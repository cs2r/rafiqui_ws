"""
Rafiqui robot + MoveIt + RViz in one launch: driver, robot model, move_group, RViz.

  ros2 launch rafiqui_driver moveit.launch.py
  ros2 launch rafiqui_driver moveit.launch.py max_velocity:=0.5
  ros2 launch rafiqui_driver moveit.launch.py rviz:=false        # no screen (Pi)
  ros2 launch rafiqui_driver moveit.launch.py driver:=false      # driver runs on another computer
  ros2 launch rafiqui_driver moveit.launch.py home_on_start:=false  # don't move to 'home' at start
  ros2 launch rafiqui_driver moveit.launch.py driver:=false description:=false
      # driver and robot model already running (robot.launch.py; the GUI's Start MoveIt button)

Starts:
  - robot_node (launch/driver.launch.py): motors, /joint_states, the
    FollowJointTrajectory action servers MoveIt sends trajectories to
  - robot_state_publisher and the world -> base_link transform
  - move_group (rafiqui_v2_moveit_config)
  - RViz with the MotionPlanning panel
  - go_home: once everything is up, moves both arms to the SRDF pose 'home'
    through MoveIt (home_on_start:=true), all groups at once, then exits

Needs the rafiqui_v2 and rafiqui_v2_moveit_config packages and MoveIt.
driver.launch.py alone needs none of them.
Do NOT also start another driver: only one program may own the serial ports.
"""
import os

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = 'rafiqui_driver'
SHARE = get_package_share_directory(PKG)

ARGS = {
    'driver': ('true', 'Start the driver here; false when it runs on another computer'),
    'rviz': ('true', 'Start RViz'),
    'description': ('true', 'Publish /robot_description and TF; false when another launch '
                            'already does (robot.launch.py)'),
    'max_velocity': ('0.5', 'Joint speed limit in rad/s, used by both the driver and MoveIt'),
    'rate_hz': ('25.0', 'Driver control loop rate'),
    'start_tolerance': ('0.05', 'rad: how far the arm may be from the start of a plan '
                                '(MoveIt default 0.01 is too tight for real servos)'),
    'config_file': (os.path.join(SHARE, 'config', 'config.json'), 'Motor config (IDs, offsets, serial port)'),
    'joint_map': (os.path.join(SHARE, 'config', 'moveit_joints.yaml'), 'URDF joint -> motor map'),
    'unity': ('false', 'Also start the Unity ros_tcp_endpoint'),
    'home_on_start': ('true', "Move the arms to the SRDF pose 'home' once everything is up"),
    'home_delay': ('2.0', "s to wait before the move to 'home' (after everything is ready)"),
}


def truthy(value):
    return value.lower() in ('1', 'true', 'yes')


def launch_setup(context):
    a = {k: LaunchConfiguration(k).perform(context) for k in ARGS}
    try:
        from moveit_configs_utils import MoveItConfigsBuilder
        moveit_share = get_package_share_directory('rafiqui_v2_moveit_config')
    except (ImportError, PackageNotFoundError) as e:
        raise RuntimeError(
            f'MoveIt or rafiqui_v2_moveit_config is not installed ({e}). Install MoveIt '
            '(ros-jazzy-moveit) and build rafiqui_v2 + rafiqui_v2_moveit_config, or run the '
            'driver only: ros2 launch rafiqui_driver driver.launch.py') from None

    moveit_config = (
        MoveItConfigsBuilder('rafiqui_v2', package_name='rafiqui_v2_moveit_config')
        .trajectory_execution(file_path='config/moveit_controllers.yaml')
        .to_moveit_configs()
    )

    # MoveIt must plan within the driver's speed cap, otherwise the driver falls
    # behind the plan and MoveIt cancels it (TIMED_OUT / CONTROL_FAILED).
    max_velocity = float(a['max_velocity'])
    planning = moveit_config.joint_limits['robot_description_planning']
    # The driver's max_velocity is already the speed limit: don't let MoveIt's
    # default 10 % scaling slow it down by another factor of ten.
    planning['default_velocity_scaling_factor'] = 1.0
    for limits in planning['joint_limits'].values():
        limits['has_velocity_limits'] = True
        limits['max_velocity'] = min(float(limits.get('max_velocity', max_velocity)), max_velocity)
    moveit_config.trajectory_execution['trajectory_execution']['allowed_start_tolerance'] = \
        float(a['start_tolerance'])

    actions = []
    if truthy(a['driver']):
        # Same driver launch as on its own; the robot model comes from below.
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(SHARE, 'launch', 'driver.launch.py')),
            launch_arguments={
                'config_file': a['config_file'],
                'joint_map': a['joint_map'],
                'max_velocity': a['max_velocity'],
                'rate_hz': a['rate_hz'],
                'description': 'false',
                'unity': a['unity'],
            }.items()))

    if truthy(a['description']):
        actions += [
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                output='log',
                parameters=[moveit_config.robot_description],
            ),
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='world_to_base_link',
                output='log',
                arguments=['--frame-id', 'world', '--child-frame-id', 'base_link'],
            ),
        ]

    actions += [
        Node(
            package='moveit_ros_move_group',
            executable='move_group',
            output='screen',
            parameters=[moveit_config.to_dict()],
        ),
    ]

    if truthy(a['home_on_start']):
        actions.append(Node(
            package=PKG,
            executable='go_home',
            output='screen',
            parameters=[moveit_config.robot_description_semantic,
                        {'pose': 'home', 'delay': float(a['home_delay'])}],
        ))

    if truthy(a['rviz']):
        actions.append(Node(
            package='rviz2',
            executable='rviz2',
            output='log',
            arguments=['-d', os.path.join(moveit_share, 'config', 'moveit.rviz')],
            parameters=[
                moveit_config.robot_description,
                moveit_config.robot_description_semantic,
                moveit_config.robot_description_kinematics,
                moveit_config.planning_pipelines,
                moveit_config.joint_limits,
            ],
        ))
    return actions


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in ARGS.items()]
        + [OpaqueFunction(function=launch_setup)])
