"""
Start the robot, made like the Panda example (moveit_gazebo_obb.py in moveit2_obb).

The driver, the MoveIt controllers (ros2_control), the MoveIt node, and RViz with
move_group for its "Plan & Execute" button.

  ros2 launch rafiqui_ros_driver robot.launch.py
  ros2 launch rafiqui_ros_driver robot.launch.py max_speed:=15.0   # slower
  ros2 launch rafiqui_ros_driver robot.launch.py rviz:=false       # no window
  ros2 launch rafiqui_ros_driver robot.launch.py driver:=false     # it runs somewhere else

The motors stay off until you send /torque_on.
"""

import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

CONFIG = os.path.join(get_package_share_directory('rafiqui_ros_driver'), 'config')
MOVEIT_CONFIG = get_package_share_directory('rafiqui_v2_moveit_config')


def start(context):
    max_speed = float(LaunchConfiguration('max_speed').perform(context))

    moveit_config = (
        MoveItConfigsBuilder('rafiqui_v2', package_name='rafiqui_v2_moveit_config')
        .robot_description(file_path=os.path.join(CONFIG, 'rafiqui_v2_real.urdf.xacro'))
        .trajectory_execution(file_path='config/moveit_controllers.yaml')
        .moveit_cpp(file_path=os.path.join(CONFIG, 'moveit_cpp.yaml'))
        .to_moveit_configs()
    )
    # MoveIt must plan a little slower than the driver allows, or the arm falls behind
    planning = moveit_config.joint_limits['robot_description_planning']
    for limits in planning['joint_limits'].values():
        limits['max_velocity'] = min(limits['max_velocity'], 0.95 * math.radians(max_speed))
    # The defaults of MoveIt are too strict for real motors
    execution = moveit_config.trajectory_execution['trajectory_execution']
    execution['allowed_start_tolerance'] = 0.05         # rad
    execution['allowed_goal_duration_margin'] = 1.5     # seconds

    # The real robot (Gazebo in the Panda example)
    driver_node = Node(
        package='rafiqui_ros_driver',
        executable='driver_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('driver')),
        additional_env={'PYTHONUNBUFFERED': '1'},       # show its messages at once
        parameters=[{'max_speed': max_speed}],
        on_exit=Shutdown(reason='the driver has stopped'),
    )

    # The MoveIt controllers: they follow the paths and send /joint_commands to the driver
    ros2_control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        output='screen',
        parameters=[os.path.join(CONFIG, 'ros2_controllers.yaml')],
    )
    load_controllers = Node(
        package='controller_manager',
        executable='spawner',
        output='screen',
        arguments=['chest_controller', 'right_arm_controller', 'left_arm_controller'],
    )

    # The MoveIt node: it receives the target poses, plans and executes
    moveit_py_node = Node(
        package='rafiqui_ros_driver',
        executable='moveit_node',
        output='screen',
        parameters=[moveit_config.to_dict()],
    )

    # The same for RViz: "Plan & Execute" asks move_group, not the MoveIt node
    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[moveit_config.to_dict(), moveit_config.planning_pipelines],
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='log',
        parameters=[moveit_config.robot_description],
    )
    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        output='log',
        arguments=['--frame-id', 'world', '--child-frame-id', 'base_link'],
    )
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        output='log',
        condition=IfCondition(LaunchConfiguration('rviz')),
        arguments=['-d', os.path.join(MOVEIT_CONFIG, 'config', 'moveit.rviz')],
        parameters=[moveit_config.robot_description, moveit_config.robot_description_semantic,
                    moveit_config.robot_description_kinematics, moveit_config.planning_pipelines,
                    moveit_config.joint_limits],
    )

    return [driver_node, ros2_control_node, load_controllers, moveit_py_node,
            move_group_node, robot_state_publisher, static_tf, rviz_node]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('driver', default_value='true', description='Start the driver'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),
        DeclareLaunchArgument('max_speed', default_value='30.0',
                              description='The fastest a joint may move, in degrees per second'),
        OpaqueFunction(function=start),
    ])
