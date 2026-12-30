"""
Rafiqui Python driver, to run on the robot computer (Raspberry Pi).

  ros2 launch rafiqui_driver driver.launch.py
  ros2 launch rafiqui_driver driver.launch.py max_velocity:=0.2
  ros2 launch rafiqui_driver driver.launch.py description:=true   # no PC: publish URDF + TF here
  ros2 launch rafiqui_driver driver.launch.py unity:=true         # also start ros_tcp_endpoint

Starts robot_node (motors, /joint_states, the FollowJointTrajectory action servers
for MoveIt, /<motor>/cmd, /release_all, /reboot_motor).

MoveIt and RViz run on the PC, which also publishes /robot_description and TF:
  ros2 launch rafiqui_driver moveit.launch.py driver:=false
Use the same ROS_DOMAIN_ID on both computers. Only use description:=true when
no PC launch publishes the robot model, otherwise TF is published twice.
"""
import os

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = 'rafiqui_driver'
SHARE = get_package_share_directory(PKG)

ARGS = {
    'config_file': (os.path.join(SHARE, 'config', 'config.json'), 'Motor config (IDs, offsets, serial port)'),
    'joint_map': (os.path.join(SHARE, 'config', 'moveit_joints.yaml'), 'URDF joint -> motor map'),
    'max_velocity': ('0.5', 'Joint speed limit in rad/s (match the PC launch max_velocity)'),
    'rate_hz': ('25.0', 'Control loop rate'),
    'description': ('false', 'Also publish /robot_description and TF (robot_state_publisher) from here'),
    'unity': ('false', 'Also start the Unity ros_tcp_endpoint'),
}


def truthy(value):
    return value.lower() in ('1', 'true', 'yes')


def launch_setup(context):
    a = {k: LaunchConfiguration(k).perform(context) for k in ARGS}
    for key in ('config_file', 'joint_map'):
        if not os.path.isfile(a[key]):
            raise RuntimeError(f'{key}: file not found: {a[key]}')

    actions = [Node(
        package=PKG,
        executable='ros_driver',
        name='robot_node',
        output='screen',
        parameters=[{
            'config_file': a['config_file'],
            'joint_map': a['joint_map'],
            'max_velocity': float(a['max_velocity']),
            'rate_hz': float(a['rate_hz']),
        }],
        # show robot.py's print() messages immediately (missing motors, READY, ...)
        additional_env={'PYTHONUNBUFFERED': '1'},
    )]

    if truthy(a['description']):
        with open(os.path.join(SHARE, 'urdf', 'rafiqui_v2.urdf')) as f:
            urdf = f.read()
        actions += [
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                output='log',
                parameters=[{'robot_description': urdf}],
            ),
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='world_to_base_link',
                output='log',
                arguments=['--frame-id', 'world', '--child-frame-id', 'base_link'],
            ),
        ]

    if truthy(a['unity']):
        try:
            endpoint = os.path.join(get_package_share_directory('ros_tcp_endpoint'), 'launch', 'endpoint.py')
            actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(endpoint)))
        except PackageNotFoundError:
            actions.append(LogInfo(msg='ros_tcp_endpoint not found: starting without the Unity TCP endpoint'))
    return actions


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in ARGS.items()]
        + [OpaqueFunction(function=launch_setup)])
