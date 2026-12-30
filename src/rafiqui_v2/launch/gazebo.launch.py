import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    # Package paths
    package_name = 'rafiqui_v2'
    package_share = get_package_share_directory(package_name)

    xacro_file = os.path.join(package_share, 'urdf', 'rafiqui_v2_gazebo.urdf.xacro')
    rviz_config_file = os.path.join(package_share, 'rviz', 'urdf.rviz')

    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    # Arguments
    rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='false',
        description='Also launch RViz'
    )
    world_arg = DeclareLaunchArgument(
        'world',
        default_value='empty.sdf',
        description='Gazebo world file'
    )

    software_rendering_arg = DeclareLaunchArgument(
        'software_rendering',
        default_value='false',
        description='Render with Mesa llvmpipe (use if Gazebo still flickers, e.g. in a VM)'
    )

    # Gazebo's Ogre2 renderer flickers in native Wayland windows; use X11 (XWayland)
    qt_xcb = SetEnvironmentVariable('QT_QPA_PLATFORM', 'xcb')
    software_rendering = SetEnvironmentVariable(
        'LIBGL_ALWAYS_SOFTWARE', '1',
        condition=IfCondition(LaunchConfiguration('software_rendering'))
    )

    # Let Gazebo resolve package://rafiqui_v2/meshes/...
    gz_resource_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        os.path.dirname(package_share)
    )

    # Gazebo
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': ['-r ', LaunchConfiguration('world')]}.items()
    )

    # Robot State Publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }]
    )

    # Spawn the robot from /robot_description
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=['-topic', 'robot_description', '-name', 'rafiqui_v2']
    )

    # Bridge sim clock and joint states to ROS
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
        ]
    )

    # RViz2
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz'))
    )

    return LaunchDescription([
        rviz_arg,
        world_arg,
        software_rendering_arg,
        qt_xcb,
        software_rendering,
        gz_resource_path,
        gazebo,
        robot_state_publisher,
        spawn_robot,
        bridge,
        rviz
    ])
