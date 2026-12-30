import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():

    # Package paths
    package_name = 'rafiqui_v2'
    package_share = get_package_share_directory(package_name)

    # URDF and RViz configuration files
    urdf_file = os.path.join(
        package_share,
        'urdf',
        'rafiqui_v2.urdf'
    )

    rviz_config_file = os.path.join(
        package_share,
        'rviz/urdf.rviz'
    )

    # Read the URDF file
    with open(urdf_file, 'r') as file:
        robot_description = file.read()

    # GUI argument
    gui_arg = DeclareLaunchArgument(
        'gui',
        default_value='true',
        description='Launch the joint state publisher GUI'
    )

    gui = LaunchConfiguration('gui')

    # Joint State Publisher (without GUI)
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description
        }],
        condition=UnlessCondition(gui)
    )

    # Joint State Publisher (with GUI)
    joint_state_publisher_gui = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        output='screen',
        parameters=[{
            'robot_description': robot_description
        }],
        condition=IfCondition(gui)
    )

    # Robot State Publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description
        }]
    )

    # RViz2
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file]
    )

    return LaunchDescription([
        gui_arg,
        joint_state_publisher,
        joint_state_publisher_gui,
        robot_state_publisher,
        rviz
    ])
