"""
Start the rafiqui_v2 robot in Gazebo (gz sim) with ros2_control and MoveIt.
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder(
            robot_name="rafiqui_v2", package_name="rafiqui_v2_moveit_config"
        )
        .robot_description(file_path="config/rafiqui_v2_gazebo.urdf.xacro")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .to_moveit_configs()
    )

    rviz_arg = DeclareLaunchArgument(
        "rviz", default_value="true", description="Launch RViz with the MoveIt plugin"
    )
    world_arg = DeclareLaunchArgument(
        "world", default_value="empty.sdf", description="Gazebo world file"
    )

    software_rendering_arg = DeclareLaunchArgument(
        "software_rendering",
        default_value="false",
        description="Render with Mesa llvmpipe (use if Gazebo still flickers, e.g. in a VM)",
    )

    # Gazebo's Ogre2 renderer flickers in native Wayland windows; use X11 (XWayland)
    qt_xcb = SetEnvironmentVariable("QT_QPA_PLATFORM", "xcb")
    software_rendering = SetEnvironmentVariable(
        "LIBGL_ALWAYS_SOFTWARE",
        "1",
        condition=IfCondition(LaunchConfiguration("software_rendering")),
    )

    # Let Gazebo resolve package://rafiqui_v2/meshes/...
    gz_resource_path = AppendEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH",
        os.path.dirname(get_package_share_directory("rafiqui_v2")),
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py"
            )
        ),
        launch_arguments={"gz_args": ["-r ", LaunchConfiguration("world")]}.items(),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="log",
        parameters=[moveit_config.robot_description, {"use_sim_time": True}],
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=["-topic", "robot_description", "-name", "rafiqui_v2"],
    )

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        output="log",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
    )

    # The controller manager runs inside Gazebo (gz_ros2_control), so spawn
    # controllers only once the robot has been created.
    controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "chest_controller",
            "right_arm_controller",
            "left_arm_controller",
        ],
        output="screen",
    )
    spawn_controllers = RegisterEventHandler(
        OnProcessExit(target_action=spawn_robot, on_exit=[controller_spawner])
    )

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict(), {"use_sim_time": True}],
    )

    rviz_config_file = os.path.join(
        get_package_share_directory("rafiqui_v2_moveit_config"),
        "config",
        "moveit.rviz",
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            {"use_sim_time": True},
        ],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    return LaunchDescription(
        [
            rviz_arg,
            world_arg,
            software_rendering_arg,
            qt_xcb,
            software_rendering,
            gz_resource_path,
            gazebo,
            robot_state_publisher,
            spawn_robot,
            clock_bridge,
            spawn_controllers,
            move_group,
            rviz_node,
        ]
    )
