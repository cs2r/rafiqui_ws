"""
Rafiqui robot with its status window: driver + robot model + robot_gui.

  ros2 launch rafiqui_driver robot.launch.py
  ros2 launch rafiqui_driver robot.launch.py max_velocity:=2.0

MoveIt is not started here: press "Start MoveIt" in the window. It runs
  ros2 launch rafiqui_driver moveit.launch.py driver:=false description:=false
with this launch's max_velocity, and "Stop MoveIt" ends it again.

Closing the window does not stop the driver (the motors keep their torque, so
the arms do not drop). The window's Shutdown button, or Ctrl-C here, stops
everything (the driver releases all motors on the way out).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = 'rafiqui_driver'
SHARE = get_package_share_directory(PKG)
SHUTDOWN_EXIT_CODE = 3   # robot_gui exits with this when its Shutdown button is pressed

ARGS = {
    'max_velocity': ('0.5', 'Joint speed limit in rad/s (driver, and MoveIt when started from the window)'),
    'rate_hz': ('25.0', 'Driver control loop rate'),
    'config_file': (os.path.join(SHARE, 'config', 'config.json'), 'Motor config (IDs, offsets, serial port)'),
    'joint_map': (os.path.join(SHARE, 'config', 'moveit_joints.yaml'), 'URDF joint -> motor map'),
    'unity': ('false', 'Also start the Unity ros_tcp_endpoint'),
    'gui': ('true', 'Open the status window'),
}


def launch_setup(context):
    a = {k: LaunchConfiguration(k).perform(context) for k in ARGS}
    actions = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(SHARE, 'launch', 'driver.launch.py')),
        launch_arguments={
            'config_file': a['config_file'],
            'joint_map': a['joint_map'],
            'max_velocity': a['max_velocity'],
            'rate_hz': a['rate_hz'],
            # robot model + TF from here, so MoveIt (started later) does not need to
            'description': 'true',
            'unity': a['unity'],
        }.items())]
    if a['gui'].lower() in ('1', 'true', 'yes'):
        gui = Node(
            package=PKG,
            executable='robot_gui',
            output='screen',
            additional_env={'RAFIQUI_ROBOT_LAUNCH': '1'},
        )

        def on_gui_exit(event, context):
            if event.returncode == SHUTDOWN_EXIT_CODE:
                return [EmitEvent(event=Shutdown(reason='Shutdown pressed in the robot window'))]
            return []

        actions += [gui, RegisterEventHandler(OnProcessExit(target_action=gui, on_exit=on_gui_exit))]
    return actions


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in ARGS.items()]
        + [OpaqueFunction(function=launch_setup)])
