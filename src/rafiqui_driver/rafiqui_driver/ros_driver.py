#!/usr/bin/env python3
import contextlib
import signal
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from std_msgs.msg import Int32, Empty, String
from ament_index_python.packages import get_package_share_directory
import os
from .robot import Robot
from .moveit_interface import MoveItInterface

ELBOW_GROUPS = {"r": "r_elbow_forearm", "l": "l_elbow_forearm"}


PKG = 'rafiqui_driver'


class RobotNode(Node):
    def __init__(self):
        super().__init__('Robot_Node')
        # Motor list, IDs, offsets and the serial port: config/config.json by default
        self.declare_parameter('config_file', os.path.join(
            get_package_share_directory(PKG), 'config', 'config.json'))
        config_path = self.get_parameter('config_file').value
        self.get_logger().info(f'Loading robot config {config_path}')
        robot = Robot(config_path)
        self.robot = robot
        self.motors = robot.motors

        for motor_name in self.motors.keys():
            self.create_subscription(Int32, f'/{motor_name}/cmd', self.create_callback(motor_name), 1)

        # elbow_1 and elbow_2 work as a pair (elbow = difference, forearm = sum),
        # so moving only one of them twists the joint. These topics move the
        # elbow and the forearm as joints: /r_elbow/cmd, /r_forearm/cmd, etc.
        self.elbow_goals = {}
        for side, group_name in ELBOW_GROUPS.items():
            joint = getattr(robot, group_name, None)
            if joint is None:
                self.get_logger().warning(f'{group_name} not available, no /{side}_elbow and /{side}_forearm topics')
                continue
            elbow, forearm = joint.get_position()
            if elbow is None:
                self.get_logger().warning(f'Cannot read {group_name}, starting its goals at 0')
                elbow, forearm = 0.0, 0.0
            # get_position() returns the forearm with the opposite sign of set_position()
            self.elbow_goals[side] = {"elbow": elbow, "forearm": -forearm}
            self.create_subscription(Int32, f'/{side}_elbow/cmd', self.create_elbow_callback(side, "elbow"), 1)
            self.create_subscription(Int32, f'/{side}_forearm/cmd', self.create_elbow_callback(side, "forearm"), 1)

        self.create_subscription(String, "/release_all", self.release_cb, 1)
        # Clear a Dynamixel hardware error (overload, overheating, ...): data = motor name,
        # or "all" for every Dynamixel. A reboot leaves torque OFF.
        self.create_subscription(String, "/reboot_motor", self.reboot_cb, 10)
        # Torque of one motor: data = "<motor name> on" or "<motor name> off"
        self.create_subscription(String, "/set_torque", self.torque_cb, 10)

        # MoveIt link: /joint_states + /<controller>/follow_joint_trajectory
        self.declare_parameter('moveit', True)
        self.declare_parameter('joint_map', os.path.join(
            get_package_share_directory(PKG), 'config', 'moveit_joints.yaml'))
        self.declare_parameter('rate_hz', 25.0)
        self.declare_parameter('max_velocity', 0.5)     # rad/s, safety cap on every joint
        self.declare_parameter('goal_tolerance', 0.05)  # rad, final position error allowed
        self.declare_parameter('goal_time', 1.0)        # s allowed after the trajectory end
        self.declare_parameter('limit_margin', 0.02)    # rad, readings this close past a limit are clamped
        self.moveit = None
        if self.get_parameter('moveit').value:
            p = lambda name: self.get_parameter(name).value
            self.moveit = MoveItInterface(
                self, robot, p('joint_map'), rate_hz=p('rate_hz'), max_velocity=p('max_velocity'),
                goal_tolerance=p('goal_tolerance'), goal_time=p('goal_time'),
                limit_margin=p('limit_margin'),
                on_elbow_command=self.elbow_commanded)

        self.get_logger().info('Robot node is running!')

    def elbow_commanded(self, group_name, elbow, forearm):
        # Keep the /<side>_elbow and /<side>_forearm topic goals in step with MoveIt
        for side, name in ELBOW_GROUPS.items():
            if name == group_name and side in self.elbow_goals:
                self.elbow_goals[side] = {"elbow": elbow, "forearm": forearm}

    def create_callback(self, motor_name):
        def callback(msg):
            motor = self.motors[motor_name]
            motor.set_position(msg.data)
            self.get_logger().debug(f'Received command for {motor_name}: {msg.data}')

        return callback

    def create_elbow_callback(self, side, axis):
        def callback(msg):
            goals = self.elbow_goals[side]
            goals[axis] = msg.data
            getattr(self.robot, ELBOW_GROUPS[side]).set_position(goals["elbow"], goals["forearm"])
            self.get_logger().debug(f'Received {side}_{axis} command: {msg.data}')

        return callback

    def reboot_cb(self, msg):
        if msg.data == 'all':
            motors = [m for m in self.motors.values() if hasattr(m, 'reboot')]
        else:
            motor = self.motors.get(msg.data)
            if motor is None or not hasattr(motor, 'reboot'):
                self.get_logger().error(f"/reboot_motor: no Dynamixel motor called '{msg.data}'")
                return
            motors = [motor]
        if self.moveit:
            self.moveit.stop_all(f'rebooting {msg.data}')
        names = ', '.join(m.name for m in motors)
        self.get_logger().warning(f"Rebooting {names}: torque stays OFF until the next command")
        lock = self.moveit.lock if self.moveit else contextlib.nullcontext()
        with lock:
            for m in motors:
                m.reboot()
            if len(motors) > 1:
                time.sleep(0.5)   # let them start up again before the next bus read

    def torque_cb(self, msg):
        parts = msg.data.split()
        if len(parts) != 2 or parts[1] not in ('on', 'off') or parts[0] not in self.motors:
            self.get_logger().error(f"/set_torque: expected '<motor> on|off', got '{msg.data}'")
            return
        motor, on = self.motors[parts[0]], parts[1] == 'on'
        if self.moveit:
            ok = self.moveit.set_motor_torque(motor, on)
        else:
            ok = motor.hold() if on else (motor.release() or True)
        if ok:
            self.get_logger().info(f"{motor.name}: torque {'ON (holding its position)' if on else 'OFF'}")
        else:
            self.get_logger().error(f"{motor.name}: could not switch torque {parts[1]} (no answer)")

    def release_cb(self, msg):
        self.get_logger().info(f"releasing-{msg.data}")
        if self.moveit:
            # otherwise the next control cycle would switch torque back on
            self.moveit.stop_all('robot released')
        self.robot.release_all()


def main(args=None):
    rclpy.init(args=args)
    try:
        ctrl_node = RobotNode()
    except RuntimeError as e:   # port busy or missing, bad config, another driver running
        print(f"ERROR: {e}", file=sys.stderr, flush=True)
        rclpy.try_shutdown()
        sys.exit(1)
    my_robot = ctrl_node.robot
    time.sleep(2)
    # Several threads, so a MoveIt action can wait for its trajectory while the
    # control loop runs. Bus access stays in the node's default (mutually
    # exclusive) callback group, so it is never used by two callbacks at once.
    executor = MultiThreadedExecutor()
    executor.add_node(ctrl_node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # A second Ctrl-C (or the launch's SIGINT/SIGTERM) arriving now would stop
        # release_all() halfway and leave some motors with torque on.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        # The control loop may still be in the middle of a bus transaction in
        # another executor thread: stop it and wait, or its read collides with
        # the torque-off commands on the serial line.
        if ctrl_node.moveit:
            ctrl_node.moveit.timer.cancel()
        executor.shutdown(timeout_sec=2.0)
        bus_lock = ctrl_node.moveit.lock if ctrl_node.moveit else contextlib.nullcontext()
        with bus_lock:
            my_robot.release_all()
        ctrl_node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
