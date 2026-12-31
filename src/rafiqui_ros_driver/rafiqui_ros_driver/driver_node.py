#!/usr/bin/env python3
"""
The driver node: it reads the robot, switches the torque of the motors and moves the joints.

It publishes:
  /joint_states   sensor_msgs/JointState           the robot joints in radians, 10 per second
  /motor_status   diagnostic_msgs/DiagnosticArray  all the motors, 1 per second

It listens to:
  /goal_command   sensor_msgs/JointState   the goals of joints in radians
  /torque_on      std_msgs/String    'all', a group (right_arm), a joint or a motor
  /torque_off     std_msgs/String    the same names
  /reboot         std_msgs/String    the same names: restart Dynamixels, to clear an error
  /stop_all       std_msgs/Empty     release all the motors and stop the node

The names and the limits of the joints are in config/joints.yaml.
Torque on: a motor holds where it is now.
When the node stops, it switches all the motors off: the arms drop.
"""

import math
import os
import signal
import sys
import termios

from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, String
import yaml

from .robot import (describe_hardware_error, DXMotor, elbow_to_motors, GOAL_POSITION_ADD,
                    HWMotor, motors_to_elbow, Robot)

CONFIG = os.path.join(get_package_share_directory('rafiqui_ros_driver'), 'config')

SPEED = 0.0                 # degrees per second of a joint, 0: full speed
ACCELERATION = 100.0        # how fast the speed rises and falls: degrees per second in one second

# The registers of a Dynamixel for a move
FULL_SPEED_ADD = 44         # "Velocity Limit": the full speed of this motor
ACCELERATION_ADD = 108      # "Profile Acceleration"
SPEED_ADD = 112             # "Profile Velocity"
SPEED_UNIT = 0.229 * 6      # one step of the speed, in degrees per second
ACCELERATION_UNIT = 21.4577     # one step of the acceleration, in degrees per second in one second


class DriverNode(Node):

    def __init__(self):
        super().__init__('driver_node')
        self.robot = Robot(os.path.join(CONFIG, 'config.json'))
        with open(os.path.join(CONFIG, 'joints.yaml')) as file:
            self.joints = yaml.safe_load(file)      # joint name: motor, sign, min and max
        self.servos = [n for n, m in self.robot.motors.items() if isinstance(m, HWMotor)]
        self.wrists = [n for n in self.servos if 'palm' in n]

        self.motor_angle = {}       # motor name: its angle in degrees, None: no answer
        self.joint_angle = {}       # joint name: where it is now, in degrees
        self.goals = {}             # joint name: its last goal in degrees, see start()
        self.stopping = False       # True: main() ends the node

        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.status_pub = self.create_publisher(DiagnosticArray, '/motor_status', 10)
        self.create_subscription(JointState, '/goal_command', self.goal_cb, 10)
        self.create_subscription(String, '/torque_on', self.torque_on_cb, 10)
        self.create_subscription(String, '/torque_off', self.torque_off_cb, 10)
        self.create_subscription(String, '/reboot', self.reboot_cb, 10)
        self.create_subscription(Empty, '/stop_all', self.stop_all_cb, 10)
        self.create_timer(0.1, self.publish_joints)
        self.create_timer(1.0, self.publish_motors)
        self.get_logger().info('Driver is running')

    # ------------------------------------------------------------ the joints

    def publish_joints(self):
        """Read the joints of the robot model and publish them. MoveIt and RViz use them."""
        self.read_joints(self.wrists)
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        for name, param in self.joints.items():
            # The model has no fingers and no neck. A joint that does not answer is left out
            if name.endswith('_Joint') and self.motor_angle.get(param['motor']) is not None:
                msg.name.append(name)
                msg.position.append(math.radians(self.joint_angle[name]))
        self.joint_pub.publish(msg)

    def read_joints(self, servos):
        """Read where the chest, the arms and these servos are now."""
        self.motor_angle.update(self.robot.read_many_dx())
        if servos:
            self.motor_angle.update(self.robot.read_many_hw(servos))
        for side in ('r_', 'l_'):                   # two motors move the elbow and the forearm
            p1, p2 = self.motor_angle.get(side + 'elbow_1'), self.motor_angle.get(side + 'elbow_2')
            self.motor_angle[side + 'elbow'], self.motor_angle[side + 'forearm'] = (
                (None, None) if p1 is None or p2 is None else motors_to_elbow(p1, p2))
        for name, param in self.joints.items():
            angle = self.motor_angle.get(param['motor'])
            if angle is not None:
                self.joint_angle[name] = angle * param['sign']

    # ------------------------------------------------------------ the goals

    def goal_cb(self, msg):
        """Receive the goals of joints, check them and send the good ones to the motors."""
        self.read_joints([servo for servo in self.servos if servo in msg.name])
        for name, position in zip(msg.name, msg.position):
            goal = math.degrees(position)
            problem = self.check_goal(name, goal)
            if problem:
                self.get_logger().warning(f'{name}: goal refused, {problem}')
            elif self.start(name, goal):
                self.get_logger().info(f'{name}: goal {goal:.1f} is good')
                self.goals[name] = goal
            else:
                self.get_logger().warning(f'{name}: the motor does not answer, send it again')

    def check_goal(self, name, goal):
        """Return why the goal is bad, or '' if it is good."""
        if name not in self.joints:
            return 'there is no such joint'
        if name not in self.joint_angle:
            return 'the joint does not answer'
        if not self.has_torque(name):
            return 'its torque is off'
        low, high = self.joints[name]['min'], self.joints[name]['max']
        if not low <= goal <= high:
            return f'{goal:.1f} is outside {low} to {high}'
        return ''

    def has_torque(self, name):
        return all(motor.torque_on for motor in self.find_motors(name))

    def start(self, name, goal):
        """Send the goal once: the motors make the whole move. False: it failed."""
        motors, sign = self.find_motors(name), self.joints[name]['sign']
        if isinstance(motors[0], HWMotor):          # a servo gets its speed as a time
            seconds = abs(goal - self.joint_angle[name]) / SPEED if SPEED else 0.1
            return motors[0].set_position(goal * sign, round(1000 * seconds))
        angles = [goal * sign]
        if len(motors) == 2:                        # they move the elbow and the forearm together
            elbow, forearm = name[:2] + 'forearm_Y_Joint', name[:2] + 'forearm_X_Joint'
            for joint in (elbow, forearm):          # no goal yet: it stays where it is now
                self.goals.setdefault(joint, self.joint_angle[joint])
            goals = {**self.goals, name: goal}      # the other joint keeps its last goal
            angles = elbow_to_motors(goals[elbow], goals[forearm])
        return all(self.start_dx(motor, angle) for motor, angle in zip(motors, angles))

    def start_dx(self, motor, angle):
        """Start one Dynamixel: its speed rises at the beginning and falls near the goal."""
        speed = (round(SPEED * motor.gear_ratio / SPEED_UNIT) if SPEED
                 else motor.read(FULL_SPEED_ADD, 4))
        acceleration = round(ACCELERATION * motor.gear_ratio / ACCELERATION_UNIT)
        return (speed is not None and motor.write(SPEED_ADD, 4, speed)
                and motor.write(ACCELERATION_ADD, 4, acceleration)
                and motor.write(GOAL_POSITION_ADD, 4, motor.to_motor(angle)))

    # ------------------------------------------------------------ the motors

    def publish_motors(self):
        """Read all the motors and publish their data."""
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        self.read_joints(self.servos)
        for name, motor in self.robot.motors.items():
            if isinstance(motor, DXMotor):
                data = motor.read_status()          # position, torque, load, temperature ...
            elif self.motor_angle[name] is not None:
                # A servo tells only its position. Its torque is the last one we sent
                data = {'position': self.motor_angle[name], 'torque_on': motor.torque_on}
            else:
                data = None
            msg.status.append(self.make_status(motor, data))
        for motor in self.robot.missing.values():   # it did not answer at the start
            msg.status.append(self.make_status(motor, None))
        self.status_pub.publish(msg)

    def make_status(self, motor, data):
        """Make the entry of one motor. data is None if it does not answer."""
        status = DiagnosticStatus(name=motor.name, level=DiagnosticStatus.OK, message='OK')
        status.hardware_id = 'Dynamixel' if isinstance(motor, DXMotor) else 'Hiwonder'
        if data is None:
            status.level, status.message = DiagnosticStatus.ERROR, 'no answer'
            return status
        error = data.pop('error', 0)
        if error:
            status.level, status.message = DiagnosticStatus.ERROR, describe_hardware_error(error)
        for key, value in data.items():
            text = f'{value:.1f}' if isinstance(value, float) else str(value)
            status.values.append(KeyValue(key=key, value=text))
        return status

    # ------------------------------------------------------------ the torque

    def torque_on_cb(self, msg):
        """Switch motors on. They hold where they are now."""
        motors = self.find_motors(msg.data)
        failed = self.robot.hold([motor for motor in motors if not motor.torque_on])
        self.goals.clear()          # the old goals do not count any more
        self.report('Torque on', msg.data, motors, failed)

    def torque_off_cb(self, msg):
        """Switch motors off. An arm drops."""
        motors = self.find_motors(msg.data)
        self.report('Torque off', msg.data, motors, self.robot.release(motors))

    def reboot_cb(self, msg):
        """Restart Dynamixels to clear their errors. Their torque goes off: an arm drops."""
        motors = [m for m in self.find_motors(msg.data) if isinstance(m, DXMotor)]
        failed = [motor.name for motor in motors if not motor.reboot()]
        self.report('Reboot', msg.data, motors, failed)

    def stop_all_cb(self, msg):
        """Release all the motors and end the node. A launch file then stops the rest."""
        failed = self.robot.release_all()
        if failed:
            self.get_logger().error('The torque may still be ON: ' + ', '.join(failed))
        self.stopping = True

    def find_motors(self, name):
        """Return the motors of 'all', a group, a joint or one motor."""
        if name in self.joints:
            name = self.joints[name]['motor']
        if name[2:] in ('elbow', 'forearm'):        # these two joints share two motors
            name = name[:2] + 'elbow_forearm'
        return self.robot.find(name)

    def report(self, action, name, motors, failed):
        """Print what was done, and publish the new state of the motors at once."""
        if not motors:
            self.get_logger().error(f"{action}: there is no motor for '{name}'")
        elif failed:
            self.get_logger().error(f'{action}: {name}. It failed for: {", ".join(failed)}')
        else:
            self.get_logger().info(f'{action}: {name}')
        self.publish_motors()


def main():
    # Ctrl-C only sets a flag. So it never interrupts a message to the motors,
    # and a second Ctrl-C never interrupts release_all()
    stop = []
    for number in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(number, lambda *args: stop.append(True))
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        node = DriverNode()
    except (RuntimeError, OSError) as e:            # no USB, or another driver is running
        print(f'ERROR: {e}', file=sys.stderr)
        sys.exit(1)
    try:
        while not stop and not node.stopping:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (OSError, termios.error) as e:           # a USB cable was pulled out
        print(f'ERROR: {e}', file=sys.stderr)
        sys.exit(1)
    finally:
        node.robot.release_all()


if __name__ == '__main__':
    main()
