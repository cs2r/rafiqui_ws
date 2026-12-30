#!/usr/bin/env python3
"""
The driver node: the only program that uses the motors.

It publishes:
  /joint_states    sensor_msgs/JointState           the robot joints, in radians
  /motor_status    diagnostic_msgs/DiagnosticArray  all the data of all the motors, 2 per second

It listens to:
  /joint_commands  sensor_msgs/JointState           where the joints must go, in radians
  /torque_on       std_msgs/String                  'all', a joint, a motor or a group (r_hand)
  /torque_off      std_msgs/String                  the same names
  /reboot          std_msgs/String                  the same names, Dynamixels only

A joint moves only after its torque is switched on with /torque_on.
"""

import math
import os
import queue
import signal
import sys
import threading
import time

from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import String
import yaml

from .robot import (describe_hardware_error, DXMotor, elbow_to_motors, HWMotor,
                    motors_to_elbow, REBOOT_TIME, Robot)

BLOCKED_ERROR = 12.0    # degrees: a joint this far behind its goal ...
BLOCKED_TIME = 1.0      # ... for this many seconds is blocked: it stops pushing
COMMAND_GAP = 0.5       # after torque on, or when blocked, a joint takes a command only after a
COMMAND_NEAR = 5.0      # pause this long (s), or if it is this close (deg): see Joint.command()
RECONNECT_TIME = 1.0    # seconds between two tries to find a lost USB device
MAX_AGE = 0.5           # seconds: an older reading does not count any more
WRIST_MAX_AGE = 1.5     # the servo board is slow when a servo misses an answer
HAND_MAX_AGE = 60.0     # the neck and hand servos are not read while a wrist moves
QUIET_TIME = 1.5        # seconds after a motion before all of them are read again
LIMIT_MARGIN = 3.0      # degrees: a reading this little past a limit is published as the limit
SILENT = 5              # a motor that misses this many answers is only asked now and then
SILENT_TIME = 2.0       # seconds between two questions to a silent servo (it takes 0.25 s)
HANDS_GROUP = 4         # how many neck and hand servos are read together with the wrists


class Joint:
    """One joint. All its angles are in degrees."""

    def __init__(self, name, motor, motors, sign=1, limits=None):
        self.name = name
        self.motor = motor          # motor name, or r_elbow, r_forearm, l_elbow, l_forearm
        self.motors = motors        # its DXMotor / HWMotor objects: two for the elbow
        self.sign = sign
        self.min, self.max = limits or (-math.inf, math.inf)
        if isinstance(motors[0], DXMotor):
            self.max_age = MAX_AGE
        else:
            self.max_age = WRIST_MAX_AGE if limits else HAND_MAX_AGE

        self.position = None        # the last reading
        self.read_time = 0.0
        self.goal = None            # where the commands want it
        self.setpoint = None        # where we send it now, on its way to the goal
        self.sent = None            # the last setpoint a servo got
        self.good_time = 0.0        # the last time it was close to its setpoint
        self.command_time = 0.0
        self.blocked = False
        self.waiting = False        # it does not take every command, see command()
        self.refused = None         # the last goal that it did not take

    def torque_on(self):
        return all(motor.torque_on for motor in self.motors)

    def is_fresh(self):
        return self.position is not None and time.monotonic() - self.read_time < self.max_age

    def published_position(self):
        """Return the position for /joint_states: MoveIt does not plan from outside a limit."""
        if self.min - LIMIT_MARGIN < self.position < self.max + LIMIT_MARGIN:
            return min(max(self.position, self.min), self.max)
        return self.position

    def read(self, positions):
        """Take the position from the motor readings {name: degrees}. True if it is new."""
        values = [positions.get(motor.name) for motor in self.motors]
        if None in values:
            return False
        if len(values) == 2:
            elbow, forearm = motors_to_elbow(*values)
            value = elbow if self.motor.endswith('elbow') else forearm
        else:
            value = values[0]
        self.position = value * self.sign
        self.read_time = time.monotonic()
        return True

    def stop(self):
        """Stay where it is now."""
        self.goal = self.setpoint = self.position

    def forget(self):
        """Torque is off: there is no goal any more."""
        self.goal = self.setpoint = self.sent = None
        self.blocked = False

    def command(self, goal):
        """Set a new goal. False if the joint cannot take it."""
        now = time.monotonic()
        paused = now - self.command_time > COMMAND_GAP
        self.command_time = now
        if self.setpoint is None:
            return False
        # The controllers repeat their last goal all the time. After torque on, or when the
        # joint was blocked, that goal can be far away: do not go back to it
        if self.waiting and not paused and abs(goal - self.position) > COMMAND_NEAR:
            return False
        self.waiting = self.blocked = False
        self.goal = min(max(goal, self.min), self.max)
        return True

    def step(self, max_step):
        """Move the setpoint to the goal, not more than max_step degrees."""
        self.setpoint += min(max(self.goal - self.setpoint, -max_step), max_step)


class DriverNode(Node):

    def __init__(self):
        super().__init__('driver_node')
        config = os.path.join(get_package_share_directory('rafiqui_ros_driver'), 'config')
        config_file = self.declare_parameter(
            'config_file', os.path.join(config, 'config.json')).value
        joints_file = self.declare_parameter(
            'joints_file', os.path.join(config, 'joints.yaml')).value
        self.rate = self.declare_parameter('rate', 50.0).value              # loops per second
        self.max_speed = self.declare_parameter('max_speed', 30.0).value    # degrees per second

        self.robot = Robot(config_file)
        self.joints = {}            # every joint, neck and hand motor that can move
        self.robot_joints = []      # only the joints of the URDF, for /joint_states
        self.make_joints(joints_file)
        if not self.dx_motors:
            raise RuntimeError('no Dynamixel motor answers. Is the robot power on?')

        self.silent = {name: 0 for name in self.robot.motors}   # answers missed in a row
        self.status = {}            # motor name: its last read_status()
        self.loop_time = {}         # 'Dynamixel' / 'Hiwonder': seconds of one loop
        self.lost = set()           # the USB devices that are gone
        self.next_dx = 0            # whose turn it is to be read
        self.next_hw = 0
        self.next_silent = 0
        self.moving_time = 0.0      # the last time a wrist, neck or hand servo moved
        self.silent_time = 0.0

        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.status_pub = self.create_publisher(DiagnosticArray, '/motor_status', 10)
        self.create_subscription(JointState, '/joint_commands', self.command_cb, 10)
        for action in ('torque_on', 'torque_off', 'reboot'):
            self.create_subscription(
                String, '/' + action, lambda msg, action=action: self.request_cb(action, msg), 10)
        self.create_timer(0.5, self.publish_status)

        # Each USB device has its own loop. Only that loop uses the device, so what the
        # topics ask for waits in a queue until the loop takes it.
        self.stopping = False
        self.dx_requests = queue.Queue()
        self.hw_requests = queue.Queue()
        self.threads = [threading.Thread(target=self.loop, args=(
            'Dynamixel', self.dx_cycle, self.robot.reconnect_dx, self.dx_requests))]
        if self.robot.HWcontroller is not None:
            self.threads.append(threading.Thread(target=self.loop, args=(
                'Hiwonder', self.hw_cycle, self.reconnect_hw, self.hw_requests)))
        for thread in self.threads:
            thread.start()
        self.get_logger().info('Driver is running. Torque: /torque_on, /torque_off')

    def make_joints(self, joints_file):
        """Create the joints of joints.yaml, then one for every other motor."""
        with open(joints_file) as file:
            config = yaml.safe_load(file)
        used = set()
        for name, param in config.items():
            motor = param['motor']
            if motor.endswith(('_elbow', '_forearm')):
                names = [motor[:2] + 'elbow_1', motor[:2] + 'elbow_2']
            else:
                names = [motor]
            used.update(names)
            if any(n not in self.robot.motors for n in names):
                self.get_logger().error(f'{name}: motor missing, this joint does not work')
                continue
            self.joints[name] = Joint(name, motor, [self.robot.motors[n] for n in names],
                                      param['sign'], (param['min'], param['max']))
            self.robot_joints.append(self.joints[name])
        for name, motor in self.robot.motors.items():
            if name not in used:
                self.joints[name] = Joint(name, name, [motor])

        self.dx_motors = [m for m in self.robot.motors.values() if isinstance(m, DXMotor)]
        self.dx_joints = [j for j in self.joints.values() if isinstance(j.motors[0], DXMotor)]
        self.hw_joints = [j for j in self.joints.values() if isinstance(j.motors[0], HWMotor)]

    # ------------------------------------------------------------ topics we listen to

    def command_cb(self, msg):
        if len(msg.name) != len(msg.position):
            self.get_logger().error('/joint_commands: name and position have different lengths')
            return
        for name, position in zip(msg.name, msg.position):
            joint = self.joints.get(name)
            if math.isnan(position):
                continue                        # the controller has no command for it yet
            if joint is None or math.isinf(position):
                self.get_logger().error(f'/joint_commands: wrong joint or position: '
                                        f'{name} {position}', throttle_duration_sec=2.0)
            elif not joint.command(math.degrees(position)) and position != joint.refused:
                joint.refused = position        # say it once, not for every repeated command
                reason = ('its torque is off' if joint.setpoint is None else
                          'it is blocked' if joint.blocked else 'the command is far from it')
                self.get_logger().warning(f'{name} does not move: {reason}',
                                          throttle_duration_sec=2.0)

    def request_cb(self, action, msg):
        name = msg.data
        motors = self.joints[name].motors if name in self.joints else self.robot.find(name)
        if not motors:
            self.get_logger().error(f"/{action}: no joint, motor or group '{name}'")
            return
        self.get_logger().info(f'{action}: {name}')
        dx = [m for m in motors if isinstance(m, DXMotor)]
        hw = [m for m in motors if isinstance(m, HWMotor)]
        if action == 'reboot':
            hw = []                             # a Hiwonder servo has no reboot
        for usb, bus_motors, requests in (('Dynamixel', dx, self.dx_requests),
                                          ('Hiwonder', hw, self.hw_requests)):
            if usb in self.lost and action != 'torque_off':
                self.get_logger().error(f'{action}: not possible, {usb} USB is lost')
            elif bus_motors:                    # torque_off waits until the USB is back
                requests.put((action, bus_motors))

    # ------------------------------------------------------------ the loops

    def loop(self, name, cycle, reconnect, requests):
        """Run cycle(dt) again and again. After an error, reconnect the USB device."""
        last = time.monotonic()
        while not self.stopping:
            start = time.monotonic()
            dt, last = start - last, start
            try:
                if name in self.lost:
                    reconnect()
                    self.lost.discard(name)
                    self.get_logger().info(f'{name} USB is back')
                self.run_requests(requests)
                cycle(min(dt, 0.1))
                self.loop_time[name] = time.monotonic() - start
                wait = 1.0 / self.rate - self.loop_time[name]
            except Exception as e:
                if name not in self.lost:
                    self.lost.add(name)
                    self.get_logger().error(f'{name} USB is lost ({type(e).__name__}: {e})')
                for joint in self.dx_joints if name == 'Dynamixel' else self.hw_joints:
                    joint.forget()
                    for motor in joint.motors:      # each one must answer again first
                        self.silent[motor.name] = SILENT
                wait = RECONNECT_TIME
            if wait > 0:
                time.sleep(wait)

    def reconnect_hw(self):
        self.robot.reconnect_hw()
        for joint in self.hw_joints:
            self.silent[joint.motor] = 0        # ask all the servos again

    def run_requests(self, requests):
        """Do what the topics /torque_on, /torque_off and /reboot asked for."""
        while not requests.empty():
            action, motors = requests.get()
            if action == 'torque_off':
                try:
                    failed = self.robot.release(motors)
                except Exception:
                    requests.put((action, motors))      # USB problem: do it when it is back
                    raise
            elif action == 'torque_on':
                failed = self.robot.hold([m for m in motors if not m.torque_on])
            else:
                failed = [m.name for m in motors if not m.reboot(wait=False)]
                time.sleep(REBOOT_TIME)
                for motor in motors:
                    motor.find_lost_turns()
            if failed:
                self.get_logger().error(f'{action} failed: ' + ', '.join(failed))

    def dx_cycle(self, dt):
        names = [m.name for m in self.dx_motors if self.silent[m.name] < SILENT]
        positions = self.robot.sync_read_dx(names)
        self.count_silent(positions)
        self.move(self.dx_joints, positions, dt)
        self.publish_joint_states()     # early: the next command has time to arrive
        self.robot.sync_write_dx(self.motor_goals(self.dx_joints))

        # All the data of one motor per loop. This also finds a silent motor that is back
        motor = self.dx_motors[self.next_dx % len(self.dx_motors)]
        self.next_dx += 1
        if self.silent[motor.name] < SILENT or motor.find_lost_turns():
            before = self.status.get(motor.name)
            status = self.status[motor.name] = motor.read_status()  # also reads its torque
            if status is not None:
                self.silent[motor.name] = 0
                if status['error'] and not (before and before['error']):
                    self.report_error(motor, status, before)

    def report_error(self, motor, status, before):
        text = f'{motor.name}: {describe_hardware_error(status["error"])}, its torque is off'
        if before:
            text += f' (load before {before["load"]:.0f} %, {before["temperature"]} C)'
        self.get_logger().error(f'{text}. Use /reboot {motor.name}, then /torque_on')

    def hw_cycle(self, dt):
        now = time.monotonic()
        moving = [j for j in self.hw_joints if j.goal != j.setpoint]
        if moving:
            self.moving_time = now
        quiet = now - self.moving_time > QUIET_TIME

        # The wrists in every loop, and a few of the neck and hand servos. These often miss
        # an answer when their torque is on, and then the board stops for 0.4 s: so while
        # something moves, ask only the ones that move
        answering = [j for j in self.hw_joints if self.silent[j.motor] < SILENT]
        wrists = [j.motor for j in answering if j in self.robot_joints]
        hands = [j.motor for j in answering
                 if j not in self.robot_joints and (quiet or j in moving)]
        self.next_hw += HANDS_GROUP
        names = wrists + [hands[(self.next_hw + i) % len(hands)]
                          for i in range(min(HANDS_GROUP, len(hands)))]
        # A silent servo makes the board slow: ask it alone, and only when nothing moves
        silent = [j.motor for j in self.hw_joints if j not in answering]
        if silent and quiet and now - self.silent_time > SILENT_TIME:
            self.silent_time = now
            self.next_silent += 1
            names = [silent[self.next_silent % len(silent)]]

        positions = self.robot.hw_read(names)
        self.count_silent(positions)
        for name in positions:
            if self.silent[name] == SILENT:
                self.get_logger().warn(f'{name} does not answer')
            elif self.silent[name] and name in wrists:
                self.get_logger().warn(f'{name} missed an answer')
        self.move(self.hw_joints, positions, dt)

        moving = [j for j in self.hw_joints if j.setpoint != j.sent]
        if moving:
            self.robot.hw_write(self.motor_goals(moving), int(1000 * max(dt, 0.02)))
            for joint in moving:
                joint.sent = joint.setpoint

    def count_silent(self, positions):
        for name, position in positions.items():
            self.silent[name] = self.silent[name] + 1 if position is None else 0

    def move(self, joints, positions, dt):
        """Take the new readings and move every setpoint one step to its goal."""
        now = time.monotonic()
        for joint in joints:
            is_new = joint.read(positions)
            if not joint.torque_on():
                joint.forget()
            elif joint.setpoint is None:
                if is_new:                          # torque was just switched on
                    joint.stop()
                    joint.sent = joint.setpoint     # it already holds there
                    joint.waiting = True
                    joint.good_time = now
            elif not joint.is_fresh():
                joint.goal = joint.setpoint         # no answer: do not move it blindly
            else:
                if is_new and abs(joint.setpoint - joint.position) < BLOCKED_ERROR:
                    joint.good_time = now
                elif is_new and now - joint.good_time > BLOCKED_TIME:
                    self.get_logger().error(
                        f'{joint.name} is blocked at {joint.position:.0f} deg, '
                        f'goal {joint.goal:.0f} deg: it stops here')
                    joint.stop()
                    joint.blocked = joint.waiting = True
                joint.step(self.max_speed * dt)

    def motor_goals(self, joints):
        """Joint setpoints -> {motor name: degrees}."""
        angles = {j.motor: j.setpoint * j.sign for j in joints if j.setpoint is not None}
        for side in ('r_', 'l_'):
            if side + 'elbow' in angles and side + 'forearm' in angles:
                angles[side + 'elbow_1'], angles[side + 'elbow_2'] = elbow_to_motors(
                    angles[side + 'elbow'], angles[side + 'forearm'])
            angles.pop(side + 'elbow', None)
            angles.pop(side + 'forearm', None)
        return angles

    # ------------------------------------------------------------ topics we publish

    def publish_joint_states(self):
        joints = [j for j in self.robot_joints if j.is_fresh()]
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = [j.name for j in joints]
        msg.position = [math.radians(j.published_position()) for j in joints]
        self.joint_pub.publish(msg)

    def publish_status(self):
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()

        driver = DiagnosticStatus(name='driver', message='OK')
        if self.lost:
            driver.level = DiagnosticStatus.ERROR
            driver.message = 'USB lost: ' + ', '.join(sorted(self.lost))
        for name, seconds in list(self.loop_time.items()):
            driver.values.append(KeyValue(key=name + ' loop ms', value=f'{1000 * seconds:.1f}'))
        msg.status.append(driver)

        for name, motor in self.robot.motors.items():
            msg.status.append(self.motor_status(name, motor))
        for name in self.robot.missing:
            msg.status.append(DiagnosticStatus(name=name, level=DiagnosticStatus.STALE,
                                               message='not found at the start'))
        self.status_pub.publish(msg)

    def motor_status(self, name, motor):
        joints = [j for j in self.joints.values() if motor in j.motors]
        data = {}
        if isinstance(motor, DXMotor):
            data.update(self.status.get(name) or {})
        elif joints[0].is_fresh():
            data['position'] = joints[0].position * joints[0].sign
        error = data.pop('error', 0)
        data['torque_on'] = motor.torque_on
        data['joints'] = ' '.join(j.name for j in joints)

        status = DiagnosticStatus(name=name, message='OK')
        if 'position' not in data or self.silent[name] >= SILENT:
            status.level, status.message = DiagnosticStatus.ERROR, 'no answer'
        elif error:
            status.level = DiagnosticStatus.ERROR
            status.message = describe_hardware_error(error)
        elif any(j.blocked for j in joints):
            status.level, status.message = DiagnosticStatus.WARN, 'blocked'
        status.values = [KeyValue(key=key, value=f'{value:.1f}' if isinstance(value, float)
                                  else str(value)) for key, value in data.items()]
        return status

    # ------------------------------------------------------------ the end

    def close(self):
        """Stop the loops, then switch every motor off."""
        self.stopping = True
        for thread in self.threads:
            thread.join(timeout=3.0)
        self.robot.release_all()


def main():
    # Our own Ctrl-C: a second one must not interrupt release_all()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stop = threading.Event()
    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, lambda *args: stop.set())
    try:
        node = DriverNode()
    except (RuntimeError, OSError) as e:    # no USB, no config file, another driver running
        print(f'ERROR: {e}', file=sys.stderr)
        sys.exit(1)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while not stop.is_set():
            executor.spin_once(timeout_sec=0.1)
    finally:
        node.close()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
