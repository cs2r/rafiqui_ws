"""Link between the Python driver and MoveIt.

MoveIt's simple controller manager (rafiqui_v2_moveit_config/config/moveit_controllers.yaml)
sends trajectories to FollowJointTrajectory action servers and reads the robot
state from /joint_states. This module provides both, on top of robot.Robot:

  /joint_states                                 sensor_msgs/JointState, URDF joint names, radians
  /<controller>/follow_joint_trajectory         control_msgs/FollowJointTrajectory
  /robot_status                                 std_msgs/String, JSON (see _publish_status)

All serial-bus I/O happens in one timer (the node's default, mutually exclusive
callback group, shared with the per-motor topic callbacks), so the bus is never
used by two callbacks at once. The action callbacks only hand a trajectory to the
timer and wait for it to finish.
"""
import json
import math
import threading
import time
import xml.etree.ElementTree as ET

import yaml
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory

from .robot import Robot, describe_hardware_error

Result = FollowJointTrajectory.Result


def elbow_to_motor_deg(elbow, forearm):
    """Elbow/forearm joint degrees -> (elbow_1, elbow_2) motor degrees.
    Same convention as the elbow group's set_position(elbow, forearm)."""
    f = -forearm
    return -elbow + f, elbow + f


def motor_deg_to_elbow(p1, p2):
    """(elbow_1, elbow_2) motor degrees -> elbow, forearm joint degrees."""
    return (p2 - p1) / 2, -(p1 + p2) / 2


class JointIO:
    """One URDF joint and the motor(s) behind it."""

    def __init__(self, name, spec, robot, logger):
        self.name = name
        self.sign = float(spec.get('sign', 1))
        if self.sign not in (1.0, -1.0):
            raise ValueError(f"{name}: sign must be 1 or -1")
        self.offset = float(spec.get('offset_rad', 0.0))
        self.kind = 'sim'
        self.motor = None
        self.group = None
        self.group_name = None
        self.axis = None
        self.position = None   # last measured, rad
        self.command = None    # last commanded, rad

        if 'motor' in spec:
            motor = robot.motors.get(spec['motor'])
            if motor is None:
                logger.warning(f"{name}: motor {spec['motor']} is missing, joint is SIMULATED")
            else:
                self.motor = motor
                self.kind = 'dx' if isinstance(motor, Robot.DXMotor) else 'hw'
        elif 'elbow_group' in spec:
            self.axis = spec.get('axis')
            if self.axis not in ('elbow', 'forearm'):
                raise ValueError(f"{name}: axis must be 'elbow' or 'forearm'")
            group = getattr(robot, spec['elbow_group'], None)
            if group is None:
                logger.warning(f"{name}: {spec['elbow_group']} is missing, joint is SIMULATED")
            else:
                self.kind = 'elbow'
                self.group = group
                self.group_name = spec['elbow_group']
        else:
            logger.info(f"{name}: no motor, joint is simulated")

        if self.kind == 'sim':
            self.position = 0.0
            self.command = 0.0

    def to_rad(self, deg):
        return self.sign * math.radians(deg) + self.offset

    def to_deg(self, rad):
        return math.degrees((rad - self.offset) * self.sign)


class ActiveTrajectory:
    """A trajectory being executed, sampled by linear interpolation."""

    def __init__(self, joints, msg, start_time, start_positions):
        self.joints = joints
        order = [msg.joint_names.index(j.name) for j in joints]
        self.times = [0.0]
        self.points = [list(start_positions)]
        for pt in msg.points:
            self.times.append(pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9)
            self.points.append([pt.positions[i] for i in order])
        self.duration = self.times[-1]
        self.start_time = start_time
        self.done = threading.Event()
        self.error_code = Result.SUCCESSFUL
        self.error_string = ''

    def sample(self, t):
        if t >= self.times[-1]:
            return self.points[-1]
        for i in range(len(self.times) - 1):
            t0, t1 = self.times[i], self.times[i + 1]
            if t < t1:
                a = 0.0 if t1 <= t0 else (t - t0) / (t1 - t0)
                return [p0 + (p1 - p0) * a for p0, p1 in zip(self.points[i], self.points[i + 1])]
        return self.points[-1]

    def finish(self, code, text=''):
        self.error_code = code
        self.error_string = text
        self.done.set()


class Controller:
    def __init__(self, name, joint_names):
        self.name = name
        self.joint_names = joint_names
        self.active = None
        self.last_result = ''   # outcome of the last trajectory, for /robot_status


class MoveItInterface:
    def __init__(self, node, robot, joint_map_file, rate_hz=25.0, max_velocity=0.5,
                 goal_tolerance=0.05, goal_time=1.0, limit_margin=0.02, on_elbow_command=None,
                 status_hz=2.0):
        self.node = node
        self.robot = robot
        self.log = node.get_logger()
        self.period = 1.0 / rate_hz
        self.max_velocity = max_velocity
        self.goal_tolerance = goal_tolerance
        self.goal_time = goal_time
        self.on_elbow_command = on_elbow_command
        self.limit_margin = limit_margin
        self.limits = {}   # joint -> (lower, upper) rad, from /robot_description
        self.lock = threading.Lock()

        with open(joint_map_file) as f:
            spec = yaml.safe_load(f)
        self.joints = {name: JointIO(name, s or {}, robot, self.log)
                       for name, s in spec['joints'].items()}
        self.controllers = {}
        for cname, jnames in spec['controllers'].items():
            unknown = [j for j in jnames if j not in self.joints]
            if unknown:
                raise ValueError(f"controller {cname}: joints not in 'joints': {unknown}")
            self.controllers[cname] = Controller(cname, jnames)

        # Elbow groups: group name -> {'elbow': JointIO, 'forearm': JointIO}
        self.elbow_groups = {}
        for j in self.joints.values():
            if j.kind == 'elbow':
                self.elbow_groups.setdefault(j.group_name, {})[j.axis] = j
        for gname, axes in self.elbow_groups.items():
            if set(axes) != {'elbow', 'forearm'}:
                raise ValueError(f"{gname} needs one 'elbow' and one 'forearm' joint")

        # Dynamixel motors read together every cycle
        self.dx_read = [j.motor for j in self.joints.values() if j.kind == 'dx']
        for gname in self.elbow_groups:
            g = self.elbow_groups[gname]['elbow'].group
            self.dx_read += [g.elbow_1, g.elbow_2]
        # Hiwonder reads are slow (USB HID): read them round-robin, one per cycle
        self.hw_joints = [j for j in self.joints.values() if j.kind == 'hw']
        self.hw_next = 0
        self.read_failures = {}
        # Hardware Error Status: one Dynamixel checked per cycle, round-robin
        self.dx_check = list({m.name: m for m in self.dx_read}.values())
        self.dx_check_next = 0
        self.faulted = {}   # motor name -> error status
        self.motor_status = {}   # motor name -> read_status() dict + 'time'

        self.status_pub = node.create_publisher(String, '/robot_status', 10)
        self.status_every = max(1, round(rate_hz / status_hz))
        self.tick_count = 0
        self.tick_times = []   # recent tick durations, s
        self.start_time = time.time()

        self.js_pub = node.create_publisher(JointState, '/joint_states', 10)
        node.create_subscription(
            String, '/robot_description', self._robot_description,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        self.action_group = ReentrantCallbackGroup()
        self.servers = []
        for ctrl in self.controllers.values():
            self.servers.append(ActionServer(
                node, FollowJointTrajectory, f'/{ctrl.name}/follow_joint_trajectory',
                execute_callback=lambda gh, c=ctrl: self._execute(c, gh),
                goal_callback=lambda req, c=ctrl: self._goal(c, req),
                cancel_callback=lambda gh: CancelResponse.ACCEPT,
                callback_group=self.action_group))

        # First read of everything (including all Hiwonder joints) before serving
        with self.lock:
            self._read(all_hw=True)
        self.last_tick = node.get_clock().now()
        self.waiting_logged = 0.0
        self.timer = node.create_timer(self.period, self._tick)
        sim = [j.name for j in self.joints.values() if j.kind == 'sim']
        self.log.info(f"MoveIt link ready: {len(self.controllers)} controllers, "
                      f"{len(self.joints)} joints at {rate_hz:.0f} Hz, max {max_velocity} rad/s"
                      + (f"; simulated joints: {', '.join(sim)}" if sim else ''))

    # ---------------------------------------------------------------- bus I/O
    def _read(self, all_hw=False):
        values = {}
        if self.dx_read:
            values = self.robot.sync_read_dx(self.dx_read)
            if all(v is None for v in values.values()):
                # the whole read failed (a corrupted reply now and then): retry once
                values = self.robot.sync_read_dx(self.dx_read)
        for j in self.joints.values():
            if j.kind == 'dx':
                self._set_measured(j, values.get(j.motor.name))
        for axes in self.elbow_groups.values():
            g = axes['elbow'].group
            p1, p2 = values.get(g.elbow_1.name), values.get(g.elbow_2.name)
            if p1 is None or p2 is None:
                self._set_measured(axes['elbow'], None)
                self._set_measured(axes['forearm'], None)
            else:
                e, f = motor_deg_to_elbow(p1, p2)
                self._set_measured(axes['elbow'], e)
                self._set_measured(axes['forearm'], f)
        if self.hw_joints:
            todo = self.hw_joints if all_hw else [self.hw_joints[self.hw_next % len(self.hw_joints)]]
            self.hw_next += 1
            for j in todo:
                try:
                    deg = j.motor.get_position()
                except Exception as e:  # USB HID errors from the xarm library
                    self.log.warning(f"{j.name}: read failed: {e}", throttle_duration_sec=5.0)
                    deg = None
                self._set_measured(j, deg)
        for j in self.joints.values():
            if j.kind == 'sim':
                j.position = j.command

    def _motor_joints(self, motor):
        out = []
        for j in self.joints.values():
            if j.motor is motor or (j.kind == 'elbow' and motor in (j.group.elbow_1, j.group.elbow_2)):
                out.append(j.name)
        return out

    def _check_hardware_error(self):
        if not self.dx_check:
            return
        motor = self.dx_check[self.dx_check_next % len(self.dx_check)]
        self.dx_check_next += 1
        info = motor.read_status()
        if info is None:
            old = self.motor_status.get(motor.name)
            if old is not None:
                old['ok'] = False
            return
        info['ok'] = True
        info['time'] = time.time()
        self.motor_status[motor.name] = info
        status = info['error']
        if status and motor.name not in self.faulted:
            self.faulted[motor.name] = status
            joints = self._motor_joints(motor)
            self.log.error(
                f"MOTOR FAULT {motor.name} (ID {motor.id}): {describe_hardware_error(status)}. "
                f"It has switched its torque off and ignores commands ({', '.join(joints)}). "
                f"Find the cause, then: ros2 topic pub --once /reboot_motor std_msgs/msg/String "
                f"\"{{data: {motor.name}}}\"")
            for ctrl in self.controllers.values():
                tr = ctrl.active
                if tr is not None and any(j.name in joints for j in tr.joints):
                    ctrl.active = None
                    tr.finish(Result.PATH_TOLERANCE_VIOLATED,
                              f"motor {motor.name} fault: {describe_hardware_error(status)}")
        elif not status and motor.name in self.faulted:
            del self.faulted[motor.name]
            self.log.info(f"{motor.name}: hardware error cleared")

    def _set_measured(self, j, deg):
        if deg is None:
            n = self.read_failures.get(j.name, 0) + 1
            self.read_failures[j.name] = n
            # one missed reading is harmless (the last value is kept): only
            # report a motor that stays silent
            if n in (3, 25) or n % 250 == 0:
                self.log.warning(f"{j.name}: no position from the motor ({n} times)")
            return
        self.read_failures[j.name] = 0
        j.position = j.to_rad(deg)

    def _write(self, joints):
        dx_goals = {}
        hw_goals = {}
        groups = set()
        for j in joints:
            if j.kind == 'dx':
                dx_goals[j.motor] = j.to_deg(j.command)
            elif j.kind == 'hw':
                hw_goals[j.motor] = j.to_deg(j.command)
            elif j.kind == 'elbow':
                groups.add(j.group_name)
        for gname in groups:
            axes = self.elbow_groups[gname]
            e_j, f_j = axes['elbow'], axes['forearm']
            e_rad = e_j.command if e_j.command is not None else e_j.position
            f_rad = f_j.command if f_j.command is not None else f_j.position
            if e_rad is None or f_rad is None:
                continue
            elbow, forearm = e_j.to_deg(e_rad), f_j.to_deg(f_rad)
            m1, m2 = elbow_to_motor_deg(elbow, forearm)
            g = e_j.group
            dx_goals[g.elbow_1] = m1
            dx_goals[g.elbow_2] = m2
            if self.on_elbow_command:
                self.on_elbow_command(gname, elbow, forearm)
        self.robot.sync_write_dx(dx_goals)
        if hw_goals:
            # all Hiwonder servos (both wrists of both arms) in one USB message
            try:
                self.robot.hw_write(hw_goals, duration=self.period * 1000)
            except Exception as e:  # USB HID errors from the xarm library
                self.log.warning(f"Hiwonder write failed: {e}", throttle_duration_sec=5.0)

    # ---------------------------------------------------------------- control loop
    def _tick(self):
        t0 = time.monotonic()
        now = self.node.get_clock().now()
        dt = min((now - self.last_tick).nanoseconds * 1e-9, 2 * self.period)
        self.last_tick = now
        max_step = self.max_velocity * dt

        with self.lock:
            to_write = []
            for ctrl in self.controllers.values():
                tr = ctrl.active
                if tr is None:
                    continue
                t = (now - tr.start_time).nanoseconds * 1e-9
                for j, goal in zip(tr.joints, tr.sample(t)):
                    step = max(-max_step, min(max_step, goal - j.command))
                    j.command += step
                to_write += tr.joints
            if to_write:
                self._write(to_write)

            self._read()
            self._check_hardware_error()

            for ctrl in self.controllers.values():
                tr = ctrl.active
                if tr is None:
                    continue
                t = (now - tr.start_time).nanoseconds * 1e-9
                if t < tr.duration:
                    continue
                final = tr.points[-1]
                errors = {j.name: abs(j.position - p) for j, p in zip(tr.joints, final)}
                if max(errors.values()) <= self.goal_tolerance:
                    ctrl.active = None
                    tr.finish(Result.SUCCESSFUL)
                elif t >= tr.duration + self.goal_time:
                    worst = max(errors, key=errors.get)
                    ctrl.active = None
                    tr.finish(Result.GOAL_TOLERANCE_VIOLATED,
                              f"{worst} is {errors[worst]:.3f} rad from its goal after {t:.1f} s")

            self._publish(now)

            self.tick_times = (self.tick_times + [time.monotonic() - t0])[-50:]
            self.tick_count += 1
            if self.tick_count % self.status_every == 0:
                self._publish_status()

    def _robot_description(self, msg):
        limits = {}
        for joint in ET.fromstring(msg.data).iter('joint'):
            lim = joint.find('limit')
            if joint.get('type') in ('revolute', 'prismatic') and lim is not None:
                limits[joint.get('name')] = (float(lim.get('lower', '-inf')), float(lim.get('upper', 'inf')))
        self.limits = limits
        self.log.info(f"Joint limits loaded from /robot_description for {len(limits)} joints")

    def _reported(self, j):
        """Measured position for /joint_states. A reading just past a URDF limit
        (motor tick rounding, a joint resting on its stop) is put back on the
        limit, or MoveIt refuses to plan from it. Further out it is left alone."""
        lo, hi = self.limits.get(j.name, (-math.inf, math.inf))
        if lo - self.limit_margin <= j.position < lo:
            return lo
        if hi < j.position <= hi + self.limit_margin:
            return hi
        return j.position

    def _publish(self, now):
        unknown = [j.name for j in self.joints.values() if j.position is None]
        if unknown:
            t = now.nanoseconds * 1e-9
            if t - self.waiting_logged > 5.0:
                self.waiting_logged = t
                self.log.warning(f"Not publishing /joint_states yet, no position for: {', '.join(unknown)}")
            return
        msg = JointState()
        msg.header.stamp = now.to_msg()
        msg.name = list(self.joints)
        msg.position = [self._reported(j) for j in self.joints.values()]
        self.js_pub.publish(msg)

    def _publish_status(self):
        """Robot status for the GUI (robot_gui), as JSON. Called with self.lock held.
        {
          "time", "uptime", "rate_hz", "max_velocity", "loop_ms" (mean, max),
          "controllers": {name: {"state": idle|moving, "progress": 0..1, "last": str,
                                 "joints": [...]}},
          "joints": {name: {"position", "command" (rad or null), "lower", "upper",
                            "kind": dx|elbow|hw|sim, "motors": [...], "read_failures"}},
          "motors": {name: {"id", "model", "joints", "ok", "torque", "error" (int),
                            "error_text", "voltage", "temperature", "load_pct" | "current_ma",
                            "age" (s since last status read)}},
          "faults": {motor: error_text}
        }"""
        now = time.time()
        ros_now = self.node.get_clock().now()
        controllers = {}
        for c in self.controllers.values():
            tr = c.active
            progress = None
            if tr is not None and tr.duration > 0:
                progress = min(1.0, (ros_now - tr.start_time).nanoseconds * 1e-9 / tr.duration)
            controllers[c.name] = {'state': 'moving' if tr is not None else 'idle',
                                   'progress': progress, 'last': c.last_result,
                                   'joints': c.joint_names}
        joints = {}
        for j in self.joints.values():
            lo, hi = self.limits.get(j.name, (None, None))
            if j.kind == 'elbow':
                motors = [j.group.elbow_1.name, j.group.elbow_2.name]
            elif j.motor is not None:
                motors = [j.motor.name]
            else:
                motors = []
            joints[j.name] = {'position': j.position, 'command': j.command,
                              'lower': lo, 'upper': hi, 'kind': j.kind, 'motors': motors,
                              'read_failures': self.read_failures.get(j.name, 0)}
        motors = {}
        # same order as the joints (then any motor not behind a joint)
        order = []
        for j in joints.values():
            order += [n for n in j['motors'] if n not in order]
        dx_by_name = {m.name: m for m in self.dx_check}
        hw_by_name = {j.motor.name: j for j in self.hw_joints}
        order += [n for n in list(dx_by_name) + list(hw_by_name) if n not in order]
        for name in order:
            if name in hw_by_name:
                j = hw_by_name[name]
                m = j.motor
                motors[name] = {'id': m.id, 'model': m.model, 'joints': [j.name], 'hw': True,
                                'torque': m.torque_on,
                                'ok': self.read_failures.get(j.name, 0) < 3,
                                'error': 0, 'error_text': ''}
                continue
            m = dx_by_name.get(name)
            if m is None:
                continue
            info = dict(self.motor_status.get(m.name, {'ok': False}))
            t = info.pop('time', None)
            info['age'] = None if t is None else now - t
            info.update(id=m.id, model=m.model, joints=self._motor_joints(m))
            err = self.faulted.get(m.name, info.get('error', 0)) or 0
            info['error'] = err
            info['error_text'] = describe_hardware_error(err) if err else ''
            motors[m.name] = info
        loop = self.tick_times or [0.0]
        status = {
            'time': now, 'uptime': now - self.start_time,
            'rate_hz': 1.0 / self.period, 'max_velocity': self.max_velocity,
            'loop_ms': [1000 * sum(loop) / len(loop), 1000 * max(loop)],
            'controllers': controllers, 'joints': joints, 'motors': motors,
            'faults': {n: describe_hardware_error(e) for n, e in self.faulted.items()},
        }
        self.status_pub.publish(String(data=json.dumps(status)))

    def _abort_joints(self, joint_names, reason):
        """Abort the running trajectories that move any of these joints. Lock held."""
        for ctrl in self.controllers.values():
            tr = ctrl.active
            if tr is not None and any(j.name in joint_names for j in tr.joints):
                ctrl.active = None
                tr.finish(Result.PATH_TOLERANCE_VIOLATED, reason)

    def set_motor_torque(self, motor, on):
        """Torque on (holding where the motor is now) or off for one motor.
        Turning a motor off aborts any trajectory that uses it."""
        with self.lock:
            joints = self._motor_joints(motor)
            if on:
                ok = motor.hold()
            else:
                self._abort_joints(joints, f'torque switched off on {motor.name}')
                motor.release()
                ok = True
            if ok and motor.name in self.motor_status:
                self.motor_status[motor.name]['torque'] = bool(on)
            for j in self.joints.values():
                if j.name in joints and j.position is not None:
                    j.command = j.position
            return ok

    def stop_all(self, reason):
        """Abort every running trajectory (the motors keep their last goal)."""
        with self.lock:
            for ctrl in self.controllers.values():
                if ctrl.active is not None:
                    ctrl.active.finish(Result.INVALID_GOAL, reason)
                    ctrl.active = None

    # ---------------------------------------------------------------- actions
    def _goal(self, ctrl, request):
        traj = request.trajectory
        names = list(traj.joint_names)
        bad = [n for n in names if n not in ctrl.joint_names]
        if not names or bad or len(set(names)) != len(names):
            self.log.error(f"{ctrl.name}: rejected goal, joints {names} (not mine: {bad})")
            return GoalResponse.REJECT
        if not traj.points or any(len(p.positions) != len(names) for p in traj.points):
            self.log.error(f"{ctrl.name}: rejected goal, empty trajectory or wrong number of positions")
            return GoalResponse.REJECT
        faulted = [n for n in names
                   if any(n in self._motor_joints(self.robot.motors[m]) for m in self.faulted)]
        if faulted:
            self.log.error(f"{ctrl.name}: rejected goal, motor fault on {faulted} "
                           f"(faulted motors: {', '.join(self.faulted)}; see /reboot_motor)")
            return GoalResponse.REJECT
        unknown = [n for n in names if self.joints[n].position is None]
        if unknown:
            self.log.error(f"{ctrl.name}: rejected goal, position unknown for {unknown}")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _execute(self, ctrl, goal_handle):
        traj = goal_handle.request.trajectory
        with self.lock:
            if ctrl.active is not None:
                ctrl.active.finish(Result.INVALID_GOAL, 'preempted by a new goal')
            joints = [self.joints[n] for n in traj.joint_names]
            for j in joints:
                # start from where the joint really is (it may have been moved
                # by hand or by the per-motor topics since the last trajectory)
                j.command = j.position
            tr = ActiveTrajectory(joints, traj, self.node.get_clock().now(),
                                  [j.position for j in joints])
            ctrl.active = tr
        self.log.info(f"{ctrl.name}: executing {len(traj.points)} points over {tr.duration:.2f} s")

        while not tr.done.wait(0.02):
            if goal_handle.is_cancel_requested:
                with self.lock:
                    if ctrl.active is tr:
                        ctrl.active = None   # motors stay at the last command
                    tr.finish(Result.SUCCESSFUL, 'canceled')
                ctrl.last_result = 'canceled'
                goal_handle.canceled()
                self.log.info(f"{ctrl.name}: canceled")
                return Result(error_code=Result.SUCCESSFUL, error_string='canceled')

        result = Result(error_code=tr.error_code, error_string=tr.error_string)
        ctrl.last_result = 'done' if tr.error_code == Result.SUCCESSFUL else f'aborted: {tr.error_string}'
        if tr.error_code == Result.SUCCESSFUL:
            goal_handle.succeed()
            self.log.info(f"{ctrl.name}: done")
        else:
            goal_handle.abort()
            self.log.warning(f"{ctrl.name}: aborted: {tr.error_string}")
        return result
