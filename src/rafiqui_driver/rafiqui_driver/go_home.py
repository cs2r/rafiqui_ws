#!/usr/bin/env python3
"""Move the robot to a named MoveIt pose (default "home") once, then exit.

Started by launch/moveit.launch.py (home_on_start:=true). It waits until
move_group and the driver's /joint_states are up, then plans and executes the
pose for each group through MoveIt, so the move is collision-checked and uses the
same speed limit as everything else.

  ros2 run rafiqui_driver go_home --ros-args \
      -p robot_description_semantic:="$(cat rafiqui_v2.srdf)"     # normally set by the launch

Parameters:
  pose                        named group_state in the SRDF        (default "home")
  groups                      groups to move, in this order        (default robot: chest and both
                              arms together; if the SRDF has no 'robot' pose: right_arm,
                              left_arm, chest one after the other)
  delay                       s to wait after everything is ready  (default 2.0)
  robot_description_semantic  the SRDF text  (set by the launch; when empty, read from
                              rafiqui_v2_moveit_config/config/rafiqui_v2.srdf)

The status window's "Go home" button runs it on its own:
  ros2 run rafiqui_driver go_home --ros-args -p delay:=0.0
"""
import os
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from sensor_msgs.msg import JointState

ERROR_NAMES = {v: k for k, v in MoveItErrorCodes.__dict__.items() if isinstance(v, int)}


class GoHome(Node):
    def __init__(self):
        super().__init__('go_home')
        self.pose = self.declare_parameter('pose', 'home').value
        self.groups = list(self.declare_parameter('groups', ['robot']).value)
        self.delay = self.declare_parameter('delay', 2.0).value
        srdf = self.declare_parameter('robot_description_semantic', '').value
        if not srdf:
            from ament_index_python.packages import get_package_share_directory
            path = os.path.join(get_package_share_directory('rafiqui_v2_moveit_config'),
                                'config', 'rafiqui_v2.srdf')
            with open(path) as f:
                srdf = f.read()
        self.targets = self._group_states(srdf)
        if self.groups == ['robot'] and 'robot' not in self.targets:
            self.groups = ['right_arm', 'left_arm', 'chest']   # older SRDF without the robot group
        self.joints_seen = set()
        self.create_subscription(JointState, '/joint_states',
                                 lambda m: self.joints_seen.update(m.name), 10)
        self.client = ActionClient(self, MoveGroup, '/move_action')

    def _group_states(self, srdf):
        """{group: {joint: value}} for the named pose."""
        if not srdf:
            raise RuntimeError('parameter robot_description_semantic (the SRDF) is empty')
        out = {}
        for gs in ET.fromstring(srdf).iter('group_state'):
            if gs.get('name') == self.pose:
                out[gs.get('group')] = {j.get('name'): float(j.get('value')) for j in gs.iter('joint')}
        return out

    def spin_for(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_ready(self, timeout=120.0):
        needed = set().union(*(self.targets.get(g, {}) for g in self.groups))
        end = time.time() + timeout
        while time.time() < end:
            if self.client.server_is_ready() and needed <= self.joints_seen:
                return True
            self.spin_for(0.2)
        missing = sorted(needed - self.joints_seen)
        self.get_logger().error(
            f"Gave up after {timeout:.0f} s: move_group ready={self.client.server_is_ready()}, "
            f"joints without a position: {missing or 'none'}")
        return False

    def move_group(self, group):
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = group
        req.num_planning_attempts = 3
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = 1.0      # the launch already caps joint speeds
        req.max_acceleration_scaling_factor = 1.0
        c = Constraints(name=self.pose)
        for joint, value in self.targets[group].items():
            c.joint_constraints.append(JointConstraint(
                joint_name=joint, position=value, tolerance_above=0.01, tolerance_below=0.01, weight=1.0))
        req.goal_constraints.append(c)
        goal.planning_options.plan_only = False
        # Start from the robot's current state, with no changes to the scene
        # (otherwise move_group warns that it ignores the supplied states)
        req.start_state.is_diff = True
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True

        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        handle = future.result()
        if not handle.accepted:
            return 'REJECTED'
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result, timeout_sec=120.0)
        if not result.done():
            return 'NO RESULT after 120 s'
        code = result.result().result.error_code.val
        return ERROR_NAMES.get(code, str(code))

    def run(self):
        groups = [g for g in self.groups if g in self.targets]
        for g in self.groups:
            if g not in self.targets:
                self.get_logger().warning(f"No '{self.pose}' pose for group {g} in the SRDF, skipping it")
        if not groups:
            self.get_logger().error(f"No '{self.pose}' pose found in the SRDF")
            return False
        self.get_logger().info(f"Waiting for move_group and the robot's joint states...")
        if not self.wait_ready():
            return False
        self.get_logger().warning(f"Moving to '{self.pose}' in {self.delay:.0f} s: {', '.join(groups)}")
        self.spin_for(self.delay)
        ok = True
        for g in groups:
            outcome = self.move_group(g)
            if outcome == 'SUCCESS':
                self.get_logger().info(f"{g}: at '{self.pose}'")
            else:
                ok = False
                hint = (' (a joint is outside its limits or in collision: move it by hand into range)'
                        if outcome == 'START_STATE_INVALID' else '')
                self.get_logger().error(f"{g}: could not go to '{self.pose}': {outcome}{hint}")
        return ok


def main(args=None):
    rclpy.init(args=args)
    node = GoHome()
    try:
        ok = node.run()
    except KeyboardInterrupt:
        ok = False
    node.destroy_node()
    rclpy.try_shutdown()
    raise SystemExit(0 if ok else 1)


if __name__ == '__main__':
    main()
