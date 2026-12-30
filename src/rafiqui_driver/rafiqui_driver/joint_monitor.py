#!/usr/bin/env python3
"""Live view of /joint_states next to the URDF limits, for calibrating
config/moveit_joints.yaml. Read-only: it never commands the robot.

  ros2 run rafiqui_driver joint_monitor

Move one joint by hand (torque off: publish to /release_all first) and check that
the value changes in the direction RViz shows and that 0 is the pose you expect.
"""
import math
import os
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String


class JointMonitor(Node):
    def __init__(self):
        super().__init__('joint_monitor')
        self.limits = {}
        self.positions = {}
        self.create_subscription(
            String, '/robot_description', self.description_cb,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(JointState, '/joint_states', self.joint_cb, 10)
        self.create_timer(0.2, self.show)

    def description_cb(self, msg):
        for joint in ET.fromstring(msg.data).iter('joint'):
            lim = joint.find('limit')
            if joint.get('type') in ('revolute', 'prismatic') and lim is not None:
                self.limits[joint.get('name')] = (float(lim.get('lower')), float(lim.get('upper')))

    def joint_cb(self, msg):
        self.positions.update(zip(msg.name, msg.position))

    def show(self):
        lines = ['\033[2J\033[H', f"{'joint':20s} {'deg':>8s}  {'URDF range (deg)':>18s}"]
        if not self.positions:
            lines.append('waiting for /joint_states (is the driver running?)')
        for name, pos in self.positions.items():
            deg = math.degrees(pos)
            if name in self.limits:
                lo, hi = (math.degrees(v) for v in self.limits[name])
                rng = f'[{lo:7.1f}, {hi:6.1f}]'
                flag = '  <-- OUT OF RANGE' if not lo - 0.01 <= deg <= hi + 0.01 else ''
            else:
                rng, flag = '', ''
            lines.append(f'{name:20s} {deg:+8.1f}  {rng:>18s}{flag}')
        print('\n'.join(lines), flush=True)


def main():
    rclpy.init()
    node = JointMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
