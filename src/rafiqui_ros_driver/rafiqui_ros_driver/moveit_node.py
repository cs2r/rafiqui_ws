#!/usr/bin/env python3
"""
The MoveIt node, made like the Panda example (arm_control_from_UI.py in moveit2_obb).

It receives a target pose from a topic, plans a path with MoveIt, and executes it.

  /right_arm/target_pose, /left_arm/target_pose   geometry_msgs/PoseStamped, for the palm
  /right_arm/reset, /left_arm/reset, /chest/reset std_msgs/Empty, go to 'home'

The target poses are measured from base_link. If the chest is turned, the arms may not
reach them ('Planning failed'): send /chest/reset first.

Start it with robot.launch.py: MoveItPy needs the parameters of the launch file.
"""

import os
import signal
import threading

from geometry_msgs.msg import PoseStamped
from moveit.planning import MoveItPy
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.wait_for_message import wait_for_message
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty


def plan_and_execute(robot, planning_component, logger):
    """Plan a path to the goal, then move."""
    logger.info('Planning trajectory')
    plan_result = planning_component.plan()
    if not plan_result:
        logger.error('Planning failed')
        return

    logger.info('Executing plan')
    status = robot.execute(plan_result.trajectory, controllers=[])      # waits for the end
    if status:
        logger.info('Arrived')
    else:
        logger.error(f'The arm did not arrive ({status.status}). Is its torque on?')


class Controller(Node):

    def __init__(self):
        super().__init__('commander')
        # MoveIt needs the positions of the joints, so the driver must be ready first
        self.get_logger().info('Waiting for the driver')
        wait_for_message(JointState, self, '/joint_states')

        # Start MoveItPy and get the planning components (move_group has the planning service)
        self.robot = MoveItPy(node_name='moveit_py', provide_planning_service=False)
        self.chest = self.robot.get_planning_component('chest')
        self.right_arm = self.robot.get_planning_component('right_arm')
        self.left_arm = self.robot.get_planning_component('left_arm')

        self.create_subscription(PoseStamped, '/right_arm/target_pose', self.r_arm_cb, 1)
        self.create_subscription(PoseStamped, '/left_arm/target_pose', self.l_arm_cb, 1)
        self.create_subscription(Empty, '/right_arm/reset', self.r_arm_reset_cb, 1)
        self.create_subscription(Empty, '/left_arm/reset', self.l_arm_reset_cb, 1)
        self.create_subscription(Empty, '/chest/reset', self.chest_reset_cb, 1)
        self.get_logger().info('Ready for targets')

    def r_arm_cb(self, msg):
        self.move_to(self.right_arm, msg, 'R_palm_Link')

    def l_arm_cb(self, msg):
        self.move_to(self.left_arm, msg, 'L_palm_Link')

    def r_arm_reset_cb(self, msg):
        self.go_home(self.right_arm)

    def l_arm_reset_cb(self, msg):
        self.go_home(self.left_arm)

    def chest_reset_cb(self, msg):
        self.go_home(self.chest)

    def move_to(self, arm, pose_goal, pose_link):
        """Move the palm to a pose."""
        if not pose_goal.header.frame_id:
            pose_goal.header.frame_id = 'base_link'
        arm.set_start_state_to_current_state()
        arm.set_goal_state(pose_stamped_msg=pose_goal, pose_link=pose_link)
        plan_and_execute(self.robot, arm, self.get_logger())

    def go_home(self, arm):
        """Move an arm, or the chest, to the position 'home' of the SRDF."""
        arm.set_start_state_to_current_state()
        arm.set_goal_state(configuration_name='home')
        plan_and_execute(self.robot, arm, self.get_logger())


def run():
    """Start MoveIt, then wait for targets."""
    try:
        rclpy.spin(Controller())
    except ExternalShutdownException:
        pass


def main():
    # Ctrl-C ends the program at once. MoveItPy alone would wait for the end of the motion
    signal.signal(signal.SIGINT, lambda *_: os._exit(0))
    rclpy.init()
    work = threading.Thread(target=run, daemon=True)
    work.start()
    work.join()
    os._exit(0)


if __name__ == '__main__':
    main()
