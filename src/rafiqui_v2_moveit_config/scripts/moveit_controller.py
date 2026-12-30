#!/usr/bin/env python3

import time
import threading

import rclpy
from rclpy.node import Node
from rclpy.logging import get_logger

from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Empty

from moveit.planning import MoveItPy
from moveit.core.robot_state import RobotState

def plan_and_execute(
    robot,
    planning_component,
    logger,
    single_plan_parameters=None,
    multi_plan_parameters=None,
    sleep_time=0.0,
):
    """Helper function to plan and execute a motion."""
    # plan to goal
    logger.info("Planning trajectory")
    if multi_plan_parameters is not None:
        plan_result = planning_component.plan(
            multi_plan_parameters=multi_plan_parameters
        )
    elif single_plan_parameters is not None:
        plan_result = planning_component.plan(
            single_plan_parameters=single_plan_parameters
        )
    else:
        plan_result = planning_component.plan()

    # execute the plan
    if plan_result:
        logger.info("Executing plan")
        robot_trajectory = plan_result.trajectory
        robot.execute(robot_trajectory, controllers=[])
    else:
        logger.error("Planning failed")

    time.sleep(sleep_time)


class Controller(Node):

    def __init__(self):
        super().__init__('commander')
        self.r_arm_sub = self.create_subscription(PoseStamped, '/right_arm/target_pose', self.r_arm_cb,10)
        self.r_arm_sub

        self.l_arm_sub = self.create_subscription(PoseStamped, '/left_arm/target_pose', self.l_arm_cb, 10)
        self.l_arm_sub

        self.r_arm_reset_sub = self.create_subscription(Empty, '/right_arm/reset', self.r_arm_reset_cb, 10)
        self.r_arm_reset_sub

        self.l_arm_reset_sub = self.create_subscription(Empty, '/left_arm/reset', self.l_arm_reset_cb, 10)
        self.l_arm_reset_sub

        self.pose_goal = PoseStamped()
        self.pose_goal.header.frame_id = "base_link"
        # instantiate MoveItPy instance and get planning component
        self.robot = MoveItPy(node_name="moveit_py")
        self.right_arm = self.robot.get_planning_component("right_arm")
        self.left_arm = self.robot.get_planning_component("left_arm")
        self.logger = get_logger("moveit_py.pose_goal")

        robot_model = self.robot.get_robot_model()
        self.robot_state = RobotState(robot_model)

    def r_arm_cb(self, data):
        self.get_logger().info(f"{data}")
        self.move_to(data.pose.position.x,
                     data.pose.position.y,
                     data.pose.position.z,
                     data.pose.orientation.x,
                     data.pose.orientation.y,
                     data.pose.orientation.z,
                     data.pose.orientation.w,
                     self.right_arm,
                     "R_palm_Link")

    def l_arm_cb(self, data):
        self.get_logger().info(f"{data}")
        self.move_to(data.pose.position.x,
                     data.pose.position.y,
                     data.pose.position.z,
                     data.pose.orientation.x,
                     data.pose.orientation.y,
                     data.pose.orientation.z,
                     data.pose.orientation.w,
                     self.left_arm,
                     "L_palm_Link")

    def r_arm_reset_cb(self, data):
        # set plan start state using predefined state
        self.right_arm.set_start_state_to_current_state()

        # set pose goal using predefined state
        self.right_arm.set_goal_state(configuration_name="home")

        # plan to goal
        plan_and_execute(self.robot, self.right_arm, self.logger, sleep_time=3.0)

    def l_arm_reset_cb(self, data):
        # set plan start state using predefined state
        self.left_arm.set_start_state_to_current_state()

        # set pose goal using predefined state
        self.left_arm.set_goal_state(configuration_name="home")

        # plan to goal
        plan_and_execute(self.robot, self.left_arm, self.logger, sleep_time=3.0)

    # function to move a gripper
    def move_to(self, x, y, z, xo, yo, zo, wo, arm, pose_link):
        self.pose_goal.pose.position.x = x
        self.pose_goal.pose.position.y = y
        self.pose_goal.pose.position.z = z
        self.pose_goal.pose.orientation.x = xo
        self.pose_goal.pose.orientation.y = yo
        self.pose_goal.pose.orientation.z = zo
        self.pose_goal.pose.orientation.w = wo
        arm.set_start_state_to_current_state()
        arm.set_goal_state(pose_stamped_msg=self.pose_goal, pose_link=pose_link)
        plan_and_execute(self.robot, arm, self.logger, sleep_time=3.0)


if __name__ == "__main__":
    rclpy.init(args=None)
    controller = Controller()
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(controller)

    executor_thread = threading.Thread(target=executor.spin, daemon=True)
    executor_thread.start()

    rate = controller.create_rate(2)
    try:
        while rclpy.ok():
            rate.sleep()
    except KeyboardInterrupt:
        pass

    executor.shutdown()
    rclpy.try_shutdown()
    executor_thread.join(timeout=2.0)