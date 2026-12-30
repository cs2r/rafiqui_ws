#!/usr/bin/env python3

import rclpy, time
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Empty


class DualArmTestPublisher(Node):
    def __init__(self):
        super().__init__("dual_arm_test_publisher")

        # Publishers
        self.pub_right = self.create_publisher(
            PoseStamped, "/right_arm/target_pose", 10
        )
        self.pub_left = self.create_publisher(
            PoseStamped, "/left_arm/target_pose", 10
        )

        self.pub_right_reset = self.create_publisher(
            Empty, "/right_arm/reset", 10
        )
        self.pub_left_reset = self.create_publisher(
            Empty, "/left_arm/reset", 10
        )

        time.sleep(3)

        self.toggle = False

        self.get_logger().info("Test publisher started")
        self.publish_targets()
        time.sleep(4)
        self.publish_targets()

    def create_pose(self, x, y, z, ox, oy, oz, ow):
        msg = PoseStamped()
        msg.header.frame_id = "base_link"
        msg.header.stamp = self.get_clock().now().to_msg()

        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.position.z = z

        msg.pose.orientation.x = ox
        msg.pose.orientation.y = oy
        msg.pose.orientation.z = oz
        msg.pose.orientation.w = ow

        return msg

    def publish_targets(self):
        if self.toggle:
            # Right arm target
            msg = self.create_pose(0.56, -0.229, 0.14, 0.30, 0.35, 0.63, 0.58)
            self.pub_right.publish(msg)
            empty = Empty()
            self.pub_left_reset.publish(empty)
            self.get_logger().info("/////////////////////////////////////////////////////////Sent target to RIGHT arm")
            self.get_logger().info("/////////////////////////////////////////////////////////RESETTING LEFT arm")
        else:
            # Left arm target
            msg = self.create_pose(0.111, 0.06, 0.29, -0.118, -0.16, 0.92, -0.32)
            self.pub_left.publish(msg)
            empty = Empty()
            self.pub_right_reset.publish(empty)
            self.get_logger().info("/////////////////////////////////////////////////////////Sent target to LEFT arm")
            self.get_logger().info("/////////////////////////////////////////////////////////RESETTING RIGHT arm")

        self.toggle = not self.toggle


def main():
    rclpy.init()
    node = DualArmTestPublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()