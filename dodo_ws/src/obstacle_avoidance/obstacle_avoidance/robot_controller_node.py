#!/usr/bin/env python3

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String

from obstacle_avoidance.logic.safety import FORWARD, STOP, TURN_LEFT, TURN_RIGHT


class RobotControllerNode(Node):

    def __init__(self):
        super().__init__('robot_controller_node')

        self.declare_parameter('linear_speed', 0.15)
        self.declare_parameter('angular_speed', 0.5)

        self.linear_speed = self.get_parameter('linear_speed').get_parameter_value().double_value
        self.angular_speed = self.get_parameter('angular_speed').get_parameter_value().double_value

        self.create_subscription(String, '/robot_decision', self._on_decision, 10)
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self._last_decision = None
        self.get_logger().info("robot_controller_node ready, publishing to /cmd_vel")

    def _on_decision(self, msg: String):
        decision = msg.data
        twist = Twist()

        if decision == FORWARD:
            twist.linear.x = self.linear_speed
            twist.angular.z = 0.0
        elif decision == TURN_LEFT:
            twist.linear.x = 0.0
            twist.angular.z = self.angular_speed   # +z = counter-clockwise = left
        elif decision == TURN_RIGHT:
            twist.linear.x = 0.0
            twist.angular.z = -self.angular_speed  # -z = clockwise = right
        elif decision == STOP:
            twist.linear.x = 0.0
            twist.angular.z = 0.0
        else:
            self.get_logger().warn(f"Unknown decision '{decision}', stopping as a precaution.")
            twist.linear.x = 0.0
            twist.angular.z = 0.0

        self.cmd_vel_pub.publish(twist)

        if decision != self._last_decision:
            self.get_logger().info(
                f"[ACTION] {decision:<22} -> /cmd_vel  "
                f"linear.x={twist.linear.x:+.2f}  angular.z={twist.angular.z:+.2f}"
            )
        self._last_decision = decision


def main(args=None):
    rclpy.init(args=args)
    node = RobotControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Publish a final STOP so the robot doesn't keep moving after Ctrl+C.
        try:
            stop_twist = Twist()
            node.cmd_vel_pub.publish(stop_twist)
        except Exception:  # noqa: BLE001
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
