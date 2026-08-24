#!/usr/bin/env python3

import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from obstacle_avoidance.logic import safety


class SafetyZoneNode(Node):

    def __init__(self):
        super().__init__('safety_zone_node')

        self.declare_parameter('safety_threshold_m', 2.00)
        self.declare_parameter('frame_width', 1280)

        self.threshold = self.get_parameter('safety_threshold_m').get_parameter_value().double_value
        self.frame_width = self.get_parameter('frame_width').get_parameter_value().integer_value

        self.create_subscription(String, '/detections', self._on_detections, 10)
        self.status_pub = self.create_publisher(String, '/safety_status', 10)
        self.decision_pub = self.create_publisher(String, '/robot_decision', 10)

        self.get_logger().info(
            f"safety_zone_node ready (threshold={self.threshold} m, "
            f"frame_width={self.frame_width}px)"
        )

    def _on_detections(self, msg: String):
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        detections = payload.get('detections', [])

        result = safety.evaluate_safety(detections, self.threshold)
        decision = safety.decide_direction(detections, self.frame_width, self.threshold)

        status_msg = String()
        status_msg.data = result['status']
        self.status_pub.publish(status_msg)

        decision_msg = String()
        decision_msg.data = decision
        self.decision_pub.publish(decision_msg)

        if result['status'] == safety.UNSAFE:
            closest = result['closest_detection']
            self.get_logger().info(
                f"UNSAFE: closest obstacle '{closest['class_name']}' at "
                f"{closest['distance_m']:.2f} m -> decision={decision}"
            )


def main(args=None):
    rclpy.init(args=args)
    node = SafetyZoneNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
