#!/usr/bin/env python3

import json

import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

from obstacle_avoidance.ros_image_tools import imgmsg_to_cv2

SAFE_COLOR = (0, 200, 0)
UNSAFE_COLOR = (0, 0, 255)
BANNER_SAFE = (0, 160, 0)
BANNER_UNSAFE = (0, 0, 200)

_DECISION_LABEL = {
    'FORWARD': 'FORWARD',
    'STOP': 'STOP',
    'STOP_AND_TURN_LEFT': 'TURN LEFT',
    'STOP_AND_TURN_RIGHT': 'TURN RIGHT',
}


class VisualizationNode(Node):

    def __init__(self):
        super().__init__('visualization_node')

        self.declare_parameter('show_window', True)
        self.declare_parameter('safety_threshold_m', 2.00)

        self.show_window = self.get_parameter('show_window').get_parameter_value().bool_value
        self._threshold = self.get_parameter('safety_threshold_m').get_parameter_value().double_value

        self._latest_detections = []
        self._safety_status = 'SAFE'
        self._robot_decision = 'FORWARD'

        self.create_subscription(Image, '/camera/image_raw', self._on_image, 10)
        self.create_subscription(String, '/detections', self._on_detections, 10)
        self.create_subscription(String, '/safety_status', self._on_safety_status, 10)
        self.create_subscription(String, '/robot_decision', self._on_decision, 10)

        if self.show_window:
            cv2.namedWindow('Dodo Obstacle Avoidance', cv2.WINDOW_NORMAL)

        self.get_logger().info('visualization_node ready.')

    def _on_detections(self, msg: String):
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        self._latest_detections = payload.get('detections', [])

    def _on_safety_status(self, msg: String):
        self._safety_status = msg.data

    def _on_decision(self, msg: String):
        self._robot_decision = msg.data
        label = _DECISION_LABEL.get(self._robot_decision, self._robot_decision)
        for det in self._latest_detections:
            is_safe = det['distance_m'] > self._threshold
            status = 'SAFE' if is_safe else 'UNSAFE'
            self.get_logger().info(
                f"[DETECT] {det['class_name']:<10} dist={det['distance_m']:.2f}m "
                f"status={status:<6} action={label}"
            )

    def _on_image(self, msg: Image):
        frame = imgmsg_to_cv2(msg).copy()

        for det in self._latest_detections:
            x1, y1, x2, y2 = [int(v) for v in det['bbox']]
            is_safe = det['distance_m'] > self._threshold
            color = SAFE_COLOR if is_safe else UNSAFE_COLOR
            label = f"{det['class_name']} {det['confidence']*100:.0f}% {det['distance_m']:.2f}m"

            cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
            (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
            cv2.rectangle(frame, (x1, max(0, y1 - th - 8)), (x1 + tw + 4, y1), color, -1)
            cv2.putText(frame, label, (x1 + 2, max(12, y1 - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)

        banner_color = BANNER_SAFE if self._safety_status == 'SAFE' else BANNER_UNSAFE
        banner_text = f"{self._safety_status}  |  {_DECISION_LABEL.get(self._robot_decision, self._robot_decision)}"
        cv2.rectangle(frame, (0, 0), (frame.shape[1], 30), banner_color, -1)
        cv2.putText(frame, banner_text, (8, 21), cv2.FONT_HERSHEY_SIMPLEX,
                    0.6, (255, 255, 255), 2, cv2.LINE_AA)

        if self.show_window:
            cv2.imshow('Dodo Obstacle Avoidance', frame)
            cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = VisualizationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
