#!/usr/bin/env python3

import json

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

from obstacle_avoidance.ros_image_tools import imgmsg_to_cv2


class YoloNode(Node):

    def __init__(self):
        super().__init__('yolo_node')

        self.declare_parameter('model_path', 'models/best.pt')
        self.declare_parameter('confidence_threshold', 0.5)
        self.declare_parameter('device', 'cpu')
        self.declare_parameter('target_classes', [''])

        model_path = self.get_parameter('model_path').get_parameter_value().string_value
        self.conf_threshold = self.get_parameter('confidence_threshold').get_parameter_value().double_value
        self.device = self.get_parameter('device').get_parameter_value().string_value
        target_classes = list(self.get_parameter('target_classes').get_parameter_value().string_array_value)
        self.target_classes = {c for c in target_classes if c}  # drop the placeholder empty string

        self.get_logger().info(f"Loading trained YOLO11 model from: {model_path}")
        try:
            from ultralytics import YOLO
        except ImportError as e:
            self.get_logger().error(
                "Could not import ultralytics. Install it with: "
                "pip install -r requirements.txt"
            )
            raise e

        self.model = YOLO(model_path)
        self.get_logger().info(
            f"Model loaded. Classes: {list(self.model.names.values())}"
        )

        self.subscription = self.create_subscription(
            Image, '/camera/image_raw', self._on_image, 10
        )
        self.publisher_ = self.create_publisher(String, '/yolo/detections', 10)

    def _on_image(self, msg: Image):
        frame = imgmsg_to_cv2(msg)

        results = self.model.predict(
            frame, conf=self.conf_threshold, device=self.device, verbose=False
        )

        detections = []
        if results:
            result = results[0]
            names = result.names
            for box in result.boxes:
                cls_id = int(box.cls[0])
                class_name = names.get(cls_id, str(cls_id)) if isinstance(names, dict) else str(cls_id)

                if self.target_classes and class_name not in self.target_classes:
                    continue

                confidence = float(box.conf[0])
                x1, y1, x2, y2 = [float(v) for v in box.xyxy[0]]

                detections.append({
                    'class_name': class_name,
                    'confidence': confidence,
                    'bbox': [x1, y1, x2, y2],
                })

        payload = {
            'stamp_sec': self.get_clock().now().nanoseconds / 1e9,
            'image_width': int(frame.shape[1]),
            'image_height': int(frame.shape[0]),
            'detections': detections,
        }

        out_msg = String()
        out_msg.data = json.dumps(payload)
        self.publisher_.publish(out_msg)


def main(args=None):
    rclpy.init(args=args)
    node = YoloNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
