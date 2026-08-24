#!/usr/bin/env python3

import json
import os

import rclpy
import yaml
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, String

from obstacle_avoidance.logic import distance_calc
from obstacle_avoidance.ros_image_tools import imgmsg_to_cv2

NO_OBSTACLE_DISTANCE_M = 999.0


class DistanceNode(Node):

    def __init__(self):
        super().__init__('distance_node')

        self.declare_parameter('calibration_path', 'config/depth_calibration.yaml')
        self.declare_parameter('distance_method', 'bbox_area')
        self.declare_parameter('safety_threshold_m', 2.00)
        self.declare_parameter('frame_width', 1280)
        self.declare_parameter('frame_height', 720)
        self.declare_parameter('fusion_rate_hz', 10.0)

        self.distance_method = self.get_parameter('distance_method').get_parameter_value().string_value
        self.safety_threshold_m = self.get_parameter('safety_threshold_m').get_parameter_value().double_value
        self.frame_width = self.get_parameter('frame_width').get_parameter_value().integer_value
        self.frame_height = self.get_parameter('frame_height').get_parameter_value().integer_value
        fusion_rate_hz = self.get_parameter('fusion_rate_hz').get_parameter_value().double_value or 10.0

        calib_path = self.get_parameter('calibration_path').get_parameter_value().string_value
        self.calib_a, self.calib_b = self._load_calibration(calib_path)

        self._latest_depth_map = None
        self._latest_detections_msg = None
        self._last_detections_stamp = None
        self._stale_timeout_sec = 1.0

        self.create_subscription(String, '/yolo/detections', self._on_detections, 10)
        self.create_subscription(Image, '/camera/depth_image', self._on_depth, 10)

        self.detections_pub = self.create_publisher(String, '/detections', 10)
        self.distance_pub = self.create_publisher(Float32, '/obstacle_distance', 10)

        self.create_timer(1.0 / fusion_rate_hz, self._on_timer)

        self.get_logger().info(
            f"distance_node ready (method={self.distance_method}, "
            f"calibration a={self.calib_a:.6g} b={self.calib_b:.6g})"
        )

    def _load_calibration(self, path: str):
        if not os.path.exists(path):
            self.get_logger().warn(
                f"No calibration file at '{path}'. Using defaults (a=1.0, b=0.0). "
                "Run: python3 obstacle_avoidance/calibrate_depth.py --source droidcam"
            )
            return 1.0, 0.0
        try:
            with open(path, 'r') as f:
                data = yaml.safe_load(f)
            return float(data['calib_a']), float(data['calib_b'])
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"Failed to load calibration from '{path}': {e}")
            return 1.0, 0.0

    def _on_detections(self, msg: String):
        self._latest_detections_msg = msg
        self._last_detections_stamp = self.get_clock().now()

    def _on_depth(self, msg: Image):
        self._latest_depth_map = imgmsg_to_cv2(msg)

    def _on_timer(self):
        if self._latest_detections_msg is None:
            return

        if self._last_detections_stamp is not None:
            age = (self.get_clock().now() - self._last_detections_stamp).nanoseconds / 1e9
            if age > self._stale_timeout_sec:
                self._latest_detections_msg = None
                self._last_detections_stamp = None
                out_msg = String()
                out_msg.data = json.dumps({'detections': []})
                self.detections_pub.publish(out_msg)
                dist_msg = Float32()
                dist_msg.data = float(NO_OBSTACLE_DISTANCE_M)
                self.distance_pub.publish(dist_msg)
                return
        try:
            payload = json.loads(self._latest_detections_msg.data)
        except json.JSONDecodeError:
            return

        raw_detections = payload.get('detections', [])
        enriched = []

        for det in raw_detections:
            bbox = det['bbox']
            class_name = det['class_name']

            area_distance = distance_calc.estimate_distance_bbox_area(
                bbox, self.frame_width, self.frame_height
            )

            depth_distance = None
            if self._latest_depth_map is not None:
                raw_value = distance_calc.sample_depth_in_bbox(self._latest_depth_map, bbox)
                if raw_value is not None:
                    depth_distance = distance_calc.relative_to_metric(
                        raw_value, self.calib_a, self.calib_b
                    )

            distance_m = distance_calc.fuse_distance(depth_distance, area_distance, self.distance_method)
            if distance_m is None:
                continue

            enriched.append({
                'class_name': class_name,
                'confidence': det['confidence'],
                'bbox': bbox,
                'distance_m': round(distance_m, 3),
            })

        out_msg = String()
        out_msg.data = json.dumps({'detections': enriched})
        self.detections_pub.publish(out_msg)

        closest = min((d['distance_m'] for d in enriched), default=NO_OBSTACLE_DISTANCE_M)
        dist_msg = Float32()
        dist_msg.data = float(closest)
        self.distance_pub.publish(dist_msg)


def main(args=None):
    rclpy.init(args=args)
    node = DistanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
