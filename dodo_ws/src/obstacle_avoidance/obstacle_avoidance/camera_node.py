#!/usr/bin/env python3

import sys
import time

import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

from obstacle_avoidance.ros_image_tools import cv2_to_imgmsg

DROIDCAM_CONNECT_RETRIES = 10
DROIDCAM_RETRY_DELAY_S   = 2.0


class CameraNode(Node):

    def __init__(self):
        super().__init__('camera_node')

        self.declare_parameter('camera_source', 'webcam')
        self.declare_parameter('webcam_index', 0)
        self.declare_parameter('droidcam_url', 'http://192.168.1.23:4747/video')
        self.declare_parameter('frame_width', 640)
        self.declare_parameter('frame_height', 480)
        self.declare_parameter('fps', 15.0)

        self.source = self.get_parameter('camera_source').get_parameter_value().string_value
        self.webcam_index = self.get_parameter('webcam_index').get_parameter_value().integer_value
        self.droidcam_url = self.get_parameter('droidcam_url').get_parameter_value().string_value
        self.frame_width = self.get_parameter('frame_width').get_parameter_value().integer_value
        self.frame_height = self.get_parameter('frame_height').get_parameter_value().integer_value
        fps = self.get_parameter('fps').get_parameter_value().double_value or 15.0

        self.publisher_ = self.create_publisher(Image, '/camera/image_raw', 10)

        self.cap = self._open_capture()
        if self.cap is None or not self.cap.isOpened():
            self.get_logger().error(
                "Could not open camera source. Check that the webcam index / "
                "DroidCam URL is correct and reachable, then re-run this node."
            )
            sys.exit(1)

        self.get_logger().info(
            f"camera_node started (source={self.source}, "
            f"{self.frame_width}x{self.frame_height} @ {fps:.1f} fps)"
        )

        self.timer = self.create_timer(1.0 / fps, self._on_timer)

    def _open_capture(self):
        if self.source == 'droidcam':
            return self._open_droidcam()
        elif self.source == 'webcam':
            self.get_logger().info(f"Opening local webcam index {self.webcam_index}")
            cap = cv2.VideoCapture(self.webcam_index)
            if cap.isOpened():
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.frame_width)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.frame_height)
            return cap
        else:
            self.get_logger().error(
                f"Unknown camera_source '{self.source}', expected 'webcam' or 'droidcam'"
            )
            return None

    def _open_droidcam(self):
        for attempt in range(1, DROIDCAM_CONNECT_RETRIES + 1):
            self.get_logger().info(
                f"Connecting to DroidCam {self.droidcam_url}  "
                f"(attempt {attempt}/{DROIDCAM_CONNECT_RETRIES})"
            )
            cap = cv2.VideoCapture(self.droidcam_url, cv2.CAP_FFMPEG)
            if cap.isOpened():
                ok, _ = cap.read()
                if ok:
                    cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.frame_width)
                    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.frame_height)
                    self.get_logger().info(
                        f"DroidCam connected ({self.frame_width}x{self.frame_height})"
                    )
                    return cap
                cap.release()
            self.get_logger().warn(
                f"DroidCam not ready yet, retrying in {DROIDCAM_RETRY_DELAY_S}s ..."
            )
            time.sleep(DROIDCAM_RETRY_DELAY_S)
        return None

    def _on_timer(self):
        if self.cap is None:
            self.get_logger().warn("No camera connection, attempting reconnect...")
            self.cap = self._open_droidcam() if self.source == 'droidcam' else None
            return

        ok, frame = self.cap.read()
        if not ok or frame is None:
            if self.source == 'droidcam':
                self.get_logger().warn("DroidCam frame lost, reconnecting...")
                self.cap.release()
                self.cap = self._open_droidcam()
                if self.cap is None:
                    self.get_logger().error("Could not reconnect to DroidCam. Is the app still running?")
            else:
                self.get_logger().warn("Camera read failed, retrying...")
                time.sleep(0.2)
            return

        if frame.shape[1] != self.frame_width or frame.shape[0] != self.frame_height:
            frame = cv2.resize(frame, (self.frame_width, self.frame_height))

        msg = cv2_to_imgmsg(
            frame, encoding='bgr8', frame_id='camera_frame',
            stamp=self.get_clock().now().to_msg(),
        )
        self.publisher_.publish(msg)

    def destroy_node(self):
        if self.cap is not None and self.cap.isOpened():
            self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
