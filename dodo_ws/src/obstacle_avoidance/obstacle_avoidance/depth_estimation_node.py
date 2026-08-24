#!/usr/bin/env python3

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

from obstacle_avoidance.ros_image_tools import cv2_to_imgmsg, imgmsg_to_cv2


class DepthEstimationNode(Node):

    def __init__(self):
        super().__init__('depth_estimation_node')

        self.declare_parameter('model_id', 'depth-anything/Depth-Anything-V2-Small-hf')
        self.declare_parameter('use_gpu', False)
        self.declare_parameter('process_every_n_frames', 2)

        model_id = self.get_parameter('model_id').get_parameter_value().string_value
        use_gpu = self.get_parameter('use_gpu').get_parameter_value().bool_value
        self.process_every_n_frames = max(
            1, self.get_parameter('process_every_n_frames').get_parameter_value().integer_value
        )

        self.get_logger().info(f"Loading monocular depth model: {model_id}")
        try:
            from transformers import pipeline
        except ImportError as e:
            self.get_logger().error(
                "Could not import transformers. Install it with: "
                "pip install -r requirements.txt"
            )
            raise e

        device = 0 if use_gpu else -1
        self.pipe = pipeline(task='depth-estimation', model=model_id, device=device)
        self.get_logger().info("Depth model loaded.")

        self._frame_count = 0
        self._last_depth_map = None

        self.subscription = self.create_subscription(
            Image, '/camera/image_raw', self._on_image, 10
        )
        self.publisher_ = self.create_publisher(Image, '/camera/depth_image', 10)

    def _on_image(self, msg: Image):
        self._frame_count += 1
        frame_bgr = imgmsg_to_cv2(msg)
        h, w = frame_bgr.shape[:2]

        run_inference = (self._frame_count % self.process_every_n_frames == 0) or (
            self._last_depth_map is None
        )

        if run_inference:
            from PIL import Image as PILImage
            rgb = frame_bgr[:, :, ::-1]  # bgr8 -> rgb
            pil_image = PILImage.fromarray(rgb)

            result = self.pipe(pil_image)
            depth_map = result['predicted_depth'].squeeze().detach().cpu().numpy().astype(np.float32)

            if depth_map.shape != (h, w):
                import cv2
                depth_map = cv2.resize(depth_map, (w, h), interpolation=cv2.INTER_LINEAR)

            self._last_depth_map = depth_map
        else:
            depth_map = self._last_depth_map

        out_msg = cv2_to_imgmsg(
            depth_map, encoding='32FC1', frame_id='camera_frame',
            stamp=msg.header.stamp,
        )
        self.publisher_.publish(out_msg)


def main(args=None):
    rclpy.init(args=args)
    node = DepthEstimationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
