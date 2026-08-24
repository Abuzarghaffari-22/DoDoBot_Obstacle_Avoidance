from __future__ import annotations

import numpy as np
from sensor_msgs.msg import Image

_BYTES_PER_PIXEL = {
    'bgr8': 3,
    'rgb8': 3,
    'mono8': 1,
    '32FC1': 4,
}


def cv2_to_imgmsg(cv_image: np.ndarray, encoding: str = 'bgr8',
                   frame_id: str = 'camera_frame', stamp=None) -> Image:
    if encoding not in _BYTES_PER_PIXEL:
        raise ValueError(f"Unsupported encoding: {encoding!r}")

    msg = Image()
    if stamp is not None:
        msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height = int(cv_image.shape[0])
    msg.width = int(cv_image.shape[1])
    msg.encoding = encoding
    msg.is_bigendian = 0

    if encoding == '32FC1':
        arr = np.ascontiguousarray(cv_image, dtype=np.float32)
    else:
        arr = np.ascontiguousarray(cv_image, dtype=np.uint8)

    msg.step = msg.width * _BYTES_PER_PIXEL[encoding]
    msg.data = arr.tobytes()
    return msg


def imgmsg_to_cv2(msg: Image) -> np.ndarray:
    if msg.encoding not in _BYTES_PER_PIXEL:
        raise ValueError(f"Unsupported encoding: {msg.encoding!r}")

    if msg.encoding == '32FC1':
        arr = np.frombuffer(msg.data, dtype=np.float32)
        return arr.reshape((msg.height, msg.width)).copy()

    arr = np.frombuffer(msg.data, dtype=np.uint8)
    channels = _BYTES_PER_PIXEL[msg.encoding]
    if channels == 1:
        return arr.reshape((msg.height, msg.width)).copy()
    return arr.reshape((msg.height, msg.width, channels)).copy()
