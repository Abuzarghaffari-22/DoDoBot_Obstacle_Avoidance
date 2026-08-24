from __future__ import annotations

from typing import Optional

import numpy as np

MIN_VALID_DISTANCE_M = 0.03
MAX_VALID_DISTANCE_M = 10.0


def clip_bbox_to_frame(bbox, frame_width: int, frame_height: int):
    """Clamp an (x1, y1, x2, y2) box so it lies fully inside the frame."""
    x1, y1, x2, y2 = bbox
    x1 = int(max(0, min(x1, frame_width - 1)))
    x2 = int(max(0, min(x2, frame_width - 1)))
    y1 = int(max(0, min(y1, frame_height - 1)))
    y2 = int(max(0, min(y2, frame_height - 1)))
    if x2 <= x1:
        x2 = min(x1 + 1, frame_width - 1)
    if y2 <= y1:
        y2 = min(y1 + 1, frame_height - 1)
    return x1, y1, x2, y2


def sample_depth_in_bbox(depth_map: np.ndarray, bbox,
                          center_fraction: float = 0.5) -> Optional[float]:
    if depth_map is None or depth_map.size == 0:
        return None

    h, w = depth_map.shape[:2]
    x1, y1, x2, y2 = clip_bbox_to_frame(bbox, w, h)

    bw, bh = (x2 - x1), (y2 - y1)
    if bw <= 0 or bh <= 0:
        return None

    cx1 = int(x1 + bw * (1 - center_fraction) / 2)
    cx2 = int(x2 - bw * (1 - center_fraction) / 2)
    cy1 = int(y1 + bh * (1 - center_fraction) / 2)
    cy2 = int(y2 - bh * (1 - center_fraction) / 2)

    if cx2 <= cx1 or cy2 <= cy1:
        cx1, cy1, cx2, cy2 = x1, y1, x2, y2

    region = depth_map[cy1:cy2, cx1:cx2]
    if region.size == 0:
        return None

    return float(np.median(region))


def relative_to_metric(raw_value: float, calib_a: float, calib_b: float) -> float:
    """Apply the calibration line and clip to a sane physical range."""
    distance_m = calib_a * raw_value + calib_b
    return float(np.clip(distance_m, MIN_VALID_DISTANCE_M, MAX_VALID_DISTANCE_M))


def estimate_distance_bbox_area(bbox, frame_width: int, frame_height: int,
                                 reference_area_ratio: float = 0.10,
                                 reference_distance_m: float = 2.0) -> Optional[float]:
    """Genuine size-independent distance estimate using bbox area ratio.

    No object height assumption needed. Works for any object class.
    When bbox fills reference_area_ratio of the frame -> reference_distance_m.
    """
    x1, y1, x2, y2 = bbox
    bbox_area = max(0.0, (x2 - x1) * (y2 - y1))
    frame_area = frame_width * frame_height
    if bbox_area <= 0 or frame_area <= 0:
        return None
    ratio = bbox_area / frame_area
    if ratio <= 0:
        return None
    distance_m = reference_distance_m * (reference_area_ratio / ratio) ** 0.5
    return float(np.clip(distance_m, MIN_VALID_DISTANCE_M, MAX_VALID_DISTANCE_M))


def estimate_distance_bbox_height(bbox_height_px: float, real_height_m: float,
                                   focal_length_px: float) -> Optional[float]:
    """Pinhole-camera distance estimate from a known real-world height."""
    if bbox_height_px is None or bbox_height_px <= 1e-6:
        return None
    distance_m = (real_height_m * focal_length_px) / bbox_height_px
    return float(np.clip(distance_m, MIN_VALID_DISTANCE_M, MAX_VALID_DISTANCE_M))


def fuse_distance(depth_distance: Optional[float], area_distance: Optional[float],
                   method: str = 'bbox_area') -> Optional[float]:
    if method in ('depth', 'bbox_area', 'bbox_height'):
        primary = depth_distance if method == 'depth' else area_distance
        fallback = area_distance if method == 'depth' else depth_distance
        return primary if primary is not None else fallback
    if method == 'hybrid':
        values = [v for v in (depth_distance, area_distance) if v is not None]
        if not values:
            return None
        return float(sum(values) / len(values))
    raise ValueError(f"Unknown fusion method: {method!r}")
