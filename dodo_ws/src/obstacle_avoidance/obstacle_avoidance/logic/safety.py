"""
Safety-zone classification and turn-direction decision logic.

Rule: distance_m > 2.00 -> SAFE, distance_m <= 2.00 -> UNSAFE
"""

from __future__ import annotations

from typing import List

SAFE = "SAFE"
UNSAFE = "UNSAFE"

FORWARD = "FORWARD"
STOP = "STOP"
TURN_LEFT = "STOP_AND_TURN_LEFT"
TURN_RIGHT = "STOP_AND_TURN_RIGHT"


def is_unsafe(distance_m: float, threshold_m: float = 2.00) -> bool:
    return distance_m <= threshold_m


def classify_detection(distance_m: float, threshold_m: float = 2.00) -> str:
    return UNSAFE if is_unsafe(distance_m, threshold_m) else SAFE


def evaluate_safety(detections: List[dict], threshold_m: float = 2.00) -> dict:
    if not detections:
        return {
            'status': SAFE,
            'closest_distance_m': None,
            'closest_detection': None,
            'unsafe_detections': [],
        }

    unsafe_detections = [d for d in detections if is_unsafe(d['distance_m'], threshold_m)]
    closest = min(detections, key=lambda d: d['distance_m'])

    status = UNSAFE if unsafe_detections else SAFE
    return {
        'status': status,
        'closest_distance_m': closest['distance_m'],
        'closest_detection': closest,
        'unsafe_detections': unsafe_detections,
    }


def _bbox_center_x(bbox) -> float:
    x1, _, x2, _ = bbox
    return (x1 + x2) / 2.0


def decide_direction(detections: List[dict], frame_width: int,
                      threshold_m: float = 2.00) -> str:
    result = evaluate_safety(detections, threshold_m)
    if result['status'] == SAFE:
        return FORWARD

    half = frame_width / 2.0
    unsafe = result['unsafe_detections']

    left_dists = [d['distance_m'] for d in unsafe if _bbox_center_x(d['bbox']) < half]
    right_dists = [d['distance_m'] for d in unsafe if _bbox_center_x(d['bbox']) >= half]

    left_clearance = min(left_dists) if left_dists else float('inf')
    right_clearance = min(right_dists) if right_dists else float('inf')

    if abs(left_clearance - right_clearance) < 0.05:
        return STOP

    return TURN_LEFT if left_clearance > right_clearance else TURN_RIGHT
