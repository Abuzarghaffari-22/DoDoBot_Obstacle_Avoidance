import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from obstacle_avoidance.logic import distance_calc, safety, calibration  # noqa: E402


# ---------------------------------------------------------------------------
# distance_calc
# ---------------------------------------------------------------------------

def test_sample_depth_in_bbox_center_region():
    depth = np.zeros((100, 100), dtype=np.float32)
    depth[:, :] = 5.0          # background
    depth[40:60, 40:60] = 50.0  # the "object" region (center of a bbox)
    value = distance_calc.sample_depth_in_bbox(depth, (30, 30, 70, 70))
    assert value == 50.0, value


def test_sample_depth_in_bbox_out_of_range_is_clamped():
    depth = np.ones((10, 10), dtype=np.float32) * 7.0
    value = distance_calc.sample_depth_in_bbox(depth, (-5, -5, 500, 500))
    assert value == 7.0


def test_relative_to_metric_linear():
    assert abs(distance_calc.relative_to_metric(10.0, 0.1, 0.0) - 1.0) < 1e-9
    assert abs(distance_calc.relative_to_metric(0.0, 0.1, 0.5) - 0.5) < 1e-9


def test_relative_to_metric_clips_to_valid_range():
    assert distance_calc.relative_to_metric(1e6, 1.0, 0.0) == distance_calc.MAX_VALID_DISTANCE_M
    assert distance_calc.relative_to_metric(-1e6, 1.0, 0.0) == distance_calc.MIN_VALID_DISTANCE_M


def test_estimate_distance_bbox_height():
    # person 1.7m tall, 200px in a frame where focal length ~ 700px
    # expected distance = 1.7 * 700 / 200 = 5.95 m
    d = distance_calc.estimate_distance_bbox_height(200, 1.7, 700)
    assert abs(d - 5.95) < 1e-6


def test_fuse_distance_methods():
    assert distance_calc.fuse_distance(1.0, 2.0, 'depth') == 1.0
    assert distance_calc.fuse_distance(None, 2.0, 'depth') == 2.0
    assert distance_calc.fuse_distance(1.0, 2.0, 'bbox_area') == 2.0
    assert distance_calc.fuse_distance(None, 2.0, 'bbox_area') == 2.0
    assert distance_calc.fuse_distance(1.0, 3.0, 'hybrid') == 2.0
    assert distance_calc.fuse_distance(None, None, 'hybrid') is None


def test_estimate_distance_bbox_area_close():
    # bbox 400x360 in 1000x900 frame -> ratio = 0.16
    # distance = 2.0 * sqrt(0.10 / 0.16) = 2.0 * 0.7906 = 1.581m
    d = distance_calc.estimate_distance_bbox_area(
        [0, 0, 400, 360], frame_width=1000, frame_height=900,
        reference_area_ratio=0.10, reference_distance_m=2.0
    )
    assert abs(d - 1.581) < 0.01, d


def test_estimate_distance_bbox_area_far():
    # bbox fills 2.5% of frame -> farther than 2m reference at 10%
    # distance = 2.0 * sqrt(0.10 / 0.025) = 2.0 * 2.0 = 4.0m
    d = distance_calc.estimate_distance_bbox_area(
        [0, 0, 50, 450], frame_width=1000, frame_height=900,
        reference_area_ratio=0.10, reference_distance_m=2.0
    )
    assert abs(d - 4.0) < 0.01, d


# ---------------------------------------------------------------------------
# calibration
# ---------------------------------------------------------------------------

def test_fit_calibration_recovers_known_line():
    # true relationship: distance = -0.02 * raw + 3.0
    raw_values = [10, 40, 70, 100]
    true_a, true_b = -0.02, 3.0
    distances = [true_a * r + true_b for r in raw_values]
    a, b = calibration.fit_calibration(raw_values, distances)
    assert abs(a - true_a) < 1e-6
    assert abs(b - true_b) < 1e-6


def test_fit_calibration_needs_at_least_two_points():
    try:
        calibration.fit_calibration([1.0], [1.0])
        assert False, "expected ValueError"
    except ValueError:
        pass


def test_fit_calibration_rejects_identical_readings():
    try:
        calibration.fit_calibration([5.0, 5.0, 5.0], [0.3, 0.6, 1.0])
        assert False, "expected ValueError"
    except ValueError:
        pass


def test_save_and_load_calibration(tmp_path_factory=None):
    import tempfile
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, 'depth_calibration.yaml')
        calibration.save_calibration(path, 1.23, -4.56, extra={'model_variant': 'small'})
        a, b = calibration.load_calibration(path)
        assert abs(a - 1.23) < 1e-9
        assert abs(b - (-4.56)) < 1e-9


# ---------------------------------------------------------------------------
# safety
# ---------------------------------------------------------------------------

def test_boundary_exactly_at_threshold_is_unsafe():
    assert safety.classify_detection(2.00) == safety.UNSAFE
    assert safety.classify_detection(2.01) == safety.SAFE
    assert safety.classify_detection(1.99) == safety.UNSAFE


def test_evaluate_safety_no_detections_is_safe():
    result = safety.evaluate_safety([])
    assert result['status'] == safety.SAFE
    assert result['closest_distance_m'] is None


def test_evaluate_safety_picks_closest():
    detections = [
        {'class_name': 'chair', 'bbox': [0, 0, 10, 10], 'distance_m': 3.0},
        {'class_name': 'person', 'bbox': [0, 0, 10, 10], 'distance_m': 0.5},
    ]
    result = safety.evaluate_safety(detections, 2.00)
    assert result['status'] == safety.UNSAFE
    assert result['closest_distance_m'] == 0.5
    assert result['closest_detection']['class_name'] == 'person'


def test_decide_direction_forward_when_all_clear():
    detections = [{'class_name': 'chair', 'bbox': [0, 0, 10, 10], 'distance_m': 3.0}]
    assert safety.decide_direction(detections, frame_width=640, threshold_m=2.00) == safety.FORWARD


def test_decide_direction_turns_away_from_obstacle_on_left():
    detections = [{'class_name': 'person', 'bbox': [50, 0, 150, 200], 'distance_m': 0.5}]
    decision = safety.decide_direction(detections, frame_width=640, threshold_m=2.00)
    assert decision == safety.TURN_RIGHT, decision


def test_decide_direction_turns_away_from_obstacle_on_right():
    detections = [{'class_name': 'person', 'bbox': [500, 0, 600, 200], 'distance_m': 0.5}]
    decision = safety.decide_direction(detections, frame_width=640, threshold_m=2.00)
    assert decision == safety.TURN_LEFT, decision


def test_decide_direction_stops_when_blocked_both_sides_equally():
    detections = [
        {'class_name': 'chair', 'bbox': [0, 0, 100, 100], 'distance_m': 0.5},
        {'class_name': 'table', 'bbox': [540, 0, 640, 100], 'distance_m': 0.5},
    ]
    decision = safety.decide_direction(detections, frame_width=640, threshold_m=2.00)
    assert decision == safety.STOP, decision


def test_decide_direction_ignores_safe_objects_when_choosing_turn():
    detections = [
        {'class_name': 'chair', 'bbox': [0, 0, 100, 100], 'distance_m': 3.0},
        {'class_name': 'person', 'bbox': [540, 0, 640, 200], 'distance_m': 0.5},
    ]
    decision = safety.decide_direction(detections, frame_width=640, threshold_m=2.00)
    assert decision == safety.TURN_LEFT, decision


def test_decide_direction_prefers_clearer_side_with_multiple_obstacles():
    detections = [
        {'class_name': 'chair', 'bbox': [0, 0, 100, 100], 'distance_m': 0.4},
        {'class_name': 'table', 'bbox': [540, 0, 640, 100], 'distance_m': 0.7},
    ]
    decision = safety.decide_direction(detections, frame_width=640, threshold_m=2.00)
    assert decision == safety.TURN_RIGHT, decision


if __name__ == '__main__':
    tests = [obj for name, obj in list(globals().items()) if name.startswith('test_')]
    failed = 0
    for t in tests:
        try:
            t()
            print(f"PASS  {t.__name__}")
        except Exception as e:  # noqa: BLE001
            failed += 1
            print(f"FAIL  {t.__name__}: {e}")
    print(f"\n{len(tests) - failed}/{len(tests)} tests passed")
    sys.exit(1 if failed else 0)
