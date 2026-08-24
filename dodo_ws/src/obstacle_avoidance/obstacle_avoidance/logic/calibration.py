from __future__ import annotations

import numpy as np
import yaml


def fit_calibration(raw_values, known_distances_m):
    if len(raw_values) != len(known_distances_m):
        raise ValueError("raw_values and known_distances_m must be the same length")
    if len(raw_values) < 2:
        raise ValueError("Need at least 2 calibration points to fit a line")

    raw = np.asarray(raw_values, dtype=np.float64)
    dist = np.asarray(known_distances_m, dtype=np.float64)

    if np.allclose(raw, raw[0]):
        raise ValueError(
            "All raw depth readings are identical -- the depth model output "
            "did not change between calibration points. Move the reference "
            "object to clearly different distances and try again."
        )

    a, b = np.polyfit(raw, dist, 1)
    return float(a), float(b)


def save_calibration(path: str, a: float, b: float, extra: dict | None = None) -> None:
    data = {
        'calib_a': a,
        'calib_b': b,
    }
    if extra:
        data.update(extra)
    with open(path, 'w') as f:
        yaml.safe_dump(data, f, default_flow_style=False)


def load_calibration(path: str):
    with open(path, 'r') as f:
        data = yaml.safe_load(f)
    return float(data['calib_a']), float(data['calib_b'])
