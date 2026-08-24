#!/usr/bin/env python3

import argparse
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from obstacle_avoidance.logic import calibration as calib_logic  # noqa: E402
from obstacle_avoidance.logic.distance_calc import sample_depth_in_bbox  # noqa: E402

ROI_FRACTION = 0.25  # central box covers the middle 25% width/height of the frame


def open_capture(source: str, index: int, url: str):
    if source == 'droidcam':
        print(f"Opening DroidCam stream: {url}")
        return cv2.VideoCapture(url)
    print(f"Opening local webcam index {index}")
    return cv2.VideoCapture(index)


def central_roi(frame_w: int, frame_h: int):
    bw, bh = int(frame_w * ROI_FRACTION), int(frame_h * ROI_FRACTION)
    x1 = frame_w // 2 - bw // 2
    y1 = frame_h // 2 - bh // 2
    return x1, y1, x1 + bw, y1 + bh


def main():
    parser = argparse.ArgumentParser(description="Calibrate the monocular depth model to meters.")
    parser.add_argument('--source', choices=['webcam', 'droidcam'], default='webcam')
    parser.add_argument('--index', type=int, default=0, help='webcam device index')
    parser.add_argument('--url', type=str, default='http://192.168.1.23:4747/video',
                         help='DroidCam stream URL')
    parser.add_argument('--model-id', type=str, default='depth-anything/Depth-Anything-V2-Small-hf')
    parser.add_argument('--output', type=str, default='config/depth_calibration.yaml')
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    args = parser.parse_args()

    print(f"Loading depth model {args.model_id} (this can take a while on first run)...")
    from PIL import Image as PILImage
    from transformers import pipeline
    pipe = pipeline(task='depth-estimation', model=args.model_id, device=-1)
    print("Model loaded.\n")

    cap = open_capture(args.source, args.index, args.url)
    if not cap.isOpened():
        print("ERROR: could not open the camera source. Check the index/URL and try again.")
        sys.exit(1)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)

    raw_values = []
    known_distances = []

    print("Controls: 'c' = capture a reading, 'q' = finish and save.\n")

    cv2.namedWindow('Depth Calibration', cv2.WINDOW_NORMAL)

    while True:
        ok, frame = cap.read()
        if not ok:
            print("Camera read failed, retrying...")
            continue

        h, w = frame.shape[:2]
        x1, y1, x2, y2 = central_roi(w, h)
        display = frame.copy()
        cv2.rectangle(display, (x1, y1), (x2, y2), (0, 255, 255), 2)
        cv2.putText(
            display,
            f"Points captured: {len(raw_values)}  |  'c'=capture  'q'=finish",
            (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2, cv2.LINE_AA,
        )
        cv2.imshow('Depth Calibration', display)

        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        if key == ord('c'):
            try:
                known_distance = float(input(
                    "Enter the KNOWN real-world distance to the object in the "
                    "yellow box, in meters (e.g. 0.30): "
                ))
            except ValueError:
                print("Not a number, skipping this capture.")
                continue

            rgb = frame[:, :, ::-1]
            pil_image = PILImage.fromarray(rgb)
            result = pipe(pil_image)
            depth_map = result['predicted_depth'].squeeze().detach().cpu().numpy().astype(np.float32)
            if depth_map.shape != (h, w):
                depth_map = cv2.resize(depth_map, (w, h), interpolation=cv2.INTER_LINEAR)

            raw_value = sample_depth_in_bbox(depth_map, (x1, y1, x2, y2))
            if raw_value is None:
                print("Could not sample a depth value, try again.")
                continue

            raw_values.append(raw_value)
            known_distances.append(known_distance)
            print(f"  Captured point #{len(raw_values)}: raw={raw_value:.4f} -> {known_distance:.3f} m\n")

    cap.release()
    cv2.destroyAllWindows()

    if len(raw_values) < 2:
        print("\nNeed at least 2 captured points to calibrate. Nothing was saved. "
              "Re-run and capture at least 2 (ideally 3-4) distances.")
        sys.exit(1)

    a, b = calib_logic.fit_calibration(raw_values, known_distances)
    os.makedirs(os.path.dirname(args.output) or '.', exist_ok=True)
    calib_logic.save_calibration(
        args.output, a, b,
        extra={
            'model_id': args.model_id,
            'num_points': len(raw_values),
            'raw_values': [float(v) for v in raw_values],
            'known_distances_m': [float(v) for v in known_distances],
        },
    )

    print(f"\nCalibration fit: distance_m = {a:.6g} * raw_value + {b:.6g}")
    print(f"Saved to {args.output}")
    print("You can now run the full ROS2 pipeline; distance_node will load this file automatically.")


if __name__ == '__main__':
    main()
