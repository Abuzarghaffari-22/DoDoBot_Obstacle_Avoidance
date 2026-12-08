# DoDo Bot – ROS 2 Robotic Perception

A ROS 2 obstacle-avoidance pipeline built around a YOLO11 detector that I trained on six indoor object classes. Each detection is given an estimated distance, compared with a safety threshold, and turned into a movement decision: move forward, or stop and turn towards the side with more clearance.

Project period: 27 August 2026 – 2 September 2026.

**Contents:** [Demonstration](#demonstration) · [My Contribution](#my-contribution) · [System Architecture](#system-architecture) · [Distance Estimation and Safety Logic](#distance-estimation-and-safety-logic) · [Running the System](#running-the-system) · [Limitations](#limitations)

## Demonstration

<img width="916" height="707" alt="DoDo Bot running" src="https://github.com/user-attachments/assets/09e4ea92-4419-4843-8d2d-0cb50d095a4b" />

| SAFE: estimate above the threshold, green box, move forward | UNSAFE: estimate at or below the threshold, red box, stop and turn |
| :---: | :---: |
| <img src="https://github.com/user-attachments/assets/08a69773-8cee-4d00-9ff2-b33436e35b6a" width="100%" alt="SAFE state" /> | <img src="https://github.com/user-attachments/assets/0fc3a2ff-bf4c-42d1-97cc-2c21fd095a4a" width="100%" alt="UNSAFE state" /> |

<img width="1384" height="232" alt="Screenshot from 8 December 2026" src="https://github.com/user-attachments/assets/2a96d990-4a17-4658-b3a2-5a3a9f52e8ba" />

<img width="842" height="702" alt="Screenshot from 8 December 2026" src="https://github.com/user-attachments/assets/0bae5614-8bdc-48fe-bf02-d283992358e3" />

The distances shown on screen are estimates, not measurements.

## My Contribution

- Trained the YOLO11 detector in Google Colab on six classes: person, chair, table, tray, trolley and bag.
- Built the seven-node ROS 2 pipeline and integrated OpenCV, with live phone-camera input through DroidCam (a USB webcam also works).
- Implemented the bounding-box distance heuristic and an optional calibration step for the depth-model branch.
- Implemented the safety classification, left/right clearance comparison and turn-direction decisions.
- Wrote 21 unit tests for the distance, calibration and safety functions.

## System Architecture

```mermaid
graph LR
    C["camera_node"]
    Y["yolo_node"]
    D["depth_estimation_node"]
    X["distance_node"]
    S["safety_zone_node"]
    R["robot_controller_node"]
    V["visualization_node"]

    C -->|"/camera/image_raw"| Y
    C -->|"/camera/image_raw"| D
    C -->|"/camera/image_raw"| V
    Y -->|"/yolo/detections"| X
    D -->|"/camera/depth_image"| X
    X -->|"/detections"| S
    X -->|"/detections"| V
    S -->|"/safety_status"| V
    S -->|"/robot_decision"| R
    S -->|"/robot_decision"| V
```

| Node | Subscribes to | Publishes | What it does |
|---|---|---|---|
| `camera_node` | – | `/camera/image_raw` (`sensor_msgs/Image`) | Reads frames from DroidCam or a USB webcam and publishes them. |
| `yolo_node` | `/camera/image_raw` | `/yolo/detections` (`std_msgs/String`, JSON) | Runs `models/best.pt` and publishes class, confidence and bounding box for detections above `confidence_threshold`. |
| `depth_estimation_node` | `/camera/image_raw` | `/camera/depth_image` (`sensor_msgs/Image`) | Runs the Depth Anything V2 Small monocular depth model and publishes a depth map, reusing the last map on intermediate frames. |
| `distance_node` | `/yolo/detections`, `/camera/depth_image` | `/detections` (`std_msgs/String`), `/obstacle_distance` (`std_msgs/Float32`) | Estimates each object's distance (bounding-box area by default; depth or a fusion of both, selected by `distance_method`) and publishes the closest. |
| `safety_zone_node` | `/detections` | `/safety_status`, `/robot_decision` (`std_msgs/String`) | Classifies detections as SAFE or UNSAFE and decides FORWARD, TURN LEFT, TURN RIGHT or STOP. |
| `robot_controller_node` | `/robot_decision` | `/cmd_vel` (`geometry_msgs/Twist`) | Converts decisions into linear and angular velocity commands. No robot-specific driver is included. |
| `visualization_node` | `/camera/image_raw`, `/detections`, `/safety_status`, `/robot_decision` | – | Draws coloured boxes, labels and the current decision in an optional OpenCV window. |

## Object Detection

The detector is a YOLO11 model I trained on six classes: person, chair, table, tray, trolley and bag. The weights are loaded from `models/best.pt`, and detections below `confidence_threshold` (default `0.25`) are discarded.

## Distance Estimation and Safety Logic

**Bounding-box estimate (default).** A box covering 10% of the frame is taken as 2.0 m away. Other boxes are scaled from that reference by the square root of the area ratio, so a box with a quarter of the reference area is estimated at twice the distance. The 10%-at-2.0 m reference is an assumption I chose, not a measurement.

**Depth-model branch (optional).** Depth Anything V2 Small produces a relative depth map. Raw values can be converted to metres with a linear fit, `distance_m = calib_a * raw_value + calib_b`, fitted by `calibrate_depth.py` from known distances that the user enters. Results are clipped to 0.03–10.0 m.

**Safety rule.** A detection is UNSAFE when its estimated distance is at or below `safety_threshold_m`, and SAFE otherwise. If any detection is unsafe, the system compares the clearance on the left and right of the frame:

- more clearance on the left: turn left;
- more clearance on the right: turn right;
- clearance difference below 0.05 m: stop;
- no unsafe detections: move forward.

Neither distance estimate has been validated against independently measured distances, so the threshold is a configured setting, not a verified physical boundary.

## Requirements

- Ubuntu 22.04
- ROS 2 Humble
- Python 3.10+
- DroidCam app on a phone, or a USB webcam

## Installation

```bash
cd dodo_ws/src/obstacle_avoidance
pip3 install -r requirements.txt --break-system-packages

cd ~/dodo_ws
colcon build
source install/setup.bash
```

## Running the System

With DroidCam:

```bash
ros2 launch obstacle_avoidance obstacle_avoidance_launch.py \
    camera_source:=droidcam \
    droidcam_url:=http://<phone-ip>:4747/video
```

With a webcam:

```bash
ros2 launch obstacle_avoidance obstacle_avoidance_launch.py
```

Camera and detector only, without distance or safety logic:

```bash
ros2 launch obstacle_avoidance camera_yolo_test_launch.py \
    camera_source:=droidcam \
    droidcam_url:=http://<phone-ip>:4747/video
```

## Configuration

Edit `config/params.yaml` or pass the values as launch arguments.

| Parameter | Default | Description |
|---|---|---|
| `camera_source` | `droidcam` | `webcam` or `droidcam` |
| `droidcam_url` | `http://<phone-ip>:4747/video` | Phone camera address |
| `confidence_threshold` | `0.25` | Minimum detection confidence |
| `safety_threshold_m` | `2.0` | Estimated distance at or below which an object is unsafe, in metres |
| `linear_speed` | `0.15` | Forward speed, m/s |
| `angular_speed` | `0.5` | Turning speed, rad/s |
| `show_window` | `true` | Set to `false` for headless or SSH use |

## Tests

`test/test_logic.py` contains 21 unit tests. They cover depth-map sampling and clipping, the linear depth conversion, the bounding-box estimates, distance fusion, calibration fitting and saving, the threshold boundary, closest-obstacle selection and turn-direction decisions. They run without ROS 2:

```bash
cd dodo_ws/src/obstacle_avoidance
python3 test/test_logic.py
```

## Project Structure

```text
dodo_ws/src/obstacle_avoidance/
├── obstacle_avoidance/
│   ├── camera_node.py
│   ├── yolo_node.py
│   ├── depth_estimation_node.py
│   ├── distance_node.py
│   ├── safety_zone_node.py
│   ├── robot_controller_node.py
│   ├── visualization_node.py
│   ├── calibrate_depth.py
│   ├── ros_image_tools.py
│   └── logic/
│       ├── safety.py
│       ├── distance_calc.py
│       └── calibration.py
├── launch/
├── config/
├── models/
└── test/
```

## Limitations

- Distance estimates have not been validated against independently measured distances.
- The bounding-box estimate assumes a fixed reference size, so it changes with object size, orientation and camera height.
- Depth Anything V2 Small gives relative depth, which is only metric after calibration.
- One monocular camera is the only sensor; nothing cross-checks its estimates.
- No detection metrics (precision, recall or mAP) are reported for the trained model.
- The controller publishes velocity commands but has not been tested on a physical robot.

## Future Work

- Compare the distance estimates with tape-measured distances and report the error.
- Report precision, recall and mAP for the detector on a held-out image set.
- Add a second sensor, such as a depth camera or an ultrasonic sensor, to cross-check the camera estimates.

## Acknowledgements

Ultralytics YOLO11, Depth Anything V2 Small (via Hugging Face), OpenCV and ROS 2 Humble.

## Author

Abuzar Ghaffari, BS Computer Science, University of Engineering and Technology, Peshawar (Jalozai Campus).