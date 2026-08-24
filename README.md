<img width="865" height="568" alt="Screenshot from 2026-08-24 18-30-51" src="https://github.com/user-attachments/assets/a74eaf7e-d30b-4c79-a71e-a5e5599fac39" /># Obstacle Avoidance — ROS2 Task 4

Real-time obstacle detection and avoidance using a trained YOLO11 model and a phone camera (DroidCam). The robot detects objects, estimates how far they are, and decides whether to move forward or stop and turn.

## Demo

| SAFE — object far away | UNSAFE — object too close |

| SAFE — object far away | UNSAFE — object too close |
|---|---|
| [**safe**](docs/<img width="865" height="568" alt="Screenshot from 2026-08-24 18-30-51" src="https://github.com/user-attachments/assets/08a69773-8cee-4d00-9ff2-b33436e35b6a" />) 
| [**unsafe**](docs/<img width="908" height="563" alt="Screenshot from 2026-08-24 18-29-43" src="https://github.com/user-attachments/assets/0fc3a2ff-bf4c-42d1-97cc-2c21fd095a4a" />) |


## How it works

The pipeline runs 7 ROS2 nodes in sequence:

```
camera_node → yolo_node → distance_node → safety_zone_node → robot_controller_node
                                                          ↑
                                          depth_estimation_node
                                          visualization_node (display only)
```

**Distance estimation** uses bbox area ratio — the bigger the object appears in the frame, the closer it is. No fixed height assumption needed, works for any object regardless of size or orientation.

**Safety rule:**
- `distance > 2.0m` → SAFE → green box → robot moves forward
- `distance <= 2.0m` → UNSAFE → red box → robot stops and turns

**Turn direction:** when unsafe, the robot turns toward whichever side of the frame has more clearance. Obstacle on the left → turn right. Obstacle on the right → turn left. Blocked both sides equally → stop.

## Requirements

- Ubuntu 22.04
- ROS2 Humble
- Python 3.10+
- DroidCam app on your phone (or a USB webcam)

## Install

```bash
cd dodo_ws/src/obstacle_avoidance
pip3 install -r requirements.txt --break-system-packages

cd ~/dodo_ws
colcon build
source install/setup.bash
```

## Run

With DroidCam:
```bash
ros2 launch obstacle_avoidance obstacle_avoidance_launch.py \
    camera_source:=droidcam \
    droidcam_url:=http://<phone-ip>:4747/video
```

With webcam:
```bash
ros2 launch obstacle_avoidance obstacle_avoidance_launch.py
```

Quick test (camera + YOLO only, no distance/safety):
```bash
ros2 launch obstacle_avoidance camera_yolo_test_launch.py \
    camera_source:=droidcam \
    droidcam_url:=http://<phone-ip>:4747/video
```

## Configuration

Edit `config/params.yaml` or pass as launch arguments:

| Parameter | Default | Description |
|---|---|---|
| `camera_source` | `droidcam` | `webcam` or `droidcam` |
| `droidcam_url` | `http://<phone-ip>:4747/video` | your phone IP |
| `confidence_threshold` | `0.25` | YOLO detection threshold |
| `safety_threshold_m` | `2.0` | unsafe distance in meters |
| `linear_speed` | `0.15` | robot forward speed m/s |
| `angular_speed` | `0.5` | robot turn speed rad/s |
| `show_window` | `true` | set false for headless/SSH |

## Tests

Unit tests cover all safety logic, distance math and calibration. No ROS2 needed to run them:

```bash
cd dodo_ws/src/obstacle_avoidance
python3 test/test_logic.py
```

## Project structure

```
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
