# Installation & Run Guide

Target system: **Ubuntu 22.04 + ROS2 Humble** (assumed already installed, per
your existing setup). If you're starting from a bare Ubuntu 22.04:

```bash
# --- ROS2 Humble (skip if already installed) ---
sudo apt update && sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo apt install -y software-properties-common
sudo add-apt-repository universe
sudo apt update && sudo apt install -y curl
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
  http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update
sudo apt install -y ros-humble-desktop python3-colcon-common-extensions python3-rosdep
sudo rosdep init && rosdep update
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

---

## 1. Copy the workspace

Copy this entire `dodo_ws/` folder to your Ubuntu machine, e.g. to
`~/dodo_ws/`, and open it in VS Code:

```bash
cp -r dodo_ws ~/dodo_ws
code ~/dodo_ws
```

Your trained model files (`best.pt`, `best.onnx`) are already inside
`~/dodo_ws/src/obstacle_avoidance/models/` — nothing to copy manually unless
you retrain later and want to swap in a new `best.pt`.

---

## 2. Install Python (pip) dependencies

```bash
cd ~/dodo_ws/src/obstacle_avoidance
pip3 install -r requirements.txt --break-system-packages
```

This installs: `ultralytics`, `torch`, `torchvision`, `transformers`,
`huggingface_hub`, `timm`, `Pillow`, `opencv-python`, `numpy`, `PyYAML`.

> **Why `--break-system-packages`?** Ubuntu 22.04 + ROS2 Humble use the
> *system* Python 3.10, and modern pip refuses to touch system-managed
> packages without this flag. It's safe here — we are not removing anything
> ROS/apt installed, only adding pip packages alongside them.

> **First run will download models.** `ultralytics` doesn't need internet
> (you already have `best.pt`), but `transformers` will download the Depth
> Anything V2 checkpoint (~100 MB for the *Small* variant) the first time
> `depth_estimation_node` or `calibrate_depth.py` runs, caching it under
> `~/.cache/huggingface/`. Make sure you have internet access at least once.

No `cv_bridge` install is needed — see
`obstacle_avoidance/ros_image_tools.py` for why (avoids a common
cv_bridge-vs-pip-opencv version conflict).

---

## 3. DroidCam setup (only needed if you want to use your phone, not the laptop webcam)

DroidCam (phone app + optional PC client) turns your Android/iOS phone into a
network camera. There are **two ways** to get its video into this project —
pick whichever is easier for you.

### Option A — Direct HTTP stream (recommended, no Linux client needed)

1. Install the **DroidCam** app on your phone (Play Store / App Store) and
   open it. Make sure your phone and Ubuntu laptop are on the **same WiFi
   network**.
2. Note the IP address and port shown in the app (port is `4747` by default).
3. That's it — no software to install on the Ubuntu side. This project reads
   the video directly over HTTP:

   ```bash
   ros2 launch obstacle_avoidance obstacle_avoidance_launch.py \
       camera_source:=droidcam \
       droidcam_url:=http://<phone-ip>:4747/video
   ```

   (Sanity check first: open `http://<phone-ip>:4747/video` in a regular
   browser tab on the laptop — you should see the MJPEG stream directly.
   If it doesn't load, double-check both devices are on the same network
   and no firewall is blocking port 4747.)

### Option B — DroidCam Linux client + v4l2loopback (creates a real `/dev/video*` device)

Use this if you'd rather have DroidCam show up as an ordinary webcam device
(useful if you also want to use it in other apps, e.g. `cheese`, `zoom`, OBS).

```bash
# 1. dependencies
sudo apt update
sudo apt install -y ffmpeg v4l2loopback-dkms build-essential linux-headers-$(uname -r)

# 2. download and install the DroidCam Linux client
#    (get the latest linux client tarball from https://droidcam.app/linux/
#     or https://github.com/dev47apps , then:)
tar -xzf droidcam_latest.zip   # or .tar.gz, depending on what you downloaded
cd droidcam
sudo ./install-client

# 3. connect (replace with your phone's IP shown in the DroidCam app)
droidcam-cli <phone-ip> 4747

# 4. find which /dev/video index DroidCam registered as:
v4l2-ctl --list-devices
```

Then point `camera_source` at `webcam` with that index, e.g. if it registered
as `/dev/video2`:

```bash
ros2 launch obstacle_avoidance obstacle_avoidance_launch.py \
    camera_source:=webcam webcam_index:=2
```

> Note: as of DroidCam client v1.6+, the standard `v4l2loopback-dkms` module
> (installed above via apt) is enough — DroidCam's own `v4l2loopback-dc`
> variant (built from the client source with `./install-video`) is optional
> and only adds a friendlier device name and Skype/Chrome compatibility.

---

## 4. Build the ROS2 workspace

```bash
cd ~/dodo_ws
colcon build --symlink-install
source install/setup.bash
```

`--symlink-install` means edits to the Python node files under
`src/obstacle_avoidance/obstacle_avoidance/` take effect immediately without
rebuilding — only changes to `setup.py`/`package.xml` or new files require a
rebuild.

---

## 5. Calibrate the depth model to meters — do this before trusting the 0.30 m rule

This is the single most important setup step. Skipping it means the depth
model's raw output (not in meters) gets used as if it were meters, which will
misfire the 0.30 m safety threshold.

```bash
cd ~/dodo_ws/src/obstacle_avoidance
python3 obstacle_avoidance/calibrate_depth.py --source webcam
# or: python3 obstacle_avoidance/calibrate_depth.py --source droidcam --url http://<phone-ip>:4747/video
```

Follow the on-screen prompts: place an object (a book, a chair back, anything
flat) inside the yellow box at a **known** distance (measure it with a tape
measure/ruler), type that distance into the terminal, press `c` to capture.
Repeat for at least 2 (ideally 3–4) distances spanning your real operating
range, e.g. **0.15 m, 0.30 m, 0.60 m, 1.00 m** — since 0.30 m is exactly your
safety threshold, definitely include a point right around there. Press `q`
when done; this writes `config/depth_calibration.yaml`.

Because `colcon build` copies `config/` into `install/.../share/obstacle_avoidance/config/`
at build time, either:

```bash
# re-run colcon build so the new calibration file gets installed, OR
colcon build --symlink-install --packages-select obstacle_avoidance

# ...or just copy it directly (faster, no rebuild):
cp config/depth_calibration.yaml \
   ~/dodo_ws/install/obstacle_avoidance/share/obstacle_avoidance/config/depth_calibration.yaml
```

Re-run this calibration if you significantly change the camera, room
lighting, or switch depth model size.

---

## 6. Run it

Quick smoke test first (camera + your YOLO model only, confirms detection
works before adding depth/ROS2 complexity):

```bash
ros2 launch obstacle_avoidance camera_yolo_test_launch.py
# in another terminal:
ros2 topic echo /yolo/detections
```

Full pipeline, laptop webcam:

```bash
ros2 launch obstacle_avoidance obstacle_avoidance_launch.py
```

Full pipeline, DroidCam:

```bash
ros2 launch obstacle_avoidance obstacle_avoidance_launch.py \
    camera_source:=droidcam \
    droidcam_url:=http://<phone-ip>:4747/video
```

Useful things to watch in other terminals while it runs:

```bash
ros2 topic echo /obstacle_distance
ros2 topic echo /safety_status
ros2 topic echo /cmd_vel
```

To connect this to a real/simulated robot base, remap `/cmd_vel` to whatever
topic your robot's driver expects, e.g.:

```bash
ros2 launch obstacle_avoidance obstacle_avoidance_launch.py \
    --ros-args -r /cmd_vel:=/your_robot/cmd_vel
```

---

## 7. Troubleshooting

| Symptom | Likely cause / fix |
|---|---|
| `Could not open camera source` | Wrong `webcam_index` (try 0, 1, 2...) or DroidCam phone/laptop not on same WiFi / wrong IP |
| `ModuleNotFoundError: ultralytics` / `transformers` | Re-run `pip3 install -r requirements.txt --break-system-packages` |
| Depth model download hangs/fails | Needs internet access on first run only (downloads to `~/.cache/huggingface/`); check connectivity |
| Distances look wildly wrong (e.g. everything "5000 m") | You haven't run `calibrate_depth.py` yet — `distance_node` will log a warning about this on startup |
| Robot never says `SAFE` even with a clear path | Check `focal_length_px` / calibration only matters for `bbox_height`/`hybrid`; for `depth` (default) re-check your calibration points, especially near 0.30 m |
| `ros2 launch` can't find `obstacle_avoidance` package | You forgot `source install/setup.bash` in that terminal, or forgot to `colcon build` after editing `setup.py`/`package.xml` |
| OpenCV window doesn't appear | You're running headless/over SSH without X forwarding — set `show_window:=false`, or SSH with `-X` |
| GPU not being used | Set `device:=cuda:0` (YOLO) and `use_gpu:=true` (depth) — requires a CUDA-enabled PyTorch install |
