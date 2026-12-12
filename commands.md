# Vision-Guided Pick-and-Place — Command Cheatsheet

> Always source before any `ros2` command in a new terminal.

---

## 0. Source (run in EVERY new terminal)

```bash
source /opt/ros/jazzy/setup.bash
source ~/homography_ws/install/setup.bash
```

---

## 1. Build

```bash
# Full build
cd ~/homography_ws
colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3

# Single package (faster)
colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 --packages-select elite_gz
```

---

## 2. Real Robot Session (Physical EC66 / EA66 + Logitech C270)

```bash
# Connect Ethernet profile (192.168.1.100/24 -> robot 192.168.1.200)
nmcli connection up elite-ec66
ping -c 2 192.168.1.200

# Terminal 1 — Driver (pendant in REMOTE mode, E-stop ready)
ros2 launch elite_arm_driver bringup.launch.py ip_address:=192.168.1.200

# Terminal 2 — MoveIt + RViz
ros2 launch elite_moveit move_group.launch.py

# Terminal 3 — Collision scene + Camera
cd ~/homography_ws
python3 src/arm_vision/arm_vision/setup_scene.py
python3 src/arm_vision/arm_vision/camera_pub.py

# Terminal 4 — Calibrate / Detect / Execute
cd ~/homography_ws
python3 src/arm_vision/arm_vision/calibrate.py
python3 src/arm_vision/arm_vision/validate.py
~/homography_ws/.yolo_venv/bin/python3 src/arm_vision/arm_vision/detect_yolo.py --conf 0.25
~/homography_ws/.yolo_venv/bin/python3 src/arm_vision/arm_vision/pick_and_place_yolo.py --dry-run
~/homography_ws/.yolo_venv/bin/python3 src/arm_vision/arm_vision/pick_and_place_yolo.py --z 0.10 --weights yolo11m.pt
```

---

## 3. Gazebo Simulation Session (3 Terminals)

- **Terminal 1 — Gazebo:** `ros2 launch elite_gz simulate_elite.launch.py`
- **Terminal 2 — MoveIt:** `ros2 launch elite_moveit move_group_sim.launch.py use_sim_time:=True`
- **Terminal 3 — Vision Scripts (`cd ~/homography_ws`):**
  - `python3 src/arm_vision/arm_vision/calibrate.py --sim`
  - `python3 src/arm_vision/arm_vision/validate.py --sim`
  - `python3 src/arm_vision/arm_vision/detect.py`
  - `python3 src/arm_vision/arm_vision/test_moveit.py`
  - `python3 src/arm_vision/arm_vision/pick_and_place.py`

---

## 4. Diagnostics

```bash
ros2 control list_controllers
ros2 topic list | grep overhead
ros2 topic hz /overhead_cam/image_raw
ros2 run rqt_image_view rqt_image_view
ros2 run tf2_ros tf2_echo base_link link6
```
