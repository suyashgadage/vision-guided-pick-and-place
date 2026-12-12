# Vision-Guided Autonomous Pick-and-Place via Planar Homography

[![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-blue.svg)](https://docs.ros.org/en/jazzy/)
[![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic%20(8.11)-orange.svg)](https://gazebosim.org/)
[![OpenCV](https://img.shields.io/badge/OpenCV-4.6+-green.svg)](https://opencv.org/)
[![Ultralytics YOLO11m](https://img.shields.io/badge/YOLO-YOLO11m-purple.svg)](https://docs.ultralytics.com/)
[![MoveIt 2](https://img.shields.io/badge/MoveIt%202-2.12-lightgrey.svg)](https://moveit.picknik.ai/)

An end-to-end **sim-to-real** vision-guided robotic manipulation pipeline built with **ROS 2 Jazzy**, **MoveIt 2**, **OpenCV**, and **YOLO11m**. The system maps 2D image coordinates $(u, v)$ from a fixed overhead monocular RGB camera directly to 3D robot `base_link` Cartesian coordinates $(X, Y, Z)$ using a planar **Homography Transformation Matrix ($\mathbf{H}$)**, validated both in **Gazebo Harmonic** and on a physical 6-DOF **RobotAnno EA66 / Elite EC66** industrial manipulator.

---

## 📽️ Demos & Pipeline Architecture

### 1. Real Robot Demo (Physical RobotAnno EA66 / Elite EC66 + Logitech C270 + YOLO11m)

<p align="center">
  <video src="docs/real_robot_hardware.mp4" width="100%" controls autoplay loop muted></video>
</p>

> 📹 **Physical Hardware View:** [`docs/real_robot_hardware.mp4`](docs/real_robot_hardware.mp4) — Real RobotAnno EA66 manipulator operating over the tabletop under the mounted Logitech C270 overhead camera rig.

<p align="center">
  <video src="docs/real_robot_screen.mp4" width="100%" controls autoplay loop muted></video>
</p>

> 📹 **Detection, RViz & Execution View:** [`docs/real_robot_screen.mp4`](docs/real_robot_screen.mp4) — Multi-object live detection (`scissors`, `mouse`, `cell phone`/remote) via **YOLO11m**, planar homography projection, and collision-free **MoveIt 2** trajectory execution around physical table/wall constraints.

### 2. Gazebo Harmonic Simulation Demo (HSV Color Detection)

<p align="center">
  <video src="docs/Test.webm" width="100%" controls autoplay loop muted></video>
</p>

> 📹 **Simulation Video:** [`docs/Test.webm`](docs/Test.webm) — End-to-end execution showing Gazebo Harmonic simulation, camera detection, and MoveIt 2 trajectory execution.

```
Overhead RGB Camera Feed (/overhead_cam/image_raw)
  [Gazebo ros_gz_bridge  OR  Logitech C270 via camera_pub.py]
       │
       ▼
Object Detection & Center Extraction
  [HSV Mask + Moments (detect.py)  OR  YOLO11m (detect_yolo.py)]
       │  [u, v] (pixel space)
       ▼
Planar Homography Perspective Transformation (H.npy / H_sim.npy)
       │  [X, Y] (robot base_link frame, meters)
       ▼
6-DOF Target Pose Assembly (X, Y, Z_hover, Downward Quaternion)
       │
       ▼
MoveIt 2 Collision-Checked Planning (setup_scene.py table & wall guards)
       │
       ▼
Robot Execution [Gazebo JTC  OR  Real EC66 via elite_arm_driver]
```

---

## 📐 Computer Vision Theory: Planar Homography

A planar homography is a projective transformation between two planes. In this setup, the 2D image plane of a monocular camera is related to the 2D workspace plane via a $3 \times 3$ projective matrix $\mathbf{H}$:

$$\begin{bmatrix} sX \\ sY \\ s \end{bmatrix} = \mathbf{H} \begin{bmatrix} u \\ v \\ 1 \end{bmatrix} = \begin{bmatrix} h_{11} & h_{12} & h_{13} \\ h_{21} & h_{22} & h_{23} \\ h_{31} & h_{32} & h_{33} \end{bmatrix} \begin{bmatrix} u \\ v \\ 1 \end{bmatrix}$$

$$X = \frac{sX}{s}, \quad Y = \frac{sY}{s}$$

- **Degrees of Freedom:** Since $\mathbf{H}$ is defined up to scale, it has **8 independent parameters**.
- **Solving $\mathbf{H}$:** Each point correspondence $(u_i, v_i) \leftrightarrow (X_i, Y_i)$ yields 2 independent linear constraints. A minimum of **4 non-collinear point pairs** is required to solve using Direct Linear Transformation (DLT) via `cv2.findHomography()`.

### Calibration Accuracy & Reprojection Error

#### Simulation (`H_sim.npy`, 4 colored cube markers)

| Marker | Ground Truth $(X, Y)$ [m] | Pixel $(u, v)$ | Predicted $(X, Y)$ [m] | Error |
|:---:|:---:|:---:|:---:|:---:|
| **Red Cube** | $(0.300, -0.100)$ | $(398, 316)$ | $(0.2987, -0.0974)$ | **$0.39\text{ cm}$** |
| **Green Cube** | $(0.500, -0.350)$ | $(590, 164)$ | $(0.5000, -0.3513)$ | **$0.13\text{ cm}$** |
| **Blue Cube** | $(0.180, 0.220)$ | $(152, 409)$ | $(0.1747, 0.2213)$ | **$0.66\text{ cm}$** |
| **Yellow Cube**| $(0.450, 0.250)$ | $(129, 202)$ | $(0.4500, 0.2513)$ | **$0.13\text{ cm}$** |

#### Physical Setup (`H.npy`, Logitech C270 @ 92 cm overhead, ~52×80 cm workspace)
- Calibration corners probed directly in `base_link` frame via `tf2_echo base_link link6`:
  `(-0.359, 0.102)`, `(-0.749, -0.252)`, `(-0.187, -0.827)`, `(0.178, -0.463)`.
- **Validation Error (un-undistorted webcam):** $\Delta x = 1.0\text{ cm}$, $\Delta y = 1.7\text{ cm}$.

---

## 🏗️ Project Structure

```
homography_ws/
├── docs/
│   ├── real_robot_hardware.mp4     # Physical RobotAnno EA66 lab execution video
│   ├── real_robot_screen.mp4       # Live YOLO11m + RViz + terminal execution video
│   └── Test.webm                   # Gazebo Harmonic simulation demo video
├── src/
│   ├── arm_vision/                 # Vision-to-Motion Pipeline (ament_python)
│   │   └── arm_vision/
│   │       ├── camera_pub.py           # Auto-detects Logitech C270 -> /overhead_cam/image_raw
│   │       ├── calibrate.py            # Interactive 4-point homography calibration (--sim / real)
│   │       ├── validate.py             # Real-time reprojection error checker
│   │       ├── detect.py               # Multi-color HSV blob & centroid detector (sim)
│   │       ├── detect_yolo.py          # Real-time YOLO11m object detector (real lab objects)
│   │       ├── setup_scene.py          # Publishes table & angled wall collisions to MoveIt 2
│   │       ├── test_moveit.py          # Basic joint trajectory validation
│   │       ├── pick_and_place.py       # Simulation HSV + MoveIt pipeline
│   │       └── pick_and_place_yolo.py  # Real-robot YOLO11m + Homography + MoveIt pipeline
│   ├── elite_arm_driver/           # Hardware driver with real-time TT pacing & safety guards
│   ├── elite_description/          # EC66/EA66 URDF/Xacro macros, meshes & kinematics
│   ├── elite_gz/                   # Gazebo Harmonic world (table, camera, cubes, bridge)
│   ├── elite_moveit/               # MoveIt 2 SRDF, OMPL planners & hardware joint limits
│   └── elite_msgs/                 # Custom message/service definitions
├── H.npy                           # Calibrated 3x3 Homography matrix (real table)
└── H_sim.npy                       # Calibrated 3x3 Homography matrix (Gazebo sim)
```

---

## ⚙️ Prerequisites & Installation

### Environment
- **OS:** Ubuntu 24.04 LTS (Noble)
- **ROS 2:** Jazzy Jalisco
- **Simulator:** Gazebo Harmonic (`gz sim 8.11+`)
- **Python:** 3.12 (`numpy 1.26.4` for `cv_bridge`, OpenCV `4.6+`, Ultralytics `YOLO11m` in isolated `.yolo_venv`, `elirobots 0.0.7`)

### Install Dependencies & Build
```bash
source /opt/ros/jazzy/setup.bash
sudo apt install -y ros-jazzy-ros2controlcli ros-jazzy-pymoveit2
pip3 install elirobots transforms3d

cd ~/homography_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

*(For YOLO nodes without upgrading system NumPy past `1.26.4`, create `.yolo_venv` with `--system-site-packages` and install `"numpy<2" "opencv-python<4.10" ultralytics`.)*

---

## 🚀 Running on the Real Robot (EC66 / EA66)

Run each step in a sourced terminal (`source /opt/ros/jazzy/setup.bash && source ~/homography_ws/install/setup.bash`), with the teach pendant in **Remote** mode and E-stop ready:

1. **Connect Ethernet & Bring Up Robot Driver:**
   ```bash
   nmcli connection up elite-ec66
   ros2 launch elite_arm_driver bringup.launch.py ip_address:=192.168.1.xxx
   ```
2. **Launch MoveIt 2 + RViz:**
   ```bash
   ros2 launch elite_moveit move_group.launch.py
   ```
3. **Apply Table & Wall Collision Guard:**
   ```bash
   cd ~/homography_ws
   python3 src/arm_vision/arm_vision/setup_scene.py
   ```
4. **Start Overhead USB Camera Stream (`/overhead_cam/image_raw`):**
   ```bash
   python3 src/arm_vision/arm_vision/camera_pub.py
   ```
5. **(First Time / New Camera Pose) Calibrate & Validate `H.npy`:**
   ```bash
   python3 src/arm_vision/arm_vision/calibrate.py
   python3 src/arm_vision/arm_vision/validate.py
   ```
6. **Run Autonomous YOLO11m + Homography Targeting:**
   ```bash
   # Preview detections / dry-run first:
   ~/homography_ws/.yolo_venv/bin/python3 src/arm_vision/arm_vision/pick_and_place_yolo.py --dry-run

   # Execute safe velocity-scaled hover over each detected object and park:
   ~/homography_ws/.yolo_venv/bin/python3 src/arm_vision/arm_vision/pick_and_place_yolo.py --z 0.10 --weights yolo11m.pt
   ```

---

## 🧪 Running in Gazebo Harmonic Simulation

1. **Gazebo Simulation:** `ros2 launch elite_gz simulate_elite.launch.py`
2. **MoveIt 2 (Sim Time):** `ros2 launch elite_moveit move_group_sim.launch.py use_sim_time:=True`
3. **HSV Calibration / Pipeline:**
   ```bash
   cd ~/homography_ws
   python3 src/arm_vision/arm_vision/calibrate.py --sim
   python3 src/arm_vision/arm_vision/pick_and_place.py
   ```

---

## 🔮 Future Work
- [ ] Camera intrinsic lens distortion calibration (`cv2.calibrateCamera`) to reduce webcam corner error below 0.5 cm.
- [ ] Physical gripper integration via `elite_arm_driver` digital/tool I/O for full grasp-and-place.

---

## 📜 Acknowledgements & Attribution
- Elite EC66 robot description, driver, and simulation assets adapted from [Neobotix / Elite Robots](https://github.com/neobotix/elite-robots2).
- Theoretical formulation grounded in Prof. Jayanta Mukhopadhyay's NPTEL Computer Vision course (IIT Kharagpur).
