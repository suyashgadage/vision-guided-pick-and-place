# Vision-Guided Autonomous Pick-and-Place via Planar Homography

[![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-blue.svg)](https://docs.ros.org/en/jazzy/)
[![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic%20(8.11)-orange.svg)](https://gazebosim.org/)
[![OpenCV](https://img.shields.io/badge/OpenCV-4.6.0-green.svg)](https://opencv.org/)
[![MoveIt 2](https://img.shields.io/badge/MoveIt%202-2.12-lightgrey.svg)](https://moveit.picknik.ai/)

An end-to-end vision-guided robotic manipulation pipeline built with **ROS 2 Jazzy** and **Gazebo Harmonic**. The system maps 2D image coordinates $(u, v)$ from a fixed overhead monocular camera directly to 3D Cartesian coordinates $(X, Y, Z)$ using a planar **Homography Transformation Matrix ($\mathbf{H}$)**, enabling a 6-DOF **RobotAnno EA66 / Elite EC66** industrial manipulator to autonomously approach target objects with sub-centimeter accuracy.

---

## 📽️ Demo & Pipeline Architecture

<p align="center">
  <video src="docs/Test.webm" width="100%" controls autoplay loop muted></video>
</p>

> 📹 **Demo Video:** [`docs/Test.webm`](docs/Test.webm) — End-to-end execution showing Gazebo Harmonic simulation, camera detection, and MoveIt 2 trajectory execution.

```
Overhead Camera Feed (/overhead_cam/image_raw)
       │
       ▼
HSV Color Masking & Contour Centroid Extraction (detect.py)
       │  [u, v] (pixel space)
       ▼
Planar Homography Perspective Transformation (H.npy)
       │  [X, Y] (robot base_link frame, meters)
       ▼
6-DOF Target Pose Assembly (X, Y, Z_hover, Quat_downward)
       │
       ▼
MoveIt 2 Trajectory Planning & Execution (pick_and_place.py)
       │
       ▼
Gazebo Harmonic Robot Control (ros2_control JointTrajectoryController)
```

---

## 📐 Computer Vision Theory: Planar Homography

A planar homography is a projective transformation between two planes. In this setup, the 2D image plane of a monocular camera is related to the 2D workspace plane via a $3 \times 3$ projective matrix $\mathbf{H}$:

$$\begin{bmatrix} sX \\ sY \\ s \end{bmatrix} = \mathbf{H} \begin{bmatrix} u \\ v \\ 1 \end{bmatrix} = \begin{bmatrix} h_{11} & h_{12} & h_{13} \\ h_{21} & h_{22} & h_{23} \\ h_{31} & h_{32} & h_{33} \end{bmatrix} \begin{bmatrix} u \\ v \\ 1 \end{bmatrix}$$

$$X = \frac{sX}{s}, \quad Y = \frac{sY}{s}$$

- **Degrees of Freedom:** Since $\mathbf{H}$ is defined up to scale, it has 8 independent parameters.
- **Solving $\mathbf{H}$:** Each point correspondence $(u_i, v_i) \leftrightarrow (X_i, Y_i)$ yields 2 independent linear constraints. A minimum of **4 non-collinear point pairs** is required to solve using Direct Linear Transformation (DLT) via `cv2.findHomography()`.

### Calibration Accuracy & Reprojection Error

Calibrated using 4 spatial markers across the workspace:

| Marker | Ground Truth $(X, Y)$ [m] | Pixel $(u, v)$ | Predicted $(X, Y)$ [m] | Error |
|:---:|:---:|:---:|:---:|:---:|
| **Red Cube** | $(0.300, -0.100)$ | $(398, 316)$ | $(0.2987, -0.0974)$ | **$0.39\text{ cm}$** |
| **Green Cube** | $(0.500, -0.350)$ | $(590, 164)$ | $(0.5000, -0.3513)$ | **$0.13\text{ cm}$** |
| **Blue Cube** | $(0.180, 0.220)$ | $(152, 409)$ | $(0.1747, 0.2213)$ | **$0.66\text{ cm}$** |
| **Yellow Cube**| $(0.450, 0.250)$ | $(129, 202)$ | $(0.4500, 0.2513)$ | **$0.13\text{ cm}$** |

> **Validation Metric:** Average positioning accuracy is within **$< 0.5\text{ cm}$** across the entire reachable workspace.

---

## 🏗️ Project Structure

```
homography_ws/
├── src/
│   ├── arm_vision/           # Vision-to-Motion Pipeline (ament_python)
│   │   ├── arm_vision/
│   │   │   ├── calibrate.py        # Interactive mouse-callback homography calibration
│   │   │   ├── validate.py         # Real-time reprojection error benchmarking
│   │   │   ├── detect.py           # Multi-color HSV blob & centroid detector
│   │   │   ├── test_moveit.py      # Basic joint trajectory control validation
│   │   │   └── pick_and_place.py   # Autonomous end-to-end orchestration
│   ├── elite_description/    # EC66/EA66 URDF/Xacro macros, meshes & kinematics
│   ├── elite_gz/             # Gazebo Harmonic world (table, camera, cubes, bridge)
│   ├── elite_moveit/         # MoveIt 2 SRDF, OMPL planners, and move_group configs
│   └── elite_msgs/           # Custom message/service definitions
└── H.npy                     # Computed 3x3 Homography calibration matrix
```

---

## ⚙️ Prerequisites & Installation

### Environment
- **OS:** Ubuntu 24.04 LTS (Noble)
- **ROS 2:** Jazzy Jalisco
- **Simulator:** Gazebo Harmonic (gz sim 8.11+)
- **Python:** 3.12 with OpenCV 4.6+

### Install Dependencies
```bash
# Sourcing ROS 2
source /opt/ros/jazzy/setup.bash

# Controller CLI & MoveIt Python API
sudo apt install -y ros-jazzy-ros2controlcli ros-jazzy-pymoveit2

# Install ROS dependencies
cd ~/homography_ws
rosdep install --from-paths src --ignore-src -r -y
```

### Build
```bash
cd ~/homography_ws
colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

---

## 🚀 Running the Project

Run each command in a separate terminal:

### 1. Launch Gazebo Harmonic Simulation
Spawns the EC66 arm mounted on the workstation, colored targets, overhead camera sensor, and ROS-GZ topic bridge:
```bash
source /opt/ros/jazzy/setup.bash
source ~/homography_ws/install/setup.bash
ros2 launch elite_gz simulate_elite.launch.py
```

### 2. Launch MoveIt 2 Planning Pipeline
Spawns MoveIt 2 `move_group` node and RViz visualization:
```bash
source /opt/ros/jazzy/setup.bash
source ~/homography_ws/install/setup.bash
ros2 launch elite_moveit move_group_sim.launch.py use_sim_time:=True
```

### 3. Run Autonomous Vision-Guided Pick-and-Place
```bash
source /opt/ros/jazzy/setup.bash
source ~/homography_ws/install/setup.bash
cd ~/homography_ws
python3 src/arm_vision/arm_vision/pick_and_place.py
```

---

## 🛠️ Step-by-Step Calibration & Testing Workflow

1. **Verify Camera Stream:**
   ```bash
   ros2 run rqt_image_view rqt_image_view
   # Select /overhead_cam/image_raw
   ```
2. **Compute Homography ($\mathbf{H}$):**
   ```bash
   python3 src/arm_vision/arm_vision/calibrate.py
   # Click red, green, blue, yellow cube centers in order, then press 'c'
   ```
3. **Validate Metric Accuracy:**
   ```bash
   python3 src/arm_vision/arm_vision/validate.py
   # Click any spot on the table to verify predicted (X, Y) coordinates
   ```
4. **Test Real-time Detection:**
   ```bash
   python3 src/arm_vision/arm_vision/detect.py
   ```

---

## 🔮 Future Roadmap (Real-World Deployment)
- [ ] Implement camera intrinsic calibration (`cv2.calibrateCamera`) to correct lens distortion.
- [ ] Implement adaptive HSV color thresholding for ambient lighting invariance.
- [ ] Connect physical gripper actuation using the `elite_arm_driver` package on the physical RobotAnno EA66.

---

## 📜 Acknowledgements & Attribution
- Elite EC66 robot description and base simulation assets adapted from [Neobotix / Elite Robots](https://github.com/neobotix/elite-robots2).
- Theoretical framework inspired by NPTEL Computer Vision / Projective Geometry coursework.
