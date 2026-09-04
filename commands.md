# Vision-Guided Pick-and-Place — Command Cheatsheet

> Always source before any `ros2` command in a new terminal.

---

## 0. Source (run in EVERY new terminal)

source /opt/ros/jazzy/setup.bash
source ~/homography_ws/install/setup.bash

---

## 1. Build

# Full build
cd ~/homography_ws
colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3

# Build a single package only (faster)
colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 --packages-select elite_gz

---

## 2. Typical Full Session (3 terminals)

Terminal 1 — Gazebo:
  source /opt/ros/jazzy/setup.bash && source ~/homography_ws/install/setup.bash
  ros2 launch elite_gz simulate_elite.launch.py

Terminal 2 — MoveIt:
  source /opt/ros/jazzy/setup.bash && source ~/homography_ws/install/setup.bash
  ros2 launch elite_moveit move_group_sim.launch.py use_sim_time:=True

Terminal 3 — Your script:
  cd ~/homography_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash
  python3 src/arm_vision/arm_vision/<script_name>.py

---

## 3. RViz only (no Gazebo, just model viewer)

source /opt/ros/jazzy/setup.bash && source ~/homography_ws/install/setup.bash
ros2 launch elite_description elite_description.launch.py

---

## 4. Diagnostics

# Check controllers are active
ros2 control list_controllers

# Check ROS 2 topics
ros2 topic list
ros2 topic list | grep overhead
ros2 topic hz /overhead_cam/image_raw

# Check Gazebo topics
gz topic -l
gz topic -l | grep -i cam

# View camera feed
ros2 run rqt_image_view rqt_image_view
# (select /overhead_cam/image_raw from dropdown)

---

## 5. Our Vision Scripts
# Run from ~/homography_ws with Gazebo (+ MoveIt for pick_and_place) running

python3 src/arm_vision/arm_vision/calibrate.py      # compute H.npy (run once per setup)
python3 src/arm_vision/arm_vision/validate.py        # check calibration accuracy
python3 src/arm_vision/arm_vision/detect.py          # live color detection
python3 src/arm_vision/arm_vision/test_moveit.py     # basic motion test
python3 src/arm_vision/arm_vision/pick_and_place.py  # full pipeline (needs MoveIt)
