#!/usr/bin/env python3
"""
pick_and_place_yolo.py — Real-robot vision-guided targeting using YOLO + Homography.

Flow:
    1. Start a background MultiThreadedExecutor so MoveIt2 callbacks run reliably
    2. Wait for /overhead_cam/image_raw and live /joint_states
    3. Record initial safe park joint configuration
    4. Run YOLO detection on one frame and map pixels -> base_link (X, Y) via H.npy
    5. Display detections, print planned 6-DOF poses, and confirm before moving
    6. Move smoothly (velocity-scaled) above each detected object, then return to park

Usage:
    # Step 1: Dry run (detect + transform only, NO robot motion)
    ~/homography_ws/.yolo_venv/bin/python3 src/arm_vision/arm_vision/pick_and_place_yolo.py --dry-run

    # Step 2: Real robot hover test (safe Z=0.25m, 10% speed)
    ~/homography_ws/.yolo_venv/bin/python3 src/arm_vision/arm_vision/pick_and_place_yolo.py --z 0.25
"""

import argparse
import math
from pathlib import Path
import sys
import threading
import time

import cv2
from cv_bridge import CvBridge
from detect_yolo import DEFAULT_WEIGHTS, detect_objects_yolo
import numpy as np
from pymoveit2 import MoveIt2
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image
from ultralytics import YOLO


JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
# Pure 180 deg rotation about X: link6 Z-axis points straight down (-Z in base_link)
DOWNWARD_QUAT_XYZW = [1.0, 0.0, 0.0, 0.0]
# Keep link6 pointing straight down (<= ~6 deg tilt), allow free yaw around Z
DOWNWARD_ORIENTATION_TOL = (0.10, 0.10, 3.14)

MIN_RADIUS_M = 0.15
MAX_RADIUS_M = 0.88


class YoloPickNode(Node):
    """Coordinates YOLO perception, homography mapping, and safe MoveIt execution."""

    def __init__(self, weights_path, h_path, vel_scale, acc_scale):
        super().__init__("pick_and_place_yolo_node")
        self.bridge = CvBridge()
        self.latest_frame = None
        self.H = np.load(h_path)
        self.cb_group = ReentrantCallbackGroup()

        self.get_logger().info(f"Loading YOLO weights: {weights_path}")
        self.model = YOLO(weights_path)

        self.sub = self.create_subscription(
            Image,
            "/overhead_cam/image_raw",
            self.image_callback,
            10,
            callback_group=self.cb_group,
        )

        self.moveit2 = MoveIt2(
            node=self,
            joint_names=JOINT_NAMES,
            base_link_name="base_link",
            end_effector_name="link6",
            callback_group=self.cb_group,
        )
        # Keep conservative physical speed/acceleration scaling
        self.moveit2.max_velocity = min(max(vel_scale, 0.02), 0.25)
        self.moveit2.max_acceleration = min(max(acc_scale, 0.01), 0.10)

    def image_callback(self, msg):
        self.latest_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")

    def pixel_to_world(self, cx, cy):
        """Transform image pixel (cx, cy) -> base_link (x, y) meters via H."""
        pixel = np.array([[[float(cx), float(cy)]]], dtype=np.float32)
        world = cv2.perspectiveTransform(pixel, self.H)
        return float(world[0][0][0]), float(world[0][0][1])

    def read_current_joints(self, timeout_sec=5.0):
        """Return current joint positions ordered by JOINT_NAMES."""
        if not self.moveit2.wait_for_joint_state(timeout_sec=timeout_sec):
            raise RuntimeError("Timed out waiting for /joint_states. Is bringup running?")
        js = self.moveit2.joint_state
        pos_map = dict(zip(js.name, js.position))
        return [float(pos_map[name]) for name in JOINT_NAMES]

    def return_to_park(self, park_joints, exec_timeout=60.0):
        """Smoothly return arm to the recorded starting/park configuration."""
        if park_joints is None or not rclpy.ok():
            return
        self.get_logger().info("Returning arm smoothly to park configuration...")
        started = self.moveit2.move_to_configuration(park_joints, timeout_sec=15.0)
        if not started:
            self.get_logger().error("Could not plan/start park return move!")
            return
        ok = self.moveit2.wait_until_executed(
            timeout_sec=exec_timeout, cancel_on_timeout=True
        )
        if ok:
            self.get_logger().info("Arm safely parked.")
        else:
            self.get_logger().error("Park move failed or timed out!")

    def move_to_target(self, wx, wy, target_z, label, exec_timeout=60.0):
        """Move link6 to hover at (wx, wy, target_z) pointing downward."""
        self.get_logger().info(
            f"Moving above '{label}' -> ({wx:.3f}, {wy:.3f}, {target_z:.3f}) m"
        )
        started = self.moveit2.move_to_pose(
            position=[wx, wy, target_z],
            quat_xyzw=DOWNWARD_QUAT_XYZW,
            tolerance_position=0.005,
            tolerance_orientation=DOWNWARD_ORIENTATION_TOL,
            timeout_sec=15.0,
        )
        if not started:
            self.get_logger().warn(
                f"Planning/dispatch failed for '{label}' "
                f"(check move_group terminal for collision/IK reason)."
            )
            return False

        ok = self.moveit2.wait_until_executed(
            timeout_sec=exec_timeout, cancel_on_timeout=True
        )
        if not ok:
            self.get_logger().warn(f"Execution failed or timed out for '{label}'.")
            return False
        self.get_logger().info(f"Reached above '{label}'.")
        return True


def main():
    parser = argparse.ArgumentParser(description="Real-robot YOLO + Homography targeting")
    parser.add_argument("--weights", default=DEFAULT_WEIGHTS, help="YOLO weights path")
    parser.add_argument("--h-path", default="H.npy", help="Homography .npy path")
    parser.add_argument("--conf", type=float, default=0.35, help="YOLO confidence threshold")
    parser.add_argument("--z", type=float, default=0.25, help="Hover Z in base_link frame (m)")
    parser.add_argument("--vel", type=float, default=0.10, help="Velocity scaling (<= 0.25)")
    parser.add_argument("--acc", type=float, default=0.025, help="Accel scaling (<= 0.10)")
    parser.add_argument(
        "--exec-timeout",
        type=float,
        default=60.0,
        help="Max seconds to wait for each trajectory execution",
    )
    parser.add_argument(
        "--bottom-center",
        action="store_true",
        help="Use bbox bottom-center for tall 3D objects",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Detect and print world coordinates without moving the robot",
    )
    parser.add_argument(
        "--yes",
        action="store_true",
        help="Skip pre-motion confirmation prompt",
    )
    args, _ = parser.parse_known_args()

    if not Path(args.h_path).exists():
        print(f"ERROR: Homography file not found: {args.h_path}", file=sys.stderr)
        sys.exit(1)

    rclpy.init()
    node = YoloPickNode(args.weights, args.h_path, args.vel, args.acc)
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    park_joints = None
    moved = False

    try:
        node.get_logger().info("Waiting for /overhead_cam/image_raw...")
        deadline = time.monotonic() + 10.0
        while rclpy.ok() and node.latest_frame is None:
            if time.monotonic() > deadline:
                raise RuntimeError("Timed out waiting for /overhead_cam/image_raw.")
            time.sleep(0.05)

        if not args.dry_run:
            node.get_logger().info("Reading initial /joint_states for park pose...")
            park_joints = node.read_current_joints()

        frame = node.latest_frame.copy()
        detections, debug_img = detect_objects_yolo(
            frame,
            node.model,
            conf=args.conf,
            use_bottom_center=args.bottom_center,
        )

        targets = []
        for det in detections:
            wx, wy = node.pixel_to_world(det["cx"], det["cy"])
            radius = math.hypot(wx, wy)
            in_bounds = MIN_RADIUS_M <= radius <= MAX_RADIUS_M
            targets.append({**det, "wx": wx, "wy": wy, "radius": radius, "ok": in_bounds})

            status = "OK" if in_bounds else "OUT_OF_REACH"
            node.get_logger().info(
                f"  {det['label']:14s} conf={det['conf']:.2f} "
                f"px=({det['cx']:3d},{det['cy']:3d}) -> "
                f"base_link=({wx:+.3f}, {wy:+.3f}, {args.z:+.3f}) r={radius:.2f}m [{status}]"
            )

        cv2.imshow("YOLO Targets (press any key to continue)", debug_img)
        cv2.waitKey(1500)
        cv2.destroyAllWindows()

        valid_targets = [t for t in targets if t["ok"]]
        if not valid_targets:
            node.get_logger().warn("No valid in-reach targets detected. Exiting cleanly.")
            return

        if args.dry_run:
            node.get_logger().info("Dry run complete — robot was not commanded.")
            return

        # Confirm while arm is still stationary at park (no input() while elevated)
        if not args.yes:
            ans = input(
                f"\nProceed to hover over {len(valid_targets)} object(s) "
                f"at Z={args.z:.2f}m, vel={node.moveit2.max_velocity:.2f}? [y/N]: "
            ).strip().lower()
            if ans not in ("y", "yes"):
                node.get_logger().info("Aborted by user before motion.")
                return

        moved = True
        for t in valid_targets:
            if not rclpy.ok():
                break
            node.move_to_target(
                t["wx"], t["wy"], args.z, t["label"], exec_timeout=args.exec_timeout
            )
            time.sleep(0.5)

        node.get_logger().info("Target sequence complete.")
    except KeyboardInterrupt:
        node.get_logger().warn("Interrupted by user — cancelling active move...")
        try:
            node.moveit2.cancel_execution()
        except Exception:
            pass
    finally:
        cv2.destroyAllWindows()
        if moved and park_joints is not None:
            node.return_to_park(park_joints, exec_timeout=args.exec_timeout)
        executor.shutdown(timeout_sec=1.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        spin_thread.join(timeout=1.0)


if __name__ == "__main__":
    main()
