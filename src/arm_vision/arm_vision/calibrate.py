#!/usr/bin/env python3
"""
calibrate.py — Compute the planar homography matrix H.

How it works:
    1. Subscribe to /overhead_cam/image_raw
    2. Display the image in a window
    3. Click each calibration marker in the printed order
    4. cv2.findHomography() solves for the 3x3 matrix H
    5. Save H to H.npy

Usage:
    python3 src/arm_vision/arm_vision/calibrate.py          # Real robot table
    python3 src/arm_vision/arm_vision/calibrate.py --sim    # Gazebo simulation
"""

import argparse

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


REAL_CALIBRATION_POINTS = [
    ("Top-Left blue tape", np.array([-0.359, 0.102], dtype=np.float32)),
    ("Bottom-Left blue tape", np.array([-0.749, -0.252], dtype=np.float32)),
    ("Bottom-Right blue tape", np.array([-0.187, -0.827], dtype=np.float32)),
    ("Top-Right blue tape", np.array([0.178, -0.463], dtype=np.float32)),
]

SIM_CALIBRATION_POINTS = [
    ("RED cube", np.array([0.30, -0.10], dtype=np.float32)),
    ("GREEN cube", np.array([0.50, -0.35], dtype=np.float32)),
    ("BLUE cube", np.array([0.18, 0.22], dtype=np.float32)),
    ("YELLOW cube", np.array([0.45, 0.25], dtype=np.float32)),
]

pixel_points = []
current_frame = None


def mouse_callback(event, x, y, flags, param):
    """Record clicked pixel coordinates."""
    global pixel_points, current_frame

    if event == cv2.EVENT_LBUTTONDOWN:
        pixel_points.append([x, y])
        print(f"  Clicked point {len(pixel_points)}: pixel ({x}, {y})")

        if current_frame is not None:
            cv2.circle(current_frame, (x, y), 6, (0, 255, 255), -1)
            cv2.putText(
                current_frame,
                str(len(pixel_points)),
                (x + 8, y - 8),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0, 255, 255),
                2,
            )
            cv2.imshow("Calibration", current_frame)


class CalibrateNode(Node):
    def __init__(self):
        super().__init__("calibrate_node")
        self.bridge = CvBridge()
        self.sub = self.create_subscription(
            Image, "/overhead_cam/image_raw", self.image_callback, 10
        )
        self.get_logger().info("Waiting for camera feed...")

    def image_callback(self, msg):
        global current_frame
        current_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")


def main():
    global current_frame, pixel_points

    parser = argparse.ArgumentParser(description="Calibrate planar homography H")
    parser.add_argument("--sim", action="store_true", help="Use Gazebo sim calibration points")
    parser.add_argument("--out", default="H.npy", help="Output .npy path")
    args, _ = parser.parse_known_args()

    calib_points = SIM_CALIBRATION_POINTS if args.sim else REAL_CALIBRATION_POINTS
    world_points = np.array([pt for _, pt in calib_points], dtype=np.float32)

    rclpy.init()
    node = CalibrateNode()

    print("Waiting for first camera frame...")
    while rclpy.ok() and current_frame is None:
        rclpy.spin_once(node, timeout_sec=0.1)
    print("Camera feed received! Opening calibration window.")

    cv2.namedWindow("Calibration")
    cv2.setMouseCallback("Calibration", mouse_callback)

    mode_label = "SIMULATION" if args.sim else "REAL ROBOT (base_link frame)"
    print(f"\n=== CALIBRATION INSTRUCTIONS ({mode_label}) ===")
    print("Click on the CENTER of each marker in this EXACT order:")
    for idx, (label, pt) in enumerate(calib_points, start=1):
        print(f"  {idx}. {label:24s} -> world ({pt[0]:6.3f}, {pt[1]:6.3f})")
    print("Press 'c' to compute H after clicking all 4 points.")
    print("Press 'r' to reset and start over.")
    print("Press 'q' to quit.\n")

    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.01)

        if current_frame is not None:
            display = current_frame.copy()
            for idx, (px, py) in enumerate(pixel_points, start=1):
                cv2.circle(display, (px, py), 6, (0, 255, 255), -1)
                cv2.putText(
                    display,
                    str(idx),
                    (px + 8, py - 8),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 255, 255),
                    2,
                )
            cv2.putText(
                display,
                f"Points: {len(pixel_points)}/4  |  r=reset  c=compute  q=quit",
                (10, 20),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (255, 255, 0),
                1,
            )
            cv2.imshow("Calibration", display)

        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            print("Quitting.")
            break
        elif key == ord("r"):
            pixel_points = []
            print("Reset! Click the 4 markers again.")
        elif key == ord("c"):
            if len(pixel_points) < 4:
                print(f"Need 4 points, only have {len(pixel_points)}. Keep clicking!")
                continue

            pts_px = np.array(pixel_points[:4], dtype=np.float32)
            print("\nPixel points collected:")
            for i, (px, wd) in enumerate(zip(pts_px, world_points)):
                print(f"  {i + 1}: pixel {px}  ->  world {wd}")

            H, mask = cv2.findHomography(pts_px, world_points)
            print(f"\nHomography matrix H:\n{H}")
            print(f"\nInlier mask: {mask.ravel()}")

            np.save(args.out, H)
            print(f"\nH saved to {args.out}")
            print("You can now run validate.py to check the accuracy.")
            break

    cv2.destroyAllWindows()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
