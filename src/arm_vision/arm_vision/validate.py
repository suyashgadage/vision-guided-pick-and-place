#!/usr/bin/env python3
"""
validate.py — Test homography accuracy by clicking known points in the feed.

Usage:
    python3 src/arm_vision/arm_vision/validate.py
    python3 src/arm_vision/arm_vision/validate.py --sim
"""

import argparse

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


current_frame = None
clicked_markers = []
bridge = CvBridge()
H = None


def mouse_callback(event, x, y, flags, param):
    if event == cv2.EVENT_LBUTTONDOWN and H is not None:
        pixel = np.array([[[x, y]]], dtype=np.float32)
        world = cv2.perspectiveTransform(pixel, H)
        wx, wy = float(world[0][0][0]), float(world[0][0][1])

        print(f"\nPixel clicked  : ({x}, {y})")
        print(f"Predicted world: ({wx:.4f}, {wy:.4f}) meters (base_link)")
        clicked_markers.append((x, y, wx, wy))


class ValidateNode(Node):
    def __init__(self):
        super().__init__("validate_node")
        self.sub = self.create_subscription(
            Image, "/overhead_cam/image_raw", self.image_callback, 10
        )

    def image_callback(self, msg):
        global current_frame
        current_frame = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")


def main():
    global H

    parser = argparse.ArgumentParser(description="Validate homography matrix H")
    parser.add_argument("--sim", action="store_true", help="Print Gazebo reference points")
    parser.add_argument("--h-path", default="H.npy", help="Path to homography .npy file")
    args, _ = parser.parse_known_args()

    H = np.load(args.h_path)
    print(f"Loaded H from {args.h_path}:\n{H}\n")

    rclpy.init()
    node = ValidateNode()

    print("Waiting for camera feed...")
    while rclpy.ok() and current_frame is None:
        rclpy.spin_once(node, timeout_sec=0.1)

    cv2.namedWindow("Validation")
    cv2.setMouseCallback("Validation", mouse_callback)

    print("\n=== VALIDATION INSTRUCTIONS ===")
    print("Click on any known point in the image. Press 'q' to quit.\n")
    if args.sim:
        print("Suggested sim points:")
        print("  Red cube    -> ( 0.300, -0.100)")
        print("  Green cube  -> ( 0.500, -0.350)")
        print("  Blue cube   -> ( 0.180,  0.220)")
        print("  Yellow cube -> ( 0.450,  0.250)\n")
    else:
        print("Suggested real points (base_link meters):")
        print("  1. Top-Left tape     -> (-0.359,  0.102)")
        print("  2. Bottom-Left tape  -> (-0.749, -0.252)")
        print("  3. Bottom-Right tape -> (-0.187, -0.827)")
        print("  4. Top-Right tape    -> ( 0.178, -0.463)")
        print("  Also click a 5th point in the middle and verify with the arm!\n")

    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.01)
        if current_frame is not None:
            display = current_frame.copy()
            for x, y, wx, wy in clicked_markers:
                cv2.circle(display, (x, y), 6, (0, 255, 255), -1)
                cv2.putText(
                    display,
                    f"({wx:.3f}, {wy:.3f})m",
                    (x + 8, y - 8),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (0, 255, 255),
                    1,
                )
            cv2.imshow("Validation", display)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

    cv2.destroyAllWindows()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
