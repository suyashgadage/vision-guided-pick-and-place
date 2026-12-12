#!/usr/bin/env python3
"""
camera_pub.py — Publish frames from the physical Logitech C270 USB webcam
to /overhead_cam/image_raw so calibrate.py, validate.py, detect.py, and
pick_and_place.py work identically on real hardware and in Gazebo.

Usage:
    python3 src/arm_vision/arm_vision/camera_pub.py
    python3 src/arm_vision/arm_vision/camera_pub.py --device /dev/video2
"""

import argparse
from pathlib import Path

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


def find_camera_index(preferred_name="C270"):
    """Return the first openable V4L2 video index matching preferred_name."""
    v4l_root = Path("/sys/class/video4linux")
    candidates = []
    if v4l_root.exists():
        for entry in sorted(v4l_root.glob("video*"), key=lambda p: int(p.name[5:])):
            name_file = entry / "name"
            dev_name = name_file.read_text().strip() if name_file.exists() else ""
            if preferred_name.lower() in dev_name.lower():
                candidates.append(int(entry.name[5:]))

    for idx in candidates:
        cap = cv2.VideoCapture(idx, cv2.CAP_V4L2)
        if cap.isOpened():
            ret, _ = cap.read()
            cap.release()
            if ret:
                return idx
    return None


class CameraPublisherNode(Node):
    """Reads frames from a V4L2 camera and publishes Image messages."""

    def __init__(self, device_arg=None, width=640, height=480, fps=15.0):
        super().__init__("overhead_cam_pub")
        self.bridge = CvBridge()
        self.pub = self.create_publisher(Image, "/overhead_cam/image_raw", 10)

        if device_arg is None:
            cam_source = find_camera_index("C270")
            if cam_source is None:
                raise RuntimeError(
                    "Could not find an active Logitech C270 camera. "
                    "Pass --device /dev/videoX explicitly."
                )
        else:
            cam_source = int(device_arg) if device_arg.isdigit() else device_arg

        self.cap = cv2.VideoCapture(cam_source, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise RuntimeError(f"Failed to open camera source: {cam_source}")

        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        actual_w = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        actual_h = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self.get_logger().info(
            f"Streaming camera ({cam_source}) at {actual_w}x{actual_h} "
            f"to /overhead_cam/image_raw"
        )

        self.timer = self.create_timer(1.0 / fps, self.timer_callback)

    def timer_callback(self):
        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().warn("Failed to read frame from camera", throttle_duration_sec=2.0)
            return
        msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "overhead_cam_link"
        self.pub.publish(msg)

    def destroy_node(self):
        if hasattr(self, "cap") and self.cap.isOpened():
            self.cap.release()
        super().destroy_node()


def main():
    parser = argparse.ArgumentParser(description="Publish USB webcam to /overhead_cam/image_raw")
    parser.add_argument("--device", default=None, help="Camera index or /dev/videoX path")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=float, default=15.0)
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = CameraPublisherNode(
        device_arg=args.device, width=args.width, height=args.height, fps=args.fps
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
