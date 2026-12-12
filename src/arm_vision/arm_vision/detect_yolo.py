#!/usr/bin/env python3
"""
detect_yolo.py — Lightweight YOLO object detector for /overhead_cam/image_raw.

Detects everyday lab objects using YOLO11n (in .yolo_venv to keep system
NumPy 1.26.4 / cv_bridge intact), draws bounding boxes + centroids, and prints
detected labels and pixel centers.

Usage:
    ~/homography_ws/.yolo_venv/bin/python3 src/arm_vision/arm_vision/detect_yolo.py
"""

import argparse
from pathlib import Path

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from ultralytics import YOLO


# Ignore background classes that cover the workspace or operator
DEFAULT_IGNORE_CLASSES = {"person", "dining table", "chair", "bench"}
DEFAULT_WEIGHTS = str(Path(__file__).resolve().parents[3] / "yolo11m.pt")


def detect_objects_yolo(
    bgr_frame,
    model,
    conf=0.40,
    ignore_classes=DEFAULT_IGNORE_CLASSES,
    target_classes=None,
    use_bottom_center=False,
):
    """
    Run YOLO inference on a BGR frame.

    Returns:
        detections: list of dicts {"label", "conf", "cx", "cy", "bbox"}
        debug_img: BGR copy with bounding boxes and target points drawn
    """
    results = model.predict(bgr_frame, conf=conf, verbose=False)
    debug_img = bgr_frame.copy()
    detections = []

    if not results:
        return detections, debug_img

    result = results[0]
    names = result.names

    for box in result.boxes:
        cls_id = int(box.cls[0])
        label = names[cls_id]
        score = float(box.conf[0])

        if target_classes is not None and label not in target_classes:
            continue
        if ignore_classes and label in ignore_classes:
            continue

        x1, y1, x2, y2 = [int(v) for v in box.xyxy[0].tolist()]
        cx = (x1 + x2) // 2
        cy = y2 if use_bottom_center else (y1 + y2) // 2

        detections.append(
            {
                "label": label,
                "conf": score,
                "cx": cx,
                "cy": cy,
                "bbox": (x1, y1, x2, y2),
            }
        )

        cv2.rectangle(debug_img, (x1, y1), (x2, y2), (0, 255, 0), 2)
        cv2.circle(debug_img, (cx, cy), 6, (0, 0, 255), -1)
        cv2.putText(
            debug_img,
            f"{label} {score:.2f} ({cx},{cy})",
            (x1, max(15, y1 - 8)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (0, 255, 0),
            2,
        )

    return detections, debug_img


class YoloDetectNode(Node):
    """Subscribes to /overhead_cam/image_raw and runs live YOLO detection."""

    def __init__(self, weights_path, conf, use_bottom_center):
        super().__init__("yolo_detect_node")
        self.bridge = CvBridge()
        self.conf = conf
        self.use_bottom_center = use_bottom_center
        self.latest_frame = None

        self.get_logger().info(f"Loading YOLO model: {weights_path}")
        self.model = YOLO(weights_path)
        self.get_logger().info("YOLO model loaded. Waiting for /overhead_cam/image_raw...")

        self.sub = self.create_subscription(
            Image, "/overhead_cam/image_raw", self.image_callback, 10
        )

    def image_callback(self, msg):
        self.latest_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")


def main():
    parser = argparse.ArgumentParser(description="Live YOLO detection on /overhead_cam/image_raw")
    parser.add_argument("--weights", default=DEFAULT_WEIGHTS, help="Path to YOLO .pt weights")
    parser.add_argument("--conf", type=float, default=0.40, help="Confidence threshold")
    parser.add_argument(
        "--bottom-center",
        action="store_true",
        help="Use bbox bottom-center instead of center (better for tall 3D objects)",
    )
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = YoloDetectNode(args.weights, args.conf, args.bottom_center)

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            if node.latest_frame is None:
                continue

            frame = node.latest_frame
            node.latest_frame = None

            detections, debug_img = detect_objects_yolo(
                frame,
                node.model,
                conf=node.conf,
                use_bottom_center=node.use_bottom_center,
            )
            for d in detections:
                node.get_logger().info(
                    f"  {d['label']:14s} conf={d['conf']:.2f} pixel=({d['cx']:3d}, {d['cy']:3d})"
                )

            cv2.imshow("YOLO Detections (q to quit)", debug_img)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
