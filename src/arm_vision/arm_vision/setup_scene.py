#!/usr/bin/env python3
"""
setup_scene.py — Publish physical workspace collision objects to MoveIt 2.

Adds the table and surrounding walls to MoveIt's PlanningScene via the
/apply_planning_scene service so MoveIt plans collision-free paths in both
RViz and Python scripts.

Run with bringup + move_group running:
    python3 src/arm_vision/arm_vision/setup_scene.py
    python3 src/arm_vision/arm_vision/setup_scene.py --clear
"""

import math
import sys

from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
import rclpy
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive


# -------------------------------------------------------
# Physical Workspace Dimensions (in base_link frame, meters)
# Edit these constants if you adjust the rig or table height.
# -------------------------------------------------------
# Table top Z relative to base_link origin (z=0 is bottom of robot base flange).
# Real setup measured down to z=-0.026 m at the far table edge, so keep -0.030 m
# to avoid false collisions with the tabletop while still blocking below-table plunges.
TABLE_TOP_Z = -0.030
TABLE_SIZE_XY = (2.0, 2.0)
TABLE_THICKNESS = 0.04

# Extra safety padding subtracted from measured wall distances (meters)
WALL_SAFETY_MARGIN = 0.03
WALL_THICKNESS = 0.05
WALL_WIDTH = 2.0
WALL_HEIGHT = 1.5

# Walls: (id, bisector_angle_deg, measured_distance_m)
#   +45 deg = center of +X and +Y
#   -45 deg = center of +X and -Y
WALL_SPECS = [
    ("wall_plus_x_plus_y", 45.0, 0.30),
    ("wall_plus_x_minus_y", -45.0, 0.60),
]


def make_box_object(obj_id, frame_id, size_xyz, center_xyz, yaw_rad=0.0):
    """Create a MoveIt CollisionObject box with given size, center, and Z-yaw."""
    co = CollisionObject()
    co.header.frame_id = frame_id
    co.id = obj_id
    co.operation = CollisionObject.ADD

    box = SolidPrimitive()
    box.type = SolidPrimitive.BOX
    box.dimensions = list(size_xyz)

    pose = Pose()
    pose.position.x = float(center_xyz[0])
    pose.position.y = float(center_xyz[1])
    pose.position.z = float(center_xyz[2])
    pose.orientation.x = 0.0
    pose.orientation.y = 0.0
    pose.orientation.z = math.sin(yaw_rad / 2.0)
    pose.orientation.w = math.cos(yaw_rad / 2.0)

    co.primitives.append(box)
    co.primitive_poses.append(pose)
    return co


def make_remove_object(obj_id, frame_id):
    """Create a CollisionObject removal message."""
    co = CollisionObject()
    co.header.frame_id = frame_id
    co.id = obj_id
    co.operation = CollisionObject.REMOVE
    return co


def build_workspace_objects():
    """Build CollisionObjects for the table and both angled walls."""
    objects = []

    # Table surface below base_link
    table_center_z = TABLE_TOP_Z - TABLE_THICKNESS / 2.0
    objects.append(
        make_box_object(
            obj_id="table",
            frame_id="base_link",
            size_xyz=(TABLE_SIZE_XY[0], TABLE_SIZE_XY[1], TABLE_THICKNESS),
            center_xyz=(0.0, 0.0, table_center_z),
            yaw_rad=0.0,
        )
    )

    # Diagonal walls around the workspace
    wall_center_z = TABLE_TOP_Z + WALL_HEIGHT / 2.0
    for wall_id, angle_deg, measured_dist in WALL_SPECS:
        yaw = math.radians(angle_deg)
        safe_dist = max(0.05, measured_dist - WALL_SAFETY_MARGIN)
        center_dist = safe_dist + WALL_THICKNESS / 2.0
        cx = center_dist * math.cos(yaw)
        cy = center_dist * math.sin(yaw)
        objects.append(
            make_box_object(
                obj_id=wall_id,
                frame_id="base_link",
                size_xyz=(WALL_THICKNESS, WALL_WIDTH, WALL_HEIGHT),
                center_xyz=(cx, cy, wall_center_z),
                yaw_rad=yaw,
            )
        )

    return objects


class SceneSetupNode(Node):
    """Applies workspace collision objects to MoveIt's PlanningScene."""

    def __init__(self):
        super().__init__("setup_scene_node")
        self.client = self.create_client(ApplyPlanningScene, "/apply_planning_scene")

    def apply(self, clear=False):
        self.get_logger().info("Waiting for /apply_planning_scene service...")
        if not self.client.wait_for_service(timeout_sec=10.0):
            self.get_logger().error(
                "/apply_planning_scene not available. Is move_group running?"
            )
            return False

        scene = PlanningScene()
        scene.is_diff = True
        if clear:
            ids = ["table"] + [w[0] for w in WALL_SPECS]
            scene.world.collision_objects = [
                make_remove_object(oid, "base_link") for oid in ids
            ]
        else:
            scene.world.collision_objects = build_workspace_objects()

        req = ApplyPlanningScene.Request()
        req.scene = scene
        future = self.client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)

        if not future.done() or future.result() is None:
            self.get_logger().error("Timed out calling /apply_planning_scene.")
            return False

        success = future.result().success
        if success:
            action = "Cleared" if clear else "Applied"
            self.get_logger().info(
                f"{action} {len(scene.world.collision_objects)} collision objects."
            )
        else:
            self.get_logger().error("MoveIt rejected planning scene update.")
        return success


def main():
    clear = "--clear" in sys.argv
    rclpy.init()
    node = SceneSetupNode()
    try:
        ok = node.apply(clear=clear)
        if not ok:
            sys.exit(1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
