#!/usr/bin/env python3
"""Compare live TF tree with URDF joint origins."""

import math
import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener, StaticTransformBroadcaster
from geometry_msgs.msg import TransformStamped
from tf_transformations import quaternion_from_euler

# URDF joint definitions: (parent, child, xyz, rpy)
URDF_JOINTS = [
    ("conveyor_base", "slider",      (0, 0, 0.21),    (0, 0, 0)),
    ("slider",        "base_link",   (0, 0, 0.11),    (0, 0, 0)),
    ("base_link",     "link_1",      (0, 0, 0.674),   (0, 0, 0)),
    ("link_1",        "link_2",      (0.305, 0, 0),   (1.5708, -1.5708, 0)),
    ("link_2",        "link_3",      (1.11, 0, 0),    (0, 0, 0)),
    ("link_3",        "link_4",      (0.2, 0, 0),     (1.5708, 0, 0)),
    ("link_4",        "link_5",      (0, 0, 1.26),    (-1.5708, 0, 0)),
    ("link_5",        "link_6",      (0, -0.248, 0),  (1.5708, 0, 0)),
]

TOLERANCE = 0.01  # meters


def q_close(q1, q2):
    """Check if two quaternions are close (same rotation)."""
    # Account for q and -q representing the same rotation
    dot = sum(a * b for a, b in zip(q1, q2))
    return abs(abs(dot) - 1.0) < 0.01


def main():
    rclpy.init()
    node = Node("check_tf")
    tf_buffer = Buffer()
    TransformListener(tf_buffer, node)

    # Wait for TF tree to be ready
    node.get_logger().info("Waiting for TF tree...")
    for i in range(10):
        rclpy.spin_once(node, timeout_sec=1.0)
        if tf_buffer.can_transform("conveyor_base", "link_6", rclpy.time.Time()):
            break
    node.get_logger().info("TF tree ready")

    print("\n" + "=" * 80)
    print("URDF vs TF Comparison")
    print("=" * 80)

    all_ok = True
    for parent, child, urdf_xyz, urdf_rpy in URDF_JOINTS:
        try:
            tf = tf_buffer.lookup_transform(parent, child, rclpy.time.Time())
            t = tf.transform.translation
            r = tf.transform.rotation

            # Expected quaternion from URDF rpy
            eq = quaternion_from_euler(*urdf_rpy)

            # Check translation
            tx_ok = abs(t.x - urdf_xyz[0]) < TOLERANCE
            ty_ok = abs(t.y - urdf_xyz[1]) < TOLERANCE
            tz_ok = abs(t.z - urdf_xyz[2]) < TOLERANCE
            t_ok = tx_ok and ty_ok and tz_ok

            # Check rotation
            q_ok = q_close([r.x, r.y, r.z, r.w], eq)

            status = "✅" if (t_ok and q_ok) else "❌"
            if not (t_ok and q_ok):
                all_ok = False

            print(f"\n{status} {parent} → {child}")
            print(f"   URDF origin: xyz=({urdf_xyz[0]:.4f}, {urdf_xyz[1]:.4f}, {urdf_xyz[2]:.4f})  rpy=({urdf_rpy[0]:.4f}, {urdf_rpy[1]:.4f}, {urdf_rpy[2]:.4f})")
            print(f"   TF actual:   xyz=({t.x:.4f}, {t.y:.4f}, {t.z:.4f})  quat=({r.x:.4f}, {r.y:.4f}, {r.z:.4f}, {r.w:.4f})")
            print(f"   URDF quat:   ({eq[0]:.4f}, {eq[1]:.4f}, {eq[2]:.4f}, {eq[3]:.4f})")

            if not t_ok:
                print(f"   ⚠ Translation mismatch!")
            if not q_ok:
                print(f"   ⚠ Rotation mismatch!")

        except Exception as e:
            print(f"\n❌ {parent} → {child}: {e}")
            all_ok = False

    print("\n" + "=" * 80)
    if all_ok:
        print("✅ All transforms match URDF!")
    else:
        print("❌ Some transforms do NOT match URDF!")
    print("=" * 80 + "\n")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
