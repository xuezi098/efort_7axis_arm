#!/usr/bin/env python3
"""Debug script to check KDL chain FK computation step by step."""
import os
import re
import sys
import xacro

from ament_index_python.packages import get_package_share_directory


def remove_comments(text):
    return re.sub(r"<!--(.*?)-->", "", text, flags=re.DOTALL)


def replace_package_url(text):
    def _replace(match):
        pkg = match.group(1)
        rest = match.group(2)
        try:
            return get_package_share_directory(pkg) + rest
        except Exception:
            return match.group(0)
    return re.sub(r"package://(\w+)(/\S+)", _replace, text)


# Process XACRO
pkg_share = get_package_share_directory("er210_7axis_gazebo")
xacro_file = os.path.join(pkg_share, "xacro", "gazebo_robot.xacro")
doc = xacro.parse(open(xacro_file))
xacro.process_doc(doc)
robot_desc = replace_package_url(remove_comments(doc.toxml()))

# Save the processed URDF for inspection
debug_urdf = "/tmp/debug_robot.urdf"
with open(debug_urdf, "w") as f:
    f.write(robot_desc)
print(f"Processed URDF saved to {debug_urdf}")

# Parse with urdf_parser_py
from urdf_parser_py.urdf import URDF
if isinstance(robot_desc, str):
    robot_bytes = robot_desc.encode("utf-8")
else:
    robot_bytes = robot_desc
robot = URDF.from_xml_string(robot_bytes)

print(f"\n=== Parsed robot: {robot.name} ===")
print(f"Links ({len(robot.links)}):")
for link in robot.links:
    print(f"  - {link.name}")

print(f"\nJoints ({len(robot.joints)}):")
for joint in robot.joints:
    origin_xyz = list(joint.origin.xyz) if joint.origin and joint.origin.xyz else [0,0,0]
    origin_rpy = list(joint.origin.rpy) if joint.origin and joint.origin.rpy else [0,0,0]
    axis = list(joint.axis) if joint.axis else [0,0,1]
    print(f"  {joint.name}: {joint.parent} -> {joint.child}")
    print(f"    type={joint.joint_type}, origin=({origin_xyz[0]:.3f}, {origin_xyz[1]:.3f}, {origin_xyz[2]:.3f})")
    print(f"    rpy=({origin_rpy[0]:.3f}, {origin_rpy[1]:.3f}, {origin_rpy[2]:.3f}), axis=({axis[0]}, {axis[1]}, {axis[2]})")

# Now build KDL chain
import PyKDL as kdl

BASE_LINK = "base_link"
TIP_LINK = "link_6"

joint_map = {}
parent_of = {}

for joint in robot.joints:
    joint_map[joint.name] = (joint.parent, joint.child, joint)
    parent_of[joint.child] = joint.name

print(f"\n=== Walking from {TIP_LINK} to {BASE_LINK} ===")
path_joints = []
current = TIP_LINK
while current != BASE_LINK:
    if current not in parent_of:
        print(f"  ERROR: no parent joint for link '{current}'")
        break
    jname = parent_of[current]
    parent, child, urdf_joint = joint_map[jname]
    path_joints.append((jname, parent, child, urdf_joint))
    print(f"  {current} -> {jname} -> {parent}")
    current = parent

path_joints.reverse()
print(f"\nChain order (base -> tip): {[j[0] for j in path_joints]}")

# Build chain
chain = kdl.Chain()
for jname, parent, child, urdf_joint in path_joints:
    if urdf_joint.origin:
        xyz = list(urdf_joint.origin.xyz) if urdf_joint.origin.xyz else [0,0,0]
        rpy = list(urdf_joint.origin.rpy) if urdf_joint.origin.rpy else [0,0,0]
    else:
        xyz, rpy = [0,0,0], [0,0,0]

    pos_vec = kdl.Vector(xyz[0], xyz[1], xyz[2])
    rot = kdl.Rotation.RPY(rpy[0], rpy[1], rpy[2])
    tip_frame = kdl.Frame(rot, pos_vec)

    axis = urdf_joint.axis if urdf_joint.axis else [0,0,1]
    kdl_axis = kdl.Vector(axis[0], axis[1], axis[2])

    if urdf_joint.joint_type in ("revolute", "continuous"):
        j = kdl.Joint(jname, kdl.Vector(0,0,0), kdl_axis, kdl.Joint.RotAxis)
    else:
        j = kdl.Joint(jname, kdl.Joint.Fixed)

    seg = kdl.Segment(child, j, tip_frame, kdl.RigidBodyInertia(0.001))
    chain.addSegment(seg)

    seg_pose = seg.pose(0)
    print(f"  Segment {jname} ({child}): pose(0) = pos({seg_pose.p.x():.3f}, {seg_pose.p.y():.3f}, {seg_pose.p.z():.3f})")

print(f"\nChain has {chain.getNrOfJoints()} joints, {chain.getNrOfSegments()} segments")

# Compute FK at zero config
arm_jnt = kdl.JntArray(6)
for i in range(6):
    arm_jnt[i] = 0.0

ee_frame = kdl.Frame()
fk_solver = kdl.ChainFkSolverPos_recursive(chain)
ret = fk_solver.JntToCart(arm_jnt, ee_frame)
print(f"\nFK solver return: {ret}")
print(f"ee_frame (in base_link): pos=({ee_frame.p.x():.4f}, {ee_frame.p.y():.4f}, {ee_frame.p.z():.4f})")
rpy = ee_frame.M.GetRPY()
print(f"  rpy=({rpy[0]:.4f}, {rpy[1]:.4f}, {rpy[2]:.4f})")

# Manually multiply chain segments
print("\n=== Manual segment multiplication ===")
T = kdl.Frame.Identity()
for i in range(chain.getNrOfSegments()):
    seg = chain.getSegment(i)
    pose = seg.pose(0)
    T = T * pose
    print(f"  After seg {i} ({seg.getName()}): pos=({T.p.x():.4f}, {T.p.y():.4f}, {T.p.z():.4f})")
    r, p, y = T.M.GetRPY()
    print(f"    rpy=({r:.4f}, {p:.4f}, {y:.4f})")

print(f"\nManual FK result: pos=({T.p.x():.4f}, {T.p.y():.4f}, {T.p.z():.4f})")
