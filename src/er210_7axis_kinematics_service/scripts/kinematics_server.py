#!/usr/bin/env python3
"""FK/IK kinematics service for ER210 belt arm using KDL."""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose, Point, Quaternion

# KDL
import PyKDL as kdl
from urdf_parser_py.urdf import URDF

from er210_7axis_kinematics_interfaces.srv import GetFK, GetIK, CurrentPosition
from sensor_msgs.msg import JointState


# URDF link names
BASE_LINK = "base_link"
TIP_LINK = "link_6"

# Fixed offset from conveyor_base to base_link (z offset includes
# seventh_axis_joint origin + robot_base_joint origin: 0.21 + 0.11)
BASE_OFFSET_Z = 0.32

# Joint limits for IK [seventh_axis, joint_1..6]
JOINT_MIN = [-5.9, -3.14159, -1.3963, -1.4486, -3.14159, -2.0944, -6.2832]
JOINT_MAX = [5.9, 3.14159, 1.0472, 1.5708, 3.14159, 2.0944, 6.2832]


def _build_chain_from_urdf(urdf_xml, base_link, tip_link):
    """Build a KDL Chain from URDF XML string by walking the kinematic tree."""
    # Handle XML encoding declaration issue in urdf_parser_py
    if isinstance(urdf_xml, str):
        urdf_xml = urdf_xml.encode("utf-8")
    robot = URDF.from_xml_string(urdf_xml)

    def _parse_origin(origin_el):
        """Parse URDF <origin> element → (pos_vec, rot_frame)."""
        xyz = [0.0, 0.0, 0.0]
        rpy = [0.0, 0.0, 0.0]
        if origin_el is not None:
            if hasattr(origin_el, "xyz") and origin_el.xyz is not None:
                xyz = list(origin_el.xyz)
            if hasattr(origin_el, "rpy") and origin_el.rpy is not None:
                rpy = list(origin_el.rpy)
        pos = kdl.Vector(xyz[0], xyz[1], xyz[2])
        rot = kdl.Rotation.RPY(rpy[0], rpy[1], rpy[2])
        return pos, kdl.Frame(rot)

    def _make_joint(urdf_joint):
        """Create a KDL Joint and the f_tip frame from a URDF joint.

        PyKDL's Segment::pose() ignores the Joint origin — the full transform
        (translation + rotation) must be placed in f_tip.  The Joint stores
        only the axis with a zero origin.
        """
        pos, tip_frame = _parse_origin(urdf_joint.origin if urdf_joint.origin else None)
        axis = urdf_joint.axis if urdf_joint.axis else [0.0, 0.0, 1.0]
        kdl_axis = kdl.Vector(axis[0], axis[1], axis[2])

        # Embed the URDF origin translation into f_tip as well
        tip_frame = kdl.Frame(tip_frame.M, pos)

        if urdf_joint.joint_type in ("revolute", "continuous"):
            j = kdl.Joint(urdf_joint.name, kdl.Vector(0, 0, 0), kdl_axis, kdl.Joint.RotAxis)
        elif urdf_joint.joint_type == "prismatic":
            j = kdl.Joint(urdf_joint.name, kdl.Vector(0, 0, 0), kdl_axis, kdl.Joint.TransAxis)
        else:
            j = kdl.Joint(urdf_joint.name, kdl.Joint.Fixed)
        return j, tip_frame

    # Build maps: joint → (parent, child, urdf_joint), child_link → parent_joint
    joint_map = {}
    parent_of = {}

    for joint in robot.joints:
        joint_map[joint.name] = (joint.parent, joint.child, joint)
        parent_of[joint.child] = joint.name

    # Walk from tip_link up to base_link to collect the chain path
    path_joints = []
    current = tip_link
    while current != base_link:
        if current not in parent_of:
            raise RuntimeError(
                f"Cannot reach '{base_link}' from '{tip_link}': "
                f"no parent joint for link '{current}'"
            )
        jname = parent_of[current]
        parent, child, urdf_joint = joint_map[jname]
        path_joints.append((jname, parent, child, urdf_joint))
        current = parent

    path_joints.reverse()  # base_link → tip_link order

    # Build KDL chain
    chain = kdl.Chain()
    for jname, parent, child, urdf_joint in path_joints:
        j, f_tip = _make_joint(urdf_joint)

        # Inertial properties for the child link
        child_link = next((l for l in robot.links if l.name == child), None)
        if child_link and child_link.inertial:
            inert = child_link.inertial
            mass = inert.mass if inert.mass else 0.001
            if inert.inertia is not None:
                ii = inert.inertia
                rot_inertia = kdl.RotationalInertia(
                    ii.ixx or 0.001, ii.ixy or 0.0, ii.ixz or 0.0,
                    ii.iyy or 0.001, ii.iyz or 0.0, ii.izz or 0.001,
                )
            else:
                rot_inertia = kdl.RotationalInertia(0.001, 0, 0, 0.001, 0, 0.001)
            rig = kdl.RigidBodyInertia(mass, kdl.Vector(0, 0, 0), rot_inertia)
        else:
            rig = kdl.RigidBodyInertia(0.001, kdl.Vector(0, 0, 0),
                                       kdl.RotationalInertia(0.001, 0, 0, 0.001, 0, 0.001))

        chain.addSegment(kdl.Segment(child, j, f_tip, rig))

    return chain


def _kdl_to_pose(frame):
    """Convert KDL Frame to geometry_msgs Pose."""
    p = frame.p
    q = frame.M.GetQuaternion()
    return Pose(
        position=Point(x=p.x(), y=p.y(), z=p.z()),
        orientation=Quaternion(x=q[0], y=q[1], z=q[2], w=q[3]),
    )


def _pose_to_kdl(pose):
    """Convert geometry_msgs Pose to KDL Frame."""
    p = kdl.Vector(pose.position.x, pose.position.y, pose.position.z)
    q = pose.orientation
    rot = kdl.Rotation.Quaternion(q.x, q.y, q.z, q.w)
    return kdl.Frame(rot, p)


def _vec_to_list(jnt_arr):
    """KDL JntArray -> Python list."""
    return [jnt_arr[i] for i in range(jnt_arr.rows())]


class KinematicsServer(Node):
    def __init__(self):
        super().__init__("kinematics_server")

        # Build KDL chain from base_link to link_6 (6-DOF arm)
        self.declare_parameter("robot_description", "")
        urdf_xml = self.get_parameter("robot_description").get_parameter_value().string_value
        if not urdf_xml:
            self.get_logger().fatal("robot_description parameter is empty")
            raise RuntimeError("robot_description not found")

        self.chain = _build_chain_from_urdf(urdf_xml, BASE_LINK, TIP_LINK)
        self.get_logger().info(
            f"KDL chain: {BASE_LINK} → {TIP_LINK} ({self.chain.getNrOfJoints()} joints)"
        )

        # FK solver
        self.fk_solver = kdl.ChainFkSolverPos_recursive(self.chain)

        # IK solvers (6-DOF arm joints)
        self.q_min = kdl.JntArray(6)
        self.q_max = kdl.JntArray(6)
        for i in range(6):
            self.q_min[i] = JOINT_MIN[i + 1]
            self.q_max[i] = JOINT_MAX[i + 1]

        self.ik_vel = kdl.ChainIkSolverVel_pinv(self.chain)
        self.ik_solver = kdl.ChainIkSolverPos_NR_JL(
            self.chain, self.q_min, self.q_max,
            self.fk_solver, self.ik_vel,
            maxiter=200, eps=1e-4,
        )

        # Alternative seeds to try when the primary seed fails
        self._alt_seeds = [
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, -0.5, 0.5, 0.0, 1.0, 0.0],
            [0.0, -1.0, 1.0, 0.0, 1.0, 0.0],
            [0.5, -0.8, -0.3, 0.0, 1.0, 0.0],
            [-0.5, -0.8, -0.3, 0.0, 1.0, 0.0],
            [0.0, -0.3, 0.8, 0.0, 0.5, 0.0],
        ]

        self.get_logger().info(
            f"FK solver: {self.fk_solver.__class__.__name__}, "
            f"IK solver: {self.ik_solver.__class__.__name__}"
        )

        # Subscribe to joint states
        self.current_joint_positions = None
        self.joint_state_sub = self.create_subscription(
            JointState, "/joint_states", self._joint_state_callback, 10
        )

        # Services
        self.fk_srv = self.create_service(GetFK, "~/get_fk", self._handle_fk)
        self.ik_srv = self.create_service(GetIK, "~/get_ik", self._handle_ik)
        self.pos_srv = self.create_service(CurrentPosition, "~/get_current_position", self._handle_current_position)
        self.get_logger().info("Kinematics services ready: ~/get_fk, ~/get_ik, ~/get_current_position")

    # -- FK ----------------------------------------------------------------
    def _handle_fk(self, request, response):
        """Forward kinematics: joint positions → Cartesian pose."""
        jnt = request.joint_positions
        if len(jnt) != 7:
            response.success = False
            response.message = f"Expected 7 joint positions, got {len(jnt)}"
            return response

        try:
            # Seventh axis: base translation along X
            seventh_pos = jnt[0]
            base_to_conveyor = kdl.Frame(
                kdl.Rotation.Identity(),
                kdl.Vector(seventh_pos, 0.0, BASE_OFFSET_Z),
            )

            # 6-DOF arm FK from base_link to link_6
            arm_jnt = kdl.JntArray(6)
            for i in range(6):
                arm_jnt[i] = jnt[i + 1]
            ee_frame = kdl.Frame()
            self.fk_solver.JntToCart(arm_jnt, ee_frame)

            # Compose: T_conveyor_to_ee = T_conveyor_to_base * T_base_to_ee
            pose = base_to_conveyor * ee_frame

            rpy = pose.M.GetRPY()
            response.position = [pose.p.x(), pose.p.y(), pose.p.z()]
            response.rpy = [rpy[0], rpy[1], rpy[2]]
            response.success = True
            self.get_logger().info(
                f"FK: joints={[f'{v:.3f}' for v in jnt]} → "
                f"pos=({pose.p.x():.3f}, {pose.p.y():.3f}, {pose.p.z():.3f}), "
                f"rpy=({rpy[0]:.3f}, {rpy[1]:.3f}, {rpy[2]:.3f})"
            )
        except Exception as e:
            response.success = False
            response.message = str(e)
            self.get_logger().error(f"FK failed: {e}")

        return response

    # -- Joint State Callback -----------------------------------------------
    def _joint_state_callback(self, msg):
        """Store current joint positions from /joint_states topic."""
        # Expected joint order: [seventh_axis_joint, joint_1, joint_2, joint_3, joint_4, joint_5, joint_6]
        if len(msg.position) >= 7:
            self.current_joint_positions = list(msg.position[:7])

    # -- Current Position ---------------------------------------------------
    def _handle_current_position(self, request, response):
        """Get current joint positions and Cartesian pose."""
        try:
            if self.current_joint_positions is None:
                response.success = False
                response.message = "No joint states received yet"
                return response

            jnt = self.current_joint_positions

            # Seventh axis: base translation along X
            seventh_pos = jnt[0]
            base_to_conveyor = kdl.Frame(
                kdl.Rotation.Identity(),
                kdl.Vector(seventh_pos, 0.0, BASE_OFFSET_Z),
            )

            # 6-DOF arm FK from base_link to link_6
            arm_jnt = kdl.JntArray(6)
            for i in range(6):
                arm_jnt[i] = jnt[i + 1]
            ee_frame = kdl.Frame()
            self.fk_solver.JntToCart(arm_jnt, ee_frame)

            # Compose: T_conveyor_to_ee = T_conveyor_to_base * T_base_to_ee
            pose = base_to_conveyor * ee_frame

            rpy = pose.M.GetRPY()
            response.joint_positions = jnt
            response.position = [pose.p.x(), pose.p.y(), pose.p.z()]
            response.rpy = [rpy[0], rpy[1], rpy[2]]
            response.success = True
            response.message = (
                f"pos=({pose.p.x():.3f}, {pose.p.y():.3f}, {pose.p.z():.3f}), "
                f"rpy=({rpy[0]:.3f}, {rpy[1]:.3f}, {rpy[2]:.3f})"
            )
            self.get_logger().info(
                f"Current: joints={[f'{v:.3f}' for v in jnt]} → "
                f"pos=({pose.p.x():.3f}, {pose.p.y():.3f}, {pose.p.z():.3f}), "
                f"rpy=({rpy[0]:.3f}, {rpy[1]:.3f}, {rpy[2]:.3f})"
            )
        except Exception as e:
            response.success = False
            response.message = str(e)
            self.get_logger().error(f"Current position failed: {e}")

        return response

    # -- IK ----------------------------------------------------------------
    def _handle_ik(self, request, response):
        """Inverse kinematics: Cartesian pose → joint positions."""
        try:
            pos = request.position
            rpy = request.rpy
            if len(pos) != 3 or len(rpy) != 3:
                response.success = False
                response.message = "position and rpy must each have 3 elements"
                return response

            target = kdl.Frame(
                kdl.Rotation.RPY(rpy[0], rpy[1], rpy[2]),
                kdl.Vector(pos[0], pos[1], pos[2]),
            )
            seed = list(request.seed) if len(request.seed) == 7 else [0.0] * 7

            self.get_logger().info(
                f"IK request: target=({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}), "
                f"rpy=({rpy[0]:.3f}, {rpy[1]:.3f}, {rpy[2]:.3f}), "
                f"seed={[f'{v:.2f}' for v in seed]}"
            )

            # Convert target from conveyor_base to base_link frame
            seventh_pos = seed[0]
            base_offset = kdl.Frame(
                kdl.Rotation.Identity(),
                kdl.Vector(seventh_pos, 0.0, BASE_OFFSET_Z),
            )
            # T_base_target = inv(T_base_to_conveyor) * T_conveyor_target
            target_in_base = base_offset.Inverse() * target

            # Solve 6-DOF IK with multi-seed fallback
            arm_seed = kdl.JntArray(6)
            for i in range(6):
                arm_seed[i] = seed[i + 1]

            arm_solution = kdl.JntArray(6)
            ret = self.ik_solver.CartToJnt(arm_seed, target_in_base, arm_solution)

            # Try alternative seeds if the primary seed failed
            if ret < 0:
                for alt in self._alt_seeds:
                    alt_seed = kdl.JntArray(6)
                    for i in range(6):
                        alt_seed[i] = alt[i]
                    ret = self.ik_solver.CartToJnt(alt_seed, target_in_base, arm_solution)
                    if ret >= 0:
                        self.get_logger().info(f"IK converged with alternative seed {alt}")
                        break

            if ret < 0:
                response.success = False
                response.message = f"IK solver error code: {ret}"
                self.get_logger().warn(response.message)
                return response

            joint_pos = [seventh_pos] + _vec_to_list(arm_solution)

            # Clamp to joint limits
            ok = True
            for i in range(7):
                if joint_pos[i] < JOINT_MIN[i] or joint_pos[i] > JOINT_MAX[i]:
                    joint_pos[i] = max(JOINT_MIN[i], min(JOINT_MAX[i], joint_pos[i]))
                    ok = False

            response.joint_positions = joint_pos
            response.success = True
            response.message = (
                f"IK solved in {ret} iterations"
                + (", clamped to limits" if not ok else "")
            )
            self.get_logger().info(
                f"IK: joints={[f'{v:.3f}' for v in joint_pos]} ({response.message})"
            )

        except Exception as e:
            response.success = False
            response.message = str(e)
            self.get_logger().error(f"IK failed: {e}")

        return response


def main():
    rclpy.init()
    node = KinematicsServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
