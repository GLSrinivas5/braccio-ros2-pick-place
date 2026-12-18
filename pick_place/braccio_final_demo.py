#!/usr/bin/env python3
"""Repeatable Braccio pick-and-place demo: ROS 2 Jazzy + Gazebo Harmonic + MoveIt 2.

One-file orchestration of the already-tested A -> B joint-space motions.

Features:
 - Automated reset of dynamic Gazebo cuboid to calibrated A (after parking arm).
 - MoveIt 2 planning/execution, checking action results.
 - Gripper trajectory controller, checking actual controller results.
 - Gazebo RuntimeLinkAttacher fixed-joint grasp/release.
 - MoveIt attached collision box DURING CARRY, using TF for its relative pose.
 - World collision box at B AFTER RETREAT (avoids fictional initial reach obstruction).
 - Stops on errors without automatically dropping an attached object.

IMPORTANT: MoveIt robot collision geometry is currently approximate; this is NOT a
certified safe collision-aware manipulation or a realistic physical grasp model.

Requires an already running attachment-enabled world named 'empty', clock bridge,
robot_state_publisher, three active controllers, and exactly one move_group.
Requires 'pickup_cuboid_A' dynamic and DETACHED at start. Keep robot workspace clear.

    source /opt/ros/jazzy/setup.bash
    source ./install/local_setup.bash
    python3 pick_place/braccio_final_demo.py --execute

Re-running: after a successful placement, the script parks the robot, resets the
cuboid to calibrated A, then runs another cycle. No respawning or restart needed.
"""

import argparse
import math
import re
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    AttachedCollisionObject, CollisionObject, Constraints,
    JointConstraint, MoveItErrorCodes, PlanningScene, PlanningSceneComponents,
)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from runtime_link_attacher.srv import AttachLink, DetachLink
from shape_msgs.msg import SolidPrimitive
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

ARM_JOINTS = ("base", "shoulder", "elbow", "wrist_pitch", "wrist_roll")
# Tested positions, all radians. Never detour through home while carrying.
POSES = {
    "home":       (1.299954, 1.399990, 1.650083, 1.499953, 1.570047),
    "lift_A":     (2.362202, 1.511873, 0.711080, 0.253301, 0.000041),
    "approach_A": (2.347692, 1.256198, 0.311818, 0.107227, 0.000050),
    "lift_B":     (0.789050, 1.511994, 0.711165, 0.253329, 0.000069),
    "approach_B": (0.789011, 1.256302, 0.311746, 0.107229, 0.000037),
}
GRIPPER_OPEN = math.radians(30.0)
GRIPPER_CLOSED = math.radians(65.0)
PARENT_LINK = "braccio::link5"       # Gazebo merged-link name (already tested)
CHILD_LINK = "pickup_cuboid_A::cuboid_link"
MODEL_NAME = "pickup_cuboid_A"
COLLISION_ID = "braccio_demo_cuboid"
MOVEIT_TOOL_LINK = "gripper_base"    # Actual MoveIt/TF frame
# Only these contacts are allowed for the attached collision object.
TOUCH_LINKS = ["gripper_base", "gripper_fix", "gripper_movable", "link5"]
SIZE = (0.025, 0.025, 0.080)
A_POSITION = (0.119027, -0.129545, 0.040000)
A_YAW = -0.794
# Assumes anchored robot was spawned with "-z 0.05": world -> base_link
# is translation (0, 0, 0.05) with no rotation. Verify if anchor changes.
BASE_IN_WORLD = (0.0, 0.0, 0.05)
WORLD_NAME = "empty"


def quaternion_multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw*bx + ax*bw + ay*bz - az*by,
        aw*by - ax*bz + ay*bw + az*bx,
        aw*bz + ax*by - ay*bx + az*bw,
        aw*bw - ax*bx - ay*by - az*bz,
    )


def quaternion_inverse(q):
    n = sum(v*v for v in q)
    if n < 1e-12:
        raise RuntimeError("Invalid quaternion from TF")
    return (-q[0]/n, -q[1]/n, -q[2]/n, q[3]/n)


def quaternion_rotate(q, vector):
    rotated = quaternion_multiply(
        quaternion_multiply(q, (*vector, 0.0)), quaternion_inverse(q)
    )
    return rotated[:3]


def yaw_quaternion(yaw):
    return (0.0, 0.0, math.sin(yaw/2.0), math.cos(yaw/2.0))


def rpy_quaternion(roll, pitch, yaw):
    """Represent a possibly tilted dynamic cuboid, including after it lands."""
    cr, sr = math.cos(roll/2), math.sin(roll/2)
    cp, sp = math.cos(pitch/2), math.sin(pitch/2)
    cy, sy = math.cos(yaw/2), math.sin(yaw/2)
    return (sr*cp*cy - cr*sp*sy,
            cr*sp*cy + sr*cp*sy,
            cr*cp*sy - sr*sp*cy,
            cr*cp*cy + sr*sp*sy)


def make_pose(position, quaternion):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = map(float, position)
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, quaternion)
    return pose


def gz_model_pose():
    """Read Gazebo's real cuboid state, rather than assuming it didn't move."""
    result = subprocess.run(
        ["gz", "model", "-m", MODEL_NAME, "--pose"],
        capture_output=True, text=True, timeout=15,
    )
    if result.returncode:
        raise RuntimeError(f"Cannot read model {MODEL_NAME}: {result.stderr or result.stdout}")
    matches = re.findall(r"\[\s*([-+\d.eE]+)\s+([-+\d.eE]+)\s+([-+\d.eE]+)\s*\]", result.stdout)
    if len(matches) < 2:
        raise RuntimeError(f"Cannot parse gz model pose:\n{result.stdout}\n{result.stderr}")
    position = tuple(float(x) for x in matches[-2])
    rpy = tuple(float(x) for x in matches[-1])
    return position, rpy


def reset_cuboid():
    """Use Gazebo UserCommands: move existing cuboid, keep its model and physics."""
    q = yaw_quaternion(A_YAW)
    xyz = A_POSITION
    request = (
        f'name: "{MODEL_NAME}", '
        f'position: {{x: {xyz[0]}, y: {xyz[1]}, z: {xyz[2]}}}, '
        f'orientation: {{x: {q[0]}, y: {q[1]}, z: {q[2]}, w: {q[3]}}}'
    )
    print("\n[RESET] Return existing cuboid to calibrated pickup A", flush=True)
    result = subprocess.run(
        ["gz", "service", "-s", f"/world/{WORLD_NAME}/set_pose",
         "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
         "--timeout", "5000", "--req", request],
        capture_output=True, text=True, timeout=12,
    )
    output = result.stdout + "\n" + result.stderr
    if result.returncode or not re.search(r"\bdata:\s*true\b", output, re.I):
        raise RuntimeError(f"Gazebo cuboid reset failed:\n{output}")
    time.sleep(0.7)  # allow physics to settle; Gazebo clock must be running
    pos, rpy = gz_model_pose()
    yaw_error = math.atan2(math.sin(rpy[2]-A_YAW), math.cos(rpy[2]-A_YAW))
    if math.dist(pos, xyz) > 0.012 or abs(yaw_error) > 0.12:
        raise RuntimeError(
            f"Cuboid drifted from A after reset: xyz={pos}; check collisions/contact"
        )
    print(f"[OK] Cuboid at {pos} (yaw {rpy[2]:.3f})", flush=True)


class Demo(Node):
    def __init__(self, scene_enabled=True):
        super().__init__("braccio_final_demo")
        self.scene_enabled = scene_enabled
        self.attached_in_gazebo = False  # managed ONLY after positive service result
        self.arm_action = ActionClient(self, MoveGroup, "/move_action")
        self.gripper_action = ActionClient(
            self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory"
        )
        self.attach_service = self.create_client(AttachLink, "/runtime_link_attacher/attach")
        self.detach_service = self.create_client(DetachLink, "/runtime_link_attacher/detach")
        if scene_enabled:
            self.scene_service = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
            self.get_scene_service = self.create_client(GetPlanningScene, "/get_planning_scene")
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)
        else:
            self.scene_service = None

    def wait(self, future, what, timeout=120.0):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise RuntimeError(f"Timeout while {what}")
        if future.exception():
            raise RuntimeError(f"Exception while {what}: {future.exception()}")
        return future.result()

    def check(self):
        endpoints = [
            ("MoveIt /move_action", self.arm_action),
            ("gripper FollowJointTrajectory", self.gripper_action),
            ("Gazebo attach", self.attach_service),
            ("Gazebo detach", self.detach_service),
        ]
        if self.scene_enabled:
            endpoints.append(("MoveIt apply_planning_scene", self.scene_service))
            endpoints.append(("MoveIt get_planning_scene", self.get_scene_service))
        for name, client in endpoints:
            available = (
                client.wait_for_server(timeout_sec=10)
                if isinstance(client, ActionClient) else
                client.wait_for_service(timeout_sec=10)
            )
            if not available:
                raise RuntimeError(f"Missing service/action: {name}")
            print(f"[READY] {name}", flush=True)

    def arm(self, name):
        print(f"\n[ARM] {name}", flush=True)
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = "braccio_arm"
        req.pipeline_id = "ompl"
        req.num_planning_attempts = 6
        req.allowed_planning_time = 12.0
        req.max_velocity_scaling_factor = 0.30
        req.max_acceleration_scaling_factor = 0.30
        req.start_state.is_diff = True
        c = Constraints()
        c.name = name
        for joint, pos in zip(ARM_JOINTS, POSES[name]):
            jc = JointConstraint()
            jc.joint_name = joint
            jc.position = float(pos)
            jc.tolerance_above = 0.015
            jc.tolerance_below = 0.015
            jc.weight = 1.0
            c.joint_constraints.append(jc)
        req.goal_constraints.append(c)
        goal.planning_options.plan_only = False
        goal.planning_options.replan = False

        handle = self.wait(self.arm_action.send_goal_async(goal), f"accepting arm {name}", 25)
        if not handle or not handle.accepted:
            raise RuntimeError(f"Arm goal rejected: {name}")
        reply = self.wait(handle.get_result_async(), f"executing arm {name}", 180)
        code = reply.result.error_code.val
        if reply.status != GoalStatus.STATUS_SUCCEEDED or code != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f"Arm {name} failed: action={reply.status}, MoveIt={code}")
        print(f"[OK] Arm {name}", flush=True)

    def gripper(self, position, label):
        print(f"\n[GRIPPER] {label}, {math.degrees(position):.0f} deg", flush=True)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ["gripper_movable_joint"]
        p = JointTrajectoryPoint()
        p.positions = [float(position)]
        p.time_from_start.sec = 3
        goal.trajectory.points.append(p)
        handle = self.wait(self.gripper_action.send_goal_async(goal), f"accepting gripper {label}", 15)
        if not handle or not handle.accepted:
            raise RuntimeError(f"Gripper rejected goal: {label}")
        reply = self.wait(handle.get_result_async(), f"moving gripper {label}", 30)
        result = reply.result
        if reply.status != GoalStatus.STATUS_SUCCEEDED or result.error_code != 0:
            raise RuntimeError(
                f"Gripper {label} failed: action={reply.status}, "
                f"error={result.error_code}, details={result.error_string}"
            )
        print(f"[OK] Gripper {label}", flush=True)

    def link(self, attach):
        label = "ATTACH" if attach else "DETACH"
        req = AttachLink.Request() if attach else DetachLink.Request()
        req.parent_link = PARENT_LINK
        req.child_link = CHILD_LINK
        client = self.attach_service if attach else self.detach_service
        print(f"\n[{label}] Gazebo fixed joint", flush=True)
        response = self.wait(client.call_async(req), label, 12)
        if not response or not response.success:
            raise RuntimeError(f"Gazebo {label} failed: {getattr(response,'message','no response')}")
        self.attached_in_gazebo = attach
        print(f"[OK] {response.message}", flush=True)

    def apply_scene(self, scene, label):
        if not self.scene_enabled:
            return
        scene.is_diff = True
        scene.robot_state.is_diff = True
        req = ApplyPlanningScene.Request()
        req.scene = scene
        response = self.wait(self.scene_service.call_async(req), f"MoveIt scene {label}", 15)
        if not response or not response.success:
            raise RuntimeError(f"MoveIt did not accept planning scene update: {label}")
        print(f"[SCENE] {label}", flush=True)

    @staticmethod
    def box_collision_object(pose, frame):
        co = CollisionObject()
        co.id = COLLISION_ID
        co.header.frame_id = frame
        co.operation = CollisionObject.ADD
        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = list(SIZE)
        co.primitives = [primitive]
        co.primitive_poses = [pose]
        return co

    def scene_remove_world_and_attached(self):
        """Remove ONLY existing demo objects from MoveIt's current planning scene.

        MoveIt may reject a REMOVE for an absent object, so do not send an
        unconditional world+attached REMOVE diff as the previous script did.
        The user has already confirmed that Gazebo itself is detached.
        """
        if not self.scene_enabled:
            return

        request = GetPlanningScene.Request()
        request.components.components = (
            PlanningSceneComponents.WORLD_OBJECT_NAMES |
            PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
        )
        response = self.wait(
            self.get_scene_service.call_async(request),
            "reading MoveIt planning scene", 15,
        )
        current = response.scene
        world_present = any(
            obj.id == COLLISION_ID for obj in current.world.collision_objects
        )
        attached_present = any(
            obj.object.id == COLLISION_ID
            for obj in current.robot_state.attached_collision_objects
        )
        print(f"[SCENE] Existing cuboid: world={world_present}, "
              f"attached={attached_present}", flush=True)

        # Separate calls so that a collision-object removal failure cannot
        # conceal the result of the other operation.
        if attached_present:
            if not self.scene_enabled:
                return
            scene = PlanningScene()
            attached = AttachedCollisionObject()
            # An empty link_name avoids rejecting removal if attached to
            # another valid link during a previous run.
            attached.object.id = COLLISION_ID
            attached.object.operation = CollisionObject.REMOVE
            scene.robot_state.attached_collision_objects.append(attached)
            self.apply_scene(scene, "remove previous attached cuboid")

        # Detaching in MoveIt may put the object back into the world.
        if world_present or attached_present:
            scene = PlanningScene()
            co = CollisionObject()
            co.id = COLLISION_ID
            co.operation = CollisionObject.REMOVE
            scene.world.collision_objects.append(co)
            self.apply_scene(scene, "remove previous world cuboid")

        if not world_present and not attached_present:
            print("[SCENE] Already clear; no removal request needed", flush=True)

    def relative_object_pose(self):
        """World cuboid pose -> base_link (known anchored offset) -> gripper_base TF.

        Input is the cuboid *actual* Gazebo pose at the grasp, not nominal geometry.
        Assumes world -> base_link has only a 0.05m z translation (the tested
        '-z 0.05' robot spawn); if robot anchor changes, update BASE_IN_WORLD.
        """
        position, rpy = gz_model_pose()
        if math.hypot(position[0] - A_POSITION[0], position[1] - A_POSITION[1]) > 0.04:
            raise RuntimeError("Cuboid no longer near pickup A at grasp; abort")
        # Convert Gazebo world coordinates to the base_link frame.
        base_point = tuple(position[i] - BASE_IN_WORLD[i] for i in range(3))
        q_object_base = rpy_quaternion(*rpy)
        # TF transform is target=gripper_base, source=base_link.
        transform = None
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline and rclpy.ok():
            try:
                transform = self.tf_buffer.lookup_transform(
                    MOVEIT_TOOL_LINK, "base_link", Time()
                )
                break
            except Exception:
                rclpy.spin_once(self, timeout_sec=0.1)
        if transform is None:
            raise RuntimeError(
                f"Cannot resolve TF base_link -> {MOVEIT_TOOL_LINK}; "
                "check robot_state_publisher and /tf"
            )
        t = transform.transform.translation
        r = transform.transform.rotation
        q = (r.x, r.y, r.z, r.w)
        moved = quaternion_rotate(q, base_point)
        relative_pos = (moved[0]+t.x, moved[1]+t.y, moved[2]+t.z)
        relative_orientation = quaternion_multiply(q, q_object_base)
        print(f"[TF] Cuboid in {MOVEIT_TOOL_LINK}: "
              f"xyz={tuple(round(v, 4) for v in relative_pos)}", flush=True)
        return make_pose(relative_pos, relative_orientation)

    def scene_attach(self, relative_pose):
        if not self.scene_enabled:
            return
        attached = AttachedCollisionObject()
        attached.link_name = MOVEIT_TOOL_LINK
        attached.touch_links = TOUCH_LINKS
        attached.object = self.box_collision_object(relative_pose, MOVEIT_TOOL_LINK)
        scene = PlanningScene()
        scene.robot_state.attached_collision_objects.append(attached)
        self.apply_scene(scene, "cuboid attached to gripper for transport")

    def scene_detach(self):
        if not self.scene_enabled:
            return
        attached = AttachedCollisionObject()
        attached.link_name = MOVEIT_TOOL_LINK
        attached.object.id = COLLISION_ID
        attached.object.operation = CollisionObject.REMOVE
        scene = PlanningScene()
        scene.robot_state.attached_collision_objects.append(attached)
        self.apply_scene(scene, "remove carried cuboid on release")

    def scene_object_at_b(self):
        if not self.scene_enabled:
            return
        position, rpy = gz_model_pose()
        # Gazebo pose -> base_link: the robot has been fixed at world (0,0,0.05).
        base_point = tuple(position[i] - BASE_IN_WORLD[i] for i in range(3))
        pose = make_pose(base_point, rpy_quaternion(*rpy))
        scene = PlanningScene()
        scene.world.collision_objects.append(self.box_collision_object(pose, "base_link"))
        self.apply_scene(scene, "stationary cuboid at B after arm retreat")

    def run(self):
        # If the user interrupted an earlier run with the cuboid still attached,
        # resetting it would be unsafe. Confirm DETACHED before execution.
        print("\n[1/12] Park arm and open fingers", flush=True)
        self.arm("home")
        self.gripper(GRIPPER_OPEN, "open")

        print("\n[2/12] Clear old MoveIt representation", flush=True)
        self.scene_remove_world_and_attached()

        print("\n[3/12] Automatically reset the dynamic cuboid to A", flush=True)
        reset_cuboid()

        print("\n[4/12] Approach pickup A", flush=True)
        self.arm("lift_A")
        self.arm("approach_A")

        print("\n[5/12] Close fingers", flush=True)
        self.gripper(GRIPPER_CLOSED, "close on cuboid")

        print("\n[6/12] Attach cuboid in Gazebo + MoveIt", flush=True)
        relative_pose = self.relative_object_pose() if self.scene_enabled else None
        self.link(True)
        self.scene_attach(relative_pose)

        print("\n[7/12] Lift object", flush=True)
        self.arm("lift_A")

        print("\n[8/12] Move directly from lift_A to lift_B", flush=True)
        self.arm("lift_B")

        print("\n[9/12] Lower object at B", flush=True)
        self.arm("approach_B")

        print("\n[10/12] Release cuboid", flush=True)
        self.link(False)
        self.scene_detach()
        self.gripper(GRIPPER_OPEN, "open at B")

        print("\n[11/12] Retreat from object and park at home", flush=True)
        self.arm("lift_B")
        self.arm("home")

        print("\n[12/12] Update MoveIt with the cuboid's new stationary pose", flush=True)
        self.scene_object_at_b()

        position, rpy = gz_model_pose()
        print("\n" + "=" * 64, flush=True)
        print("SUCCESS: Automated A -> B PICK AND PLACE COMPLETE", flush=True)
        print(f"Gazebo cuboid at X={position[0]:.4f}, Y={position[1]:.4f}, "
              f"Z={position[2]:.4f}, yaw={rpy[2]:.4f}", flush=True)
        print("Repeat with the SAME command; next run resets the cuboid.", flush=True)
        print("=" * 64, flush=True)


def check_single_move_group():
    cmd = ["pgrep", "-f", "/opt/ros/jazzy/lib/moveit_ros_move_group/move_group"]
    result = subprocess.run(cmd, capture_output=True, text=True)
    pids = [p for p in result.stdout.splitlines() if p.strip()]
    # pgrep -f may match shell wrapper processes, so the ROS action warning is
    # still the ultimate indicator of duplicate servers.
    if len(pids) != 1:
        raise RuntimeError(
            f"Expected ONE move_group process, found {len(pids)} ({pids}). "
            "Stop duplicate MoveIt launches before executing."
        )


def main():
    parser = argparse.ArgumentParser(description="Braccio final A-to-B demo with object reset")
    parser.add_argument("--execute", action="store_true", help="Required to enable movement")
    parser.add_argument("--no-scene-object", action="store_true",
                        help="Disable MoveIt attached-object collision model (diagnostic fallback)")
    args = parser.parse_args()
    if not args.execute:
        parser.print_help()
        print("\nNothing moved. Add --execute to run.")
        return 0

    print("\nBRACCIO — AUTOMATED PICK & PLACE DEMONSTRATION")
    print("Gazebo: empty, pickup_cuboid_A dynamic, RuntimeLinkAttacher")
    print("MoveIt: one move_group, three active controllers, /clock bridge")
    print("NOTE: Gazebo cuboid must be DETACHED when starting (not carried).")
    print("Planning-scene object:", "OFF (diagnostic)" if args.no_scene_object else "ON")
    check_single_move_group()
    answer = input("Cuboid is DETACHED and the workspace is clear? Type YES: ").strip()
    if answer != "YES":
        print("Cancelled; no robot motion sent.")
        return 0

    rclpy.init()
    node = Demo(scene_enabled=not args.no_scene_object)
    try:
        node.check()
        node.run()
        return 0
    except (KeyboardInterrupt, RuntimeError, subprocess.TimeoutExpired) as error:
        print(f"\nSTOPPED: {error}", file=sys.stderr)
        if node.attached_in_gazebo:
            print("WARNING: cuboid may still be ATTACHED in Gazebo. ",
                  "Do not reset it or move the arm blindly; inspect the scene and detach safely.",
                  file=sys.stderr)
        else:
            print("Cuboid not marked attached by this script. Inspect Gazebo before restarting.",
                  file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
