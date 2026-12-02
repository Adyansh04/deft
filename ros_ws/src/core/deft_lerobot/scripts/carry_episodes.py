#!/usr/bin/env python3
"""Pick an object where the simulator says it is and carry it over a target, as LeRobot episodes.

A scripted expert on ground truth, for imitation data: the policy trained on the episodes sees only
what the recorder records (the cameras, the joints), never the simulator's poses. Each episode the
arm starts at its ready pose with the gripper open; the marker says ``record:<n>:<task>``; the tool
comes down on the object from above (Pilz PTP, then LIN), the gripper closes, the object is lifted
and carried over the episode's target; the marker says ``keep:<n>`` when the object came along, or
``discard:<n>``. Out of the episode the object is set down at the target, so the next episode
starts from there. The targets take turns. deft_lerobot's recorder (lerobot/record_episodes.py)
records what the marker cuts. Needs the simulator, the stack with MoveIt, the skills (for the
ready pose) and the bridge:

    ROBOT_PROFILE=<robot.yaml> ros2 run deft_lerobot carry_episodes.py --object red_cube \\
        --episodes 20 --task "Carry the red cube over the socket" --ros-args -p use_sim_time:=true

Python: it sequences ROS actions a few times a minute (data generation).
"""

from __future__ import annotations

import argparse
import importlib.util
import math
import os
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import ParallelGripperCommand
from deft_msgs.action import MoveArmToNamedPose
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    Constraints,
    MotionPlanRequest,
    OrientationConstraint,
    PositionConstraint,
)
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

_spec = importlib.util.spec_from_file_location(
    'robot_profile',
    Path(get_package_share_directory('deft_robot')) / 'python' / 'robot_profile.py',
)
robot_profile = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(robot_profile)

#: The marker is latched: a recorder that starts late still reads the current one.
QOS_MARKER = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
)


def top_down(x: float, y: float, z: float, yaw: float) -> Pose:
    """Return the tool's pose pointing straight down, turned ``yaw`` about the vertical.

    The tool's z points down and its y (the fingers' closing axis) is the world's -y turned by yaw:
    the rotation is yaw about z after half a turn about x: quaternion (cos(yaw/2), sin(yaw/2), 0,
    0).
    """
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = x, y, z
    pose.orientation.x = math.cos(yaw / 2.0)
    pose.orientation.y = math.sin(yaw / 2.0)
    pose.orientation.z = 0.0
    pose.orientation.w = 0.0
    return pose


def grasp_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    """Return the yaw that closes the fingers across a box's faces, nearest the ready pose's (0)."""
    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    # A box looks the same every quarter turn: the turn within +-45 degrees of 0.
    return (yaw + math.pi / 4.0) % (math.pi / 2.0) - math.pi / 4.0


class Expert:
    """The expert's ROS side: the object's pose, MoveIt, the gripper and the episode marker.

    Args:
        node: The node it runs on.
        profile: The robot's profile (deft_robot's robot_profile.load).
        args: The command line.
    """

    def __init__(self, node: Node, profile: dict, args: argparse.Namespace) -> None:
        self.node, self.args = node, args
        self.arm = robot_profile.arm(profile, '')
        self.gripper = robot_profile.gripper(profile, self.arm['end_effector'])
        self.frame = profile['planning_frame']
        self.poses: dict[str, Pose] = {}
        node.create_subscription(TFMessage, '/sim/objects', self.on_objects, 10)
        self.marker = node.create_publisher(String, '/lerobot/episode', QOS_MARKER)
        self.move = ActionClient(node, MoveGroup, '/move_action')
        self.grip = ActionClient(node, ParallelGripperCommand, self.gripper['action'])
        self.named = ActionClient(node, MoveArmToNamedPose, '/move_arm_to_named_pose')
        opening = self.gripper['opening']
        joints, widths = np.asarray(opening['joint']), np.asarray(opening['width_m'])
        order = np.argsort(widths)
        #: The gripper joint open to args.open_width_m, and closed to args.stop_margin short of its
        #: end: at an end stop the simulated joint overshoots it, and ros2_control then stops the
        #: gripper's controller.
        self.open_joint = float(np.interp(args.open_width_m, widths[order], joints[order]))
        closed, widest = joints[np.argmin(widths)], joints[np.argmax(widths)]
        self.closed_joint = float(closed - np.sign(closed - widest) * args.stop_margin)

    def on_objects(self, msg: TFMessage) -> None:
        for transform in msg.transforms:
            pose = Pose()
            t, r = transform.transform.translation, transform.transform.rotation
            pose.position.x, pose.position.y, pose.position.z = t.x, t.y, t.z
            pose.orientation = r
            self.poses[transform.child_frame_id] = pose

    def wait(self, future, timeout_s: float):
        """Spin until a future is done; return its result, or None on a timeout."""
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout_s)
        return future.result() if future.done() else None

    def run_action(self, client: ActionClient, goal, timeout_s: float):
        """Send a goal and return its result message, or None when it fails to answer in time."""
        if not client.wait_for_server(timeout_sec=10.0):
            return None
        handle = self.wait(client.send_goal_async(goal), 10.0)
        if handle is None or not handle.accepted:
            return None
        result = self.wait(handle.get_result_async(), timeout_s)
        return None if result is None else result.result

    def move_tool(self, pose: Pose, planner: str) -> bool:
        """Move the tool to a pose with Pilz (``PTP`` or ``LIN``); return whether it got there."""
        target = PoseStamped()
        target.header.frame_id = self.frame
        target.pose = pose
        position = PositionConstraint(header=target.header, link_name=self.arm['tcp_frame'])
        position.constraint_region.primitives = [
            SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[1e-4])
        ]
        position.constraint_region.primitive_poses = [pose]
        position.weight = 1.0
        orientation = OrientationConstraint(
            header=target.header,
            orientation=pose.orientation,
            link_name=self.arm['tcp_frame'],
            absolute_x_axis_tolerance=1e-3,
            absolute_y_axis_tolerance=1e-3,
            absolute_z_axis_tolerance=1e-3,
            weight=1.0,
        )
        request = MotionPlanRequest(
            group_name=self.arm['group'],
            pipeline_id='pilz_industrial_motion_planner',
            planner_id=planner,
            num_planning_attempts=1,
            allowed_planning_time=5.0,
            max_velocity_scaling_factor=self.args.velocity_scale,
            max_acceleration_scaling_factor=self.args.velocity_scale,
            goal_constraints=[
                Constraints(
                    position_constraints=[position], orientation_constraints=[orientation]
                )
            ],
        )
        goal = MoveGroup.Goal(request=request)
        goal.planning_options.plan_only = False
        result = self.run_action(self.move, goal, 60.0)
        ok = result is not None and result.error_code.val == 1
        if not ok:
            code = None if result is None else result.error_code.val
            self.node.get_logger().warning(f'{planner} to the tool pose failed (code {code})')
        return ok

    def gripper_to(self, joint: float) -> bool:
        """Send the gripper's joint to a position; a stall on an object counts as done."""
        goal = ParallelGripperCommand.Goal()
        goal.command.name = [self.gripper['joint']]
        goal.command.position = [joint]
        goal.command.effort = [self.args.grip_effort]
        return self.run_action(self.grip, goal, 15.0) is not None

    def ready(self) -> bool:
        """Move the arm to its ready pose (the skills' move_arm_to_named_pose)."""
        result = self.run_action(
            self.named, MoveArmToNamedPose.Goal(name=self.arm['ready_state']), 60.0
        )
        return result is not None and result.success

    def object_pose(self) -> Pose | None:
        """Return the object's newest pose from the simulator, waiting up to 2 s for one."""
        self.poses.pop(self.args.object, None)
        end = time.monotonic() + 2.0
        while time.monotonic() < end and self.args.object not in self.poses:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        return self.poses.get(self.args.object)

    def mark(self, text: str) -> None:
        self.marker.publish(String(data=text))
        self.node.get_logger().info(f'Marker: {text}')


def episode(expert: Expert, n: int, target: tuple[float, float]) -> bool | None:
    """Run episode n towards a target; return whether to keep it, or None if it could not start."""
    args = expert.args
    if not (expert.gripper_to(expert.open_joint) and expert.ready()):
        return None
    start = expert.object_pose()
    if start is None:
        expert.node.get_logger().error(f'No pose for {args.object} on /sim/objects')
        return None
    p, q = start.position, start.orientation
    yaw = grasp_yaw(q.x, q.y, q.z, q.w)
    grasp_z = p.z + args.grasp_above_m
    expert.mark(f'record:{n}:{args.task}')
    log = expert.node.get_logger()
    pregrasp = top_down(p.x, p.y, grasp_z + args.approach_m, yaw)
    grasp = top_down(p.x, p.y, grasp_z, yaw)
    lifted = top_down(p.x, p.y, grasp_z + args.lift_m, yaw)
    carried_to = top_down(*target, args.carry_z_m, 0.0)
    steps = (
        ('pregrasp', lambda: expert.move_tool(pregrasp, 'PTP')),
        ('grasp', lambda: expert.move_tool(grasp, 'LIN')),
        ('close', lambda: expert.gripper_to(expert.closed_joint)),
        ('lift', lambda: expert.move_tool(lifted, 'LIN')),
        ('carry', lambda: expert.move_tool(carried_to, 'PTP')),
    )
    ok = True
    for name, step in steps:
        ok = step()
        at = expert.object_pose()
        where = None
        if at is not None:
            where = [round(at.position.x, 3), round(at.position.y, 3), round(at.position.z, 3)]
        log.info(f'{name}: {"done" if ok else "FAILED"}, object at {where}')
        if not ok:
            break
    carried = expert.object_pose()
    kept = (
        ok
        and carried is not None
        and carried.position.z > p.z + args.lift_m / 2.0
        and math.hypot(carried.position.x - target[0], carried.position.y - target[1]) < 0.05
    )
    expert.mark(f'{"keep" if kept else "discard"}:{n}')
    # Set it down at the target, so the next episode starts from there.
    if kept:
        expert.move_tool(top_down(*target, grasp_z, 0.0), 'LIN')
    expert.gripper_to(expert.open_joint)
    expert.move_tool(top_down(*target, grasp_z + args.approach_m, 0.0), 'LIN')
    return kept


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--object', default='red_cube', help='Its name on /sim/objects')
    parser.add_argument('--task', default='Carry the cube over the target')
    parser.add_argument('--episodes', type=int, default=20, help='Episodes to keep')
    parser.add_argument(
        '--targets',
        type=float,
        nargs='+',
        default=[0.50, 0.15, 0.50, -0.15],
        help='Targets x y, metres in the planning frame, taken in turn',
    )
    parser.add_argument('--carry-z-m', type=float, default=0.20, help="The tool's carry height")
    parser.add_argument(
        '--grasp-above-m',
        type=float,
        default=0.01,
        help="The tool above the object's frame where it grasps, metres",
    )
    parser.add_argument('--approach-m', type=float, default=0.10)
    parser.add_argument('--lift-m', type=float, default=0.12)
    parser.add_argument('--velocity-scale', type=float, default=0.3)
    parser.add_argument('--grip-effort', type=float, default=40.0)
    parser.add_argument(
        '--open-width-m', type=float, default=0.07, help='How far the fingers open, metres'
    )
    parser.add_argument(
        '--stop-margin',
        type=float,
        default=0.02,
        help="How far short of its end the gripper joint closes, in the joint's unit",
    )
    args, ros_args = parser.parse_known_args()
    targets = list(zip(args.targets[::2], args.targets[1::2], strict=True))
    rclpy.init(args=[sys.argv[0], *ros_args])
    node = rclpy.create_node('carry_episodes')
    profile = robot_profile.load(Path(os.environ['ROBOT_PROFILE']))
    expert = Expert(node, profile, args)
    kept, n = 0, 0
    try:
        while kept < args.episodes and n < 3 * args.episodes:
            result = episode(expert, n, targets[n % len(targets)])
            if result is None:
                break
            kept += int(result)
            n += 1
            node.get_logger().info(f'Episode {n}: {"kept" if result else "discarded"} ({kept})')
    finally:
        expert.mark('end')
        node.destroy_node()
        rclpy.shutdown()
    return 0 if kept >= args.episodes else 1


if __name__ == '__main__':
    sys.exit(main())
