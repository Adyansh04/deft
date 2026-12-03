#!/usr/bin/env python3
"""Run a task's stage again and again in the simulator, marking each run as a LeRobot episode.

Each episode: the arm goes to one of the SRDF poses at random (the skills' move_arm_to_named_pose),
the simulator puts the task's parts as they are just before the stage (sim/reset_task, after its
reset_stage parameter), the marker says ``record:<n>:<task>``, the skills run the stage
(run_stage), and the marker says ``keep:<n>`` when the stage succeeded or ``discard:<n>``.
deft_lerobot's recorder (lerobot/record_episodes.py, in LeRobot's environment) records the
episodes the marker cuts. Needs the simulator with the task, the stack with MoveIt and the task
scene, the skills with the task and the bridge:

    ros2 run deft_lerobot expert_episodes.py --stage ring --episodes 50 \\
        --task "Put the ring on the post" --ros-args -p use_sim_time:=true

With --policy, a trained LeRobot policy runs each episode instead of the skills (run_policy.py
with the deft_ros robot, through the bridge and MoveIt Servo, which needs servo:=true): the
stage's contacts are allowed in MoveIt's scene for its duration, and an episode succeeds when the
part ends at its goal on its mate (the simulator's ground truth). The gripper then opens, the arm
goes back to ready and the parts to their start.

With --dataset (the recorder's), a kept episode waits until the recorder has saved it: the recorder
reads no marker while it saves, and would miss an episode that starts and ends meanwhile.

Python: it sequences ROS services and actions a few times a minute (data generation).
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import math
import os
import random
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import ParallelGripperCommand
from deft_msgs.action import MoveArmToNamedPose, RunStage
from deft_msgs.srv import AllowContacts, AttachPart
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

_spec = importlib.util.spec_from_file_location(
    'robot_profile',
    Path(get_package_share_directory('deft_robot')) / 'python' / 'robot_profile.py',
)
robot_profile = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(robot_profile)
#: The robot's profile (its bringup's config/robot.yaml): ``ROBOT_PROFILE``, which must be set.
PROFILE = robot_profile.load(os.environ['ROBOT_PROFILE'])
_GRIPPER = robot_profile.gripper(PROFILE, robot_profile.arm(PROFILE)['end_effector'])
#: The links a policy's gripper touches parts and their supports with, and what it comes near.
GRIPPER_LINKS = tuple(_GRIPPER['touch_links'])
#: LeRobot's command line with deft's plugins, in LeRobot's own environment.
LEROBOT_PYTHON = '/opt/lerobot-venv/bin/python'
LEROBOT_DIR = Path('/deft/ros_ws/src/core/deft_lerobot/lerobot')
#: The gripper's action, its joint, and that joint fully open, in its unit (the profile).
GRIPPER_ACTION = _GRIPPER['action']
GRIPPER_JOINT = _GRIPPER['joint']
GRIPPER_OPEN_M = robot_profile.open_joint(_GRIPPER)

#: The marker is latched: a recorder that starts late still reads the current one.
QOS_MARKER = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
)


class Expert:
    """The clients of one run of episodes.

    Args:
        node: The node that calls them.
        timeout_s: The longest wait for a service or a server, in s.
    """

    def __init__(self, node: Node, timeout_s: float) -> None:
        self.node = node
        self.timeout_s = timeout_s
        self.marker = node.create_publisher(String, '/lerobot/episode', QOS_MARKER)
        self.reset = node.create_client(Trigger, '/sim/reset_task')
        self.set_parameters = node.create_client(SetParameters, '/deft_sim/set_parameters')
        self.stage = ActionClient(node, RunStage, '/run_stage')
        self.pose = ActionClient(node, MoveArmToNamedPose, '/move_arm_to_named_pose')
        self.gripper = ActionClient(node, ParallelGripperCommand, GRIPPER_ACTION)
        self.allow = node.create_client(AllowContacts, '/task_scene/allow_contacts')
        self.attach = node.create_client(AttachPart, '/task_scene/attach')
        self.poses: dict[str, np.ndarray] = {}
        node.create_subscription(TFMessage, '/sim/objects', self.on_poses, 10)

    def on_poses(self, msg: TFMessage) -> None:
        """Keep the simulator's latest pose of each object (4 x 4, world)."""
        for tf in msg.transforms:
            t, q = tf.transform.translation, tf.transform.rotation
            T = np.eye(4)
            T[:3, :3] = quaternion_matrix(q.x, q.y, q.z, q.w)
            T[:3, 3] = (t.x, t.y, t.z)
            self.poses[tf.child_frame_id] = T

    def allow_contacts(self, pairs: list[tuple[str, str]], allowed: bool) -> None:
        """Allow or forbid contacts in MoveIt's scene.

        Raises:
            RuntimeError: If task_scene refuses.
        """
        request = AllowContacts.Request(
            first=[a for a, _ in pairs], second=[b for _, b in pairs], allowed=allowed
        )
        response = self.call(self.allow, request)
        if not response.success:
            raise RuntimeError(f'task_scene: {response.message}')

    def detach(self, part: str) -> None:
        """Put the part back in MoveIt's world, wherever the simulator then has it.

        A part not attached is refused, which changes nothing.
        """
        self.call(self.attach, AttachPart.Request(part=part, attach=False))

    def mark(self, text: str) -> None:
        """Give the episode marker."""
        self.marker.publish(String(data=text))

    def call(self, client, request):
        """Call a service and return its response.

        Raises:
            RuntimeError: If the service is not offered or does not answer in time.
        """
        if not client.wait_for_service(timeout_sec=self.timeout_s):
            raise RuntimeError(f'{client.srv_name} is not offered')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=self.timeout_s)
        if future.result() is None:
            raise RuntimeError(f'{client.srv_name} did not answer')
        return future.result()

    def run(self, client: ActionClient, goal, limit_s: float):
        """Send an action goal and return its result, or None if refused or late.

        Raises:
            RuntimeError: If the action server is not up.
        """
        if not client.wait_for_server(timeout_sec=self.timeout_s):
            raise RuntimeError(f'{client._action_name} is not offered')
        sent = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node, sent, timeout_sec=self.timeout_s)
        handle = sent.result()
        if handle is None or not handle.accepted:
            return None
        done = handle.get_result_async()
        rclpy.spin_until_future_complete(self.node, done, timeout_sec=limit_s)
        if done.result() is None:
            handle.cancel_goal_async()
            return None
        return done.result().result

    def reset_before(self, stage: str) -> None:
        """Put the parts as they are just before a stage.

        Raises:
            RuntimeError: If the simulator refuses or does not answer.
        """
        value = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=stage)
        self.call(
            self.set_parameters,
            SetParameters.Request(parameters=[Parameter(name='reset_stage', value=value)]),
        )
        response = self.call(self.reset, Trigger.Request())
        if not response.success:
            raise RuntimeError(f'The simulator did not reset: {response.message}')

    def settle(self, seconds: float, stall_s: float = 10.0) -> None:
        """Wait for a time on the robot's clock, the simulator's under use_sim_time.

        A slow simulator renders a scene's change in few frames a wall second; its clock counts
        them. The wait ends early once the clock stands still for ``stall_s`` wall seconds.

        Args:
            seconds: How long to wait on the robot's clock, s.
            stall_s: How long the clock may stand still before the wait ends, wall seconds.
        """
        clock = self.node.get_clock()
        end = clock.now() + Duration(seconds=seconds)
        last, still_since = clock.now(), time.monotonic()
        while clock.now() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            now = clock.now()
            if now != last:
                last, still_since = now, time.monotonic()
            elif time.monotonic() - still_since > stall_s:
                return


def quaternion_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    """Return the rotation matrix of a unit quaternion."""
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def pose_matrix(entry: dict) -> np.ndarray:
    """Return a task.yaml pose (xyz in m, rpy in degrees about the fixed axes) as 4 x 4."""
    r, p, y = np.radians(entry.get('rpy', [0.0, 0.0, 0.0]))
    Rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    Rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    T = np.eye(4)
    T[:3, :3] = Rz @ Ry @ Rx
    T[:3, 3] = entry.get('xyz', [0.0, 0.0, 0.0])
    return T


def stage_contacts(spec: dict, name: str) -> list[tuple[str, str]]:
    """Return the contacts a stage may make, for MoveIt's scene.

    The gripper's links with the part, its mate, its support and the table; the part with its mate
    and support; and the stage's own pairs.
    """
    stage = next(s for s in spec['stages'] if s['name'] == name)
    part = stage['part']
    mate = spec['scene']['goal'][part]['in']
    support = spec['scene']['start'][part].get('in')
    near = [x for x in (part, mate, support, 'table') if x]
    pairs = [(link, x) for link in GRIPPER_LINKS for x in near]
    pairs += [(part, x) for x in (mate, support) if x]
    pairs += [tuple(pair) for pair in stage.get('contacts', [])]
    return pairs


def recover(expert: Expert, args: argparse.Namespace, spec: dict) -> None:
    """Let go of the stage's part and bring the arm back to ready and the parts to their start.

    A failed stage can leave the arm on a part, the part still attached in MoveIt's scene, where
    no start pose can be planned: the stage's contacts are allowed while the fingers open, the
    part goes back to the world and the arm backs off.
    """
    stage = next(s for s in spec['stages'] if s['name'] == args.stage)
    pairs = stage_contacts(spec, args.stage)
    expert.allow_contacts(pairs, True)
    try:
        expert.run(
            expert.gripper,
            ParallelGripperCommand.Goal(
                command=JointState(name=[GRIPPER_JOINT], position=[GRIPPER_OPEN_M])
            ),
            30.0,
        )
        expert.detach(stage['part'])
        expert.run(expert.pose, MoveArmToNamedPose.Goal(name='ready'), 120.0)
        expert.reset_before(args.stage)
    finally:
        expert.allow_contacts(pairs, False)


def run_policy(expert: Expert, args: argparse.Namespace, spec: dict) -> tuple[bool, str]:
    """Run one episode of the stage with the policy; return success and the part's error."""
    stage = next(s for s in spec['stages'] if s['name'] == args.stage)
    part = stage['part']
    goal = spec['scene']['goal'][part]
    mate = goal['in']
    pairs = stage_contacts(spec, args.stage)
    expert.allow_contacts(pairs, True)
    try:
        command = [
            LEROBOT_PYTHON,
            'run_policy.py',
            f'--policy={args.policy}',
            f'--images={args.images}',
            *(['--effort'] if args.effort else []),
            f'--task={args.task}',
            f'--duration-s={args.rollout_s}',
        ]
        env = {**os.environ, 'HF_HUB_OFFLINE': '1', 'PYTHONPATH': str(LEROBOT_DIR)}
        with open('/tmp/rollout.log', 'w') as log:
            done = subprocess.run(
                command,
                cwd=LEROBOT_DIR,
                env=env,
                timeout=args.rollout_s + 120,
                check=False,
                stdout=log,
                stderr=subprocess.STDOUT,
            )
        if done.returncode != 0:
            tail = Path('/tmp/rollout.log').read_text().strip().splitlines()[-3:]
            expert.node.get_logger().warning(f'The rollout failed ({done.returncode}): {tail}')
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            rclpy.spin_once(expert.node, timeout_sec=0.1)
        verdict = judge(expert, part, mate, pose_matrix(goal))
        # The policy leaves the arm where it stopped, perhaps on a part: it lets go and backs off
        # with the stage's contacts still allowed, or the next start pose cannot be planned.
        expert.run(
            expert.gripper,
            ParallelGripperCommand.Goal(
                command=JointState(name=[GRIPPER_JOINT], position=[GRIPPER_OPEN_M])
            ),
            30.0,
        )
        expert.run(expert.pose, MoveArmToNamedPose.Goal(name='ready'), 120.0)
        # A part can stay caught on a finger: the parts go back to their start, away from the arm.
        expert.reset_before(args.stage)
    finally:
        expert.allow_contacts(pairs, False)
    return verdict


def judge(expert: Expert, part: str, mate: str, goal: np.ndarray) -> tuple[bool, str]:
    """Return whether the part is at its goal on its mate (3 mm, 20 degrees), and how far off."""
    if part not in expert.poses or mate not in expert.poses:
        return False, 'no ground truth'
    want = expert.poses[mate] @ goal
    have = expert.poses[part]
    off_m = (np.linalg.inv(want) @ have)[:3, 3]
    error_m = float(np.linalg.norm(off_m))
    tilt = math.degrees(math.acos(float(np.clip(want[:3, 2] @ have[:3, 2], -1.0, 1.0))))
    dx, dy, dz = 1e3 * off_m
    return (
        error_m < 0.003 and tilt < 20.0,
        f'{1e3 * error_m:.1f} mm (goal frame {dx:+.1f} {dy:+.1f} {dz:+.1f}), tilt {tilt:.0f} deg',
    )


def saved_episodes(root: Path) -> int:
    """Return the episodes a LeRobot dataset holds by its meta/info.json, 0 before it has one."""
    try:
        return int(json.loads((root / 'meta' / 'info.json').read_text())['total_episodes'])
    except (OSError, ValueError, KeyError):
        return 0


def wait_saved(root: Path, before: int, limit_s: float) -> bool:
    """Wait until a dataset holds more than ``before`` episodes; return whether it did in time.

    Args:
        root: The dataset's directory.
        before: Its episodes before the one waited for.
        limit_s: The longest wait, in seconds.
    """
    deadline = time.monotonic() + limit_s
    while saved_episodes(root) <= before:
        if time.monotonic() > deadline:
            return False
        time.sleep(0.5)
    return True


def main() -> int:
    """Run the episodes; return 0 when every one ran, kept or not."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--stage', required=True, help="The stage, a name in the task's stages")
    parser.add_argument('--task', required=True, help="The episodes' task text, for the dataset")
    parser.add_argument('--episodes', type=int, default=50, help='Episodes to run')
    parser.add_argument(
        '--poses', default='ready,view_left,view_right', help='SRDF poses an episode starts from'
    )
    parser.add_argument('--seed', type=int, default=0, help='Seed of the start poses')
    parser.add_argument('--stage-limit-s', type=float, default=600.0, help='Longest stage, s')
    parser.add_argument(
        '--settle-s', type=float, default=1.5, help="Rest after a reset, s on the robot's clock"
    )
    parser.add_argument('--policy', help='A trained LeRobot policy (its pretrained_model) to run')
    parser.add_argument('--rollout-s', type=int, default=60, help="A policy episode's length, s")
    parser.add_argument('--task-file', default='/deft/tasks/assembly/task.yaml')
    parser.add_argument('--images', default='wrist:480x640,overhead:360x640')
    parser.add_argument('--effort', action='store_true', help='The policy observes efforts')
    parser.add_argument(
        '--dataset', type=Path, help="The recorder's dataset: a kept episode waits for its save"
    )
    parser.add_argument('--save-limit-s', type=float, default=300.0, help='Longest save wait, s')
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    rclpy.init(args=sys.argv)
    node = rclpy.create_node('expert_episodes')
    expert = Expert(node, timeout_s=30.0)
    log = node.get_logger()
    rng = random.Random(args.seed)
    poses = args.poses.split(',')
    spec = yaml.safe_load(Path(args.task_file).read_text())
    kept = 0
    try:
        for n in range(args.episodes):
            pose = rng.choice(poses)
            moved = expert.run(expert.pose, MoveArmToNamedPose.Goal(name=pose), 120.0)
            if moved is None or not moved.success:
                log.warning(f'Episode {n}: the arm did not reach {pose}; recovering')
                recover(expert, args, spec)
                moved = expert.run(expert.pose, MoveArmToNamedPose.Goal(name=pose), 120.0)
            if moved is None or not moved.success:
                log.warning(f'Episode {n}: the arm did not reach {pose}; skipped')
                continue
            expert.reset_before(args.stage)
            # The recording starts once the reset shows in the cameras' frames.
            expert.settle(args.settle_s)
            expert.mark(f'record:{n}:{args.task}')
            started = time.monotonic()
            if args.policy:
                success, reason = run_policy(expert, args, spec)
            else:
                result = expert.run(
                    expert.stage, RunStage.Goal(stage=args.stage), args.stage_limit_s
                )
                success = result is not None and result.success
                reason = 'done' if success else (result.message if result else 'no result')
            before = saved_episodes(args.dataset) if args.dataset else 0
            expert.mark(f'{"keep" if success else "discard"}:{n}')
            kept += success
            log.info(
                f'Episode {n} from {pose}: {"kept" if success else "discarded"} after '
                f'{time.monotonic() - started:.0f} s ({reason}); {kept} kept of {n + 1}'
            )
            # The recorder reads the verdict at its own rate: hold it a moment.
            time.sleep(1.0)
            if success and args.dataset and not wait_saved(args.dataset, before, args.save_limit_s):
                log.warning(f'Episode {n}: not saved after {args.save_limit_s:.0f} s')
            if not success and not args.policy:
                recover(expert, args, spec)
        expert.mark('end')
        time.sleep(1.0)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
