"""Run a trained LeRobot policy on the robot through deft_lerobot's bridge.

Once for a set time (``--policy``), or as a service (``--serve``) that runs a stage's policy each
time a skill asks, from where the skill handed the part over until the policy has let go of it:
ZMQ request-reply, frames ``run`` and the stage's name in; ``ok``, the steps and when the policy
let go (s, -1 when it did not) out, or ``error`` and the reason. Every request gets a reply. A
skill that takes the arm back sends the bridge ``stop``: the episode ends at its next action.

lerobot-rollout keeps only a real robot's ``.pos`` and ``.vel`` state, so a policy trained on the
joints' efforts too gets a shorter state than it was trained on; this runner gives the policy the
robot's whole observation, as the recorder stored it. In a service's episodes:

- A joint without stops (``continuous_joints``) is given to the policy within a turn of zero at
  the episode's start, as the simulator's datasets hold it, and its targets are taken back to the
  robot's turn.
- The gripper's action in the datasets is its measured opening: while the policy keeps it nearer
  the opening its training data held the part at (``held_knuckle``) than the stage's open one,
  the gripper is commanded closed (``knuckle_closed``, squeezing as the skills' grasp does), and
  open once the policy lets go. The stack's own grip squeezes tighter than the simulator's data
  held, so the measured opening is no reference.

Runs in LeRobot's environment, from here:

    HF_HUB_OFFLINE=1 PYTHONPATH=$PWD /opt/lerobot-venv/bin/python run_policy.py \\
        --policy <checkpoint>/pretrained_model --images wrist:480x640,overhead:360x640 --effort \\
        --task "Put the ring on the post" --duration-s 60
    HF_HUB_OFFLINE=1 PYTHONPATH=$PWD /opt/lerobot-venv/bin/python run_policy.py \\
        --serve <robot>_bringup/config/policies.yaml

Python because LeRobot is Python.
"""

from __future__ import annotations

import argparse
import logging
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import torch
import yaml
import zmq
from lerobot.configs.policies import PreTrainedConfig
from lerobot.policies import prepare_observation_for_inference
from lerobot.policies.factory import get_policy_class, make_pre_post_processors
from lerobot.processor import policy_output_to_transition, transition_to_policy_action
from lerobot.utils.constants import OBS_STATE, OBS_STR
from lerobot.utils.feature_utils import build_dataset_frame, hw_to_dataset_features
from lerobot_robot_deft import DeftRos, DeftRosConfig
from lerobot_robot_deft.deft_ros import JOINTS

log = logging.getLogger('run_policy')


@dataclass(frozen=True, slots=True)
class Gripper:
    """How a stage's gripper action becomes a command (see the module's docstring)."""

    #: The knuckle opened off the part, rad (the stage's opening).
    open: float
    #: The knuckle commanded while the part is held, rad.
    closed: float
    #: The knuckle on the part in the policy's training data, rad.
    held: float


@dataclass(frozen=True, slots=True)
class Episode:
    """What one run of a policy did."""

    #: Actions sent.
    steps: int
    #: The step the policy let go of the part at, or -1 if it did not.
    let_go: int


def turn_offsets(positions: np.ndarray, continuous: np.ndarray) -> np.ndarray:
    """Return the whole turns, rad, that bring each continuous joint within half a turn of zero.

    Args:
        positions: The joints' positions, rad (the gripper's in its own unit).
        continuous: Which joints have no stops.

    Returns:
        The offset to add to each position (0 for a joint with stops).
    """
    return np.where(continuous, -2.0 * np.pi * np.round(positions / (2.0 * np.pi)), 0.0)


def is_holding(action: float, gripper: Gripper) -> bool:
    """Return whether the policy's gripper action keeps the part held.

    Args:
        action: The policy's gripper action, the opening it wants measured (rad).
        gripper: The stage's gripper settings.
    """
    return abs(action - gripper.held) < abs(action - gripper.open)


@dataclass
class Policy:
    """A loaded policy with its processors."""

    policy: object
    preprocessor: object
    postprocessor: object
    device: str

    @classmethod
    def load(cls, checkpoint: str) -> Policy:
        """Load a checkpoint's pretrained_model onto the GPU if there is one."""
        device = 'cuda' if torch.cuda.is_available() else 'cpu'
        config = PreTrainedConfig.from_pretrained(checkpoint)
        config.device = device
        policy = get_policy_class(config.type).from_pretrained(checkpoint, config=config)
        policy.to(device).eval()
        pre, post = make_pre_post_processors(config, pretrained_path=checkpoint)
        return cls(policy, pre, post, device)


def run_episode(
    robot: DeftRos,
    policy: Policy,
    *,
    task: str,
    max_s: float,
    fps: int,
    continuous: np.ndarray,
    gripper: Gripper | None = None,
    retreat_s: float = 0.0,
) -> Episode:
    """Run the policy on the robot from its present state, at ``fps``, and stop the arm.

    Args:
        robot: The connected robot.
        policy: The loaded policy.
        task: The episodes' task text.
        max_s: The longest the episode runs, s.
        fps: Actions a second.
        continuous: Which of the robot's joints have no stops.
        gripper: The stage's gripper settings; None sends the gripper action as it comes.
        retreat_s: How long the policy runs on after it let go (it backs off), s.

    Returns:
        What the episode did.
    """
    features = hw_to_dataset_features(robot.observation_features, OBS_STR)
    joints = len(JOINTS)
    policy.policy.reset()
    period_s = 1.0 / fps
    offsets = None
    let_go = -1
    steps = 0
    started = time.perf_counter()
    next_s = started
    try:
        while time.perf_counter() - started < max_s:
            frame = build_dataset_frame(features, robot.get_observation(), OBS_STR)
            if offsets is None:
                offsets = turn_offsets(frame[OBS_STATE][:joints], continuous)
            frame[OBS_STATE][:joints] += offsets
            # Read before inference, which turns the frame's arrays into tensors in place.
            state = np.array(frame[OBS_STATE][:joints])
            with torch.inference_mode():
                observation = prepare_observation_for_inference(
                    frame, torch.device(policy.device), task, robot.name
                )
                transition = policy_output_to_transition(
                    policy.policy.select_action(policy.preprocessor(observation))
                )
                action = policy.postprocessor(transition_to_policy_action(transition))
            values = action.squeeze(0).cpu().numpy().astype(float)
            if steps % fps == 0:
                log.info('%3d s: action - state %s', steps // fps, np.round(values - state, 3))
            values -= offsets
            if gripper is not None:
                if let_go < 0 and not is_holding(values[-1], gripper):
                    let_go = steps
                # Once let go the part stays let go: closing again could pull it back out.
                values[-1] = gripper.open if let_go >= 0 else gripper.closed
            robot.send_action(
                {f'{joint}.pos': float(v) for joint, v in zip(JOINTS, values, strict=True)}
            )
            steps += 1
            if let_go >= 0 and steps - let_go >= retreat_s * fps:
                break
            next_s += period_s
            delay_s = next_s - time.perf_counter()
            if delay_s > 0:
                time.sleep(delay_s)
            else:
                next_s = time.perf_counter()
    finally:
        robot.stop()
    log.info('Ran %d steps in %.0f s, let go at %d', steps, time.perf_counter() - started, let_go)
    return Episode(steps, let_go)


def serve(config_path: Path) -> None:
    """Answer requests to run a stage's policy until interrupted (see the module's docstring)."""
    config = yaml.safe_load(config_path.read_text())
    stages = config['stages']
    continuous = np.array([joint in config['continuous_joints'] for joint in JOINTS])
    robot = DeftRos(
        DeftRosConfig(endpoint=config['bridge'], images=config['images'], effort=config['effort'])
    )
    policies: dict[str, Policy] = {}
    socket = zmq.Context.instance().socket(zmq.REP)
    socket.setsockopt(zmq.LINGER, 0)
    socket.bind(config['endpoint'])
    log.info('Serving %s on %s', ', '.join(stages), config['endpoint'])
    while True:
        request = socket.recv_multipart()
        try:
            if len(request) != 2 or request[0] != b'run':
                raise ValueError(f'Not a run request: {request[:1]}')
            name = request[1].decode()
            if name not in stages:
                raise ValueError(f'No policy for stage {name!r} (have {list(stages)})')
            stage = stages[name]
            if name not in policies:
                policies[name] = Policy.load(stage['checkpoint'])
            if not robot.is_connected:
                robot.connect()
            episode = run_episode(
                robot,
                policies[name],
                task=stage['task'],
                max_s=float(stage['max_s']),
                fps=int(config['fps']),
                continuous=continuous,
                gripper=Gripper(
                    open=float(stage['open_knuckle']),
                    closed=float(config['knuckle_closed']),
                    held=float(stage['held_knuckle']),
                ),
                retreat_s=float(config['retreat_s']),
            )
            let_go_s = episode.let_go / config['fps'] if episode.let_go >= 0 else -1.0
            reply = [b'ok', str(episode.steps).encode(), f'{let_go_s:.2f}'.encode()]
        except Exception as error:  # a server loop answers every request
            log.exception('Request %s failed', request)
            if robot.is_connected:
                robot.disconnect()
            reply = [b'error', repr(error).encode()]
        socket.send_multipart(reply)


def main() -> None:
    """Run the policy once for a set time, or serve the stages' policies."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--serve', type=Path, help="The stages' policies (YAML): serve them")
    parser.add_argument('--policy', help="The checkpoint's pretrained_model: run it once")
    parser.add_argument('--task', default='', help="The episodes' task text")
    parser.add_argument('--duration-s', type=float, default=60.0, help='How long it runs, s')
    parser.add_argument('--fps', type=int, default=15, help='Actions a second (the data rate)')
    parser.add_argument('--endpoint', default='tcp://127.0.0.1:5590', help="The bridge's endpoint")
    parser.add_argument('--images', default='wrist:480x640', help='name:HEIGHTxWIDTH,...')
    parser.add_argument('--effort', action='store_true', help='The policy observes efforts')
    args = parser.parse_args()
    # LeRobot sets up the root logger on import.
    logging.basicConfig(level=logging.INFO, format='[run_policy] %(message)s', force=True)
    if args.serve:
        serve(args.serve)
        return
    if not args.policy:
        parser.error('give --policy (run once) or --serve (serve the stages)')
    robot = DeftRos(DeftRosConfig(endpoint=args.endpoint, images=args.images, effort=args.effort))
    robot.connect()
    try:
        run_episode(
            robot,
            Policy.load(args.policy),
            task=args.task,
            max_s=args.duration_s,
            fps=args.fps,
            continuous=np.zeros(len(JOINTS), dtype=bool),
        )
    finally:
        robot.disconnect()


if __name__ == '__main__':
    main()
