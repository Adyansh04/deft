"""LeRobot's ``deft_ros`` robot: the robot the stack runs, through its bridge node."""

from __future__ import annotations

import importlib.util
import os
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from lerobot.robots import Robot

from .bridge import BridgeClient, Observation
from .config_deft_ros import DeftRosConfig

_CORE = Path(__file__).resolve().parents[3]
_spec = importlib.util.spec_from_file_location(
    'robot_profile', _CORE / 'deft_robot' / 'python' / 'robot_profile.py'
)
robot_profile = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(robot_profile)

if 'ROBOT_PROFILE' not in os.environ:
    raise RuntimeError("Set ROBOT_PROFILE to the robot's <robot>_bringup/config/robot.yaml")
#: The robot's profile (its bringup's config/robot.yaml), from ``ROBOT_PROFILE``.
PROFILE = Path(os.environ['ROBOT_PROFILE'])
#: The arm's joints and the gripper, in the bridge's order: positions in rad, the gripper's in its
#: joint's unit (as its controller takes it). Dataset features are named after them.
JOINTS = (*robot_profile.arm(robot_profile.load(PROFILE))['joints'], 'gripper')
TWO_PI = 2.0 * np.pi


def wrapped(angle_rad: np.ndarray) -> np.ndarray:
    """Return angles turned into [-pi, pi), rad."""
    return np.remainder(angle_rad + np.pi, TWO_PI) - np.pi


class TurnCounter:
    """Keeps joint angles continuous where a continuous joint's reading wraps at +-pi.

    A reading that changes by more than half a turn between two observations has wrapped (no joint
    turns that far in one frame): a whole turn is added or taken off from then on. A joint with
    limits never wraps, so it reads as it is.

    Args:
        joints: How many joints it follows.
    """

    def __init__(self, joints: int) -> None:
        #: What is added to each joint's reading, rad: whole turns.
        self.offset = np.zeros(joints)
        self._last: np.ndarray | None = None

    def reset(self) -> None:
        """Count turns afresh from the next reading."""
        self.offset[:] = 0.0
        self._last = None

    def track(self, reading_rad: np.ndarray) -> np.ndarray:
        """Return the readings, rad, on the turn that continues the last ones."""
        if self._last is not None:
            self.offset -= TWO_PI * np.nan_to_num(np.round((reading_rad - self._last) / TWO_PI))
            self._last = np.where(np.isfinite(reading_rad), reading_rad, self._last)
        else:
            self._last = reading_rad.copy()
        return reading_rad + self.offset


class DeftRos(Robot):
    """The robot through the stack: joint positions, efforts and camera images in, targets out.

    Actions go to the bridge, which turns them into MoveIt Servo joint jogs (collision and limit
    checked) and gripper goals; a passive robot sends none. A camera's image is
    ``observation.images.<name>`` in a dataset, at its configured size. A continuous joint's
    position counts whole turns (TurnCounter) instead of wrapping at +-pi, from the first
    observation or the last start_episode(); targets go back onto the readings' turn.

    Args:
        config: The robot's configuration.
    """

    config_class = DeftRosConfig
    name = 'deft_ros'

    def __init__(self, config: DeftRosConfig) -> None:
        super().__init__(config)
        self.config = config
        self._sizes = config.camera_sizes()
        self._bridge: BridgeClient | None = None
        #: The bridge's last answer to an observation (its episode marker for a recorder).
        self.last_observation: Observation | None = None
        #: The commanded positions at the last observation, the arm's on its readings' turns.
        self.commanded: np.ndarray | None = None
        self._turns = TurnCounter(len(JOINTS) - 1)

    @property
    def observation_features(self) -> dict:
        """Each joint's position (and effort, if observed) as floats, each camera (h, w, 3)."""
        features = {f'{joint}.pos': float for joint in JOINTS}
        if self.config.effort:
            features |= {f'{joint}.effort': float for joint in JOINTS}
        return features | {name: (*size, 3) for name, size in self._sizes.items()}

    @property
    def cameras(self) -> dict[str, str]:
        """The cameras by name, with their dataset keys (LeRobot's scripts count them)."""
        return {name: f'observation.images.{name}' for name in self._sizes}

    @property
    def action_features(self) -> dict:
        """Each joint's target position (float)."""
        return {f'{joint}.pos': float for joint in JOINTS}

    @property
    def is_connected(self) -> bool:
        """Whether the bridge answered on connect."""
        return self._bridge is not None

    def connect(self, calibrate: bool = True) -> None:
        """Reach the bridge and check that it serves every configured camera at a fitting size.

        Raises:
            TimeoutError: If the bridge does not answer.
            RuntimeError: If the bridge has no joint state or image yet.
            ValueError: If a camera is missing, or its image is smaller than configured or of
                another aspect.
        """
        bridge = BridgeClient(self.config.endpoint, self.config.timeout_s)
        try:
            images = bridge.observe().images
            for name, (height, width) in self._sizes.items():
                if name not in images:
                    raise ValueError(f'The bridge serves no {name} camera (it has {list(images)})')
                h, w = images[name].shape[:2]
                if h < height or w < width or h * width != w * height:
                    raise ValueError(
                        f'The {name} image is {h} x {w}, which does not scale down to the '
                        f'configured {height} x {width}'
                    )
        except Exception:
            bridge.close()
            raise
        self._bridge = bridge

    @property
    def is_calibrated(self) -> bool:
        """Always: the stack's controllers own the arm's calibration."""
        return True

    def calibrate(self) -> None:
        """Nothing to do: the stack's controllers own the arm's calibration."""

    def configure(self) -> None:
        """Nothing to do: the stack configures the arm."""

    def get_observation(self) -> dict[str, Any]:
        """Return each joint's measured position (and effort) and every camera's image."""
        observation = self._bridge.observe()
        self.last_observation = observation
        measured = np.asarray(observation.measured, dtype=float)
        arm = self._turns.track(measured[:-1])
        commanded = np.asarray(observation.commanded, dtype=float)
        # A command lies within half a turn of where its joint is.
        self.commanded = np.r_[arm + wrapped(commanded[:-1] - measured[:-1]), commanded[-1]]
        positions = np.r_[arm, measured[-1]]
        out: dict[str, Any] = dict(
            zip((f'{joint}.pos' for joint in JOINTS), map(float, positions), strict=True)
        )
        if self.config.effort:
            # A joint that reports no effort reads 0, so a dataset never holds NaN.
            efforts = np.nan_to_num(observation.effort, nan=0.0)
            out |= dict(
                zip((f'{joint}.effort' for joint in JOINTS), map(float, efforts), strict=True)
            )
        for name, (height, width) in self._sizes.items():
            image = observation.images[name]
            if image.shape[:2] != (height, width):
                image = cv2.resize(image, (width, height), interpolation=cv2.INTER_AREA)
            out[name] = image
        return out

    def start_episode(self) -> None:
        """Count continuous joints' turns afresh: an episode starts on its readings' turns."""
        self._turns.reset()

    def send_action(self, action: dict[str, Any]) -> dict[str, Any]:
        """Send the joint targets to the bridge, unless passive; return the action as given."""
        if not self.config.passive:
            targets = np.array([float(action[f'{joint}.pos']) for joint in JOINTS])
            # The bridge measures a target's distance from the joint's reading, on its turn.
            targets[:-1] -= self._turns.offset
            self._bridge.act(targets.tolist())
        return action

    def stop(self) -> None:
        """Stop the arm, unless passive (the bridge sends no more joint jogs); stay connected."""
        if self._bridge is not None and not self.config.passive:
            self._bridge.release()

    def disconnect(self) -> None:
        """Stop the arm, unless passive, and close the connection."""
        if self._bridge is None:
            return
        try:
            self.stop()
        finally:
            self._bridge.close()
            self._bridge = None
