"""The Python profile reader on a profile written here, as the simulator and LeRobot load it."""

from __future__ import annotations

import importlib.util
from pathlib import Path

import pytest

MODULE = Path(__file__).resolve().parents[1] / 'python' / 'robot_profile.py'
spec = importlib.util.spec_from_file_location('robot_profile', MODULE)
robot_profile = importlib.util.module_from_spec(spec)
spec.loader.exec_module(robot_profile)

PROFILE = """
/**:
  ros__parameters:
    robot:
      name: test_arm
      end_effectors: [hand]
      end_effector:
        hand:
          joint: finger
          opening: {joint: [0.0, 0.4, 0.8], width_m: [0.085, 0.05, 0.0]}
      arms: [left, right]
      arm:
        left: {joints: [a1, a2]}
        right: {joints: [b1, b2]}
"""


@pytest.fixture
def profile(tmp_path: Path) -> dict:
    path = tmp_path / 'robot.yaml'
    path.write_text(PROFILE)
    return robot_profile.load(path)


def test_arms_by_name_and_the_only_arm(profile: dict) -> None:
    assert robot_profile.arm(profile, 'right')['joints'] == ['b1', 'b2']
    with pytest.raises(ValueError, match='2 arms'):
        robot_profile.arm(profile)
    with pytest.raises(ValueError, match="no arm 'middle'"):
        robot_profile.arm(profile, 'middle')


def test_open_joint_of_a_linkage(profile: dict) -> None:
    assert robot_profile.open_joint(robot_profile.gripper(profile, 'hand')) == 0.0


def test_a_file_that_is_no_profile(tmp_path: Path) -> None:
    path = tmp_path / 'other.yaml'
    path.write_text('node:\n  ros__parameters: {a: 1}\n')
    with pytest.raises(ValueError, match='no /\\*\\* ros__parameters robot'):
        robot_profile.load(path)
