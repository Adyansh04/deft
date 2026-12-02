"""The robot's profile (robot.yaml) for Python outside ROS.

The simulator, Isaac Lab, the GraspGenX server and LeRobot's plugins run in their own Python
environments and cannot import an ament package, so they load this file by its path::

    spec = importlib.util.spec_from_file_location('robot_profile', path)
    robot_profile = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(robot_profile)

It reads the same keys as piper_robot's C++ reader (its README lists them).
"""

from __future__ import annotations

from pathlib import Path

import yaml


def load(path: str | Path) -> dict:
    """Return the ``robot.*`` parameters of a profile file.

    Args:
        path: The profile, a ROS 2 parameter file with a ``/**`` section.

    Raises:
        ValueError: If the file holds no ``/** ros__parameters robot`` group.
    """
    with Path(path).open() as f:
        doc = yaml.safe_load(f)
    try:
        return doc['/**']['ros__parameters']['robot']
    except (KeyError, TypeError) as error:
        raise ValueError(f'{path} holds no /** ros__parameters robot group') from error


def arm(profile: dict, name: str = '') -> dict:
    """Return an arm's group of the profile.

    Args:
        profile: What ``load`` returned.
        name: The arm's name; empty for the robot's only arm.

    Raises:
        ValueError: If there is no such arm, or ``name`` is empty and the robot has several.
    """
    names = profile['arms']
    if not name:
        if len(names) != 1:
            raise ValueError(f"robot '{profile['name']}' has {len(names)} arms: name one")
        name = names[0]
    if name not in names:
        raise ValueError(f"robot '{profile['name']}' has no arm '{name}'")
    return profile['arm'][name]


def gripper(profile: dict, name: str) -> dict:
    """Return a gripper's group of the profile.

    Raises:
        ValueError: If there is no such gripper.
    """
    if name not in profile['end_effectors']:
        raise ValueError(f"robot '{profile['name']}' has no gripper '{name}'")
    return profile['end_effector'][name]


def open_joint(gripper_group: dict) -> float:
    """Return the gripper joint's value at its widest opening, in the joint's unit."""
    table = gripper_group['opening']
    widest = max(range(len(table['width_m'])), key=lambda i: table['width_m'][i])
    return float(table['joint'][widest])
