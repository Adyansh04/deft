"""Puts this directory on sys.path for the tests, so they import the plugins by name."""

import os
from pathlib import Path

# The plugins read the robot's joints from its profile: the tests use deft_robot's test robot.
os.environ.setdefault(
    'ROBOT_PROFILE',
    str(Path(__file__).resolve().parents[2] / 'deft_robot' / 'test' / 'test_robot' / 'robot.yaml'),
)
