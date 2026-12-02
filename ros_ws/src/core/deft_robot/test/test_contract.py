"""The robot contract on the test robot: seven joints (two continuous), a revolute gripper."""

from __future__ import annotations

import copy
import importlib.util
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

HERE = Path(__file__).resolve().parent
ROBOT = HERE / 'test_robot'


def _module(name: str):
    spec = importlib.util.spec_from_file_location(name, HERE.parent / 'python' / f'{name}.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


robot_profile = _module('robot_profile')
robot_contract = _module('robot_contract')


@pytest.fixture
def files() -> tuple[dict, ET.Element, ET.Element, dict]:
    profile = robot_profile.load(ROBOT / 'robot.yaml')
    urdf = ET.parse(ROBOT / 'test_robot.urdf').getroot()
    srdf = ET.parse(ROBOT / 'test_robot.srdf').getroot()
    controllers = yaml.safe_load((ROBOT / 'controllers.yaml').read_text())
    return profile, urdf, srdf, controllers


def test_the_test_robot_keeps_the_contract(files: tuple) -> None:
    assert robot_contract.problems(*files) == []


def test_a_broken_profile_is_reported(files: tuple) -> None:
    profile, urdf, srdf, controllers = files
    broken = copy.deepcopy(profile)
    broken['arm']['main']['joints'][6] = 'a8'
    broken['arm']['main']['ready_state'] = 'ready'
    broken['end_effector']['hand']['opening']['joint'] = [0.0, 0.4, 0.9]
    found = robot_contract.problems(broken, urdf, srdf, controllers)
    assert any('no joint a8' in p for p in found)
    assert any('ready_state ready' in p for p in found)
    assert any('outside the joint limits' in p for p in found)
    assert any('does not drive its joints' in p for p in found)
