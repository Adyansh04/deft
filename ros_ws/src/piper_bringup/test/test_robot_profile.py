"""The Piper keeps the robot contract: its profile matches its URDF, SRDF and controllers.

The checks are piper_robot's robot_contract.py, which every robot's bringup package runs.
"""

from __future__ import annotations

import importlib.util
import xml.etree.ElementTree as ET
from pathlib import Path

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory

SHARE = Path(get_package_share_directory('piper_bringup'))
MODULES = Path(get_package_share_directory('piper_robot')) / 'python'


def _module(name: str):
    spec = importlib.util.spec_from_file_location(name, MODULES / f'{name}.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_the_piper_keeps_the_robot_contract() -> None:
    robot_profile = _module('robot_profile')
    robot_contract = _module('robot_contract')
    profile = robot_profile.load(SHARE / 'config' / 'robot.yaml')
    description = Path(get_package_share_directory('piper_description'))
    xacro_file = description / 'urdf' / 'piper.urdf.xacro'
    urdf = ET.fromstring(xacro.process_file(str(xacro_file), mappings={'hardware': 'mock'}).toxml())
    srdf_file = Path(get_package_share_directory('piper_moveit_config')) / 'config' / 'piper.srdf'
    srdf = ET.parse(srdf_file).getroot()
    controllers = yaml.safe_load((SHARE / 'config' / 'controllers.yaml').read_text())
    assert robot_contract.problems(profile, urdf, srdf, controllers) == []
