"""Checks the Piper's profile (config/robot.yaml) against the files it repeats.

The profile names frames, joints, groups, states and controllers that the URDF, the SRDF and
controllers.yaml define; a rename in one of them must not leave the profile pointing at nothing.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import xacro
import yaml
from ament_index_python.packages import get_package_share_directory

SHARE = Path(get_package_share_directory('piper_bringup'))


def _params(path: Path) -> dict:
    with path.open() as f:
        return yaml.safe_load(f)['/**']['ros__parameters']


@pytest.fixture(scope='module')
def robot() -> dict:
    return _params(SHARE / 'config' / 'robot.yaml')['robot']


@pytest.fixture(scope='module')
def urdf() -> ET.Element:
    path = Path(get_package_share_directory('piper_description')) / 'urdf' / 'piper.urdf.xacro'
    return ET.fromstring(xacro.process_file(str(path), mappings={'hardware': 'mock'}).toxml())


@pytest.fixture(scope='module')
def srdf() -> ET.Element:
    share = Path(get_package_share_directory('piper_moveit_config'))
    return ET.parse(share / 'config' / 'piper.srdf').getroot()


@pytest.fixture(scope='module')
def controllers() -> dict:
    with (SHARE / 'config' / 'controllers.yaml').open() as f:
        return yaml.safe_load(f)


def _links(urdf: ET.Element) -> set[str]:
    return {link.get('name') for link in urdf.iter('link')}


def _joint(urdf: ET.Element, name: str) -> ET.Element:
    found = [j for j in urdf.iter('joint') if j.get('name') == name]
    assert found, f'the URDF has no joint {name}'
    return found[0]


def test_every_arm_matches_the_urdf_srdf_and_its_controller(
    robot: dict, urdf: ET.Element, srdf: ET.Element, controllers: dict
) -> None:
    links = _links(urdf)
    groups = {g.get('name') for g in srdf.iter('group')}
    for name in robot['arms']:
        arm = robot['arm'][name]
        for joint in arm['joints']:
            assert _joint(urdf, joint).get('type') != 'fixed', f'{joint} is fixed'
        assert arm['base_frame'] in links
        assert arm['tcp_frame'] in links
        assert arm['wrist_turn_joint'] in arm['joints']
        assert arm['group'] in groups
        states = {s.get('name') for s in srdf.iter('group_state') if s.get('group') == arm['group']}
        assert arm['ready_state'] in states
        assert arm['rest_state'] in states
        controller = controllers[arm['trajectory_controller']]['ros__parameters']
        assert controller['joints'] == arm['joints']
        assert arm['end_effector'] in robot['end_effectors']


def test_every_gripper_matches_the_urdf_srdf_and_its_controller(
    robot: dict, urdf: ET.Element, srdf: ET.Element, controllers: dict
) -> None:
    links = _links(urdf)
    groups = {g.get('name') for g in srdf.iter('group')}
    for name in robot['end_effectors']:
        gripper = robot['end_effector'][name]
        limit = _joint(urdf, gripper['joint']).find('limit')
        table = gripper['opening']['joint']
        assert float(limit.get('lower')) <= table[0] and table[-1] <= float(limit.get('upper'))
        assert set(gripper['touch_links']) <= links
        assert gripper['group'] in groups
        controller_name = gripper['action'].strip('/').split('/')[0]
        assert controllers[controller_name]['ros__parameters']['joint'] == gripper['joint']


def test_every_camera_frame_is_in_the_urdf(robot: dict, urdf: ET.Element) -> None:
    links = _links(urdf)
    for name in robot.get('cameras', []):
        assert robot['camera'][name]['frame'] in links
