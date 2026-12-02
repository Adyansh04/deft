"""Checks a robot's profile against the files it repeats: the URDF, the SRDF and controllers.yaml.

Each robot's bringup package runs it in a test (the robot contract); like robot_profile.py it is
loaded by path. Returns the problems found, so a test can print them all at once.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET


def _joints(urdf: ET.Element) -> dict[str, ET.Element]:
    # The robot's own joints only: a <ros2_control> block holds <joint> entries of the same names.
    return {joint.get('name'): joint for joint in urdf.findall('joint')}


def problems(profile: dict, urdf: ET.Element, srdf: ET.Element, controllers: dict) -> list[str]:
    """Return what in the profile does not match the URDF, the SRDF or the controllers.

    Args:
        profile: The ``robot.*`` group (robot_profile.load).
        urdf: The robot's URDF, expanded from its xacro.
        srdf: The robot's SRDF.
        controllers: controllers.yaml, controller names at the top.
    """
    found = []
    links = {link.get('name') for link in urdf.findall('link')}
    joints = _joints(urdf)
    groups = {group.get('name') for group in srdf.iter('group')}

    def states_of(group: str) -> set[str]:
        return {s.get('name') for s in srdf.iter('group_state') if s.get('group') == group}

    def controller(name: str) -> dict:
        return (controllers.get(name) or {}).get('ros__parameters') or {}

    for name in profile.get('end_effectors', []):
        gripper = profile['end_effector'][name]
        where = f'gripper {name}'
        joint = joints.get(gripper['joint'])
        table = gripper['opening']['joint']
        if joint is None:
            found.append(f'{where}: no joint {gripper["joint"]} in the URDF')
        elif joint.get('type') != 'continuous':
            limit = joint.find('limit')
            lower, upper = float(limit.get('lower')), float(limit.get('upper'))
            if table[0] < lower or table[-1] > upper:
                found.append(f'{where}: opening table {table} outside the joint limits')
        missing = set(gripper['touch_links']) - links
        if missing:
            found.append(f'{where}: touch links {sorted(missing)} are not in the URDF')
        if gripper['group'] not in groups:
            found.append(f'{where}: no SRDF group {gripper["group"]}')
        action_controller = gripper['action'].strip('/').split('/')[0]
        if controller(action_controller).get('joint') != gripper['joint']:
            found.append(
                f'{where}: controller {action_controller} does not drive {gripper["joint"]}'
            )

    for name in profile['arms']:
        arm = profile['arm'][name]
        where = f'arm {name}'
        for joint in arm['joints']:
            if joint not in joints:
                found.append(f'{where}: no joint {joint} in the URDF')
            elif joints[joint].get('type') == 'fixed':
                found.append(f'{where}: joint {joint} is fixed')
        for key in ('base_frame', 'tcp_frame'):
            if arm[key] not in links:
                found.append(f'{where}: {key} {arm[key]} is not a URDF link')
        if arm['wrist_turn_joint'] not in arm['joints']:
            found.append(f'{where}: wrist_turn_joint {arm["wrist_turn_joint"]} is not its joint')
        if arm['group'] not in groups:
            found.append(f'{where}: no SRDF group {arm["group"]}')
        for key in ('ready_state', 'rest_state'):
            if arm[key] not in states_of(arm['group']):
                found.append(f'{where}: {key} {arm[key]} is not a state of {arm["group"]}')
        if controller(arm['trajectory_controller']).get('joints') != arm['joints']:
            found.append(f'{where}: {arm["trajectory_controller"]} does not drive its joints')
        if arm['end_effector'] not in profile.get('end_effectors', []):
            found.append(f'{where}: end_effector {arm["end_effector"]} is not in the profile')

    for name in profile.get('cameras', []):
        frame = profile['camera'][name]['frame']
        if frame not in links:
            found.append(f'camera {name}: frame {frame} is not a URDF link')
    return found
