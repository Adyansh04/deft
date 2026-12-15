"""The simulator's URDF helpers on small inline URDFs (no Isaac Sim, no robot needed)."""

from __future__ import annotations

import numpy as np
import robot

URDF = (
    '<robot name="r">'
    '<link name="a"><visual><geometry><mesh filename='
    '"file:///opt/ros/lyrical/share/robotiq_description/meshes/visual/base.dae"/>'
    '</geometry></visual></link>'
    '<joint name="lift" type="prismatic"><limit lower="0" upper="0.035" effort="1" velocity="1"/>'
    '</joint>'
    '<joint name="turn" type="continuous"><limit effort="1" velocity="1"/></joint>'
    '</robot>'
)


def test_installed_files_of_known_packages_become_package_urls() -> None:
    urls = robot.package_urls(URDF, {'robotiq_description': '/deft/data/sim/robotiq_description'})
    assert 'package://robotiq_description/meshes/visual/base.dae' in urls
    assert robot.package_urls(URDF, {'other': '/x'}) == URDF


def test_only_limited_joints_have_position_limits() -> None:
    assert robot.position_limits(URDF) == {'lift': (0.0, 0.035)}


def test_a_passive_linkage_follows_its_leader_where_it_is() -> None:
    # A knuckle commanded closed but stopped by a part: its linkage keeps the pads parallel.
    targets = np.array([0.8, 0.0])
    lower = np.array([0.0, -np.inf])
    robot.couple_mimics(targets, np.array([0.23, 0.5]), [(1, 0, -1.0, 0.0)], lower)
    np.testing.assert_allclose(targets, [0.8, -0.23])


def test_a_second_finger_and_its_leader_are_steered_onto_the_relation() -> None:
    targets = np.array([0.8, 0.0])
    robot.couple_mimics(targets, np.array([0.3, 0.2]), [(1, 0, 1.0, 0.0)], np.array([0.0, 0.0]))
    # 0.1 behind its leader: each moves half of it towards the other.
    np.testing.assert_allclose(targets, [0.75, 0.85])


def test_a_twins_followers_take_their_leaders_targets() -> None:
    targets = np.array([0.8, 0.0, 0.0])
    mimics = [(1, 0, 1.0, 0.0), (2, 0, 2.0, 0.1)]
    robot.couple_mimics(targets, None, mimics, np.array([0.0, 0.0, -np.inf]))
    np.testing.assert_allclose(targets, [0.8, 0.8, 1.7])
