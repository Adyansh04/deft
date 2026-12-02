"""The simulator's URDF helpers on small inline URDFs (no Isaac Sim, no robot needed)."""

from __future__ import annotations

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
