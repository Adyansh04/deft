"""run_policy.py's turn offsets and gripper mapping."""

from __future__ import annotations

import numpy as np
import pytest
from run_policy import Gripper, has_opened, is_holding, turn_offsets


def test_turn_offsets_bring_continuous_joints_within_half_a_turn() -> None:
    positions = np.array([9.7, -9.639, 0.5, 3.0, 0.4])
    continuous = np.array([True, True, False, True, False])
    shifted = positions + turn_offsets(positions, continuous)
    np.testing.assert_allclose(shifted[[0, 1, 3]], [9.7 - 4 * np.pi, -9.639 + 4 * np.pi, 3.0])
    assert np.all(np.abs(shifted[continuous]) <= np.pi)
    # Joints with stops and the gripper keep their values.
    np.testing.assert_array_equal(shifted[~continuous], positions[~continuous])


def test_turn_offsets_are_whole_turns() -> None:
    positions = np.linspace(-30.0, 30.0, 61)
    offsets = turn_offsets(positions, np.ones_like(positions, dtype=bool))
    np.testing.assert_allclose(offsets / (2.0 * np.pi), np.round(offsets / (2.0 * np.pi)))


@pytest.mark.parametrize(
    ('action', 'holding'),
    [(0.661, True), (0.63, True), (0.60, False), (0.573, False), (0.75, True)],
)
def test_is_holding_until_nearer_the_open_knuckle(action: float, holding: bool) -> None:
    # The shaft: held at 0.661 rad in the training data, open at 0.573 rad.
    assert is_holding(action, Gripper(open=0.573, closed=0.8, held=0.661)) is holding


@pytest.mark.parametrize(
    ('knuckle', 'opened'),
    [(0.231, False), (0.213, False), (0.17, False), (0.15, True), (0.110, True), (0.0, True)],
)
def test_has_opened_once_the_knuckle_is_nearer_the_open_one(knuckle: float, opened: bool) -> None:
    # gear_b: held at 0.213 rad in the training data, opened off the part at 0.110.
    assert has_opened(knuckle, Gripper(open=0.110, closed=0.8, held=0.213)) is opened
