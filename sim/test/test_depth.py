"""The stereo depth model: its error and its registration into the colour camera (no Isaac Sim)."""

from __future__ import annotations

import depth
import numpy as np
import pytest

CAMERA = {'width_px': 64, 'height_px': 48, 'fx_px': 50.0}


def test_register_without_offset_keeps_each_pixel() -> None:
    K = depth.intrinsics(CAMERA)
    z = np.full((48, 64), 0.5, dtype=np.float32)
    z[10:20, 30:40] = 0.3
    out = depth.register(z, K, K, np.eye(4), (48, 64), fill_px=1)
    np.testing.assert_allclose(out, z, atol=1e-6)


def test_register_moves_points_by_the_parallax_and_keeps_the_nearest() -> None:
    K = depth.intrinsics(CAMERA)
    z = np.zeros((48, 64), dtype=np.float32)
    z[24, 32] = 0.5  # on the optical axis
    z[24, 34] = 0.25
    # The depth camera 10 mm to the colour camera's left (-x): a point at 0.5 m moves
    # fx * -0.01 / 0.5 = -1 px in the colour image, one at 0.25 m -2 px: both land on column 31-32.
    T = np.eye(4)
    T[0, 3] = -0.01
    out = depth.register(z, K, K, T, (48, 64), fill_px=1)
    assert out[24, 31] == pytest.approx(0.5)
    assert out[24, 32] == pytest.approx(0.25)
    assert np.count_nonzero(out) == 2


def test_register_fills_the_footprint_nearest_first() -> None:
    K = depth.intrinsics(CAMERA)
    z = np.zeros((48, 64), dtype=np.float32)
    z[24, 32], z[24, 33] = 0.5, 0.4
    out = depth.register(z, K, K, np.eye(4), (48, 64), fill_px=3)
    assert np.count_nonzero(out) == 12
    # Their 3 x 3 squares overlap on columns 32 and 33: the nearer point keeps them.
    assert out[24, 32] == pytest.approx(0.4)
    assert out[24, 31] == pytest.approx(0.5)


def test_stereo_error_grows_with_the_square_of_the_distance() -> None:
    sigma = depth.stereo_error_m(
        np.array([0.43, 0.86]), fx_px=379.0, baseline_m=0.055, subpixel_px=0.08
    )
    assert sigma[0] == pytest.approx(0.43**2 * 0.08 / (379.0 * 0.055))
    assert sigma[1] == pytest.approx(4.0 * sigma[0])
