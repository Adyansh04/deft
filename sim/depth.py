"""A stereo depth camera's error and its registration into a colour camera, in NumPy.

No Isaac Sim needed, so the tests import it; sensors.DepthSensor runs it on rendered depth.
Lengths in metres, pixels as image indices (column u, row v), optical frames (z forward).
"""

from __future__ import annotations

import numpy as np


def intrinsics(cfg: dict) -> np.ndarray:
    """Return a camera's 3 x 3 matrix: ``fx_px`` on both axes, the principal point at the centre."""
    fx = float(cfg['fx_px'])
    return np.array(
        [[fx, 0.0, cfg['width_px'] / 2.0], [0.0, fx, cfg['height_px'] / 2.0], [0.0, 0.0, 1.0]]
    )


def stereo_error_m(z_m: np.ndarray, *, fx_px: float, baseline_m: float, subpixel_px: float):
    """Return a stereo camera's depth error (1 sigma) at each distance, metres.

    A disparity found to ``subpixel_px`` gives an error that grows with the square of the
    distance: z^2 * subpixel_px / (fx_px * baseline_m).
    """
    return z_m * z_m * (subpixel_px / (fx_px * baseline_m))


def register(
    depth_m: np.ndarray,
    K_depth: np.ndarray,
    K_colour: np.ndarray,
    T_colour_depth: np.ndarray,
    shape: tuple[int, int],
    fill_px: int,
) -> np.ndarray:
    """Return depth registered into the colour camera, metres, 0 where nothing projects.

    Each valid depth pixel is moved to where the colour camera sees its point and fills a
    ``fill_px`` square around it there; where several land on one pixel the nearest wins, as
    depth_image_proc's register node does with fill_upsampling.

    Args:
        depth_m: Depth along the depth camera's optical axis, metres, 0 where invalid.
        K_depth: The depth camera's 3 x 3 matrix.
        K_colour: The colour camera's 3 x 3 matrix.
        T_colour_depth: The depth optical frame in the colour optical frame, 4 x 4.
        shape: The colour image's (height, width).
        fill_px: Side of the square each depth pixel fills, colour pixels.
    """
    v, u = np.nonzero(depth_m > 0.0)
    z = depth_m[v, u]
    x = (u + 0.5 - K_depth[0, 2]) / K_depth[0, 0] * z
    y = (v + 0.5 - K_depth[1, 2]) / K_depth[1, 1] * z
    p = T_colour_depth[:3, :3] @ np.stack([x, y, z]) + T_colour_depth[:3, 3:4]
    in_front = p[2] > 1e-3
    p = p[:, in_front]
    zc = p[2]
    uc = np.floor(K_colour[0, 0] * p[0] / zc + K_colour[0, 2]).astype(np.int64)
    vc = np.floor(K_colour[1, 1] * p[1] / zc + K_colour[1, 2]).astype(np.int64)
    offsets = np.arange(fill_px) - fill_px // 2
    du, dv = np.meshgrid(offsets, offsets)
    uu = (uc[:, None] + du.ravel()).ravel()
    vv = (vc[:, None] + dv.ravel()).ravel()
    zz = np.repeat(zc, fill_px * fill_px)
    h, w = shape
    keep = (uu >= 0) & (uu < w) & (vv >= 0) & (vv < h)
    # Where several points land on one pixel the nearest wins.
    out = np.full(h * w, np.inf, dtype=np.float32)
    np.minimum.at(out, vv[keep] * w + uu[keep], zz[keep].astype(np.float32))
    out[np.isinf(out)] = 0.0
    out = out.reshape(shape)
    return out
