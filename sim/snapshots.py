"""Pictures of the running simulation, for debugging: chosen views rendered to PNG files.

Not a robot sensor: nothing publishes these images and no dataset records them. The views are a
task's preview views (task.yaml, in the world frame) and the robot's snapshot views (sim.yaml's
``snapshots.views``: in the world frame, or on one of the robot's links, which they then follow).
``sim/snapshot`` (std_srvs/Trigger) asks for one set; the ``deft_sim`` node's
``snapshot_period_s`` parameter takes a set every so many seconds of simulation time while it is
above zero, and its ``snapshot_views`` parameter (comma separated, empty for all) names the views
a set takes, so a run can be filmed from a few of them. Each set is written as
``<dir>/<nnnn>_<view>.png``; the service's answer names the files at once, and the main loop writes
them a few frames later.

Python because it runs inside Isaac Sim's own interpreter, as the rest of the simulator.
"""

from __future__ import annotations

import threading
from pathlib import Path

import numpy as np
import sensors
from PIL import Image
from std_srvs.srv import Trigger

# Defaults of sim.yaml's optional ``snapshots`` section: a 50 degree horizontal field of view.
DEFAULTS = {
    'dir': '/deft/data/sim/snapshots',
    'width_px': 960,
    'height_px': 540,
    'fx_px': 1029.0,
    'near_m': 0.01,
    'far_m': 10.0,
    'views': {},
}
# Frames rendered before a capture is read: the first frames of a new render product are blank.
WARMUP_FRAMES = 3
# Frames a capture waits at most for every view's image: a busy renderer takes longer to give one.
MAX_FRAMES = 30


def look_at(eye: np.ndarray, target: np.ndarray) -> np.ndarray:
    """Return the optical frame (z forward, x right, y down) of a camera at eye facing target.

    Raises:
        ValueError: If the camera would look straight along the parent frame's z (no horizon).
    """
    forward = (target - eye) / np.linalg.norm(target - eye)
    right = np.cross(forward, [0.0, 0.0, 1.0])
    if np.linalg.norm(right) < 1e-6:
        raise ValueError('A snapshot view looks straight along z; tilt it a little')
    right /= np.linalg.norm(right)
    T = np.eye(4)
    T[:3, :3] = np.column_stack((right, np.cross(forward, right), forward))
    T[:3, 3] = eye
    return T


class Snapshots:
    """Renders the snapshot views on request or periodically, from the simulator's main loop.

    Args:
        node: The simulator's node; serves ``sim/snapshot`` and owns ``snapshot_period_s``.
        stage: The stage.
        cfg: sim.yaml's ``snapshots`` section, or an empty dict for the defaults.
        task_views: A task's preview views (``{name: {eye, target}}``, world frame), or none.
        link_body: For a robot link, the prim path of the body that carries it and the link's
            pose in that body (a fixed link is merged into its parent body).
    """

    def __init__(self, node, stage, cfg: dict, task_views: dict, link_body) -> None:
        self._cfg = {**DEFAULTS, **cfg}
        self._node = node
        self._dir = Path(self._cfg['dir'])
        self._cameras: dict[str, str] = {}
        views = {**task_views, **self._cfg['views']}
        for name, view in views.items():
            T = look_at(np.asarray(view['eye'], float), np.asarray(view['target'], float))
            parent = '/World/Snapshots'
            if 'link' in view:
                parent, T_link = link_body(view['link'])
                T = T_link @ T
            path = f'{parent}/snapshot_{name}'
            sensors.define_camera(stage, path, T, self._cfg)
            self._cameras[name] = path
        #: Guards ``_pending``, set by the rclpy thread and taken by the main loop.
        self._lock = threading.Lock()
        self._pending: list[int] = []
        self._count = 0
        self._last_periodic_s = -np.inf
        node.declare_parameter('snapshot_period_s', 0.0)
        node.declare_parameter('snapshot_views', '')
        node.create_service(Trigger, 'sim/snapshot', self._on_request)

    def _chosen(self) -> dict[str, str]:
        """Return the views a set takes: those ``snapshot_views`` names, or all of them."""
        names = {
            name.strip()
            for name in str(self._node.get_parameter('snapshot_views').value).split(',')
            if name.strip()
        }
        return {name: path for name, path in self._cameras.items() if not names or name in names}

    def _queue(self) -> int:
        with self._lock:
            self._count += 1
            self._pending.append(self._count)
            return self._count

    def _on_request(self, _request: Trigger.Request, response: Trigger.Response):
        """Queue one set (rclpy thread) and name its files."""
        if not self._cameras:
            response.success = False
            response.message = 'No snapshot views: the task has no preview views, sim.yaml none'
            return response
        number = self._queue()
        files = [str(self._dir / f'{number:04d}_{name}.png') for name in self._chosen()]
        response.success = True
        response.message = ' '.join(files)
        return response

    def step(self, app, sim_time_s: float) -> None:
        """Capture the queued and periodic sets; call from the main loop after a frame."""
        period_s = float(self._node.get_parameter('snapshot_period_s').value)
        if self._cameras and period_s > 0.0 and sim_time_s - self._last_periodic_s >= period_s:
            self._last_periodic_s = sim_time_s
            self._queue()
        with self._lock:
            numbers, self._pending = self._pending, []
        for number in numbers:
            self._capture(app, number)

    def _capture(self, app, number: int) -> None:
        # Imported here: Replicator loads with its extension, after the simulator starts.
        import omni.replicator.core as rep

        size = (int(self._cfg['width_px']), int(self._cfg['height_px']))
        products, annotators = [], {}
        for name, path in self._chosen().items():
            product = rep.create.render_product(path, size)
            annotator = rep.AnnotatorRegistry.get_annotator('rgb')
            annotator.attach([product])
            products.append(product)
            annotators[name] = annotator
        images: dict[str, np.ndarray] = {}
        for frame in range(MAX_FRAMES):
            app.update()
            if frame + 1 < WARMUP_FRAMES:
                continue
            for name, annotator in annotators.items():
                image = np.asarray(annotator.get_data())
                if name not in images and image.ndim == 3 and image.size:
                    images[name] = image
            if len(images) == len(annotators):
                break
        self._dir.mkdir(parents=True, exist_ok=True)
        for name, image in images.items():
            Image.fromarray(image[..., :3]).save(self._dir / f'{number:04d}_{name}.png')
        if missing := sorted(annotators.keys() - images.keys()):
            self._node.get_logger().warning(
                f'Snapshot {number}: no image from {", ".join(missing)} in {MAX_FRAMES} frames'
            )
        for annotator in annotators.values():
            annotator.detach()
        # Render products cost a frame each while they live: none outlives its capture.
        for product in products:
            product.destroy()
