"""The robot's cameras: RTX cameras that publish as their real drivers do.

Colour, depth aligned to colour and their camera info go out under the driver's names
(``<namespace>/color/image_raw``, ``color/camera_info`` and the configured depth topics) from Isaac
Sim's OmniGraph camera helpers, which publish from C++. A camera with a ``depth_sensor`` gets its
depth from :class:`DepthSensor` instead: a stereo depth camera beside the colour one, with its own
resolution, range and error.
"""

from __future__ import annotations

import json
import queue
import threading

import depth
import numpy as np
import omni.graph.core as og
import usdrt.Sdf
from builtin_interfaces.msg import Time as TimeMsg
from pxr import Gf, Sdf, Usd, UsdGeom
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image

# Every camera publisher's QoS: reliable serves the stack's best-effort sensor subscribers and
# RViz's reliable default alike; only the latest frames matter.
SENSOR_QOS = json.dumps(
    {
        'history': 'keepLast',
        'depth': 10,
        'reliability': 'reliable',
        'durability': 'volatile',
        'deadline': 0.0,
        'lifespan': 0.0,
        'liveliness': 'systemDefault',
        'leaseDuration': 0.0,
    }
)
HELPER_TYPES = {
    'Rgb': 'isaacsim.ros2.bridge.ROS2CameraHelper',
    'RgbInfo': 'isaacsim.ros2.bridge.ROS2CameraInfoHelper',
    'Depth': 'isaacsim.ros2.bridge.ROS2CameraHelper',
    'DepthInfo': 'isaacsim.ros2.bridge.ROS2CameraInfoHelper',
}


def frame_skip(render_hz: float, rate_hz: float) -> int:
    """Return the rendered frames to skip between published ones for the rate nearest rate_hz."""
    return min(range(int(render_hz)), key=lambda k: abs(render_hz / (k + 1) - rate_hz))


def place(stage: Usd.Stage, path: str, T: np.ndarray, type_name: str = 'Xform') -> Usd.Prim:
    """Define a prim at a path with a 4 x 4 transform in its parent."""
    prim = stage.DefinePrim(Sdf.Path(path), type_name)
    xformable = UsdGeom.Xformable(prim)
    xformable.ClearXformOpOrder()
    # USD's matrices act on row vectors.
    xformable.AddTransformOp().Set(Gf.Matrix4d(*np.asarray(T, dtype=float).T.flatten()))
    return prim


def define_camera(stage: Usd.Stage, path: str, T_optical: np.ndarray, cfg: dict) -> None:
    """Define a pinhole camera: centred principal point, no distortion.

    Args:
        stage: The stage.
        path: The camera's prim path.
        T_optical: Its optical frame in the prim's parent (z forward, x right, y down).
        cfg: ``width_px``, ``height_px``, the focal length ``fx_px`` and the render range
            ``near_m`` to ``far_m``.
    """
    width_px, height_px = int(cfg['width_px']), int(cfg['height_px'])
    # USD cameras look along -z with y up: half a turn about x from the optical frame.
    flip = np.diag([1.0, -1.0, -1.0, 1.0])
    camera = UsdGeom.Camera(place(stage, path, T_optical @ flip, 'Camera'))
    aperture_mm = 20.955
    camera.CreateHorizontalApertureAttr(aperture_mm)
    camera.CreateVerticalApertureAttr(aperture_mm * height_px / width_px)
    camera.CreateFocalLengthAttr(aperture_mm * float(cfg['fx_px']) / width_px)
    camera.CreateClippingRangeAttr(Gf.Vec2f(float(cfg['near_m']), float(cfg['far_m'])))
    camera.CreateProjectionAttr('perspective')


def add_camera(
    stage: Usd.Stage, path: str, T_optical: np.ndarray, cfg: dict, render_hz: float
) -> None:
    """Add a camera and its publishers: colour, and depth aligned to it when ``cfg['depth']``.

    The image has the real colour camera's focal length with the principal point at its centre
    and no distortion; the camera info describes exactly that image.

    Args:
        stage: The stage.
        path: The camera's prim path, under the body that carries it.
        T_optical: The colour optical frame in that body (z forward, x right, y down).
        cfg: sim.yaml's ``camera`` or ``overhead_camera`` section.
        render_hz: Frames rendered a second.
    """
    define_camera(stage, path, T_optical, cfg)
    width_px, height_px = int(cfg['width_px']), int(cfg['height_px'])
    skip = frame_skip(render_hz, float(cfg['rate_hz']))
    helpers = {
        'Rgb': ('color/image_raw', 'rgb', cfg['color_frame_id']),
        'RgbInfo': ('color/camera_info', None, cfg['color_frame_id']),
    }
    # A depth sensor publishes its own registered depth (DepthSensor).
    if cfg['depth'] and cfg['depth_sensor'] is None:
        helpers['Depth'] = (cfg['depth_topic'], 'depth', cfg['depth_frame_id'])
        helpers['DepthInfo'] = (cfg['depth_info_topic'], None, cfg['depth_frame_id'])
    values = [
        ('RenderProduct.inputs:cameraPrim', [usdrt.Sdf.Path(path)]),
        ('RenderProduct.inputs:width', width_px),
        ('RenderProduct.inputs:height', height_px),
    ]
    for node, (topic, kind, frame_id) in helpers.items():
        values += [
            (f'{node}.inputs:nodeNamespace', cfg['namespace']),
            (f'{node}.inputs:frameId', frame_id),
            (f'{node}.inputs:topicName', topic),
            (f'{node}.inputs:frameSkipCount', skip),
            (f'{node}.inputs:qosProfile', SENSOR_QOS),
        ]
        if kind is not None:
            values.append((f'{node}.inputs:type', kind))
    graph = f'/Graphs/{Sdf.Path(path).name}'
    keys = og.Controller.Keys
    og.Controller.edit(
        {
            'graph_path': graph,
            'evaluator_name': 'push',
            'pipeline_stage': og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_ONDEMAND,
        },
        {
            keys.CREATE_NODES: [
                ('OnTick', 'omni.graph.action.OnTick'),
                ('RenderProduct', 'isaacsim.core.nodes.IsaacCreateRenderProduct'),
            ]
            + [(node, HELPER_TYPES[node]) for node in helpers],
            keys.CONNECT: [('OnTick.outputs:tick', 'RenderProduct.inputs:execIn')]
            + [
                (f'RenderProduct.outputs:{out}', f'{node}.inputs:{inp}')
                for node in helpers
                for out, inp in (('execOut', 'execIn'), ('renderProductPath', 'renderProductPath'))
            ],
            keys.SET_VALUES: values,
        },
    )
    og.Controller.evaluate_sync(graph)


class DepthSensor:
    """A stereo depth camera beside a colour camera, delivered as its driver and ROS deliver it.

    It renders depth from its own pose at its own resolution and field of view, drops what lies
    nearer than ``min_m`` or beyond ``max_m``, adds the stereo error that grows with the square of
    the distance, rounds to millimetres, and publishes it (16UC1, mm) on ``raw_topic``. The same
    frame registered into the colour camera (:func:`depth.register`) goes to the camera's
    ``depth_topic`` with the colour camera's info. The processing runs on a thread of its own,
    newest frame first.

    Args:
        node: The simulator's node, which publishes.
        stage: The stage.
        path: The depth camera's prim path, in the body that carries both cameras.
        T_depth: The depth optical frame in that body.
        T_colour: The colour optical frame in that body.
        cfg: The camera's section of the sim config, with its ``depth_sensor``.
        render_hz: Frames rendered a second.
    """

    def __init__(
        self,
        node: Node,
        stage: Usd.Stage,
        path: str,
        *,
        T_depth: np.ndarray,
        T_colour: np.ndarray,
        cfg: dict,
        render_hz: float,
    ) -> None:
        import omni.replicator.core as rep

        self.cfg, self.sensor = cfg, cfg['depth_sensor']
        define_camera(stage, path, T_depth, self.sensor)
        self.shape_depth = (int(self.sensor['height_px']), int(self.sensor['width_px']))
        self.shape_colour = (int(cfg['height_px']), int(cfg['width_px']))
        product = rep.create.render_product(path, self.shape_depth[::-1])
        self.annotator = rep.AnnotatorRegistry.get_annotator('distance_to_image_plane')
        self.annotator.attach([product])
        self.K_depth, self.K_colour = depth.intrinsics(self.sensor), depth.intrinsics(cfg)
        self.T_colour_depth = np.linalg.inv(T_colour) @ T_depth
        # Each depth pixel covers about this many colour pixels across, at equal distance.
        self.fill_px = int(np.ceil(self.K_colour[0, 0] / self.K_depth[0, 0]))
        self.skip = frame_skip(render_hz, float(self.sensor['rate_hz']))
        self.frames = 0
        self.rng = np.random.default_rng(int(self.sensor['seed']))
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        ns = cfg['namespace']
        self.pub_raw = node.create_publisher(Image, f'{ns}/{self.sensor["raw_topic"]}', qos)
        self.pub_raw_info = node.create_publisher(
            CameraInfo, f'{ns}/{self.sensor["raw_info_topic"]}', qos
        )
        self.pub_reg = node.create_publisher(Image, f'{ns}/{cfg["depth_topic"]}', qos)
        self.pub_reg_info = node.create_publisher(
            CameraInfo, f'{ns}/{cfg["depth_info_topic"]}', qos
        )
        self.jobs: queue.Queue = queue.Queue(maxsize=1)
        self.worker = threading.Thread(target=self._work, name='depth_sensor', daemon=True)
        self.worker.start()

    def step(self, t_s: float) -> None:
        """Take the frame just rendered, every ``skip + 1`` frames, for the worker thread."""
        self.frames += 1
        if (self.frames - 1) % (self.skip + 1):
            return
        data = self.annotator.get_data()
        if data is None or np.size(data) == 0:
            return
        frame_m = np.array(data, dtype=np.float32).reshape(self.shape_depth)
        try:
            self.jobs.put_nowait((t_s, frame_m))
        except queue.Full:
            pass  # the worker is behind: this frame is dropped, as a slow driver drops it

    def stop(self) -> None:
        """End the worker thread."""
        self.jobs.put(None)
        self.worker.join(timeout=2.0)

    def _work(self) -> None:
        while (job := self.jobs.get()) is not None:
            t_s, frame_m = job
            s = self.sensor
            valid = np.isfinite(frame_m) & (frame_m >= s['min_m']) & (frame_m <= s['max_m'])
            z = np.where(valid, frame_m, 0.0).astype(np.float32)
            sigma = depth.stereo_error_m(
                z, fx_px=s['fx_px'], baseline_m=s['baseline_m'], subpixel_px=s['subpixel_px']
            )
            z = np.where(valid, z + self.rng.standard_normal(z.shape, dtype=np.float32) * sigma, 0)
            z_mm = np.clip(np.rint(z * 1000.0), 0, 65535).astype(np.uint16)
            stamp = _stamp(t_s)
            self.pub_raw.publish(_image(z_mm, stamp, s['frame_id']))
            self.pub_raw_info.publish(_info(self.K_depth, self.shape_depth, stamp, s['frame_id']))
            registered = depth.register(
                z_mm.astype(np.float32) / 1000.0,
                self.K_depth,
                self.K_colour,
                self.T_colour_depth,
                self.shape_colour,
                self.fill_px,
            )
            reg_mm = np.rint(registered * 1000.0).astype(np.uint16)
            frame = self.cfg['depth_frame_id']
            self.pub_reg.publish(_image(reg_mm, stamp, frame))
            self.pub_reg_info.publish(_info(self.K_colour, self.shape_colour, stamp, frame))


def _stamp(t_s: float) -> TimeMsg:
    sec = int(t_s)
    return TimeMsg(sec=sec, nanosec=int(round((t_s - sec) * 1e9)) % 1_000_000_000)


def _image(depth_mm: np.ndarray, stamp: TimeMsg, frame_id: str) -> Image:
    msg = Image(height=depth_mm.shape[0], width=depth_mm.shape[1], encoding='16UC1')
    msg.header.stamp, msg.header.frame_id = stamp, frame_id
    msg.is_bigendian, msg.step = 0, depth_mm.shape[1] * 2
    msg.data = depth_mm.tobytes()
    return msg


def _info(K: np.ndarray, shape: tuple[int, int], stamp: TimeMsg, frame_id: str) -> CameraInfo:
    msg = CameraInfo(height=shape[0], width=shape[1], distortion_model='plumb_bob')
    msg.header.stamp, msg.header.frame_id = stamp, frame_id
    msg.d = [0.0] * 5
    msg.k = K.flatten().tolist()
    msg.r = np.eye(3).flatten().tolist()
    msg.p = np.hstack([K, np.zeros((3, 1))]).flatten().tolist()
    return msg
