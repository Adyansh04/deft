"""A contact task's stage as a vectorized Isaac Lab environment, its part held above its mate.

The scene is the task's task.yaml as the simulator builds it (sim/task.py reads it, sim/task_usd.py
writes each part as the USD file the simulator loads): the fixed part the stage's mate stands on,
the parts of earlier stages at their goals, and the stage's part held in the robot's gripper a
little off its approach above its mate (the stack's MoveIt skills bring it there). The action is
the arm's joint position targets and the gripper knuckle's target, as the stack's recorder stores
them; :class:`StageExpert` computes them from the simulation's ground truth. Every environment
resets at once. Python because Isaac Lab is Python.
"""

from __future__ import annotations

import os
import random
import sys
from dataclasses import MISSING
from pathlib import Path

import isaaclab.envs.mdp as mdp
import isaaclab.sim as sim_utils
import numpy as np
import torch
import warp as wp
import yaml
from isaaclab.assets import ArticulationCfg, AssetBaseCfg, RigidObjectCfg
from isaaclab.envs import DirectRLEnv, DirectRLEnvCfg
from isaaclab.managers import EventTermCfg, SceneEntityCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sensors import TiledCameraCfg
from isaaclab.sim import SimulationCfg
from isaaclab.utils import configclass
from isaaclab.utils import math as math_utils
from isaaclab_physx.physics import PhysxCfg

#: The repository, mounted at /deft in the simulator's image.
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'sim'))
import task as task_spec  # noqa: E402  (the simulator's task loader)
import task_usd  # noqa: E402

#: Where the parts' USD files are written (sim/task_usd.py's cache).
USD_CACHE = ROOT / 'data' / 'lab' / 'task_usd'
#: The share of the arm's way back to its posture, along its null space, taken in one IK step.
POSTURE_GAIN = 0.2


@configclass
class ArmCfg:
    """The robot a stage runs on and how its joints map to the action."""

    robot: ArticulationCfg = MISSING
    #: The arm's joints from the base out, as the action orders them.
    arm_joints: list[str] = MISSING
    #: The body between the gripper's pads (the stack's TCP).
    tcp_body: str = MISSING
    #: Each gripper joint and the multiple of the knuckle's angle it follows (the URDF's mimics).
    gripper_mimic: dict[str, float] = MISSING
    #: The knuckle closed, rad: held there, its drive's spring squeezes what the pads stop on.
    knuckle_closed: float = MISSING
    #: The gripper's opening: knuckle angles (rad) and the gap between the pads (m) they give.
    opening_knuckle_rad: list[float] = MISSING
    opening_width_m: list[float] = MISSING
    #: A pose with the tool pointing down near the task, where inverse kinematics starts.
    ik_seed_joints: list[float] = MISSING
    #: The gripper's pad links (regular expressions), for their friction.
    pad_bodies: list[str] = MISSING
    #: How far a joint's command may lead the joint, rad: the stack's guarded moves fault beyond
    #: it (the guarded controller's max_tracking_error_rad).
    max_lead_rad: float = 0.1

    def knuckle_for(self, width_m: float) -> float:
        """Return the knuckle angle that opens the pads ``width_m`` apart, rad."""
        joint = np.asarray(self.opening_knuckle_rad)
        width = np.asarray(self.opening_width_m)
        # The gap shrinks as the knuckle closes: interpolate on the reversed table.
        return float(np.interp(width_m, width[::-1], joint[::-1]))


@configclass
class RandomizationCfg:
    """Domain randomization: each range drawn per environment, the lighting once a round."""

    #: Static and dynamic friction of the stage's part and of the gripper's pads.
    part_static_friction: tuple[float, float] = (0.25, 0.5)
    part_dynamic_friction: tuple[float, float] = (0.2, 0.45)
    pad_static_friction: tuple[float, float] = (0.6, 1.0)
    pad_dynamic_friction: tuple[float, float] = (0.5, 0.9)
    #: The part's mass as a multiple of its estimate from the CAD (prints vary in fill).
    part_mass_scale: tuple[float, float] = (0.7, 1.3)
    #: The arm drives' stiffness and damping as a multiple of the simulator's (unfitted to the arm).
    arm_gain_scale: tuple[float, float] = (0.8, 1.2)
    #: The dome light's intensity, and how far each colour channel strays below white.
    light_intensity: tuple[float, float] = (500.0, 2000.0)
    light_color_variation: float = 0.15
    #: The parts' colours, each channel drawn in this range (prints come in any colour).
    part_color: tuple[float, float] = (0.05, 0.95)


@configclass
class StageCfg:
    """The stage of a task the environment runs, and how its start is randomized."""

    #: The task's directory (holding task.yaml) and the stage's name there.
    task_dir: str = MISSING
    stage: str = MISSING
    #: Up to how much further back along its approach the part starts than the stack hands it
    #: over (its guided insert's start, or a twist's or a screw's approach, in task.yaml), m.
    start_back_noise_m: float = 0.005
    #: The part's start off its approach across it, m, and about it, rad (uniform, each way).
    start_xy_noise_m: float = 0.002
    start_yaw_noise_rad: float = 0.035
    #: The part's offset in the fingers from its grasp, m (uniform, each way): the stack's picks
    #: leave a part 1.5-1.6 mm off its grasp, and a nut policy trained on 1 mm seated 11 of 16 at
    #: 2 mm.
    in_hand_noise_m: float = 0.0025
    #: How far the expert turns the part each way about its approach while it is blocked, rad
    #: (a gear finding its mate's teeth); 0 for none.
    search_turn_rad: float = 0.0
    #: Where the arm's inverse kinematics starts for this stage, rad (the arm's joints), or None
    #: for the arm's own seed: the stack's arm at the stage, so a 7-joint arm takes the same turn
    #: about its shoulder-wrist line.
    ik_seed_joints: list[float] | None = None
    randomization: RandomizationCfg = RandomizationCfg()


@configclass
class AssemblyStageEnvCfg(DirectRLEnvCfg):
    """A stage's environment: 240 Hz physics, actions at 15 Hz, as the stack records."""

    arm: ArmCfg = MISSING
    stage: StageCfg = MISSING
    #: The robot's wrist camera (observation ``wrist``, uint8 rgb), or none.
    camera: TiledCameraCfg | None = None
    decimation = 16
    episode_length_s = 20.0
    # A render after each reset, or a camera's first frame shows the scene before it.
    num_rerenders_on_reset = 1
    #: The arm's joint targets and the knuckle's, rad.
    action_space = 8
    #: Joint positions (arm, knuckle) and efforts (arm, knuckle), as the stack's recorder stores.
    observation_space = 16
    state_space = 0
    sim: SimulationCfg = SimulationCfg(
        dt=1 / 240,
        gravity=(0.0, 0.0, -9.81),
        physics=PhysxCfg(
            solver_type=1,
            max_position_iteration_count=192,
            max_velocity_iteration_count=1,
            bounce_threshold_velocity=0.2,
            friction_offset_threshold=0.01,
            friction_correlation_distance=0.00625,
            gpu_max_rigid_contact_count=2**23,
            gpu_max_rigid_patch_count=2**23,
            gpu_collision_stack_size=2**28,
            gpu_max_num_partitions=1,
        ),
    )
    # Physics parsed per environment: a replica keeps the first robot's anchor to the world.
    scene: InteractiveSceneCfg = InteractiveSceneCfg(
        num_envs=32, env_spacing=1.5, replicate_physics=False
    )


def _pose(T: np.ndarray) -> tuple[tuple[float, ...], tuple[float, ...]]:
    """Return a 4 x 4 pose as Isaac Lab's position and (x, y, z, w) quaternion."""
    quat = math_utils.quat_from_matrix(torch.as_tensor(T[:3, :3], dtype=torch.float32))
    return tuple(float(v) for v in T[:3, 3]), tuple(float(v) for v in quat)


def randomize_dome_light(
    env,
    env_ids: torch.Tensor | None,
    intensity_range: tuple[float, float],
    color_variation: float,
    light: str = 'light',
) -> None:
    """Give the scene's dome light a random intensity and a tint (every environment shares it)."""
    del env_ids
    prim = env.scene[light].prim
    prim.GetAttribute('inputs:intensity').Set(random.uniform(*intensity_range))
    tint = tuple(1.0 - random.uniform(0.0, color_variation) for _ in range(3))
    prim.GetAttribute('inputs:color').Set(tint)


@configclass
class AssemblyEventsCfg:
    """The stage's domain randomization terms, filled in for its part by add_stage_scene()."""


def stage_events(cfg: AssemblyStageEnvCfg, part: str, parts: list[str]) -> AssemblyEventsCfg:
    """Return the event terms that randomize a stage (Isaac Lab's, plus the dome light).

    Args:
        cfg: The stage's environment configuration.
        part: The stage's part.
        parts: Every moving part in the scene, the stage's included.
    """
    r = cfg.stage.randomization
    events = AssemblyEventsCfg()
    events.part_material = EventTermCfg(
        func=mdp.randomize_rigid_body_material,
        mode='startup',
        params={
            'asset_cfg': SceneEntityCfg(part),
            'static_friction_range': r.part_static_friction,
            'dynamic_friction_range': r.part_dynamic_friction,
            'restitution_range': (0.0, 0.0),
            'num_buckets': 64,
        },
    )
    events.pad_material = EventTermCfg(
        func=mdp.randomize_rigid_body_material,
        mode='startup',
        params={
            'asset_cfg': SceneEntityCfg('robot', body_names=cfg.arm.pad_bodies),
            'static_friction_range': r.pad_static_friction,
            'dynamic_friction_range': r.pad_dynamic_friction,
            'restitution_range': (0.0, 0.0),
            'num_buckets': 64,
        },
    )
    events.part_mass = EventTermCfg(
        func=mdp.randomize_rigid_body_mass,
        mode='startup',
        params={
            'asset_cfg': SceneEntityCfg(part),
            'mass_distribution_params': r.part_mass_scale,
            'operation': 'scale',
        },
    )
    events.arm_gains = EventTermCfg(
        func=mdp.randomize_actuator_gains,
        mode='reset',
        params={
            'asset_cfg': SceneEntityCfg('robot', joint_names=cfg.arm.arm_joints),
            'stiffness_distribution_params': r.arm_gain_scale,
            'damping_distribution_params': r.arm_gain_scale,
            'operation': 'scale',
        },
    )
    if cfg.camera is not None:
        # Seen by the camera only: the parts' colours, once a round.
        for name in parts:
            setattr(
                events,
                f'{name}_color',
                EventTermCfg(
                    func=mdp.randomize_visual_color,
                    mode='reset',
                    params={
                        'asset_cfg': SceneEntityCfg(name),
                        'colors': dict.fromkeys(('r', 'g', 'b'), r.part_color),
                        'event_name': f'{name}_color',
                    },
                ),
            )
    events.light = EventTermCfg(
        func=randomize_dome_light,
        mode='reset',
        params={
            'intensity_range': r.light_intensity,
            'color_variation': r.light_color_variation,
        },
    )
    return events


def stage_spec(task_dir: Path, stage: str) -> tuple[task_spec.Task, dict, int]:
    """Return the task, the stage's entry in task.yaml and its index among the stages.

    Raises:
        ValueError: If the task has no such stage.
    """
    spec = task_spec.load(task_dir)
    entries = yaml.safe_load((task_dir / 'task.yaml').read_text())['stages']
    names = [entry['name'] for entry in entries]
    if stage not in names:
        raise ValueError(f'{spec.name} has no stage {stage!r} (it has {names})')
    return spec, entries[names.index(stage)], names.index(stage)


def add_stage_scene(cfg: AssemblyStageEnvCfg) -> None:
    """Put the robot, a table and the stage's parts in the environment's scene config.

    The fixed parts become static colliders, the parts of earlier stages rigid bodies at their
    goals, the stage's part a rigid body (placed in the hand at each reset).
    """
    task_dir = Path(cfg.stage.task_dir)
    spec, entry, index = stage_spec(task_dir, cfg.stage.stage)
    files = task_usd.build(spec, USD_CACHE)
    scene = cfg.scene
    scene.robot = cfg.arm.robot.replace(prim_path='{ENV_REGEX_NS}/Robot')
    # The task's poses have the table's top at z 0 and the robot's base at the origin.
    scene.table = AssetBaseCfg(
        prim_path='{ENV_REGEX_NS}/Table',
        spawn=sim_utils.CuboidCfg(
            size=(0.9, 1.2, 0.04),
            collision_props=sim_utils.CollisionPropertiesCfg(),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.62, 0.48, 0.33)),
        ),
        init_state=AssetBaseCfg.InitialStateCfg(pos=(0.45, 0.0, -0.02)),
    )
    scene.light = AssetBaseCfg(
        prim_path='/World/Light',
        spawn=sim_utils.DomeLightCfg(intensity=1500.0, color=(0.9, 0.9, 0.9)),
    )
    for name, T in spec.fixed.items():
        if name not in files:
            continue
        pos, rot = _pose(T)
        setattr(
            scene,
            name,
            AssetBaseCfg(
                prim_path=f'{{ENV_REGEX_NS}}/{name}',
                spawn=sim_utils.UsdFileCfg(usd_path=str(files[name])),
                init_state=AssetBaseCfg.InitialStateCfg(pos=pos, rot=rot),
            ),
        )
    earlier = [part for _, part in spec.stages[:index]]
    for name in [*earlier, entry['part']]:
        pos, rot = _pose(spec.states['goal'][name])
        setattr(
            scene,
            name,
            RigidObjectCfg(
                prim_path=f'{{ENV_REGEX_NS}}/{name}',
                spawn=sim_utils.UsdFileCfg(usd_path=str(files[name])),
                init_state=RigidObjectCfg.InitialStateCfg(pos=pos, rot=rot),
            ),
        )
    if cfg.camera is not None:
        scene.wrist_camera = cfg.camera
    cfg.events = stage_events(cfg, entry['part'], [*earlier, entry['part']])


class AssemblyStageEnv(DirectRLEnv):
    """A stage of a contact task, its part in the hand above its mate (see the module).

    Args:
        cfg: The environment's configuration.
        render_mode: Gymnasium's render mode.
    """

    cfg: AssemblyStageEnvCfg

    def __init__(self, cfg: AssemblyStageEnvCfg, render_mode: str | None = None, **kwargs):
        add_stage_scene(cfg)
        spec, entry, index = stage_spec(Path(cfg.stage.task_dir), cfg.stage.stage)
        self.spec, self.entry = spec, entry
        self.part_name = entry['part']
        self.earlier = [part for _, part in spec.stages[:index]]
        super().__init__(cfg, render_mode, **kwargs)
        self.robot = self.scene['robot']
        self.part = self.scene[self.part_name]
        self._init_tensors()

    def _init_tensors(self) -> None:
        arm = self.cfg.arm
        robot = self.robot
        self.arm_ids = [robot.joint_names.index(name) for name in arm.arm_joints]
        self.gripper_ids = [robot.joint_names.index(name) for name in arm.gripper_mimic]
        self.gripper_mimic = torch.tensor(list(arm.gripper_mimic.values()), device=self.device)
        # The second finger: the first gripper joint after the knuckle with stops of its own (the
        # linkage's passive joints have none), and its multiple of the knuckle's angle.
        limits = robot.data.joint_pos_limits.torch[0, self.gripper_ids]
        stops = (limits.abs() < 1.0e6).all(-1).tolist()
        mimic = list(arm.gripper_mimic.values())
        second = next((i for i in range(1, len(stops)) if stops[i]), None)
        self.finger_pair = (
            None
            if second is None
            else (self.gripper_ids[0], self.gripper_ids[second], mimic[second] / mimic[0])
        )
        # Each passive linkage joint and the knuckle on its side (the one its name shares the
        # longest start with), and its multiple of that knuckle's angle.
        names = list(arm.gripper_mimic)
        knuckles = [0] if second is None else [0, second]
        linkage = [i for i in range(1, len(names)) if not stops[i]]
        side = [
            max(knuckles, key=lambda k, i=i: len(os.path.commonprefix([names[i], names[k]])))
            for i in linkage
        ]
        self.linkage_ids = [self.gripper_ids[i] for i in linkage]
        self.linkage_knuckle_ids = [self.gripper_ids[k] for k in side]
        self.linkage_ratio = torch.tensor(
            [mimic[i] / mimic[k] for i, k in zip(linkage, side, strict=True)], device=self.device
        )
        self.tcp_id = robot.body_names.index(arm.tcp_body)
        n = self.num_envs
        to = {'device': self.device, 'dtype': torch.float32}
        grasp = self.entry['grasp']
        # The TCP in the part's frame as the stage grasps it, and the part's goal in the world.
        in_part = task_spec.pose_matrix(grasp['xyz'], grasp.get('rpy', [0.0, 0.0, 0.0]))
        pos, rot = _pose(in_part)
        self.grasp_pos = torch.tensor(pos, **to).repeat(n, 1)
        self.grasp_quat = torch.tensor(rot, **to).repeat(n, 1)
        pos, rot = _pose(self.spec.states['goal'][self.part_name])
        self.goal_pos = torch.tensor(pos, **to).repeat(n, 1)
        self.goal_quat = torch.tensor(rot, **to).repeat(n, 1)
        # The approach in the world: the goal's frame takes the part's approach axis there.
        axis = torch.tensor(self.entry.get('approach_axis', [0.0, 0.0, 1.0]), **to).repeat(n, 1)
        self.approach = math_utils.quat_apply(self.goal_quat, axis)
        # Two directions across the approach, for searching about it.
        helper = torch.tensor([0.0, 0.0, 1.0], **to).repeat(n, 1)
        upright = (self.approach * helper).sum(-1, keepdim=True).abs() > 0.9
        helper = torch.where(upright, torch.tensor([1.0, 0.0, 0.0], **to), helper)
        across = torch.cross(self.approach, helper, dim=-1)
        self.across_u = torch.nn.functional.normalize(across, dim=-1)
        self.across_v = torch.cross(self.approach, self.across_u, dim=-1)
        # The part starts where the stack hands it over: back along its approach from its goal
        # to its guided insert's start, or for a twist or a screw to its approach.
        if self.entry.get('motion') == 'insert':
            self.start_back_m = float(self.entry['guide']['from_m'])
        else:
            self.start_back_m = float(self.entry['approach_m'])
        # A twist stage goes on turned back from its goal by the twist, then turns into it.
        self.twist_rad = float(np.radians(self.entry.get('twist_deg', 0.0)))
        # A screw is a twist of its turns: a right-hand thread runs in turning clockwise seen from
        # above, so about the approach, which points out of the mate.
        if screw := self.entry.get('screw'):
            self.twist_rad = -2.0 * np.pi * float(screw['turns'])
        #: How far a twisting part may be turned from its goal and count, rad: the twist's last
        #: tenth, where the stack's twist ends on its stop, or a thread's play (20 degrees).
        self.twist_tolerance_rad = min(0.1 * abs(self.twist_rad), np.radians(20.0))
        back = torch.full((n,), -self.twist_rad, **to)
        self.entry_quat = math_utils.quat_mul(
            math_utils.quat_from_angle_axis(back, self.approach), self.goal_quat
        )
        self.open_knuckle = arm.knuckle_for(float(grasp.get('width_m', 0.03)) + 0.01)
        self.joint_targets = torch.zeros((n, robot.num_joints), **to)
        #: The arm's joints its inverse kinematics holds in the null space, rad: the episode's
        #: start, and its seed while the start is found.
        self.posture = torch.zeros((n, len(self.arm_ids)), **to)
        self.actions = torch.zeros((n, self.cfg.action_space), **to)

    # Kinematics -------------------------------------------------------------------------------

    def tcp_pose(self) -> tuple[torch.Tensor, torch.Tensor]:
        """Return the TCP's position (env frame, m) and (x, y, z, w) orientation."""
        data = self.robot.data
        pos = data.body_pos_w.torch[:, self.tcp_id] - self.scene.env_origins
        return pos, data.body_quat_w.torch[:, self.tcp_id]

    def part_pose(self) -> tuple[torch.Tensor, torch.Tensor]:
        """Return the stage's part's position (env frame, m) and (x, y, z, w) orientation."""
        data = self.part.data
        return data.root_pos_w.torch - self.scene.env_origins, data.root_quat_w.torch

    def tcp_jacobian(self) -> torch.Tensor:
        """Return the TCP's geometric Jacobian over the arm's joints, (n, 6, arm joints)."""
        jacobian = self.robot.data.body_link_jacobian_w.torch
        # A floating base (an imported robot held by a joint to its prim) adds the root body and
        # six base columns first: both come from the shapes.
        base = jacobian.shape[-1] - self.robot.num_joints
        body = self.tcp_id - (self.robot.num_bodies - jacobian.shape[1])
        columns = [base + i for i in self.arm_ids]
        return jacobian[:, body, :, :][:, :, columns]

    def command_offset(self, command: torch.Tensor) -> torch.Tensor:
        """Return how far commanded arm joints put the TCP from where it is, (n, 6).

        To first order: metres along x, y, z then a rotation vector in radians, world axes. Under
        load (the arm's weight, a push on a part) the drives hold the arm off its command by this.
        """
        measured = self.robot.data.joint_pos.torch[:, self.arm_ids]
        lag = math_utils.wrap_to_pi(command - measured)
        return (self.tcp_jacobian() @ lag.unsqueeze(-1)).squeeze(-1)

    def command_tcp_pose(self, command: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
        """Return the TCP pose commanded arm joints give, to first order.

        Position in the env frame, m, and (x, y, z, w) orientation.
        """
        tcp_pos, tcp_quat = self.tcp_pose()
        offset = self.command_offset(command)
        turn = offset[:, 3:]
        angle = turn.norm(dim=-1)
        axis = turn / angle.clamp(min=1e-9).unsqueeze(-1)
        quat = math_utils.quat_mul(math_utils.quat_from_angle_axis(angle, axis), tcp_quat)
        return tcp_pos + offset[:, :3], quat

    def arm_step_toward(
        self,
        pos: torch.Tensor,
        quat: torch.Tensor,
        max_step_m: float,
        max_turn_rad: float,
        command: torch.Tensor | None = None,
    ) -> tuple[torch.Tensor, torch.Tensor]:
        """Return arm joint targets that move the TCP toward a pose by at most the given steps.

        One damped least squares step from the command, as the stack's guarded controller steps:
        what the drives give under load (the arm's weight, a push on a part) stays between the
        command and the arm instead of adding up in the command. In the arm's null space the
        joints move back toward ``posture``.

        Args:
            pos: The TCP's target position, env frame, m.
            quat: The TCP's target (x, y, z, w) orientation.
            max_step_m: Largest move of the commanded TCP in one step, m.
            max_turn_rad: Largest turn of the commanded TCP in one step, rad.
            command: The arm's commanded joints, rad; the measured ones when ``None``.

        Returns:
            The new commanded joints, rad, and how far the commanded TCP was from the target, m.
        """
        measured = self.robot.data.joint_pos.torch[:, self.arm_ids]
        if command is None:
            command = measured
        # A continuous joint's command is kept on the turn the joint reads.
        command = measured + math_utils.wrap_to_pi(command - measured)
        tcp_pos, tcp_quat = self.tcp_pose()
        pos_error, rot_error = math_utils.compute_pose_error(
            tcp_pos, tcp_quat, pos, quat, rot_error_type='axis_angle'
        )
        offset = self.command_offset(command)
        pos_error = pos_error - offset[:, :3]
        rot_error = rot_error - offset[:, 3:]
        off_m = pos_error.norm(dim=-1)
        pos_norm = off_m.unsqueeze(-1).clamp(min=1e-9)
        rot_norm = rot_error.norm(dim=-1, keepdim=True).clamp(min=1e-9)
        pos_error = pos_error * (max_step_m / pos_norm).clamp(max=1.0)
        rot_error = rot_error * (max_turn_rad / rot_norm).clamp(max=1.0)
        error = torch.cat((pos_error, rot_error), dim=-1).unsqueeze(-1)
        J = self.tcp_jacobian()
        Jt = J.transpose(1, 2)
        damping = 0.05**2 * torch.eye(6, device=self.device).unsqueeze(0)
        step = Jt @ torch.linalg.solve(J @ Jt + damping, error)
        # In the arm's null space its joints are held to the posture, as the stack's arm keeps its
        # shape (a 7-joint arm turns its tool on the wrist); the last joint, which rolls the tool,
        # is free. The null space is exact: the damped inverse's would hold the TCP back too.
        free = torch.linalg.svd(J).Vh[:, J.shape[1] :]
        null = free.transpose(1, 2) @ free
        back = math_utils.wrap_to_pi(self.posture - command)
        back[:, -1] = 0.0
        step = step + POSTURE_GAIN * null @ back.unsqueeze(-1)
        # No joint's command leads it further than the stack's guarded moves allow before they
        # fault: a blocked turn does not wind up.
        limit = self.cfg.arm.max_lead_rad
        lead = (command + step.squeeze(-1) - measured).clamp(-limit, limit)
        return measured + lead, off_m

    # The environment's steps ----------------------------------------------------------------

    def _pre_physics_step(self, actions: torch.Tensor) -> None:
        self.actions = torch.nan_to_num(actions.clone().to(self.device))
        arm = len(self.arm_ids)
        self.joint_targets[:, self.arm_ids] = self.actions[:, :arm]
        self.joint_targets[:, self.gripper_ids] = self.actions[:, arm, None] * self.gripper_mimic

    def _apply_action(self) -> None:
        self._send_targets()

    def _send_targets(self) -> None:
        """Send the joint targets to the drives, both fingers steered onto their mimic relation.

        The real 2F-85's fingers are one mechanism, the simulated ones two drives: as the stack's
        simulator does, each knuckle's target is moved by half their deviation from the relation,
        so a held part stays centred between the pads; the linkage follows the knuckles.
        """
        q = self.robot.data.joint_pos.torch
        targets = self.joint_targets.clone()
        if self.finger_pair is not None:
            lead, follow, multiplier = self.finger_pair
            deviation = q[:, follow] - multiplier * q[:, lead]
            targets[:, follow] -= deviation / 2.0
            targets[:, lead] += deviation / (2.0 * multiplier)
        # The linkage follows its knuckle where the knuckle is, as the real four-bar keeps the
        # pads parallel: driven to the command, a part that stops the knuckle short tilts the pads
        # and drops the fingertips below the part.
        targets[:, self.linkage_ids] = q[:, self.linkage_knuckle_ids] * self.linkage_ratio
        self.robot.set_joint_position_target_index(target=targets)

    def _get_observations(self) -> dict:
        data = self.robot.data
        ids = [*self.arm_ids, self.gripper_ids[0]]
        positions = data.joint_pos.torch[:, ids]
        # PhysX's measured joint forces, as the simulator publishes them to the stack, so the
        # datasets merge (applied_torque is only the drive's estimate).
        efforts = wp.to_torch(self.robot.root_view.get_dof_projected_joint_forces())[:, ids]
        observations = {'policy': torch.cat((positions, efforts), dim=-1)}
        if self.cfg.camera is not None:
            rgb = self.scene['wrist_camera'].data.output['rgb']
            observations['wrist'] = getattr(rgb, 'torch', rgb)[..., :3]
        return observations

    def _get_rewards(self) -> torch.Tensor:
        return self.seated().float()

    def _get_dones(self) -> tuple[torch.Tensor, torch.Tensor]:
        time_out = self.episode_length_buf >= self.max_episode_length - 1
        return torch.zeros_like(time_out), time_out

    def placed(self, tolerance_m: float = 0.0015) -> torch.Tensor:
        """Return which environments have the part at its goal's position, within metres."""
        pos, _ = self.part_pose()
        return (pos - self.goal_pos).norm(dim=-1) < tolerance_m

    def seated(self, tolerance_m: float = 0.0015) -> torch.Tensor:
        """Return which environments have the part at its goal: placed, and turned in if it twists.

        A twisting part counts within twist_tolerance_rad of its goal's turn.

        Args:
            tolerance_m: How far the part may be from its goal's position, m.
        """
        seated = self.placed(tolerance_m)
        if self.twist_rad:
            _, quat = self.part_pose()
            turn_rad = math_utils.quat_error_magnitude(quat, self.goal_quat)
            seated &= turn_rad < self.twist_tolerance_rad
        return seated

    # Resets -----------------------------------------------------------------------------------

    def step_physics(self) -> None:
        """Step the simulation once without an action (resets only: all environments step)."""
        self.scene.write_data_to_sim()
        self.sim.step(render=False)
        self.scene.update(dt=self.physics_dt)

    def _reset_idx(self, env_ids) -> None:
        super()._reset_idx(env_ids)
        cfg = self.cfg
        n = self.num_envs
        self.sim.physics_manager.set_gravity((0.0, 0.0, 0.0))
        # The parts of earlier stages at their goals.
        for name in self.earlier:
            asset = self.scene[name]
            pose = asset.data.default_root_pose.torch.clone()
            pose[:, :3] += self.scene.env_origins
            asset.write_root_pose_to_sim_index(root_pose=pose)
            asset.write_root_velocity_to_sim_index(
                root_velocity=torch.zeros((n, 6), device=self.device)
            )
            asset.reset()
        # The part's start: back along its approach from its goal, off it a little across and
        # about it.
        rand = lambda: 2.0 * torch.rand((n, 3), device=self.device) - 1.0  # noqa: E731
        back = self.start_back_m + cfg.stage.start_back_noise_m * torch.rand(
            (n, 1), device=self.device
        )
        offset = rand() * cfg.stage.start_xy_noise_m
        offset -= (offset * self.approach).sum(-1, keepdim=True) * self.approach
        start_pos = self.goal_pos + self.approach * back + offset
        yaw = rand()[:, :1].squeeze(-1) * cfg.stage.start_yaw_noise_rad
        start_quat = math_utils.quat_mul(
            math_utils.quat_from_angle_axis(yaw, self.approach), self.entry_quat
        )
        tcp_pos, tcp_quat = math_utils.combine_frame_transforms(
            start_pos, start_quat, self.grasp_pos, self.grasp_quat
        )
        # The last episode's part out of the fingers' way under the table while the arm moves.
        parked = self.part.data.default_root_pose.torch.clone()
        parked[:, :3] = self.scene.env_origins + torch.tensor([0.0, 0.0, -0.5], device=self.device)
        self.part.write_root_pose_to_sim_index(root_pose=parked)
        self.part.write_root_velocity_to_sim_index(
            root_velocity=torch.zeros((n, 6), device=self.device)
        )
        # The arm there by inverse kinematics, from its seed, the gripper open.
        joints = self.robot.data.default_joint_pos.torch.clone()
        seed = cfg.stage.ik_seed_joints or cfg.arm.ik_seed_joints
        joints[:, self.arm_ids] = torch.tensor(seed, device=self.device)
        joints[:, self.gripper_ids] = self.open_knuckle * self.gripper_mimic
        self.posture[:] = joints[:, self.arm_ids]
        self._write_joints(joints)
        for _ in range(60):
            joints[:, self.arm_ids], _ = self.arm_step_toward(tcp_pos, tcp_quat, 0.05, 0.3)
            self._write_joints(joints)
        self.posture[:] = joints[:, self.arm_ids]
        # The part in the hand where the grasp puts it, off it by the in-hand noise.
        part_in_tcp_quat = math_utils.quat_inv(self.grasp_quat)
        part_in_tcp_pos = -math_utils.quat_apply(part_in_tcp_quat, self.grasp_pos)
        part_pos, part_quat = math_utils.combine_frame_transforms(
            *self.tcp_pose(), part_in_tcp_pos, part_in_tcp_quat
        )
        part_pos = part_pos + rand() * cfg.stage.in_hand_noise_m
        pose = torch.cat((part_pos + self.scene.env_origins, part_quat), dim=-1)
        self.part.write_root_pose_to_sim_index(root_pose=pose)
        self.part.write_root_velocity_to_sim_index(
            root_velocity=torch.zeros((n, 6), device=self.device)
        )
        self.part.reset()
        # Close the fingers on it, the arm held where it is and the part kept in place as the tray
        # keeps it on a real pick (a free part is knocked over by the first finger to touch it),
        # then let gravity act.
        self.joint_targets[:] = joints
        self.joint_targets[:, self.gripper_ids] = cfg.arm.knuckle_closed * self.gripper_mimic
        still = torch.zeros((n, 6), device=self.device)
        for _ in range(60):
            self.part.write_root_pose_to_sim_index(root_pose=pose)
            self.part.write_root_velocity_to_sim_index(root_velocity=still)
            self._send_targets()
            self.step_physics()
        self.sim.physics_manager.set_gravity(tuple(cfg.sim.gravity))
        # The arm sags on its drives and the part settles in the fingers (0.1 s) before the
        # episode measures them.
        for _ in range(24):
            self._send_targets()
            self.step_physics()
        self.actions[:, : len(self.arm_ids)] = self.joint_targets[:, self.arm_ids]
        self.actions[:, len(self.arm_ids)] = cfg.arm.knuckle_closed

    def _write_joints(self, joints: torch.Tensor) -> None:
        """Put every environment's joints at positions, at rest, and step once to update."""
        self.robot.write_joint_position_to_sim_index(position=joints)
        self.robot.write_joint_velocity_to_sim_index(velocity=torch.zeros_like(joints))
        self.robot.set_joint_position_target_index(target=joints)
        self.robot.reset()
        self.step_physics()


class StageExpert:
    """A scripted expert for an insertion stage, computed for every environment at once.

    It aligns the part on its approach from its measured pose in the fingers (as the stack's
    skills measure it), slides it down the approach with the command never more than ``lead_m``
    past where the free arm would hold the part (the drives' stiffness bounds the force), searches
    in small circles across the approach when it stops short, turns a twisting part into its goal
    once it is on, then opens the fingers and backs off once the part is seated. It steps its
    command as the stack's guarded controller does.

    Args:
        env: The stage's environment.
        speed_m_s: Speed along the approach, m/s.
        lead_m: Furthest the target leads the TCP along the approach, m.
        search_m: Radius of the search circles, m.
        twist_rad_s: Rate a twisting part is turned at, rad/s.
    """

    #: The phases, in order.
    PHASES = ('align', 'insert', 'twist', 'release', 'retreat', 'done')
    ALIGN, INSERT, TWIST, RELEASE, RETREAT, DONE = range(len(PHASES))

    def __init__(
        self,
        env: AssemblyStageEnv,
        speed_m_s: float = 0.01,
        lead_m: float = 0.0006,
        search_m: float = 0.0005,
        twist_rad_s: float = 0.5,
    ) -> None:
        self.env = env
        self.speed_m_s = speed_m_s
        self.lead_m = lead_m
        self.search_m = search_m
        self.twist_rad_s = twist_rad_s
        n, device = env.num_envs, env.device
        self.phase = torch.zeros(n, dtype=torch.long, device=device)
        self.timer = torch.zeros(n, device=device)
        self.stall = torch.zeros(n, device=device)
        self.depth = torch.zeros(n, device=device)
        # How far along the approach the command holds the free arm beyond where it is (its sag), m.
        self.sag = torch.zeros(n, device=device)
        # The aim's shift across the approach that puts the part where it should be, m.
        self.correction = torch.zeros((n, 3), device=device)
        #: How close across the approach the part is aligned before the insert, m (the stage's).
        self.align_m = float(env.entry.get('guide', {}).get('align_m', 0.0003))
        self.in_part_pos = torch.zeros((n, 3), device=device)
        self.in_part_quat = torch.zeros((n, 4), device=device)
        self.knuckle = torch.full((n,), env.cfg.arm.knuckle_closed, device=device)
        # How far a twisting part has been turned from its entry, rad.
        self.turned = torch.zeros(n, device=device)

    def reset(self) -> None:
        """Start every environment's episode over: measure how each part sits in the fingers."""
        self.phase[:] = self.ALIGN
        self.timer[:] = 0.0
        self.stall[:] = 0.0
        self.turned[:] = 0.0
        self.sag[:] = 0.0
        self.correction[:] = 0.0
        self.knuckle[:] = self.env.cfg.arm.knuckle_closed
        part_pos, part_quat = self.env.part_pose()
        self.in_part_pos, self.in_part_quat = math_utils.subtract_frame_transforms(
            part_pos, part_quat, *self.env.tcp_pose()
        )
        self.depth = ((part_pos - self.env.goal_pos) * self.env.approach).sum(-1)
        self.start_depth = self.depth.clone()

    def act(self) -> torch.Tensor:
        """Return every environment's action: arm joint targets and the knuckle target."""
        env = self.env
        dt = env.step_dt
        self.timer += dt
        part_pos, _ = env.part_pose()
        tcp_pos, _ = env.tcp_pose()
        command = env.joint_targets[:, env.arm_ids]
        command_pos, command_quat = env.command_tcp_pose(command)
        height = ((part_pos - env.goal_pos) * env.approach).sum(-1)
        # Where the part should be: on its approach at the depth reached, circling when stalled.
        phase_angle = 6.0 * self.stall
        circle = self.search_m * torch.clamp(self.stall, max=1.0).unsqueeze(-1)
        across = (
            torch.cos(phase_angle).unsqueeze(-1) * env.across_u
            + torch.sin(phase_angle).unsqueeze(-1) * env.across_v
        )
        aligning = self.phase == self.ALIGN
        inserting = self.phase == self.INSERT
        twisting = self.phase == self.TWIST
        # Down the approach, never further than the lead past where the free arm would hold the
        # part, and pressing at most a millimetre past its seat.
        reach = height + self.sag - self.lead_m
        # The depth the arm has been following, against which the part's progress is judged.
        given = self.depth
        self.depth = torch.where(
            inserting | twisting,
            # Never back past where it started: a part that tilts or slips up in the fingers would
            # otherwise draw the command up after it, without end.
            torch.maximum(self.depth - self.speed_m_s * dt, reach)
            .clamp(-0.001, None)
            .minimum(self.start_depth),
            self.depth,
        )
        nominal = env.goal_pos + env.approach * self.depth.unsqueeze(-1)
        # While aligning, the misses across the approach seen on the part add up into the aim, as
        # the stack's guided insert aligns (the arm falls short the same way each time near here).
        miss = nominal - part_pos
        miss = miss - (miss * env.approach).sum(-1, keepdim=True) * env.approach
        correction = self.correction + 0.3 * miss
        correction = correction * (
            0.005 / correction.norm(dim=-1, keepdim=True).clamp(min=1e-9)
        ).clamp(max=1.0)
        self.correction = torch.where(aligning.unsqueeze(-1), correction, self.correction)
        want = nominal + self.correction + circle * across * inserting.unsqueeze(-1)
        # Turned back and forth about the approach while blocked, as far as the stage allows.
        sweep = env.cfg.stage.search_turn_rad * torch.clamp(self.stall, max=1.0)
        turn = sweep * torch.sin(3.0 * self.stall) * inserting
        # A twisting part turns from its entry into its goal at the twist rate, pressed on, until
        # it is seen there: the hand up to a quarter past the twist, where the part lags in the
        # fingers.
        twist = env.twist_rad
        _, part_quat = env.part_pose()
        to_goal = math_utils.quat_mul(env.goal_quat, math_utils.quat_inv(part_quat))
        short_rad = (math_utils.axis_angle_from_quat(to_goal) * env.approach).sum(-1) * np.sign(
            twist
        )
        # Whole turns are counted on the hand; only the last half turn closes on the part's angle,
        # which a quaternion knows within one turn.
        counting = self.turned.abs() < abs(twist) - np.pi
        rate = torch.where(counting | (short_rad > 0.0), self.twist_rad_s * dt, 0.0)
        turned = (self.turned.abs() + rate).clamp(max=1.25 * abs(twist)) * np.sign(twist)
        self.turned = torch.where(twisting, turned, self.turned)
        want_quat = math_utils.quat_mul(
            math_utils.quat_from_angle_axis(turn + self.turned, env.approach), env.entry_quat
        )
        target_pos, target_quat = math_utils.combine_frame_transforms(
            want, want_quat, self.in_part_pos, self.in_part_quat
        )
        # Backing off from the command along the fingers, away from the part, the fingers open:
        # not along the approach, which runs back out of a rail.
        retreating = self.phase == self.RETREAT
        fingers = torch.zeros_like(command_pos)
        fingers[:, 2] = 1.0
        back = -math_utils.quat_apply(command_quat, fingers)
        target_pos = torch.where(retreating.unsqueeze(-1), command_pos + back * 0.01, target_pos)
        target_quat = torch.where(retreating.unsqueeze(-1), command_quat, target_quat)
        joints, off_m = env.arm_step_toward(target_pos, target_quat, 0.004, 0.05, command)
        holding = (self.phase == self.RELEASE) | (self.phase == self.DONE)
        joints = torch.where(holding.unsqueeze(-1), command, joints)
        # Phase changes. The free arm's sag along the approach is taken as the insert starts.
        # Aligned, or given up on after 2 s as the stack gives up after its aligning moves.
        close = (miss.norm(dim=-1) < self.align_m) | (self.timer > 2.0)
        aligned = aligning & (off_m < 0.0004) & close
        sag = ((command_pos - tcp_pos) * env.approach).sum(-1)
        self.sag = torch.where(aligned, sag, self.sag)
        self.phase = torch.where(aligned, self.INSERT, self.phase)
        progress = height < given - self.sag + self.lead_m * 0.5
        self.stall = torch.where(
            inserting & ~progress, self.stall + dt, torch.zeros_like(self.stall)
        )
        seated = env.seated()
        # On its mate, or held up on it (a thread's start): the twist takes it in.
        start_twist = inserting & (env.placed() | (self.stall > 0.3)) & ~seated
        start_twist &= torch.tensor(bool(twist), device=env.device)
        self.phase = torch.where(start_twist, self.TWIST, self.phase)
        # A twisted part is let go within a degree of its goal, for the fingers' give as they open.
        turned_in = (short_rad.abs() < 0.0175) | (self.turned.abs() >= 1.25 * abs(twist))
        start_release = (inserting | twisting) & seated & (turned_in if twist else True)
        self.phase = torch.where(start_release, self.RELEASE, self.phase)
        self.timer = torch.where(start_release, torch.zeros_like(self.timer), self.timer)
        self.knuckle = torch.where(
            self.phase >= self.RELEASE,
            torch.full_like(self.knuckle, env.open_knuckle),
            self.knuckle,
        )
        released = (self.phase == self.RELEASE) & (self.timer > 0.6)
        self.phase = torch.where(released, self.RETREAT, self.phase)
        self.timer = torch.where(released, torch.zeros_like(self.timer), self.timer)
        backed = (self.phase == self.RETREAT) & (self.timer > 1.5)
        self.phase = torch.where(backed, self.DONE, self.phase)
        return torch.cat((joints, self.knuckle.unsqueeze(-1)), dim=-1)

    def done(self) -> torch.Tensor:
        """Return which environments' experts have finished (seated, released and backed off)."""
        return self.phase == self.DONE
