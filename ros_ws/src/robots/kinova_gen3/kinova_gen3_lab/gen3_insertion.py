"""Force-guided peg-in-hole insertion with the Kinova Gen3 and its Robotiq 2F-85.

Isaac Lab's FORGE peg insertion (Noseworthy et al., "FORGE: Force-Guided Exploration for Robust
Contact-Rich Manipulation under Uncertainty", https://arxiv.org/abs/2408.04587; the task in
``isaaclab_tasks.contrib.forge``) on the Gen3 instead of the Franka. The policy sees the tool's
pose relative to a noisy estimate of the hole, the tool's velocities, the wrench at the gripper's
flange and the force limit it must keep under; it asks for tool pose targets relative to the hole,
which a task-space impedance controller follows with Kinova's joint torque limits (39 N m on
joints 1 to 4, 9 N m on 5 to 7). The wrench comes from a frame between the arm's flange and the
gripper, where Kortex reports its tool wrench estimate on the real arm.

The robot comes from the same URDF the simulator and MoveIt use (``kinova_gen3_description``,
expanded with ``hardware:=isaac`` to ``data/sim/kinova_gen3.urdf``): :func:`prepare_urdf` drops
the camera frames, adds the wrench frame and imports it with its fixed links kept, so ``tcp`` (the
point between the pads) is a body. The 2F-85's linkage joints are imported as plain joints, each
driven to where its URDF mimic puts it (PhysX's mimic constraints blew the reset up), as the
simulator drives them. Python because Isaac Lab is Python.
"""

from __future__ import annotations

import importlib.util
import xml.etree.ElementTree as ET
from pathlib import Path

import isaaclab.sim as sim_utils
import numpy as np
import torch
import yaml
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg
from isaaclab.utils import configclass
from isaaclab_physx.sim.schemas import (
    PhysxArticulationCfg,
    PhysxCollisionCfg,
    PhysxRigidBodyCfg,
)
from isaaclab_tasks.contrib.factory.factory_env_cfg import FactorySceneCfg
from isaaclab_tasks.contrib.factory.factory_tasks_cfg import RobotCfg
from isaaclab_tasks.contrib.forge.forge_env import ForgeEnv
from isaaclab_tasks.contrib.forge.forge_env_cfg import (
    ForgeCtrlCfg,
    ForgeObsRandCfg,
    ForgeTaskPegInsertCfg,
)
from isaaclab_tasks.contrib.forge.forge_tasks_cfg import ForgePegInsert

#: The repository, mounted at /deft in the simulator's image.
ROOT = Path(__file__).resolve().parents[5]
ROBOT = ROOT / 'ros_ws/src/robots/kinova_gen3'
#: The robot description as the simulator imports it (the dev container's xacro writes it).
SIM_URDF = ROOT / 'data/sim/kinova_gen3.urdf'
#: Robotiq's description, copied beside it (the simulator's image has no ROS packages).
ROBOTIQ = ROOT / 'data/sim/robotiq_description'
#: The URDF this task imports, and where its USD conversions go.
LAB_URDF = ROOT / 'data/lab/kinova_gen3_lab.urdf'
LAB_USD = ROOT / 'data/lab/usd'

ARM_JOINTS = [f'joint_{i}' for i in range(1, 8)]
#: The 2F-85's joints and how each follows the knuckle (the URDF's mimic multipliers).
GRIPPER_MIMIC = {
    'robotiq_85_left_knuckle_joint': 1.0,
    'robotiq_85_right_knuckle_joint': -1.0,
    'robotiq_85_left_inner_knuckle_joint': 1.0,
    'robotiq_85_right_inner_knuckle_joint': -1.0,
    'robotiq_85_left_finger_tip_joint': -1.0,
    'robotiq_85_right_finger_tip_joint': 1.0,
}
#: The knuckle fully closed, radians: the controller holds it there, so the drive's spring
#: squeezes whatever the fingers stop on.
KNUCKLE_CLOSED = 0.8
#: The tool 0.12 m over the hole's default spot (0.6, 0, 0.05), pointing down, closing along y;
#: joints 1, 3 and 5 at 0, pi and 0 keep the arm in the x-z plane. Also the null-space posture.
RESET_JOINTS = [0.0, 0.8601, 3.1416, -1.1788, 0.0, -1.1007, 1.5708]
#: Links that only carry frames for the cameras: not needed here, and massless.
CAMERA_LINKS = ('camera_link', 'camera_color_frame', 'camera_depth_frame')
#: The link whose incoming joint carries the wrench FORGE observes (the name it looks up).
WRENCH_LINK = 'force_sensor'


#: The packages the URDF's meshes come from, and where the simulator's image finds them.
PACKAGES = {
    'kinova_gen3_description': str(ROBOT / 'kinova_gen3_description'),
    'robotiq_description': str(ROBOTIQ),
}


def _sim_robot():
    """Return the simulator's URDF helpers (``sim/robot.py``), loaded by path."""
    spec = importlib.util.spec_from_file_location('deft_sim_robot', ROOT / 'sim' / 'robot.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def gripper_opening_table() -> tuple[np.ndarray, np.ndarray]:
    """Return the 2F-85's opening table from the robot's profile: knuckle angles (rad), gaps (m)."""
    profile = yaml.safe_load((ROBOT / 'kinova_gen3_bringup/config/robot.yaml').read_text())
    opening = profile['/**']['ros__parameters']['robot']['end_effector']['gripper']['opening']
    return np.asarray(opening['joint'], dtype=float), np.asarray(opening['width_m'], dtype=float)


def knuckle_for_opening(width_m: float) -> float:
    """Return the knuckle angle that opens the pads ``width_m`` apart, radians."""
    joint, width = gripper_opening_table()
    # The gap shrinks as the knuckle turns: interpolate on the reversed table.
    return float(np.interp(width_m, width[::-1], joint[::-1]))


def _inertial(link: ET.Element, mass_kg: float) -> None:
    inertial = ET.SubElement(link, 'inertial')
    ET.SubElement(inertial, 'origin', xyz='0 0 0', rpy='0 0 0')
    ET.SubElement(inertial, 'mass', value=str(mass_kg))
    ET.SubElement(
        inertial, 'inertia', ixx='1e-6', ixy='0', ixz='0', iyy='1e-6', iyz='0', izz='1e-6'
    )


def prepare_urdf(source: Path = SIM_URDF, target: Path = LAB_URDF) -> Path:
    """Write the URDF this task imports from the simulator's.

    It drops the camera frames, puts a ``force_sensor`` link between ``end_effector_link`` and the
    gripper, and gives the links without inertia (``world``, ``end_effector_link``, ``tcp``,
    ``force_sensor``) 10 g each, as the import keeps fixed links as bodies. ``world`` stays: fixed
    to it, the arm imports as a fixed-base articulation, which clones into every environment.

    Raises:
        FileNotFoundError: If the simulator's URDF has not been written yet.
    """
    root = ET.fromstring(_sim_robot().package_urls(source.read_text(), PACKAGES))
    drop = set(CAMERA_LINKS)
    for joint in list(root.findall('joint')):
        if joint.find('child').get('link') in drop:
            root.remove(joint)
    for link in list(root.findall('link')):
        if link.get('name') in drop:
            root.remove(link)
    for joint in root.findall('joint'):
        if joint.find('child').get('link') == 'robotiq_85_base_link':
            joint.find('parent').set('link', WRENCH_LINK)
    ET.SubElement(root, 'link', name=WRENCH_LINK)
    joint = ET.SubElement(root, 'joint', name=f'{WRENCH_LINK}_joint', type='fixed')
    ET.SubElement(joint, 'parent', link='end_effector_link')
    ET.SubElement(joint, 'child', link=WRENCH_LINK)
    ET.SubElement(joint, 'origin', xyz='0 0 0', rpy='0 0 0')
    for link in root.findall('link'):
        if link.find('inertial') is None:
            _inertial(link, 0.01)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(ET.tostring(root, encoding='unicode'))
    return target


GEN3_RIGID_PROPS = PhysxRigidBodyCfg(
    disable_gravity=True,
    max_depenetration_velocity=5.0,
    linear_damping=0.0,
    angular_damping=0.0,
    max_linear_velocity=1000.0,
    max_angular_velocity=3666.0,
    enable_gyroscopic_forces=True,
    solver_position_iteration_count=192,
    solver_velocity_iteration_count=1,
    max_contact_impulse=1e32,
)

GEN3_ROBOT = ArticulationCfg(
    prim_path='{ENV_REGEX_NS}/Robot',
    spawn=sim_utils.UrdfFileCfg(
        asset_path=str(LAB_URDF),
        usd_dir=str(LAB_USD),
        fix_base=True,
        merge_fixed_joints=False,
        convert_mimic_joints_to_normal_joints=True,
        ros_package_paths=[{'name': name, 'path': path} for name, path in PACKAGES.items()],
        joint_drive=None,
        activate_contact_sensors=True,
        rigid_props=GEN3_RIGID_PROPS,
        articulation_props=[
            PhysxArticulationCfg(
                enabled_self_collisions=False,
                solver_position_iteration_count=192,
                solver_velocity_iteration_count=1,
            )
        ],
        collision_props=PhysxCollisionCfg(contact_offset=0.005, rest_offset=0.0),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        joint_pos={**dict(zip(ARM_JOINTS, RESET_JOINTS, strict=True)), 'robotiq_85_.*': 0.0},
        pos=(0.0, 0.0, 0.0),
        rot=(0.0, 0.0, 0.0, 1.0),
    ),
    actuators={
        # Torque-controlled through the task-space impedance controller: no joint springs, the
        # efforts and speeds capped at Kinova's limits.
        'gen3_shoulder': ImplicitActuatorCfg(
            joint_names_expr=['joint_[1-4]'],
            stiffness=0.0,
            damping=0.0,
            friction=0.0,
            armature=0.0,
            joint_effort_limit=39.0,
            joint_velocity_limit=1.3963,
        ),
        'gen3_wrist': ImplicitActuatorCfg(
            joint_names_expr=['joint_[5-7]'],
            stiffness=0.0,
            damping=0.0,
            friction=0.0,
            armature=0.0,
            joint_effort_limit=9.0,
            joint_velocity_limit=1.2218,
        ),
        # Every joint of the linkage is driven to its mimic of the knuckle, and the springs make
        # the grip: 40 N m/rad on each knuckle about 0.08 rad short of closed on the 8 mm peg is
        # about 3 N m, some 50 N at each pad (Robotiq: 20 to 235 N).
        'robotiq': ImplicitActuatorCfg(
            joint_names_expr=['robotiq_85_.*'],
            stiffness=40.0,
            damping=1.0,
            friction=0.0,
            armature=0.0,
            joint_effort_limit=5.0,
            joint_velocity_limit=2.0,
        ),
    },
)


@configclass
class Gen3SceneCfg(FactorySceneCfg):
    """FORGE's scene with the Gen3 in the Franka's place."""

    robot = GEN3_ROBOT


@configclass
class Gen3CtrlCfg(ForgeCtrlCfg):
    """FORGE's controller on the Gen3: its reset pose and null-space posture."""

    reset_joints = RESET_JOINTS
    default_dof_pos_tensor = RESET_JOINTS


@configclass
class Gen3ObsRandCfg(ForgeObsRandCfg):
    """FORGE's observation noise, with a tool wrench estimated from joint torques.

    Kortex estimates the tool wrench from the actuators' torque sensors, not a wrist sensor: 2 N
    of noise (FORGE: 1 N for the Franka's wrist sensor).
    """

    ft_force = 2.0


@configclass
class Gen3PegInsert(ForgePegInsert):
    """The 8 mm peg in its hole, held by the 2F-85."""

    # The peg's top level with the top of the pads: tcp (the pads' centre) half a pad below it.
    robot_cfg: RobotCfg = RobotCfg(franka_fingerpad_length=0.019, friction=0.75)


@configclass
class Gen3PegInsertCfg(ForgeTaskPegInsertCfg):
    """FORGE's peg insertion with the Gen3 and its 2F-85."""

    task = Gen3PegInsert()
    ctrl: Gen3CtrlCfg = Gen3CtrlCfg()
    obs_rand: Gen3ObsRandCfg = Gen3ObsRandCfg()
    # Physics parsed per environment, not replicated from the first: the imported robot's joint to
    # the world anchors on the robot's own prim, and a replica keeps the first environment's anchor,
    # pinning every robot there.
    scene: Gen3SceneCfg = Gen3SceneCfg(
        num_envs=128, env_spacing=2.0, clone_in_fabric=False, replicate_physics=False
    )


class Gen3ForgeEnv(ForgeEnv):
    """FORGE's environment with the Franka's fingers and hand swapped for the Gen3's 2F-85.

    The Franka's fingertip frame becomes the Gen3's ``tcp`` body, its two finger joints the 2F-85's
    six, and a closed gripper the knuckle at :data:`KNUCKLE_CLOSED` with the others at their mimics.
    """

    def __init__(self, cfg: Gen3PegInsertCfg, render_mode: str | None = None, **kwargs):
        prepare_urdf()
        super().__init__(cfg, render_mode, **kwargs)

    def _init_tensors(self):
        # Factory looks up the Franka's finger bodies; tcp stands for all three (its Jacobian is
        # then the fingertip Jacobian Factory averages from the two fingers).
        names = self._robot.body_names
        self.ctrl_target_joint_pos = torch.zeros(
            (self.num_envs, self._robot.num_joints), device=self.device
        )
        self.ema_factor = self.cfg.ctrl.ema_factor
        self.dead_zone_thresholds = None
        self.fixed_pos_obs_frame = torch.zeros((self.num_envs, 3), device=self.device)
        self.init_fixed_pos_obs_noise = torch.zeros((self.num_envs, 3), device=self.device)
        self.fingertip_body_idx = names.index('tcp')
        self.left_finger_body_idx = self.right_finger_body_idx = self.fingertip_body_idx
        self.last_update_timestamp = 0.0
        self.prev_fingertip_pos = torch.zeros((self.num_envs, 3), device=self.device)
        self.prev_fingertip_quat = (
            torch.tensor([0.0, 0.0, 0.0, 1.0], device=self.device)
            .unsqueeze(0)
            .repeat(self.num_envs, 1)
        )
        self.prev_joint_pos = torch.zeros((self.num_envs, 7), device=self.device)
        self.ep_succeeded = torch.zeros((self.num_envs,), dtype=torch.long, device=self.device)
        self.ep_success_times = torch.zeros((self.num_envs,), dtype=torch.long, device=self.device)
        joints = self._robot.joint_names
        if joints[:7] != ARM_JOINTS:
            raise RuntimeError(f'The arm joints must come first, in order: {joints}')
        self.gripper_ids = [joints.index(name) for name in GRIPPER_MIMIC]
        self.gripper_mimic = torch.tensor(list(GRIPPER_MIMIC.values()), device=self.device)

    def _compute_intermediate_values(self, dt):
        super()._compute_intermediate_values(dt)
        # Factory slices a fixed base's Jacobian; a floating base's has the root body and 6 base
        # columns first. Taken from the Jacobian's shape, so either import works.
        jacobian = self._robot.data.body_link_jacobian_w.torch
        base = jacobian.shape[-1] - self._robot.num_joints
        body = self.fingertip_body_idx - (self._robot.num_bodies - jacobian.shape[1])
        self.fingertip_midpoint_jacobian = jacobian[:, body, 0:6, base : base + 7]
        self.left_finger_jacobian = self.right_finger_jacobian = self.fingertip_midpoint_jacobian
        self.arm_mass_matrix = self._robot.data.mass_matrix.torch[
            :, base : base + 7, base : base + 7
        ]

    def _get_observations(self):
        # A NaN state (rare, see generate_ctrl_signals) must not reach the policy; the next reset,
        # which writes every environment's state, clears it. Counted in the log as nan_obs.
        obs = super()._get_observations()
        bad = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        for value in obs.values():
            bad |= ~torch.isfinite(value).all(dim=-1)
        self.extras.setdefault('log', {})['nan_obs'] = bad.float().sum()
        return {
            key: torch.nan_to_num(value, nan=0.0, posinf=0.0, neginf=0.0)
            for key, value in obs.items()
        }

    def _get_rewards(self):
        # Factory's action penalty is one norm over every environment's actions, scaled by 0: a NaN
        # action in one environment (its state went NaN) makes every environment's reward NaN.
        self.actions = torch.nan_to_num(self.actions, nan=0.0, posinf=0.0, neginf=0.0)
        self.prev_actions = torch.nan_to_num(self.prev_actions, nan=0.0, posinf=0.0, neginf=0.0)
        return torch.nan_to_num(super()._get_rewards(), nan=0.0, posinf=0.0, neginf=0.0)

    def _gripper_pose(self, knuckle_rad: float) -> torch.Tensor:
        return knuckle_rad * self.gripper_mimic

    def _set_franka_to_default_pose(self, joints, env_ids):
        """Put the Gen3 at its reset pose with the gripper open to 1.25 times the peg's width."""
        del joints  # Factory's retry passes the Franka's joints: the Gen3 has its own.
        opening = self.cfg_task.held_asset_cfg.diameter * 1.25
        joint_pos = self._robot.data.default_joint_pos.torch[env_ids]
        joint_pos[:, :7] = torch.tensor(self.cfg.ctrl.reset_joints, device=self.device)[None, :]
        joint_pos[:, self.gripper_ids] = self._gripper_pose(knuckle_for_opening(opening))
        joint_vel = torch.zeros_like(joint_pos)
        joint_effort = torch.zeros_like(joint_pos)
        self.ctrl_target_joint_pos[env_ids, :] = joint_pos
        self._robot.set_joint_position_target_index(
            target=self.ctrl_target_joint_pos[env_ids], env_ids=env_ids
        )
        self._robot.write_joint_position_to_sim_index(position=joint_pos, env_ids=env_ids)
        self._robot.write_joint_velocity_to_sim_index(velocity=joint_vel, env_ids=env_ids)
        self._robot.reset()
        self._robot.set_joint_effort_target_index(target=joint_effort, env_ids=env_ids)
        self.step_sim_no_action()

    def generate_ctrl_signals(
        self,
        ctrl_target_fingertip_midpoint_pos,
        ctrl_target_fingertip_midpoint_quat,
        ctrl_target_gripper_dof_pos,
    ):
        """Factory's arm torques, with the 2F-85 held closed (Factory only ever closes it)."""
        super().generate_ctrl_signals(
            ctrl_target_fingertip_midpoint_pos,
            ctrl_target_fingertip_midpoint_quat,
            ctrl_target_gripper_dof_pos,
        )
        self.ctrl_target_joint_pos[:, self.gripper_ids] = self._gripper_pose(KNUCKLE_CLOSED)
        self.joint_torque[:, 7:] = 0.0
        # Rarely (about once in 1e5 steps) a state turns NaN; its torques must not spread it.
        self.joint_torque = torch.nan_to_num(self.joint_torque, nan=0.0, posinf=0.0, neginf=0.0)
        self._robot.set_joint_position_target_index(target=self.ctrl_target_joint_pos)
        self._robot.set_joint_effort_target_index(target=self.joint_torque)
