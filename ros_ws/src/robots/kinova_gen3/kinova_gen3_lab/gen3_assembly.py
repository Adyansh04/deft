"""The Kinova Gen3's stages of the gearbox task as vectorized environments (deft_lab.assembly).

The Gen3 and its Robotiq 2F-85 come from the same URDF as in gen3_insertion.py, under joint
position drives with the gains the simulator gives them (kinova_gen3_bringup's sim.yaml), so the
expert's joint targets move the arm as the stack's controllers do in Isaac Sim. Python because
Isaac Lab is Python.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET

import isaaclab.sim as sim_utils
from deft_lab.assembly import ArmCfg, AssemblyStageEnv, AssemblyStageEnvCfg, StageCfg
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.sensors import TiledCameraCfg
from isaaclab.utils import configclass

from .gen3_insertion import (
    ARM_JOINTS,
    GEN3_ROBOT,
    GRIPPER_MIMIC,
    KNUCKLE_CLOSED,
    ROBOT,
    ROOT,
    gripper_opening_table,
    prepare_urdf,
)


def srdf_state(name: str) -> list[float]:
    """Return the arm's joints in one of the stack's named poses (the MoveIt config's SRDF), rad.

    Raises:
        ValueError: If the SRDF has no such state.
    """
    srdf = ROBOT / 'kinova_gen3_moveit_config' / 'config' / 'kinova_gen3.srdf'
    for state in ET.parse(srdf).getroot().iter('group_state'):
        if state.get('name') == name:
            values = {j.get('name'): float(j.get('value')) for j in state.iter('joint')}
            return [values[joint] for joint in ARM_JOINTS]
    raise ValueError(f'{srdf} has no state {name!r}')


#: The gearbox stages that insert a part straight along its approach.
GEARBOX_INSERT_STAGES = ('shaft', 'gear_a', 'gear_b', 'slider')

_KNUCKLES = 'robotiq_85_(left|right)_knuckle_joint'
_LINKAGE = 'robotiq_85_(left|right)_(inner_knuckle|finger_tip)_joint'

#: The Gen3 under sim.yaml's position drives: N m/rad and N m s/rad, Kinova's torque and speed
#: limits; the knuckles soft (their spring is the grip), the linkage stiff on its mimics. Its links
#: weigh, as in the stack's simulator, so the joints measure their load.
GEN3_POSITION_ROBOT = GEN3_ROBOT.replace(
    spawn=GEN3_ROBOT.spawn.replace(
        rigid_props=GEN3_ROBOT.spawn.rigid_props.replace(disable_gravity=False)
    ),
    actuators={
        'gen3_shoulder': ImplicitActuatorCfg(
            joint_names_expr=['joint_[1-4]'],
            stiffness=10000.0,
            damping=100.0,
            joint_effort_limit=39.0,
            joint_velocity_limit=1.3963,
        ),
        'gen3_wrist': ImplicitActuatorCfg(
            joint_names_expr=['joint_[5-7]'],
            stiffness=3000.0,
            damping=30.0,
            joint_effort_limit=9.0,
            joint_velocity_limit=1.2218,
        ),
        'robotiq_knuckles': ImplicitActuatorCfg(
            joint_names_expr=[_KNUCKLES],
            stiffness=5.0,
            damping=1.0,
            joint_effort_limit=5.0,
            joint_velocity_limit=2.0,
        ),
        'robotiq_linkage': ImplicitActuatorCfg(
            joint_names_expr=[_LINKAGE],
            stiffness=500.0,
            damping=5.0,
            joint_effort_limit=50.0,
            joint_velocity_limit=2.0,
        ),
    },
)

_OPENING_KNUCKLE, _OPENING_WIDTH = gripper_opening_table()

GEN3_ARM = ArmCfg(
    robot=GEN3_POSITION_ROBOT,
    arm_joints=ARM_JOINTS,
    tcp_body='tcp',
    gripper_mimic=GRIPPER_MIMIC,
    knuckle_closed=KNUCKLE_CLOSED,
    opening_knuckle_rad=[float(v) for v in _OPENING_KNUCKLE],
    opening_width_m=[float(v) for v in _OPENING_WIDTH],
    # From the stack's ready pose, so the arm takes the stack's elbow among the 7-joint arm's
    # solutions and its joints read as in the stack's recordings.
    ik_seed_joints=srdf_state('ready'),
    pad_bodies=['robotiq_85_(left|right)_finger_tip_link'],
)


#: The link the vision module sits on, where the URDF importer nests it: each link under its parent.
GEN3_CAMERA_LINK = (
    '{ENV_REGEX_NS}/Robot/Geometry/world/base_link/shoulder_link/half_arm_1_link/half_arm_2_link/'
    'forearm_link/spherical_wrist_1_link/spherical_wrist_2_link/bracelet_link/end_effector_link'
)

#: The vision module's colour camera where the URDF puts camera_color_frame (an optical frame,
#: on end_effector_link turned half a turn about z), at the stack's recorded 640 x 360: Kinova's
#: 68.7 degree diagonal at 1280 x 720 is fx 1074.3 px, so 537.15 px here (17.588 mm over 20.955).
GEN3_WRIST_CAMERA = TiledCameraCfg(
    prim_path=f'{GEN3_CAMERA_LINK}/wrist_camera',
    offset=TiledCameraCfg.OffsetCfg(
        pos=(0.0, 0.05639, -0.00305), rot=(0.0, 0.0, 1.0, 0.0), convention='ros'
    ),
    data_types=['rgb'],
    spawn=sim_utils.PinholeCameraCfg(
        focal_length=17.588, horizontal_aperture=20.955, clipping_range=(0.05, 10.0)
    ),
    width=640,
    height=360,
)


#: The stack's arm where it hands each stage's part over (the carry's end), rad, measured from its
#: recordings (Adyansh/gen3-gearbox-<stage>, 4 Dec 2026; the nut's joint 7 within a turn): the
#: lab's inverse kinematics starts there and keeps that shape, as the stack's arm does.
STACK_HANDOVER_JOINTS = {
    'shaft': [-0.130, 0.701, -0.367, 1.734, 0.320, 0.788, -0.644],
    'gear_a': [-0.400, 0.664, 0.004, 1.717, -0.012, 0.765, -1.975],
    'gear_b': [-0.338, 0.734, -0.027, 1.576, 0.019, 0.841, -1.805],
    'nut': [-0.863, 0.917, 0.929, 1.614, -0.821, 1.052, 1.634],
    'cap': [-0.362, 0.616, -0.019, 1.728, 0.000, 0.823, -1.918],
    'slider': [-0.013, 0.938, -0.360, 1.296, 0.335, 0.998, -0.426],
}


@configclass
class Gen3GearboxShaftCfg(AssemblyStageEnvCfg):
    """The shaft into the base's hex socket."""

    arm = GEN3_ARM
    camera = GEN3_WRIST_CAMERA
    stage = StageCfg(
        task_dir=str(ROOT / 'tasks' / 'gearbox'),
        stage='shaft',
        ik_seed_joints=STACK_HANDOVER_JOINTS['shaft'],
    )


@configclass
class Gen3GearboxGearACfg(Gen3GearboxShaftCfg):
    """Gear A onto the shaft's journal, its keyed bore over the lugs."""

    stage = StageCfg(
        task_dir=str(ROOT / 'tasks' / 'gearbox'),
        stage='gear_a',
        ik_seed_joints=STACK_HANDOVER_JOINTS['gear_a'],
    )


@configclass
class Gen3GearboxGearBCfg(Gen3GearboxShaftCfg):
    """Gear B onto the post, turned back and forth to find gear A's teeth."""

    stage = StageCfg(
        task_dir=str(ROOT / 'tasks' / 'gearbox'),
        stage='gear_b',
        ik_seed_joints=STACK_HANDOVER_JOINTS['gear_b'],
        search_turn_rad=0.13,
    )


@configclass
class Gen3GearboxNutCfg(Gen3GearboxShaftCfg):
    """The nut onto the threaded post, screwed down its 3.75 turns to gear B's hub."""

    stage = StageCfg(
        task_dir=str(ROOT / 'tasks' / 'gearbox'),
        stage='nut',
        ik_seed_joints=STACK_HANDOVER_JOINTS['nut'],
    )
    # 3.75 turns at the expert's 0.5 rad/s take some 47 s.
    episode_length_s = 70.0


@configclass
class Gen3GearboxCapCfg(Gen3GearboxShaftCfg):
    """The cap onto gear A's hub, then turned 45 degrees to lock on the shaft."""

    stage = StageCfg(
        task_dir=str(ROOT / 'tasks' / 'gearbox'),
        stage='cap',
        ik_seed_joints=STACK_HANDOVER_JOINTS['cap'],
    )


@configclass
class Gen3GearboxSliderCfg(Gen3GearboxShaftCfg):
    """The cover into the base's dovetail rail, from the stack's handover 85 mm out, to its stop."""

    stage = StageCfg(
        task_dir=str(ROOT / 'tasks' / 'gearbox'),
        stage='slider',
        ik_seed_joints=STACK_HANDOVER_JOINTS['slider'],
    )
    # The cover slides some 80 mm along the rail against its friction, at about 4 mm/s.
    episode_length_s = 40.0


class Gen3AssemblyStageEnv(AssemblyStageEnv):
    """A gearbox stage on the Gen3: writes the URDF it imports first."""

    def __init__(self, cfg: AssemblyStageEnvCfg, render_mode: str | None = None, **kwargs):
        prepare_urdf()
        super().__init__(cfg, render_mode, **kwargs)
