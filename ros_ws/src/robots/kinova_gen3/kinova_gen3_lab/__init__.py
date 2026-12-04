"""The Kinova Gen3's Isaac Lab tasks, on the same URDF the stack and the simulator use.

Isaac Lab's scripts register them through ``--external_callback kinova_gen3_lab.register``, with
``/deft/lab`` and ``/deft/ros_ws/src/robots/kinova_gen3`` on ``PYTHONPATH``. Python because Isaac
Lab is Python.
"""

from __future__ import annotations

import gymnasium as gym

#: Force-guided peg insertion with the Kinova Gen3 and its 2F-85 (deft_lab.gen3_insertion).
GEN3_INSERT_TASK = 'Gen3-PegInsert'
#: Isaac Lab's FORGE peg insertion on its Franka, trained the same way: the Gen3's reference.
FRANKA_INSERT_TASK = 'Franka-Forge-PegInsert'
#: The gearbox's insertion stages with their part in the hand (deft_lab.assembly), by task id.
GEARBOX_TASKS = {
    'Gen3-Gearbox-Shaft': 'Gen3GearboxShaftCfg',
    'Gen3-Gearbox-GearA': 'Gen3GearboxGearACfg',
    'Gen3-Gearbox-GearB': 'Gen3GearboxGearBCfg',
    'Gen3-Gearbox-Nut': 'Gen3GearboxNutCfg',
    'Gen3-Gearbox-Cap': 'Gen3GearboxCapCfg',
    'Gen3-Gearbox-Slider': 'Gen3GearboxSliderCfg',
}
#: FORGE's rl_games settings for its peg insertion (Isaac Lab ships no RSL-RL ones).
FORGE_RL_GAMES = 'isaaclab_tasks.contrib.forge.agents:rl_games_ppo_cfg.yaml'


def register() -> None:
    """Register the Gen3's tasks with gymnasium; a second call does nothing."""
    if GEN3_INSERT_TASK in gym.registry:
        return
    for task_id, cfg in GEARBOX_TASKS.items():
        gym.register(
            id=task_id,
            entry_point='kinova_gen3_lab.gen3_assembly:Gen3AssemblyStageEnv',
            disable_env_checker=True,
            kwargs={'env_cfg_entry_point': f'kinova_gen3_lab.gen3_assembly:{cfg}'},
        )
    gym.register(
        id=GEN3_INSERT_TASK,
        entry_point='kinova_gen3_lab.gen3_insertion:Gen3ForgeEnv',
        disable_env_checker=True,
        kwargs={
            'env_cfg_entry_point': 'kinova_gen3_lab.gen3_insertion:Gen3PegInsertCfg',
            'rsl_rl_cfg_entry_point': 'kinova_gen3_lab.agents:Gen3InsertPPORunnerCfg',
            # FORGE's own trainer and settings.
            'rl_games_cfg_entry_point': FORGE_RL_GAMES,
        },
    )
    gym.register(
        id=FRANKA_INSERT_TASK,
        entry_point='isaaclab_tasks.contrib.forge.forge_env:ForgeEnv',
        disable_env_checker=True,
        kwargs={
            'env_cfg_entry_point': (
                'isaaclab_tasks.contrib.forge.forge_env_cfg:ForgeTaskPegInsertCfg'
            ),
            'rsl_rl_cfg_entry_point': 'kinova_gen3_lab.agents:FrankaInsertPPORunnerCfg',
            'rl_games_cfg_entry_point': FORGE_RL_GAMES,
        },
    )
