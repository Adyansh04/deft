"""Isaac Lab tasks for deft's robots, on the simulator's own robot descriptions and joint drives.

Isaac Lab's training and play scripts register them through
``--external_callback deft_lab.register`` (with ``/deft/lab`` on ``PYTHONPATH``). Python
because Isaac Lab is Python.
"""

from __future__ import annotations

import gymnasium as gym

#: The reach task: the tool to a pose over the table, as the stack's controllers move the arm.
REACH_TASK = 'Piper-Reach'
#: Force-guided peg insertion with the Kinova Gen3 and its 2F-85 (deft_lab.gen3_insertion).
GEN3_INSERT_TASK = 'Gen3-PegInsert'
#: Isaac Lab's FORGE peg insertion on its Franka, trained the same way: the Gen3's reference.
FRANKA_INSERT_TASK = 'Franka-Forge-PegInsert'
#: FORGE's rl_games settings for its peg insertion (Isaac Lab ships no RSL-RL ones).
FORGE_RL_GAMES = 'isaaclab_tasks.contrib.forge.agents:rl_games_ppo_cfg.yaml'


def register() -> None:
    """Register deft's tasks with gymnasium; a second call does nothing."""
    if REACH_TASK in gym.registry:
        return
    gym.register(
        id=REACH_TASK,
        entry_point='isaaclab.envs:ManagerBasedRLEnv',
        disable_env_checker=True,
        kwargs={
            'env_cfg_entry_point': 'deft_lab.reach_env_cfg:PiperReachEnvCfg',
            'rsl_rl_cfg_entry_point': 'deft_lab.agents:PiperReachPPORunnerCfg',
        },
    )
    gym.register(
        id=GEN3_INSERT_TASK,
        entry_point='deft_lab.gen3_insertion:Gen3ForgeEnv',
        disable_env_checker=True,
        kwargs={
            'env_cfg_entry_point': 'deft_lab.gen3_insertion:Gen3PegInsertCfg',
            'rsl_rl_cfg_entry_point': 'deft_lab.agents:Gen3InsertPPORunnerCfg',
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
            'rsl_rl_cfg_entry_point': 'deft_lab.agents:FrankaInsertPPORunnerCfg',
            'rl_games_cfg_entry_point': FORGE_RL_GAMES,
        },
    )
