"""RSL-RL PPO settings of deft's Isaac Lab tasks."""

from __future__ import annotations

from isaaclab.utils import configclass
from isaaclab_rl.rsl_rl import (
    RslRlMLPModelCfg,
    RslRlOnPolicyRunnerCfg,
    RslRlPpoAlgorithmCfg,
    RslRlRNNModelCfg,
)


@configclass
class PiperReachPPORunnerCfg(RslRlOnPolicyRunnerCfg):
    """PPO for the reach policy: a 256-128-64 MLP with normalised observations."""

    num_steps_per_env = 64
    max_iterations = 1000
    save_interval = 50
    experiment_name = 'piper_reach'
    obs_groups = {'actor': ['policy'], 'critic': ['policy']}
    actor = RslRlMLPModelCfg(
        hidden_dims=[256, 128, 64],
        activation='elu',
        obs_normalization=True,
        distribution_cfg=RslRlMLPModelCfg.GaussianDistributionCfg(init_std=1.0),
    )
    critic = RslRlMLPModelCfg(hidden_dims=[256, 128, 64], activation='elu', obs_normalization=True)
    algorithm = RslRlPpoAlgorithmCfg(
        value_loss_coef=1.0,
        use_clipped_value_loss=True,
        clip_param=0.2,
        entropy_coef=0.0,
        num_learning_epochs=8,
        num_mini_batches=8,
        learning_rate=5.0e-4,
        schedule='adaptive',
        gamma=0.99,
        lam=0.95,
        desired_kl=0.008,
        max_grad_norm=1.0,
    )


@configclass
class Gen3InsertPPORunnerCfg(RslRlOnPolicyRunnerCfg):
    """PPO for force-guided insertion, after FORGE's rl_games settings.

    A two-layer LSTM before a 512-128-64 MLP, as FORGE's (1024 wide there, 512 here for speed), so
    the policy can tell a contact from the force noise over several steps; the critic also sees the
    privileged state (the assets' true poses, the gains). Actions clipped to +-1 as FORGE's
    rl_games clips them (its actions are pose targets scaled to bounds, unbounded ones blew the
    physics up), and a fixed learning rate (adaptive, it climbed to 1e-2 in 4 iterations).
    """

    num_steps_per_env = 64
    max_iterations = 400
    save_interval = 25
    experiment_name = 'gen3_peg_insert'
    # FORGE resets every environment at once: no episodes started at random lengths.
    init_at_random_ep_len = False
    clip_actions = 1.0
    obs_groups = {'actor': ['policy'], 'critic': ['critic']}
    actor = RslRlRNNModelCfg(
        hidden_dims=[512, 128, 64],
        activation='elu',
        obs_normalization=True,
        rnn_type='lstm',
        rnn_hidden_dim=512,
        rnn_num_layers=2,
        distribution_cfg=RslRlMLPModelCfg.GaussianDistributionCfg(init_std=1.0),
    )
    critic = RslRlRNNModelCfg(
        hidden_dims=[512, 128, 64],
        activation='elu',
        obs_normalization=True,
        rnn_type='lstm',
        rnn_hidden_dim=512,
        rnn_num_layers=2,
    )
    algorithm = RslRlPpoAlgorithmCfg(
        value_loss_coef=2.0,
        use_clipped_value_loss=True,
        clip_param=0.2,
        entropy_coef=0.0,
        num_learning_epochs=4,
        num_mini_batches=16,
        learning_rate=1.0e-4,
        schedule='fixed',
        gamma=0.995,
        lam=0.95,
        desired_kl=0.008,
        max_grad_norm=1.0,
    )


@configclass
class FrankaInsertPPORunnerCfg(Gen3InsertPPORunnerCfg):
    """The same PPO for FORGE's own Franka task, the reference run."""

    experiment_name = 'franka_forge_peg_insert'
