"""Runs a trained policy in a contact task's stage and reports how many episodes it finishes.

The policy answers from policy_server.py, in LeRobot's environment, over a local socket: every
environment's actions at once, each step. An episode succeeds when the part is seated as the
policy opens the gripper and still seated when the round ends. On the Kinova Gen3, in the sim
image with /deft/lab and the robot's folder on PYTHONPATH, the server already running:

    /isaaclab/isaaclab.sh -p /deft/lab/eval_policy.py --task Gen3-Gearbox-Shaft --num_envs 16 \\
        --rounds 2 --register kinova_gen3_lab.register

Python because Isaac Lab is Python.
"""

from __future__ import annotations

import argparse
import importlib
import socket

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
parser.add_argument('--task', required=True, help="The stage's registered task")
parser.add_argument('--num_envs', type=int, default=16, help='Environments run at once')
parser.add_argument('--rounds', type=int, default=2, help='Episodes of every environment')
parser.add_argument('--register', required=True, help='module.function that registers the task')
parser.add_argument('--port', type=int, default=5591, help="The policy server's local port")
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
# The policy sees the wrist camera; the scene's camera is added when the task is made.
args.enable_cameras = True
app = AppLauncher(args).app

import gymnasium as gym  # noqa: E402  (after the app starts)
import numpy as np  # noqa: E402
import policy_link  # noqa: E402
import torch  # noqa: E402
from isaaclab_tasks.utils import parse_env_cfg  # noqa: E402

#: The arm's joints lead the state and the action (the knuckle follows them).
ARM = 7


def main() -> None:
    """Run the rounds with the policy in the loop and print what each achieved."""
    module, function = args.register.rsplit('.', 1)
    getattr(importlib.import_module(module), function)()
    cfg = parse_env_cfg(args.task, device=args.device, num_envs=args.num_envs)
    env = gym.make(args.task, cfg=cfg).unwrapped
    n = env.num_envs
    # One step short of the time limit, where every environment would reset on its own.
    steps = int(env.max_episode_length) - 2
    succeeded = 0
    with socket.create_connection(('127.0.0.1', args.port)) as server:
        for round_index in range(args.rounds):
            obs, _ = env.reset()
            state = obs['policy'].cpu().numpy()
            # PhysX keeps a joint without limits within a turn; the datasets count its turns.
            turns = np.zeros((n, ARM), dtype=np.float32)
            previous = state[:, :ARM].copy()
            # The knuckle as it holds the part: the datasets' gripper action is its measured
            # opening, so the policy keeps it near here until it lets go.
            held = state[:, ARM].copy()
            let_go = np.full(n, -1)
            seated_at_let_go = np.zeros(n, dtype=bool)
            ever_seated = np.zeros(n, dtype=bool)
            for step in range(steps):
                state = obs['policy'].cpu().numpy()
                jump = state[:, :ARM] - previous
                turns -= 2.0 * np.pi * np.round(jump / (2.0 * np.pi))
                previous = state[:, :ARM].copy()
                state[:, :ARM] += turns
                policy_link.send(
                    server,
                    {
                        'observation.state': state,
                        'observation.images.wrist': obs['wrist'].cpu().numpy(),
                        'reset': np.array(step == 0),
                    },
                )
                reply = policy_link.receive(server)
                if reply is None or 'error' in reply:
                    reason = 'closed' if reply is None else str(reply['error'])
                    raise RuntimeError(f'The policy server failed: {reason}')
                action = reply['action'].copy()
                action[:, :ARM] -= turns
                # Held closed while the policy keeps the opening nearer the held part's than the
                # open one: the drive then holds the knuckle closed and its spring grips, as on the
                # stack's grasp.
                closing = action[:, ARM] > 0.5 * (held + env.open_knuckle)
                action[:, ARM] = np.where(closing, env.cfg.arm.knuckle_closed, env.open_knuckle)
                obs, *_ = env.step(torch.as_tensor(action, device=env.device))
                seated = env.seated().cpu().numpy()
                ever_seated |= seated
                now = (let_go < 0) & ~closing
                let_go[now] = step
                seated_at_let_go[now] = seated[now]
            success = seated_at_let_go & env.seated().cpu().numpy()
            succeeded += int(success.sum())
            print(
                f'Round {round_index}: {int(success.sum())} of {n} seated, let go and still seated '
                f'({int(ever_seated.sum())} ever seated, {int((let_go >= 0).sum())} let go, '
                f'{int(seated_at_let_go.sum())} seated as they let go); '
                f'{steps * env.step_dt:.1f} s simulated',
                flush=True,
            )
    print(f'{succeeded} of {n * args.rounds} episodes succeeded', flush=True)
    env.close()


if __name__ == '__main__':
    main()
    app.close()
