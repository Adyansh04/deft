"""Runs a contact task's stage with its scripted expert in many environments at once.

Prints, for each round of every environment, how many seated their part and how long the round
took in simulated and wall time, then the successful episodes a wall hour. With ``--record`` each
successful episode is written as a compressed numpy file (``state``, ``action`` and the ``wrist``
camera's uint8 frames, a row a step, and ``task``): episodes_to_lerobot.py turns them into a
LeRobot dataset like the stack's. On the Kinova Gen3, in the sim image with /deft/lab and the
robot's folder on PYTHONPATH:

    /isaaclab/isaaclab.sh -p /deft/lab/run_stage_expert.py --task Gen3-Gearbox-Shaft \\
        --num_envs 32 --rounds 3 \\
        --register kinova_gen3_lab.register --record /deft/data/lab/episodes/shaft \\
        --text "Insert the shaft into the hex socket of the base"

Python because Isaac Lab is Python.
"""

from __future__ import annotations

import argparse
import importlib
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
parser.add_argument('--task', required=True, help="The stage's registered task")
parser.add_argument('--num_envs', type=int, default=32, help='Environments run at once')
parser.add_argument('--rounds', type=int, default=3, help='Episodes of every environment')
parser.add_argument('--register', required=True, help='module.function that registers the task')
parser.add_argument('--no_camera', action='store_true', help='Run without the wrist camera')
parser.add_argument('--record', type=Path, help='Directory for the successful episodes')
parser.add_argument('--text', default='', help="The episodes' task text, for the dataset")
parser.add_argument(
    '--seed', type=int, help='Random seed; without one, torch draws the same numbers in every run'
)
parser.add_argument(
    '--overview', type=Path, help='Directory for a clip of every environment (frames as numpy)'
)
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
# The scene's camera is added when the task is made, after the launcher scans for cameras.
args.enable_cameras = not args.no_camera or args.overview is not None
app = AppLauncher(args).app

import gymnasium as gym  # noqa: E402  (after the app starts)
import numpy as np  # noqa: E402
import torch  # noqa: E402
from deft_lab.assembly import StageExpert  # noqa: E402
from isaaclab_tasks.utils import parse_env_cfg  # noqa: E402
from isaaclab_visualizers.kit import KitVisualizerCfg  # noqa: E402


def save(path: Path, state: np.ndarray, action: np.ndarray, wrist: np.ndarray | None) -> None:
    """Write one episode's frames as a compressed numpy file."""
    frames = {'state': state, 'action': action, 'task': np.array(args.text)}
    if wrist is not None:
        frames['wrist'] = wrist
    np.savez_compressed(path, **frames)


def main() -> None:
    """Run the rounds, print what each achieved and record the successful episodes."""
    module, function = args.register.rsplit('.', 1)
    getattr(importlib.import_module(module), function)()
    cfg = parse_env_cfg(args.task, device=args.device, num_envs=args.num_envs)
    cfg.seed = args.seed
    if args.no_camera:
        cfg.camera = None
    if args.overview:
        # The Kit viewport without a window: one camera over every environment.
        cfg.sim.visualizer_cfgs = [
            KitVisualizerCfg(headless=True, window_width=1280, window_height=720)
        ]
    env = gym.make(args.task, cfg=cfg).unwrapped
    overview, viewer = [], None
    if args.overview:
        viewer = next(v for v in env.sim.visualizers if hasattr(v, 'render_rgb_array'))
        # From outside one corner of the grid along its diagonal: near arms large, the rest behind.
        low, high = env.scene.env_origins.min(0).values, env.scene.env_origins.max(0).values
        eye = low + torch.tensor([-1.5, -1.5, 2.5], device=env.device)
        target = low + 0.35 * (high - low) + torch.tensor([0.0, 0.0, 0.2], device=env.device)
        viewer.set_camera_view(eye.tolist(), target.tolist())
    expert = StageExpert(env)
    n = env.num_envs
    steps_max = int(env.max_episode_length) + 1
    if args.record:
        args.record.mkdir(parents=True, exist_ok=True)
    writer = ThreadPoolExecutor(max_workers=8)
    total, seated_total, wall_total, written = 0, 0, 0.0, 0
    for round_index in range(args.rounds):
        obs, _ = env.reset()
        expert.reset()
        states = np.zeros((steps_max, n, env.cfg.observation_space), dtype=np.float32)
        actions = np.zeros((steps_max, n, env.cfg.action_space), dtype=np.float32)
        camera = args.record is not None and 'wrist' in obs
        # Pages are only taken as frames are written: an episode's length, not the time limit.
        wrist = np.zeros((steps_max, *obs['wrist'].shape), dtype=np.uint8) if camera else None
        finished = np.full(n, -1)
        # Seated as the expert finished: the episode ends there, whatever the part does later.
        success = np.zeros(n, dtype=bool)
        started = time.perf_counter()
        step = 0
        while step < steps_max:
            action = expert.act()
            states[step] = obs['policy'].cpu().numpy()
            actions[step] = action.cpu().numpy()
            if wrist is not None:
                wrist[step] = obs['wrist'].cpu().numpy()
            obs, _, _, truncated, _ = env.step(action)
            if viewer is not None:
                overview.append(viewer.render_rgb_array())
            done = expert.done().cpu().numpy()
            now_done = (finished < 0) & done
            finished[now_done] = step
            success[now_done] = env.seated().cpu().numpy()[now_done]
            step += 1
            # Every environment resets together at the time limit; finished ones hold till then.
            if bool(done.all()) or bool(truncated.any()):
                break
        wall_s = time.perf_counter() - started
        total += n
        seated_total += int(success.sum())
        wall_total += wall_s
        counts = torch.bincount(expert.phase, minlength=len(StageExpert.PHASES)).tolist()
        phases = ', '.join(
            f'{name} {k}' for name, k in zip(StageExpert.PHASES, counts, strict=True)
        )
        print(
            f'Round {round_index}: {int(success.sum())} of {n} seated, released and backed off '
            f'(phases at the end: {phases}); {step * env.step_dt:.1f} s simulated in '
            f'{wall_s:.1f} s',
            flush=True,
        )
        if args.record:
            jobs = []
            for i in np.flatnonzero(success):
                end = int(finished[i]) + 1
                path = args.record / f'round{round_index:03d}_env{i:03d}.npz'
                # Views, not copies: the round waits for its saves before its buffers are reused.
                frames = wrist[:end, i] if wrist is not None else None
                jobs.append(writer.submit(save, path, states[:end, i], actions[:end, i], frames))
            for job in jobs:
                job.result()
            written += len(jobs)
    print(
        f'{seated_total} of {total} episodes succeeded; {3600.0 * seated_total / wall_total:.0f} '
        f'successful episodes a wall hour; {written} written',
        flush=True,
    )
    writer.shutdown()
    if args.overview:
        args.overview.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(args.overview / 'overview.npz', frames=np.stack(overview))
        print(f'{len(overview)} overview frames in {args.overview}', flush=True)
    env.close()


if __name__ == '__main__':
    main()
    app.close()
