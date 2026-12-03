"""Runs a contact task's stage with its scripted expert in many environments at once.

Prints, for each round of every environment, how many seated their part and how long the round
took in simulated and wall time, then the successful episodes a wall hour. With ``--record`` each
successful episode is written as a compressed numpy file (``state`` (T, 16), ``action`` (T, 8),
``wrist`` (T, 360, 640, 3) uint8, ``task``): episodes_to_lerobot.py turns them into a LeRobot
dataset like the stack's. On the Kinova Gen3, in the sim image with /deft/lab and the robot's
folder on PYTHONPATH:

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
    '--video', type=Path, help='Directory for an overview of every environment (frames as numpy)'
)
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
# The scene's camera is added when the task is made, after the launcher scans for cameras.
args.enable_cameras = not args.no_camera or args.video is not None
app = AppLauncher(args).app

import gymnasium as gym  # noqa: E402  (after the app starts)
import isaaclab.sim as sim_utils  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402
from deft_lab.assembly import StageExpert  # noqa: E402
from isaaclab.sensors import CameraCfg  # noqa: E402
from isaaclab_tasks.utils import parse_env_cfg  # noqa: E402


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
    if args.no_camera:
        cfg.camera = None
    if args.video:
        # One camera over the whole grid of environments, placed once they are laid out.
        cfg.scene.overview = CameraCfg(
            prim_path='/World/Overview',
            data_types=['rgb'],
            spawn=sim_utils.PinholeCameraCfg(focal_length=18.0, clipping_range=(0.1, 200.0)),
            width=1280,
            height=720,
        )
    env = gym.make(args.task, cfg=cfg).unwrapped
    overview = []
    if args.video:
        origins = env.scene.env_origins
        centre = origins.mean(0)
        extent = float((origins.max(0).values - origins.min(0).values).norm()) + 2.0
        eye = centre + torch.tensor([-0.45, -0.55, 0.35], device=env.device) * extent
        env.scene['overview'].set_world_poses_from_view(eye.unsqueeze(0), centre.unsqueeze(0))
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
        states = np.zeros((steps_max, n, 16), dtype=np.float32)
        actions = np.zeros((steps_max, n, 8), dtype=np.float32)
        camera = args.record is not None and 'wrist' in obs
        wrist = np.zeros((steps_max, n, 360, 640, 3), dtype=np.uint8) if camera else None
        finished = np.full(n, -1)
        started = time.perf_counter()
        step = 0
        while step < steps_max:
            action = expert.act()
            states[step] = obs['policy'].cpu().numpy()
            actions[step] = action.cpu().numpy()
            if wrist is not None:
                wrist[step] = obs['wrist'].cpu().numpy()
            obs, _, _, truncated, _ = env.step(action)
            if args.video:
                rgb = env.scene['overview'].data.output['rgb']
                overview.append(getattr(rgb, 'torch', rgb)[0, ..., :3].cpu().numpy())
            done = expert.done().cpu().numpy()
            finished[(finished < 0) & done] = step
            step += 1
            # Every environment resets together at the time limit; finished ones hold till then.
            if bool(done.all()) or bool(truncated.any()):
                break
        wall_s = time.perf_counter() - started
        success = (expert.done() & env.seated()).cpu().numpy()
        total += n
        seated_total += int(success.sum())
        wall_total += wall_s
        phases = torch.bincount(expert.phase, minlength=5).tolist()
        print(
            f'Round {round_index}: {int(success.sum())} of {n} seated, released and backed off '
            f'(phases align/insert/release/retreat/done {phases}); {step * env.step_dt:.1f} s '
            f'simulated in {wall_s:.1f} s',
            flush=True,
        )
        if args.record:
            jobs = []
            for i in np.flatnonzero(success):
                end = int(finished[i]) + 1
                path = args.record / f'round{round_index:03d}_env{i:03d}.npz'
                frames = wrist[:end, i].copy() if wrist is not None else None
                jobs.append(
                    writer.submit(
                        save, path, states[:end, i].copy(), actions[:end, i].copy(), frames
                    )
                )
            for job in jobs:
                job.result()
            written += len(jobs)
    print(
        f'{seated_total} of {total} episodes succeeded; {3600.0 * seated_total / wall_total:.0f} '
        f'successful episodes a wall hour; {written} written',
        flush=True,
    )
    writer.shutdown()
    if args.video:
        args.video.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(args.video / 'overview.npz', frames=np.stack(overview))
        print(f'{len(overview)} overview frames in {args.video}', flush=True)
    env.close()


if __name__ == '__main__':
    main()
    app.close()
