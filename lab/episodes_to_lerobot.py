"""Turns episodes from run_stage_expert.py (numpy files) into a LeRobot dataset like the stack's.

The dataset takes its features from one the stack recorded (``--like``), so the two merge: joint
positions and efforts as ``observation.state``, the commanded joints as ``action`` (the
gripper's measured opening, as the stack records it), the wrist camera as
``observation.images.wrist`` at 15 frames a second. Runs in LeRobot's environment:

    /opt/lerobot-venv/bin/python /deft/lab/episodes_to_lerobot.py \\
        --episodes /deft/data/lab/episodes/shaft --root /deft/data/lerobot/lab-gearbox-shaft \\
        --like /deft/data/lerobot/clean/gearbox-shaft-s60

Python because LeRobot is Python.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from lerobot.datasets.lerobot_dataset import LeRobotDataset

#: Features LeRobot adds itself, not part of a frame.
DEFAULT_FEATURES = ('timestamp', 'frame_index', 'episode_index', 'index', 'task_index')


def main() -> None:
    """Write every episode file in order into a new dataset."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--episodes', type=Path, required=True, help='The numpy files')
    parser.add_argument('--root', type=Path, required=True, help="The new dataset's directory")
    parser.add_argument('--like', type=Path, required=True, help='A stack dataset to match')
    parser.add_argument('--repo-id', default='local/lab', help="The dataset's name")
    args = parser.parse_args()
    info = json.loads((args.like / 'meta' / 'info.json').read_text())
    features = {k: v for k, v in info['features'].items() if k not in DEFAULT_FEATURES}
    for feature in features.values():
        feature.pop('info', None)
    dataset = LeRobotDataset.create(
        args.repo_id,
        info['fps'],
        features,
        root=args.root,
        robot_type=info['robot_type'],
        use_videos=True,
        image_writer_threads=4,
    )
    files = sorted(args.episodes.glob('*.npz'))
    for path in files:
        episode = np.load(path)
        text = str(episode['task'])
        state = episode['state'].copy()
        action = episode['action'].copy()
        joints = action.shape[1] - 1
        # PhysX keeps a joint without limits within a turn: its whole turns are put back, so a
        # continuous joint turns on as the stack's joint states count it.
        state[:, :joints] = np.unwrap(state[:, :joints], axis=0)
        action[:, :joints] = np.unwrap(action[:, :joints], axis=0)
        # The stack's gripper controller publishes no command: its measured opening stands in.
        action[:, -1] = state[:, joints]
        for t in range(len(action)):
            dataset.add_frame(
                {
                    'observation.state': state[t],
                    'action': action[t],
                    'observation.images.wrist': episode['wrist'][t],
                    'task': text,
                }
            )
        dataset.save_episode()
    dataset.finalize()
    print(f'{len(files)} episodes into {args.root}', flush=True)


if __name__ == '__main__':
    main()
