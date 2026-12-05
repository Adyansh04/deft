"""Serves a trained LeRobot policy to eval_policy.py's environments over a local socket.

The sim image has no LeRobot: this runs in LeRobot's environment and answers each request with
the policy's actions for every environment at once (policy_link.py's messages). A request holds
the policy's input features by name, images as uint8 rows of height x width x channels, and
``reset`` at an episode's start; the reply holds ``action``, or ``error`` with the reason.

    /opt/lerobot-venv/bin/python /deft/lab/policy_server.py \\
        --policy /deft/data/lerobot/act-lab-shaft-v4/checkpoints/last/pretrained_model

Python because LeRobot is Python.
"""

from __future__ import annotations

import argparse
import logging
import socket

import numpy as np
import policy_link
import torch
from lerobot.configs.policies import PreTrainedConfig
from lerobot.configs.types import FeatureType
from lerobot.policies.factory import get_policy_class, make_pre_post_processors
from lerobot.processor import policy_output_to_transition, transition_to_policy_action

log = logging.getLogger('policy_server')


def main() -> None:
    """Load the policy and answer one client's requests until it closes, then the next's."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--policy', required=True, help="The checkpoint's pretrained_model")
    parser.add_argument('--port', type=int, default=5591, help='The local port to listen on')
    parser.add_argument('--task', default='', help="The episodes' task text")
    args = parser.parse_args()
    # LeRobot sets up the root logger on import.
    logging.basicConfig(level=logging.INFO, format='[policy_server] %(message)s', force=True)
    device = 'cuda' if torch.cuda.is_available() else 'cpu'
    config = PreTrainedConfig.from_pretrained(args.policy)
    config.device = device
    policy = get_policy_class(config.type).from_pretrained(args.policy, config=config)
    policy.to(device).eval()
    preprocessor, postprocessor = make_pre_post_processors(config, pretrained_path=args.policy)
    images = {k for k, f in config.input_features.items() if f.type == FeatureType.VISUAL}
    # A policy trained without the efforts takes the state's leading positions only.
    sizes = {k: f.shape[0] for k, f in config.input_features.items() if f.type == FeatureType.STATE}
    with socket.create_server(('127.0.0.1', args.port)) as server:
        log.info('Serving %s on port %d', config.type, args.port)
        while True:
            connection, _ = server.accept()
            with connection:
                serve(
                    connection,
                    policy,
                    preprocessor,
                    postprocessor,
                    images,
                    sizes,
                    args.task,
                    device,
                )


def serve(connection, policy, preprocessor, postprocessor, images, sizes, task, device) -> None:
    """Answer a client's requests until it closes; a failed request is answered with its error."""
    while (request := policy_link.receive(connection)) is not None:
        try:
            if bool(request.pop('reset', False)):
                policy.reset()
            batch = {}
            for name, values in request.items():
                if name in sizes:
                    values = values[:, : sizes[name]]
                tensor = torch.from_numpy(np.ascontiguousarray(values)).to(device)
                if name in images:
                    tensor = tensor.permute(0, 3, 1, 2).float() / 255.0
                batch[name] = tensor
            n = next(iter(batch.values())).shape[0]
            batch['task'] = [task] * n
            with torch.inference_mode():
                output = policy.select_action(preprocessor(batch))
                action = postprocessor(
                    transition_to_policy_action(policy_output_to_transition(output))
                )
            policy_link.send(connection, {'action': action.cpu().numpy().astype(np.float32)})
        except Exception as error:  # a server loop answers every request
            log.exception('Request failed')
            policy_link.send(connection, {'error': np.array(repr(error))})


if __name__ == '__main__':
    main()
