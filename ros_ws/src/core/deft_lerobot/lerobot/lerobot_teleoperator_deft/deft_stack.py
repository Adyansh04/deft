"""LeRobot's ``deft_stack`` teleoperator: the arm's commanded joint positions, as actions.

The operator drives the arm with the stack's own teleoperation (the keyboard jog through MoveIt
Servo, the gripper keys); this teleoperator reads what that commands, through deft_lerobot's
bridge node, so that ``lerobot-record`` with a passive ``deft_ros`` robot records it as the action.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np
from lerobot.teleoperators.config import TeleoperatorConfig
from lerobot.teleoperators.teleoperator import Teleoperator
from lerobot_robot_deft.bridge import BridgeClient
from lerobot_robot_deft.deft_ros import JOINTS, TurnCounter, wrapped


@TeleoperatorConfig.register_subclass('deft_stack')
@dataclass
class DeftStackConfig(TeleoperatorConfig):
    """The stack's own teleoperation, read through the bridge node."""

    #: The bridge's endpoint.
    endpoint: str = 'tcp://127.0.0.1:5590'
    #: How long a reply of the bridge may take, in s.
    timeout_s: float = 1.0


class DeftStack(Teleoperator):
    """The arm's commanded joint positions (the trajectory controller's reference) as actions.

    The gripper's action is its measured opening: its controller publishes no command.

    Args:
        config: The teleoperator's configuration.
    """

    config_class = DeftStackConfig
    name = 'deft_stack'

    def __init__(self, config: DeftStackConfig) -> None:
        super().__init__(config)
        self.config = config
        self._bridge: BridgeClient | None = None
        self._turns = TurnCounter(len(JOINTS) - 1)

    @property
    def action_features(self) -> dict:
        """Each joint's target position (float), as ``deft_ros`` takes them."""
        return {f'{joint}.pos': float for joint in JOINTS}

    @property
    def feedback_features(self) -> dict:
        """None: the stack's teleoperation takes no feedback from LeRobot."""
        return {}

    @property
    def is_connected(self) -> bool:
        """Whether the bridge answered on connect."""
        return self._bridge is not None

    def connect(self, calibrate: bool = True) -> None:
        """Reach the bridge.

        Raises:
            TimeoutError: If the bridge does not answer.
            RuntimeError: If the bridge has no joint state or image yet.
        """
        bridge = BridgeClient(self.config.endpoint, self.config.timeout_s)
        try:
            bridge.observe()
        except Exception:
            bridge.close()
            raise
        self._bridge = bridge

    @property
    def is_calibrated(self) -> bool:
        """Always: nothing to calibrate."""
        return True

    def calibrate(self) -> None:
        """Nothing to calibrate."""

    def configure(self) -> None:
        """Nothing to configure."""

    def get_action(self) -> dict[str, Any]:
        """Return each joint's commanded position, a continuous joint's counting whole turns."""
        observation = self._bridge.observe()
        measured = np.asarray(observation.measured, dtype=float)
        commanded = np.asarray(observation.commanded, dtype=float)
        # On deft_ros's turns: the commanded joint within half a turn of where it is.
        arm = self._turns.track(measured[:-1]) + wrapped(commanded[:-1] - measured[:-1])
        values = np.r_[arm, commanded[-1]]
        return dict(zip((f'{joint}.pos' for joint in JOINTS), map(float, values), strict=True))

    def send_feedback(self, feedback: dict[str, Any]) -> None:
        """Ignore feedback: the stack's teleoperation takes none."""

    def disconnect(self) -> None:
        """Close the connection."""
        if self._bridge is not None:
            self._bridge.close()
            self._bridge = None
