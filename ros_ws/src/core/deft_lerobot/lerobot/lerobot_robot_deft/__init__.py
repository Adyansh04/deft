"""LeRobot's ``deft_ros`` robot: the robot the stack runs, through deft_lerobot's bridge node.

Python because LeRobot is Python; it runs in LeRobot's own Python 3.12 environment
(/opt/lerobot-venv), outside ROS.
"""

from .config_deft_ros import DeftRosConfig
from .deft_ros import DeftRos

__all__ = ['DeftRos', 'DeftRosConfig']
