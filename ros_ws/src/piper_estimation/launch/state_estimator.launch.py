"""The arm's contact and grasp estimates: ~/tcp_wrench and ~/grasped of state_estimator.

ros2 launch piper_estimation state_estimator.launch.py

Parameters come in three layers, later wins: config/state_estimator.yaml, the robot's profile
(robot.yaml) and the robot's overlay for this node; both robot files default to the Piper's.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='false',
                choices=['true', 'false'],
                description='true: follow /clock from the simulator.',
            ),
            DeclareLaunchArgument(
                'robot_config',
                default_value=PathJoinSubstitution(
                    [FindPackageShare('piper_bringup'), 'config', 'robot.yaml']
                ),
                description="The robot's profile (robot.* parameters). Default: the Piper's.",
            ),
            DeclareLaunchArgument(
                'robot_overrides',
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare('piper_bringup'),
                        'config',
                        'overrides',
                        'state_estimator.yaml',
                    ]
                ),
                description="The robot's values for this node. Default: the Piper's.",
            ),
            Node(
                package='piper_estimation',
                executable='state_estimator',
                parameters=[
                    PathJoinSubstitution(
                        [FindPackageShare('piper_estimation'), 'config', 'state_estimator.yaml']
                    ),
                    LaunchConfiguration('robot_config'),
                    LaunchConfiguration('robot_overrides'),
                    {
                        'use_sim_time': ParameterValue(
                            LaunchConfiguration('use_sim_time'), value_type=bool
                        )
                    },
                ],
                output='screen',
            ),
        ]
    )
