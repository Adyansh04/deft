"""LeRobot's bridge to the stack: lerobot_bridge, serving LeRobot's plugins over ZMQ.

Needs the stack with MoveIt Servo (bringup.launch.py motion:=true moveit:=true servo:=true):
    ros2 launch deft_lerobot lerobot_bridge.launch.py robot:=piper use_sim_time:=true

Parameters come in three layers, later wins: config/lerobot_bridge.yaml, the robot's profile
(robot.yaml) and the robot's overlay for this node. Both robot files come from the robot's
bringup (robot:=<prefix>).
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
                'robot',
                description="The robot, by its packages' prefix (piper, kinova_gen3): its "
                '<robot>_bringup holds the robot files below.',
            ),
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='false',
                choices=['true', 'false'],
                description='true: follow /clock from the simulator.',
            ),
            DeclareLaunchArgument(
                'robot_config',
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare([LaunchConfiguration('robot'), '_bringup']),
                        'config',
                        'robot.yaml',
                    ]
                ),
                description="The robot's profile (robot.* parameters). Default: "
                '<robot>_bringup/config/robot.yaml.',
            ),
            DeclareLaunchArgument(
                'robot_overrides',
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare([LaunchConfiguration('robot'), '_bringup']),
                        'config',
                        'overrides',
                        'lerobot_bridge.yaml',
                    ]
                ),
                description="The robot's values for this node. Default: "
                '<robot>_bringup/config/overrides/lerobot_bridge.yaml.',
            ),
            Node(
                package='deft_lerobot',
                executable='lerobot_bridge',
                parameters=[
                    PathJoinSubstitution(
                        [FindPackageShare('deft_lerobot'), 'config', 'lerobot_bridge.yaml']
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
