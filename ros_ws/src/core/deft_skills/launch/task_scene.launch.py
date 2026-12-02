"""Start task_scene, which keeps MoveIt's planning scene in step with a task's parts.

Needs move_group (the robot's bringup with moveit:=true) and the parts' poses (Isaac Sim's
sim/objects):
    ros2 launch deft_skills task_scene.launch.py robot:=piper \
        task_file:=/deft/tasks/assembly/task.yaml use_sim_time:=true

The planning frame, the TCP and the links a held part may touch come from the robot's profile
(robot_config, the robot's by default).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    """Declare the arguments and the task_scene node."""
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'robot',
                description="The robot, by its packages' prefix (piper, kinova_gen3): its "
                '<robot>_bringup holds the robot files below.',
            ),
            DeclareLaunchArgument(
                'task_file',
                description="The task's task.yaml (tasks/<task>/task.yaml): its parts and meshes.",
            ),
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='false',
                choices=['true', 'false'],
                description='true: on the simulator clock (/clock), as the rest of the stack.',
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
            Node(
                package='deft_skills',
                executable='task_scene',
                name='task_scene',
                parameters=[
                    PathJoinSubstitution(
                        [FindPackageShare('deft_skills'), 'config', 'task_scene.yaml']
                    ),
                    LaunchConfiguration('robot_config'),
                    {
                        'task_file': LaunchConfiguration('task_file'),
                        'use_sim_time': ParameterValue(
                            LaunchConfiguration('use_sim_time'), value_type=bool
                        ),
                    },
                ],
                output='screen',
            ),
        ]
    )
