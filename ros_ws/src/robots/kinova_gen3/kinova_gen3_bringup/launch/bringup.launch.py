"""The Kinova Gen3's stack: robot_state_publisher, the controller_manager, the controllers, MoveIt.

Without the arm, planning and jogging in RViz:
    ros2 launch kinova_gen3_bringup bringup.launch.py hardware:=mock motion:=true moveit:=true \
        rviz:=true
Against Isaac Sim (sim/sim.py with this package's config/sim.yaml), on its clock:
    ros2 launch kinova_gen3_bringup bringup.launch.py hardware:=isaac motion:=true moveit:=true
With a task's parts in MoveIt's scene (the simulator started with TASK=peg_in_hole):
    ros2 launch kinova_gen3_bringup bringup.launch.py hardware:=isaac motion:=true moveit:=true \
        task_file:=/deft/tasks/peg_in_hole/task.yaml
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    AndSubstitution,
    Command,
    EqualsSubstitution,
    LaunchConfiguration,
    NotEqualsSubstitution,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    hardware = LaunchConfiguration('hardware')
    motion = LaunchConfiguration('motion')
    # The simulator's clock drives every node of the stack, or none.
    use_sim_time = EqualsSubstitution(hardware, 'isaac')

    robot_description = ParameterValue(
        Command(
            [
                'xacro ',
                PathJoinSubstitution(
                    [FindPackageShare('kinova_gen3_description'), 'urdf', 'kinova_gen3.urdf.xacro']
                ),
                ' hardware:=',
                hardware,
                ' robot_ip:=',
                LaunchConfiguration('robot_ip'),
                ' gripper_link:=',
                LaunchConfiguration('gripper_link'),
            ]
        ),
        value_type=str,
    )
    controllers = PathJoinSubstitution(
        [FindPackageShare('kinova_gen3_bringup'), 'config', 'controllers.yaml']
    )

    def spawner(name, condition=None, inactive=False):
        return Node(
            package='controller_manager',
            executable='spawner',
            # Controllers take their parameters from the spawner, not from the controller_manager.
            arguments=[
                name,
                '--controller-manager',
                '/controller_manager',
                '--param-file',
                controllers,
                *(['--inactive'] if inactive else []),
            ],
            condition=condition,
        )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'hardware',
                default_value='mock',
                choices=['mock', 'isaac', 'real'],
                description="mock: ros2_control's mock, no arm. isaac: the arm in Isaac Sim "
                '(sim/sim.py), over its joint topics and on its clock. real: the arm through '
                "Kinova's kortex_driver, which is not built for Lyrical yet.",
            ),
            DeclareLaunchArgument(
                'robot_ip',
                default_value='192.168.1.10',
                description="hardware:=real only. The arm's address.",
            ),
            DeclareLaunchArgument(
                'gripper_link',
                default_value='arm',
                choices=['arm', 'usb'],
                description="hardware:=real only. arm: the 2F-85 on the wrist's interface module, "
                'driven through the arm. usb: its own RS-485 link.',
            ),
            DeclareLaunchArgument(
                'motion',
                default_value='false',
                choices=['true', 'false'],
                description='true: also start the arm and gripper controllers. '
                'false: joint states only.',
            ),
            DeclareLaunchArgument(
                'moveit',
                default_value='false',
                choices=['true', 'false'],
                description='true: also start MoveIt (move_group); needs motion:=true to move.',
            ),
            DeclareLaunchArgument(
                'servo',
                default_value='false',
                choices=['true', 'false'],
                description='moveit:=true only. true: also start MoveIt Servo for jogging.',
            ),
            DeclareLaunchArgument(
                'rviz',
                default_value='false',
                choices=['true', 'false'],
                description='moveit:=true only. true: open RViz with the MoveIt panel.',
            ),
            DeclareLaunchArgument(
                'task_file',
                default_value='',
                description="A task's task.yaml (tasks/<task>/task.yaml): deft_skills' task_scene "
                "puts its parts in MoveIt's planning scene at the poses on /sim/objects (needs "
                'moveit:=true). Empty: no task scene.',
            ),
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                parameters=[{'robot_description': robot_description, 'use_sim_time': use_sim_time}],
                output='screen',
            ),
            Node(
                package='controller_manager',
                executable='ros2_control_node',
                parameters=[controllers, {'use_sim_time': use_sim_time}],
                remappings=[('~/robot_description', '/robot_description')],
                output='screen',
            ),
            spawner('joint_state_broadcaster'),
            spawner('arm_controller', IfCondition(motion)),
            spawner('gripper_controller', IfCondition(motion)),
            # Inactive until a skill switches it in for a guarded move.
            spawner('guarded_motion_controller', IfCondition(motion), inactive=True),
            spawner('policy_position_controller', IfCondition(motion), inactive=True),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare('kinova_gen3_moveit_config'),
                            'launch',
                            'moveit.launch.py',
                        ]
                    )
                ),
                launch_arguments={
                    'servo': LaunchConfiguration('servo'),
                    'rviz': LaunchConfiguration('rviz'),
                    'use_sim_time': use_sim_time,
                }.items(),
                condition=IfCondition(LaunchConfiguration('moveit')),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare('deft_skills'), 'launch', 'task_scene.launch.py']
                    )
                ),
                launch_arguments={
                    'robot': 'kinova_gen3',
                    'task_file': LaunchConfiguration('task_file'),
                    'use_sim_time': use_sim_time,
                }.items(),
                condition=IfCondition(
                    AndSubstitution(
                        LaunchConfiguration('moveit'),
                        NotEqualsSubstitution(LaunchConfiguration('task_file'), ''),
                    )
                ),
            ),
        ]
    )
