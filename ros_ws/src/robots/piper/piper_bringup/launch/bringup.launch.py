"""The Piper's stack: robot_state_publisher, the controller_manager, the controllers, MoveIt.

Read-only on the real arm (motors untouched, nothing sent):
    ros2 launch piper_bringup bringup.launch.py hardware:=can rviz:=true
Commanding the real arm, firmware speed at 10 %:
    ros2 launch piper_bringup bringup.launch.py hardware:=can enable:=true motion:=true
Without the arm, planning and jogging in RViz:
    ros2 launch piper_bringup bringup.launch.py hardware:=mock motion:=true moveit:=true rviz:=true
Against Isaac Sim (sim/sim.py running), on its clock:
    ros2 launch piper_bringup bringup.launch.py hardware:=isaac motion:=true moveit:=true
With a task's parts in MoveIt's planning scene (sim/sim.py running with TASK=assembly):
    ros2 launch piper_bringup bringup.launch.py hardware:=isaac motion:=true moveit:=true \
        task_file:=/deft/tasks/assembly/task.yaml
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
    NotSubstitution,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    hardware = LaunchConfiguration('hardware')
    motion = LaunchConfiguration('motion')
    moveit = LaunchConfiguration('moveit')
    rviz = LaunchConfiguration('rviz')
    policy = LaunchConfiguration('policy')
    task_file = LaunchConfiguration('task_file')
    # The simulator's clock drives every node of the stack, or none.
    use_sim_time = EqualsSubstitution(hardware, 'isaac')

    robot_description = ParameterValue(
        Command(
            [
                'xacro ',
                PathJoinSubstitution(
                    [FindPackageShare('piper_description'), 'urdf', 'piper.urdf.xacro']
                ),
                ' hardware:=',
                hardware,
                ' can_interface:=',
                LaunchConfiguration('can_interface'),
                ' enable_on_activate:=',
                LaunchConfiguration('enable'),
                ' speed_percent:=',
                LaunchConfiguration('speed_percent'),
                ' gripper_effort_nm:=',
                LaunchConfiguration('gripper_effort_nm'),
                ' motion_mode:=',
                LaunchConfiguration('motion_mode'),
            ]
        ),
        value_type=str,
    )
    controllers = PathJoinSubstitution(
        [FindPackageShare('piper_bringup'), 'config', 'controllers.yaml']
    )

    def spawner(name, condition=None):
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
            ],
            condition=condition,
        )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'hardware',
                default_value='mock',
                choices=['mock', 'can', 'isaac'],
                description='mock: ros2_control mock, no arm. can: the real arm over CAN. isaac: '
                'the arm in Isaac Sim (sim/sim.py), over its joint topics and on its clock.',
            ),
            DeclareLaunchArgument(
                'can_interface',
                default_value='can_follower',
                description='CAN interface of the arm, up at 1 Mbit/s (hardware:=can).',
            ),
            DeclareLaunchArgument(
                'enable',
                default_value='false',
                choices=['true', 'false'],
                description='hardware:=can only. true: enable the motors and send commands. false: '
                'read-only, nothing is sent to the arm.',
            ),
            DeclareLaunchArgument(
                'speed_percent',
                default_value='10',
                description='Firmware speed scaling for MOVE J, 1-100 percent of 3 rad/s.',
            ),
            DeclareLaunchArgument(
                'gripper_effort_nm',
                default_value='0.5',
                description='hardware:=can only. The gripper motor torque limit, 0-5 N m: how '
                'hard a closed gripper squeezes a part. piper_hardware refuses to start outside '
                'that range.',
            ),
            DeclareLaunchArgument(
                'motion_mode',
                default_value='joint',
                choices=['joint', 'cpv', 'mit'],
                description='hardware:=can only. joint: MOVE J, the firmware interpolates each '
                'target. cpv: MOVE CPV streaming. mit: per-joint impedance (gains in the URDF).',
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
                'policy',
                default_value='',
                description='A trained reach policy (policy.onnx, with its policy.onnx.data beside '
                "it): start deft_controllers' policy_runner with it, which moves the arm through "
                'MoveIt Servo (needs moveit:=true servo:=true), inactive until its ~/set_active. '
                'Empty: no policy runner.',
            ),
            DeclareLaunchArgument(
                'task_file',
                default_value='',
                description="A task's task.yaml (tasks/<task>/task.yaml): deft_skills' task_scene "
                "puts its parts in MoveIt's planning scene at the poses on /sim/objects (needs "
                'moveit:=true). Empty: no task scene.',
            ),
            DeclareLaunchArgument(
                'rviz',
                default_value='false',
                choices=['true', 'false'],
                description='true: open RViz here, with the MoveIt panel if moveit:=true.',
            ),
            DeclareLaunchArgument(
                'rviz_config',
                default_value=PathJoinSubstitution(
                    [FindPackageShare('piper_moveit_config'), 'config', 'moveit.rviz']
                ),
                description="With moveit:=true, the RViz config RViz opens with: MoveIt's own by "
                "default; this package's rviz/mission.rviz adds the camera, perception and grasps.",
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
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare('deft_controllers'), 'launch', 'policy_runner.launch.py']
                    )
                ),
                launch_arguments={
                    'robot': 'piper',
                    'model_path': policy,
                    'use_sim_time': use_sim_time,
                }.items(),
                condition=IfCondition(NotEqualsSubstitution(policy, '')),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare('deft_skills'), 'launch', 'task_scene.launch.py']
                    )
                ),
                launch_arguments={
                    'robot': 'piper',
                    'task_file': task_file,
                    'use_sim_time': use_sim_time,
                }.items(),
                condition=IfCondition(
                    AndSubstitution(moveit, NotEqualsSubstitution(task_file, ''))
                ),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare('piper_moveit_config'), 'launch', 'moveit.launch.py']
                    )
                ),
                launch_arguments={
                    'servo': LaunchConfiguration('servo'),
                    'rviz': rviz,
                    'rviz_config': LaunchConfiguration('rviz_config'),
                    'use_sim_time': use_sim_time,
                }.items(),
                condition=IfCondition(moveit),
            ),
            Node(
                package='rviz2',
                executable='rviz2',
                arguments=[
                    '-d',
                    PathJoinSubstitution([FindPackageShare('piper_bringup'), 'rviz', 'piper.rviz']),
                ],
                condition=IfCondition(AndSubstitution(rviz, NotSubstitution(moveit))),
            ),
        ]
    )
