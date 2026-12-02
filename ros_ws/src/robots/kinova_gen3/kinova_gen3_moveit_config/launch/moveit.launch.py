"""MoveIt 2 for the Kinova Gen3 and its 2F-85: move_group (OMPL, Pilz, TRAC-IK), Servo and RViz.

Needs robot_state_publisher and the controllers up; kinova_gen3_bringup starts this with
moveit:=true:
    ros2 launch kinova_gen3_bringup bringup.launch.py hardware:=mock motion:=true moveit:=true \
        rviz:=true
On its own, next to a running bringup:
    ros2 launch kinova_gen3_moveit_config moveit.launch.py servo:=true rviz:=true
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessIO
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    share = get_package_share_directory('kinova_gen3_moveit_config')
    xacro = os.path.join(
        get_package_share_directory('kinova_gen3_description'), 'urdf', 'kinova_gen3.urdf.xacro'
    )
    config = (
        MoveItConfigsBuilder('kinova_gen3', package_name='kinova_gen3_moveit_config')
        .robot_description(file_path=xacro)
        .robot_description_semantic(file_path='config/kinova_gen3.srdf')
        .robot_description_kinematics(file_path='config/kinematics.yaml')
        .joint_limits(file_path='config/joint_limits.yaml')
        .pilz_cartesian_limits(file_path='config/pilz_cartesian_limits.yaml')
        .trajectory_execution(file_path='config/moveit_controllers.yaml')
        .planning_pipelines(
            pipelines=['ompl', 'pilz_industrial_motion_planner'], default_planning_pipeline='ompl'
        )
        # robot_state_publisher publishes the description; move_group adds the semantic one, so
        # clients (skills, MoveGroupInterface) need neither as a parameter.
        .planning_scene_monitor(
            publish_robot_description=False, publish_robot_description_semantic=True
        )
        .to_moveit_configs()
    )
    sim_time = {
        'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    }
    description = [
        config.robot_description,
        config.robot_description_semantic,
        config.robot_description_kinematics,
        config.joint_limits,
    ]
    with open(os.path.join(share, 'config', 'servo_kinematics.yaml')) as f:
        servo_kinematics = {'robot_description_kinematics': yaml.safe_load(f)}
    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        parameters=[config.to_dict(), sim_time],
        output='screen',
    )
    servo = Node(
        package='moveit_servo',
        executable='servo_node',
        name='servo_node',
        parameters=[
            os.path.join(share, 'config', 'servo.yaml'),
            config.robot_description,
            config.robot_description_semantic,
            servo_kinematics,
            config.joint_limits,
            sim_time,
        ],
        output='screen',
        condition=IfCondition(LaunchConfiguration('servo')),
    )

    # Servo waits for its first planning scene update: the scene it requests from move_group at
    # start, or a change of the joint states, which an arm at rest (the mock) never has. So it
    # starts once move_group serves the scene.
    def start_servo_when_ready(event):
        return [servo] if b'You can start planning now' in event.text else None

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'servo',
                default_value='false',
                choices=['true', 'false'],
                description='true: also start MoveIt Servo for jogging (keyboard_jog).',
            ),
            DeclareLaunchArgument(
                'rviz',
                default_value='false',
                choices=['true', 'false'],
                description='true: open RViz with the MotionPlanning panel.',
            ),
            DeclareLaunchArgument(
                'rviz_config',
                default_value=os.path.join(share, 'config', 'moveit.rviz'),
                description='The RViz config RViz opens with (rviz:=true): MotionPlanning only by '
                'default.',
            ),
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='false',
                choices=['true', 'false'],
                description='true: follow /clock from the simulator.',
            ),
            move_group,
            RegisterEventHandler(
                OnProcessIO(
                    target_action=move_group,
                    on_stdout=start_servo_when_ready,
                    on_stderr=start_servo_when_ready,
                )
            ),
            Node(
                package='rviz2',
                executable='rviz2',
                arguments=['-d', LaunchConfiguration('rviz_config')],
                parameters=[*description, config.planning_pipelines, sim_time],
                output='log',
                condition=IfCondition(LaunchConfiguration('rviz')),
            ),
        ]
    )
