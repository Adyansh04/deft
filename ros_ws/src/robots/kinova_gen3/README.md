# Kinova Gen3

The Kinova Gen3 7-DoF on deft, with a Robotiq 2F-85 gripper and Kinova's vision module (a colour
and a depth camera at the wrist). It runs in `ros2_control`'s mock and in Isaac Sim; the real arm
needs Kinova's `kortex_driver`, which is not built for ROS 2 Lyrical yet.

| Folder | What it holds |
|---|---|
| [`kinova_gen3_description`](kinova_gen3_description/README.md) | The URDF: Kinova's arm, the 2F-85 and the camera frames, with `ros2_control` for the mock, Isaac Sim and the real arm |
| [`kinova_gen3_moveit_config`](kinova_gen3_moveit_config/README.md) | MoveIt: the SRDF, kinematics, joint limits and planning |
| [`kinova_gen3_bringup`](kinova_gen3_bringup/README.md) | The launch file, controllers, the robot's profile (`config/robot.yaml`), the overrides for the core's nodes and the Isaac Sim config (`config/sim.yaml`) |
| [`kinova_gen3_lab`](kinova_gen3_lab/README.md) | Isaac Lab tasks: force-guided peg insertion (`Gen3-PegInsert`) |

The core's packages are on `main` and in every robot branch
([Architecture](../../../../docs/ARCHITECTURE.md)).

## Run

On the host, from the repository root, start the dev container and build:

```bash
./scripts/manage.sh start
./scripts/manage.sh build
./scripts/manage.sh exec
```

In the container's shell, the arm in the mock with MoveIt, then the skills:

```bash
ros2 launch kinova_gen3_bringup bringup.launch.py hardware:=mock motion:=true moveit:=true rviz:=true
ros2 launch deft_skills skills.launch.py robot:=kinova_gen3
```

Isaac Sim with the vision module: [`kinova_gen3_bringup`](kinova_gen3_bringup/README.md#in-isaac-sim).
Training the insertion: [`kinova_gen3_lab`](kinova_gen3_lab/README.md).

## Credits

- [ros2_kortex](https://github.com/Kinovarobotics/ros2_kortex) by Kinova (BSD-3-Clause): the
  arm's URDF and meshes, and the link pairs MoveIt never checks for collision.
- [robotiq_description](https://github.com/PickNikRobotics/ros2_robotiq_gripper) by PickNik
  Robotics (BSD-3-Clause): the 2F-85.
- [FORGE](https://arxiv.org/abs/2408.04587) (Noseworthy et al.) in Isaac Lab: the insertion task
  `kinova_gen3_lab` adapts.
