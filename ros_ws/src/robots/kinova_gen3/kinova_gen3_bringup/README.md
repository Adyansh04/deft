# kinova_gen3_bringup

Starts the Kinova Gen3 7-DoF and its Robotiq 2F-85 for deft: `robot_state_publisher`, the
`ros2_control` controller manager and controllers, and MoveIt. It also holds the robot's facts for
the stack's nodes: the profile `config/robot.yaml` and the overlays in `config/overrides/`.

```bash
ros2 launch kinova_gen3_bringup bringup.launch.py hardware:=mock motion:=true moveit:=true rviz:=true
ros2 launch deft_skills skills.launch.py robot:=kinova_gen3
```

## In Isaac Sim

`config/sim.yaml` is the Gen3's simulator config for `sim/sim.py`: the arm at Kinova's effort and
speed limits, the 2F-85, a table with cubes, and the vision module as Kinova's `kinova_vision`
driver publishes it. The colour camera gives 1280 x 720 at 30 frames a second (68.7 degrees
diagonal) on `/camera/color/image_raw`. The depth camera beside it gives 480 x 270 at 30 frames a
second (72 degrees diagonal), nothing nearer than 0.18 m, with a RealSense's stereo error, on
`/camera/depth/image_raw`, and registered to colour on `/camera/depth_registered/image_rect`
(16UC1, mm). Joint efforts on `/joint_states` stand for the actuators' torque sensors.

The simulator's image has no ROS packages, so the dev container writes the URDF and copies
Robotiq's description beside it first:

```bash
./scripts/manage.sh exec bash -c 'mkdir -p /deft/data/sim && xacro /deft/ros_ws/src/robots/kinova_gen3/kinova_gen3_description/urdf/kinova_gen3.urdf.xacro hardware:=isaac > /deft/data/sim/kinova_gen3.urdf && cp -rL /opt/ros/lyrical/share/robotiq_description /deft/data/sim/'
docker compose --profile sim up -d sim
docker exec -it deft-sim /isaac-sim/python.sh /deft/sim/sim.py --config /deft/ros_ws/src/robots/kinova_gen3/kinova_gen3_bringup/config/sim.yaml
```

Then, in the dev container:

```bash
ros2 launch kinova_gen3_bringup bringup.launch.py hardware:=isaac motion:=true moveit:=true
ros2 launch deft_skills skills.launch.py robot:=kinova_gen3 use_sim_time:=true
```

## Launch arguments

| Argument | Default | Meaning |
|---|---|---|
| `hardware` | `mock` | `mock` (no arm), `isaac` (Isaac Sim over its joint topics, on its clock) or `real` (Kinova's `kortex_driver`, not built for Lyrical yet) |
| `motion` | `false` | `true` also starts `arm_controller` and `gripper_controller` |
| `moveit` | `false` | `true` also starts `move_group` |
| `servo` | `false` | With `moveit:=true`, also starts MoveIt Servo |
| `rviz` | `false` | With `moveit:=true`, opens RViz with the MoveIt panel |
| `task_file` | empty | A task's `task.yaml`: `deft_skills`' `task_scene` keeps its parts in MoveIt's scene at the simulator's poses (with `moveit:=true`) |
| `robot_ip` | `192.168.1.10` | `hardware:=real`: the arm's address |
| `gripper_link` | `arm` | `hardware:=real`: `arm` drives the 2F-85 through the wrist's interface module, `usb` over its own RS-485 link |

## Controllers

| Controller | Type | Joints |
|---|---|---|
| `joint_state_broadcaster` | `JointStateBroadcaster` | `joint_1` to `joint_7` and `robotiq_85_left_knuckle_joint`, with position, velocity and effort (the joint torque sensors, N m) |
| `arm_controller` | `JointTrajectoryController` | `joint_1` to `joint_7` (position) |
| `gripper_controller` | `GripperActionController` (`/gripper_controller/gripper_cmd`) | `robotiq_85_left_knuckle_joint`, 0 rad open to 0.8 rad closed |

## The profile

`config/robot.yaml` gives the arm (`arm` group, `tcp` frame, `ready` and `rest` states), the 2F-85
as a parallel gripper with its opening table (85 mm at 0 rad down to 0 at 0.8 rad, from the URDF's
linkage) and the vision module's colour camera (`camera_color_frame`, `/camera/color/image_raw`,
depth registered to colour on `/camera/depth_registered/image_rect`). `deft_robot`'s README lists
the keys. `config/overrides/deft_skills.yaml` holds the skills' values for this arm and table.
`config/policies.yaml` lists the gearbox stages' trained policies (on Hugging Face,
`Adyansh/act-gen3-gearbox-<stage>`, downloaded the first time) for `deft_lerobot`'s
`run_policy.py --serve`, which inserts a stage the skills name in `task.policy_stages`; the
bridge's overlay stops such an insertion past 40 N or 4 N m at the tool (to be tuned at the arm).

`config/task.rviz` is a view for watching a task run: MoveIt's planning scene with the task's parts
(a held part in purple), the planned paths, the TCP's axes, the tool's estimated wrench (force in
red) and the skills' grasps, the camera on the base and the tray:

```bash
rviz2 -d $(ros2 pkg prefix kinova_gen3_bringup)/share/kinova_gen3_bringup/config/task.rviz \
    --ros-args -p use_sim_time:=true
```

## Tests

```bash
./scripts/manage.sh test kinova_gen3_bringup
```

`test/test_robot_profile.py` checks the profile against the URDF, the SRDF and `controllers.yaml`
(`deft_robot`'s robot contract).
