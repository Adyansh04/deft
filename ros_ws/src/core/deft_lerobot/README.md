# deft_lerobot

[LeRobot](https://github.com/huggingface/lerobot) (Hugging Face) on the robot's stack: recording
datasets while an operator drives the arm, and running LeRobot policies on it. LeRobot pins numpy
below 2.3, which has no wheels for Lyrical's Python 3.14, so it runs in its own Python 3.12
environment (`/opt/lerobot-venv`, from `docker/dev/lerobot/`) and reaches the stack through a
bridge node over ZMQ instead of rclpy.

- `lerobot_bridge` (C++) serves the arm's joint positions, efforts and commanded positions (the
  trajectory controller's), its cameras' colour images (`cameras`, `camera_topics`: the wrist and
  the overhead camera) and an episode marker (`/lerobot/episode`, latched `std_msgs/String`), and
  turns joint targets into gripper goals and either MoveIt Servo joint jogs (so Servo checks
  collisions and joint limits) or a ramped reference for a position controller switched in while
  a client has control (`command_path`).
- `lerobot/lerobot_robot_deft`: LeRobot's `deft_ros` robot. Observations: `joint1.pos` to
  `joint6.pos` (rad), `gripper.pos` (one finger's travel, m), with `--robot.effort=true` each
  joint's effort, and the cameras of `--robot.images` (default `wrist:480x640`; an image served
  larger is scaled down to its size, e.g. `overhead:360x640`); actions: the same joint positions
  as targets. `--robot.passive=true` sends no actions.
- `lerobot/lerobot_teleoperator_deft`: LeRobot's `deft_stack` teleoperator, the arm's commanded
  positions as actions, so recording takes what the stack's own teleoperation (the keyboard jog)
  commands. The gripper's action is its measured opening: its controller publishes no command.
- `lerobot/deft_lerobot.py`: LeRobot's command line with the two plugins registered (LeRobot finds
  plugins only as installed packages; these run from the source).

- `lerobot/record_episodes.py`: records LeRobot episodes cut by the episode marker
  (`record:<n>:<task>`, then `keep:<n>` or `discard:<n>`; `end` stops it).
- `scripts/expert_episodes.py` (`ros2 run`): runs a contact task's stage again and again in the
  simulator as episodes: the arm to a random SRDF pose, the simulator's `sim/reset_task` to just
  before the stage, the marker, the skills' `run_stage`, and `keep` when it succeeded.
- `scripts/carry_episodes.py` (`ros2 run`): a scripted expert on the simulator's ground truth
  (`/sim/objects`) for any robot's profile (`ROBOT_PROFILE`): from the ready pose it comes down on
  an object from above (Pilz PTP, then LIN, through `move_group`), grips it, lifts it and carries
  it over a target, `keep` when the object came along; out of the episode it sets the object down
  there, so the next episode starts from where the last ended.

Python for the plugins and the recorder because LeRobot is Python; for the experts because they
sequence services and actions a few times a minute.

## Run

The stack with Servo, then the bridge (in the sim, on its clock):

```bash
ros2 launch <robot>_bringup bringup.launch.py hardware:=isaac motion:=true moveit:=true servo:=true
ros2 launch deft_lerobot lerobot_bridge.launch.py use_sim_time:=true
```

Recording: drive the arm with `deft_teleop`'s keyboard jog while LeRobot records; datasets stay
local (`HF_HUB_OFFLINE=1`, nothing goes to the Hugging Face Hub):

```bash
cd /deft/ros_ws/src/core/deft_lerobot/lerobot
HF_HUB_OFFLINE=1 PYTHONPATH=$PWD /opt/lerobot-venv/bin/python deft_lerobot.py record \
    --robot.type=deft_ros --robot.passive=true --teleop.type=deft_stack \
    --dataset.repo_id=local/pick_cube --dataset.root=/deft/data/lerobot/pick_cube \
    --dataset.push_to_hub=false --dataset.num_episodes=10 --dataset.episode_time_s=30 \
    --dataset.fps=15 --dataset.single_task="Pick up the red cube" --display_data=false
```

Scripted demonstrations of a contact task's stage, with the simulator (`TASK=assembly`, a
`TASK_SEED` for the fixture's placement), the stack with the task (`task_file:=...`), the skills
with it and the bridge up:

```bash
cd /deft/ros_ws/src/core/deft_lerobot/lerobot
HF_HUB_OFFLINE=1 PYTHONPATH=$PWD /opt/lerobot-venv/bin/python record_episodes.py \
    --root /deft/data/lerobot/assembly_ring --repo-id local/assembly_ring \
    --images wrist:480x640,overhead:360x640 --effort --episodes 20 &
ros2 run deft_lerobot expert_episodes.py --stage ring --episodes 20 \
    --task "Put the ring on the post" --dataset /deft/data/lerobot/assembly_ring \
    --ros-args -p use_sim_time:=true
```

`--dataset` names the recorder's dataset: after a kept episode the expert waits (up to
`--save-limit-s`, 300 s) until the recorder has saved it, since the recorder reads no marker while
it saves and would miss an episode that started and ended meanwhile.

Pick-and-carry demonstrations for another robot, here the Kinova Gen3 (its bringup's profile and
its overlay for the bridge, which names its camera), with the simulator on the Gen3's config and
the skills up for the ready pose. The expert sees the simulator's poses; the dataset holds only
the camera, the joints and the commanded positions:

```bash
B=$(ros2 pkg prefix kinova_gen3_bringup)/share/kinova_gen3_bringup/config
export ROBOT_PROFILE=$B/robot.yaml
ros2 launch deft_lerobot lerobot_bridge.launch.py use_sim_time:=true \
    robot_config:=$B/robot.yaml robot_overrides:=$B/overrides/lerobot_bridge.yaml &
cd /deft/ros_ws/src/core/deft_lerobot/lerobot
HF_HUB_OFFLINE=1 PYTHONPATH=$PWD /opt/lerobot-venv/bin/python record_episodes.py \
    --root /deft/data/lerobot/gen3_cube_carry --repo-id local/gen3_cube_carry \
    --images wrist:360x640 --effort --episodes 20 &
ros2 run deft_lerobot carry_episodes.py --object red_cube --episodes 20 \
    --task "Pick up the red cube and carry it over the target" --ros-args -p use_sim_time:=true
```

The gripper opens only as wide as `--open-width-m` and closes `--stop-margin` short of its end:
a joint driven to its end stop can read past it, which `ros2_control` takes for a fault.

With `--policy <checkpoint>/pretrained_model` (and the stack's `servo:=true`),
`expert_episodes.py` evaluates a trained policy on the stage instead: each episode
`lerobot/run_policy.py` runs the policy for `--rollout-s`, the stage's contacts allowed in
MoveIt's scene, and the episode counts as a success when the part ends within 3 mm of its goal on
its mate (the simulator's ground truth). `run_policy.py` gives the policy the robot's whole
observation, efforts included, where `lerobot-rollout` keeps only a robot's `.pos` and `.vel`
state.

As a service (`run_policy.py --serve <robot>_bringup/config/policies.yaml`) it runs a stage's policy
each time the skills ask (`deft_skills`' `task.policy_stages`): from where they hand the part over
until the policy has let go of it and the gripper has opened (the arm held where it is, for
`release_s` at most), or the stage's `max_s`; steps follow the robot's clock (its joint states'
stamps), so a simulator slower than the wall clock gets a step every 1/fps of its time. The file
gives the endpoint (`tcp://127.0.0.1:5592`, frames `run` and the stage's name; the reply `ok`, the
steps and when the policy let go, or `error` and why), what the policies observe, and per stage the
checkpoint, task text, `max_s` and opening. A joint without stops (`continuous_joints`) is given to
a policy within a turn of zero at the episode's start, as the simulator's datasets hold it. The
gripper's action in the datasets is its measured opening, so the gripper is commanded closed
(`knuckle_closed`) while the policy keeps it nearer the opening its training data held the part at
(`held_knuckle`) than the stage's open one (`open_knuckle`), and open once it lets go.

A LeRobot policy drives the arm through `deft_ros` without `passive`. With `command_path: servo`
its joint targets go through Servo, so a target the arm cannot reach without a collision or past a
joint limit stops it there; Servo also slows the arm within its proximity threshold of anything in
the planning scene, which halts an insertion. A policy that touches parts on purpose (a learned
insertion) runs with `command_path: position`, as position drives took its targets in the lab.
`deft_lerobot.py train` hands over to LeRobot's `lerobot-train`, and
`deft_lerobot.py rollout` to `lerobot-rollout`, for a policy that observes no efforts.

## The bridge

| Topic, service or action | Type | Direction |
|---|---|---|
| `/joint_states` | `sensor_msgs/JointState` | In |
| `/arm_controller/controller_state` | `control_msgs/JointTrajectoryControllerState` | In: the commanded positions (its `output`, what the joints are sent) |
| `/<guarded_controller>/controller_state` | `control_msgs/JointTrajectoryControllerState` | In: the commanded positions while that controller drives the arm |
| `/wrist_camera/color/image_raw` | `sensor_msgs/Image` (rgb8 or bgr8) | In |
| `/servo_node/delta_joint_cmds` | `control_msgs/JointJog` | Out (`servo`), at 100 Hz while targets come |
| `/servo_node/switch_command_type` | `moveit_msgs/ServoCommandType` | Called (`servo`): joint jog |
| `/<position_controller>/commands` | `std_msgs/Float64MultiArray` | Out (`position`), at 100 Hz while targets come |
| `/controller_manager/switch_controller` | `controller_manager_msgs/SwitchController` | Called (`position`): the arm to `position_controller` and back |
| `/gripper_controller/gripper_cmd` | `control_msgs/ParallelGripperCommand` | Goals |
| `/robot_description` | `std_msgs/String` (latched) | In: which joints turn without stops |
| `/state_estimator/tcp_wrench` (`wrench_topic`) | `geometry_msgs/WrenchStamped` | In, when the force guard is on |

The ZMQ protocol (`include/deft_lerobot/bridge_protocol.hpp`) is request-reply on
`tcp://127.0.0.1:5590`: `observe`, `act` with the seven targets, `release`, `stop`. Through Servo
(`command_path: servo`), a joint's jog velocity is `jog_gain` (10 /s) times its distance to the
target (the short way round for a joint the URDF makes continuous), capped at `max_jog_velocity` (1
rad/s). Through the position controller (`command_path: position`, a forward controller of the arm's
positions that the bridge switches in for a client's control and back to the trajectory controller
after it), each joint's reference starts at its measured position and steps towards the target at up
to `max_jog_velocity`, never more than `max_lead_rad` (0.1 rad) off the measured position, so a
blocked joint presses with a bounded command. Targets and references count turns during a
client's control: from the joint state as control starts, which is where ros2_control's command
limits take the controller's commands from, the bridge counts a joint without stops' turns, and
`run_policy.py` puts a policy's targets on that turn, so a screw's target, turns away, is reached
the long way (the trajectory controller keeps such a joint within half a turn and cannot follow a
stream across it). Between controls the bridge reports such a joint as the joint states give it.
When no target has come for `target_timeout_s` (0.5 s) the bridge stops: Servo ramps the arm down,
or the controller holds it where it is. Each time a client takes control the gripper's goal is sent
again, since the skills may have moved the gripper meanwhile. The force guard (`max_force_n`,
`max_torque_nm`; 0 by default, off) tares `deft_estimation`'s tool wrench when the arm starts on a
client's targets, low-passes it (`wrench_filter_hz`, 5 Hz) and stops the arm once it has stayed past
either limit for `force_hold_s` (0.1 s), logging the largest wrench it saw when each control ends;
it refuses targets without that wrench, and after a trip, until a `release`. `stop`, which a skill
sends to take the arm back, refuses them the same way. Once a client's control ends (no targets,
`release`, `stop` or a trip) Servo is paused (`pause_service`), so the skills' next moves get the
arm's controller, and it is unpaused when targets come again; the position path holds the arm where
it is and hands it back to the trajectory controller instead. Parameters:
`config/lerobot_bridge.yaml`, then the robot's profile (its arm's joints and trajectory controller,
the gripper's joint and action) and its overlay for the bridge (the cameras and their topics, the
gripper's deadband and effort, `guarded_controller`, `command_path`), the robot's in
`<robot>_bringup/config/`.

## Tests

```bash
./scripts/manage.sh test deft_lerobot
```

`test_bridge_protocol` checks the frames' encoding and decoding (lengths, non-finite values), the
jog law, the position path's reference steps (the step and lead caps, turns) and the
force guard (tare, filter, hold time, torque, reset);
`test_lerobot_plugins` (pytest, in LeRobot's environment) runs the robot and the teleoperator
against a stub of the bridge: observations, the order of the targets, passive mode, release on
disconnect, a refused request and a bridge that does not answer.
