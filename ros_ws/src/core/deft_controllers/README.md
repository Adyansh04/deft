# deft_controllers

Controllers that move the arm:

- `deft_controllers/GuardedMotionController`, a `ros2_control` controller for guarded moves: the
  tool goes along a straight line until a force condition holds, and the stop starts on the
  control cycle it holds. Contact stages use it to stop on force instead of pushing a position
  target into a part. It also runs compliant screws: the held part turned along a thread under a
  light force, the arm giving way across the axis.
- `policy_runner`, a node that moves the arm with a trained reach policy (ONNX) through MoveIt
  Servo.

## Guarded moves

### Run

The controller sits in the robot's `controllers.yaml` (type
`deft_controllers/GuardedMotionController`, the parameters below) and bringup loads it inactive.
It claims the arm joints' position commands, so it takes over from the trajectory controller for
a move:

```bash
ros2 control switch_controllers --activate guarded_motion_controller --deactivate arm_controller
ros2 action send_goal /guarded_motion_controller/guarded_move deft_msgs/action/GuardedMove \
  "{direction: {z: -1.0}, distance_m: 0.05, speed_m_s: 0.01, stop_when: [{signal: 0, comparison: 0, threshold: 5.0}]}"
ros2 control switch_controllers --activate arm_controller --deactivate guarded_motion_controller
```

That move goes up to 5 cm down at 1 cm/s and stops once the tool presses down with more than
5 N. `deft_skills` switches the controllers itself around the moves it makes.

### How it moves the arm

- Active, it holds the arm where the controller before it left it (its last command, else the
  measured positions).
- A goal first holds still for `tare_s` and takes the mean estimated wrench as its bias, unless
  `keep_tare` reuses the previous move's (for a move that starts in contact).
- The tool then follows the line at its orientation where the move started: a jerk-limited
  profile (Ruckig) under `max_speed_m_s`, `max_acceleration_m_s2` and `max_jerk_m_s3`, turned
  into joint commands by closed-loop inverse kinematics (damped least squares; a 7-joint arm's
  spare motion is pulled towards where the move started). Each joint command is capped at
  `max_joint_velocity_rad_s`. A `compliant` goal gives way across the line to the forces that
  arise during the move, as a screw does across its axis (`screw_lateral_stiffness_n_m`,
  `screw_admittance_m_s_per_n`, `screw_max_speed_m_s`, `screw_max_offset_m`): a part drawn out
  of a close fit centres in it instead of being dragged against its walls.
- Every cycle it estimates the external wrench at `tip_link` from the joint torques (the gravity
  model of the URDF, as `deft_estimation` does), removes the bias and low-passes it at
  `filter_cutoff_hz`. A condition counts after `min_elapsed_s` of motion and once it has held for
  `debounce_cycles` cycles; on that cycle the profile switches to a stop under the same caps, and
  the arm holds where it comes to rest.
- Conditions: the force against the motion (what the tool presses along its direction), the
  force's magnitude or the torque's, each above or below a threshold; any one stops the move.
- It faults and holds, aborting the goal, on a joint state that is missing or not finite, a joint
  command that would come within `joint_limit_margin_rad` of its limit, or a joint lagging its
  command by more than `max_tracking_error_rad` (the arm is blocked or slipping).
- The control loop allocates nothing and never blocks (`test_guarded_motion` counts allocations).

### Action

`~/guarded_move` (`deft_msgs/action/GuardedMove`): one goal at a time, the next refused until it
ends. A move that covers its distance or stops on a condition succeeds, with the outcome, the
condition, the travel and the wrench at the stop in the result; a cancel brings the tool to rest
under the caps; a fault aborts. Feedback at `feedback_rate_hz`: the travel and the force against
the motion.

`~/controller_state` (`control_msgs/JointTrajectoryControllerState`): while the controller is
active, what it commands each joint (`reference`) and where each joint is (`feedback`), as the
joint trajectory controller publishes them, so a recorder takes the commands from whichever runs.

### Screws

`~/screw` (`deft_msgs/action/ScrewMove`) turns the held part along a thread about the part's own
axis (the goal's `point` and `axis`, so a part held off the tool's axis turns in place), with the
arm compliant, the way industrial nutrunners find and follow a thread:

1. Contact: after the tare, the tool goes along the axis until it presses with 70 % of the axial
   force (up to `screw_approach_m`, else STUCK).
2. Start search: it turns the unscrew way under the force until the part drops by a quarter
   pitch (its thread falling into the mate's start), or for the goal's `backspin_rad` (a turn).
   Held back by `screw_torque_nm` while turning back, the part is caught: it backs off.
3. Run-down: it turns the screw way. Along the axis the tool gives way until it presses with the
   force (admittance `screw_admittance_m_s_per_n`, carried along the thread's advance); across
   the axis it gives way to the flanks' force on a soft spring (`screw_lateral_stiffness_n_m`, at
   most `screw_max_offset_m`), so the thread centres the part.
4. It stops when the torque about the axis reaches `screw_torque_nm`, or when the part advances
   less than half the thread's advance over an eighth of a turn. After half a turn or more that
   has followed the thread, that is SEATED; earlier it is a jam: it backs off a quarter turn
   against the turn that jammed, without pressing, and starts again from contact, up to
   `screw_tries` times, then STUCK, as after `max_turns` of run-down.

A twist is a screw of pitch 0 (a bayonet): it presses the part on as in step 1, then turns it
`max_turns` under the force, slowing to stop on that turn, and ends SEATED; held back by the
torque before the last tenth of its turn, it ends STUCK. Every turn ramps under
`screw_turn_acceleration_rad_s2`. A 7-joint arm's posture turns with the
wrist joint whose axis is the screw's, so the spare joint stays put over many turns. A screw
that seats succeeds; a stuck one aborts with outcome STUCK; feedback gives the phase, the net turn
and advance, the axial force, the torque about the axis and the give across it. A joint that lags
its command faults the screw like a guarded move, and the message names the joint.

```bash
ros2 action send_goal /guarded_motion_controller/screw deft_msgs/action/ScrewMove \
  "{axis: {z: -1.0}, point: {x: 0.5, y: 0.15, z: 0.06}, pitch_m: 0.004, right_handed: true, max_turns: 4.0}"
```

### Parameters

The robot's values in its bringup's `controllers.yaml`; code defaults in brackets.

| Parameter | Meaning |
|---|---|
| `joints` | The arm's joints, the chain from `base_link` to `tip_link` in its order |
| `base_link`, `tip_link` | The frame of lines and wrenches; the tool's link |
| `default_speed_m_s`, `max_speed_m_s` | A goal's speed when it gives none (0.01), and the cap (0.05) |
| `max_acceleration_m_s2`, `max_jerk_m_s3` | Caps along the line, for moving and stopping (0.5, 5) |
| `max_joint_velocity_rad_s` | Cap of each joint command (0.5) |
| `joint_limit_margin_rad` | Kept inside each joint's URDF limits (0.02) |
| `max_tracking_error_rad` | Largest lag of a joint behind its command (0.1) |
| `tare_s` | Standing still to take the bias (0.2) |
| `min_elapsed_s` | Motion before a condition counts (0.05) |
| `filter_cutoff_hz`, `debounce_cycles` | Wrench low-pass (20) and cycles a condition must hold (2) |
| `position_gain`, `orientation_gain`, `nullspace_gain`, `damping` | Inverse kinematics (20/s, 20/s, 1/s, 0.01) |
| `feedback_rate_hz` | Feedback while a move runs (50) |
| `screw_force_n`, `screw_turn_rate_rad_s`, `screw_lateral_stiffness_n_m`, `screw_torque_nm` | A screw's axial force, turn rate, stiffness across the axis and seating torque when its goal gives none (3 N, 0.5 rad/s, 500 N/m, 0.3 N m) |
| `screw_max_turn_rate_rad_s`, `screw_turn_acceleration_rad_s2` | Cap of a screw's turn, below `max_joint_velocity_rad_s` (1.0), and its acceleration (10) |
| `screw_admittance_m_s_per_n`, `screw_max_speed_m_s`, `screw_max_offset_m` | How fast the tool gives way to a force (0.001), at most (0.005), and its farthest offset across the axis (0.002) |
| `screw_approach_m`, `screw_tries` | How far a screw looks for the thread (0.01) and its tries after a jam (3) |

The cycle is the controller manager's `update_rate`. The design follows the guarded moves of
Intrinsic's ICON ([Intrinsic Core](https://github.com/intrinsic-ai/intrinsic-core), Apache 2.0):
conditions evaluated between sensing and control, the stop started on the same cycle.

## Reach policy

`policy_runner` moves the arm with a reach policy (ONNX, from the robot's Isaac Lab reach task)
through MoveIt Servo: the tool goes to a target pose, the joints moving under velocity and
acceleration caps, and Servo checks every command for collisions, joint limits and
singularities.

### Run

Bringup starts it, inactive, when given a policy (`policy.onnx`, with its `policy.onnx.data`
beside it) and Servo:

```bash
ros2 launch <robot>_bringup bringup.launch.py hardware:=isaac motion:=true moveit:=true servo:=true policy:=/deft/data/policies/reach/policy.onnx
ros2 service call /policy_runner/set_active std_srvs/srv/SetBool "{data: true}"
ros2 topic pub --once /policy_runner/target_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: base_link}, pose: {position: {x: 0.25, y: 0.0, z: 0.07}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}}}"
ros2 service call /policy_runner/set_active std_srvs/srv/SetBool "{data: false}"
```

That target is 7 cm above the table, 25 cm in front of the base, the tool pointing down. The
policy was trained from SRDF `ready` with targets 15 to 30 cm in front, 15 cm to either side and 3
to 10 cm above the table, tilted at most 15 degrees: move to `ready` first, and keep targets in
that box. On the real arm, the first run of a policy goes at reduced caps, with the user's go.

### How it moves the arm

- `~/set_active` true switches Servo to joint jogs and starts from the measured positions, at rest;
  it is refused before every joint has a state on `/joint_states` or while Servo is not running.
  The joints hold until a target arrives; a target sent while inactive is ignored.
- At `policy_rate_hz` (50 Hz, every fourth of the 200 Hz ramp steps) the policy reads joints 1 to
  6 (positions in rad, velocities in rad/s) and the target (position in m, then the quaternion x,
  y, z, w, in `base_link`), and gives one action per joint.
- Each action sets the joint's wanted position: `action_offset` plus `action_scale` times the
  action, inside the URDF's limits.
- Every ramp step `JointRamp` moves each joint's command towards it: the commanded velocity is the
  fastest from which the joint still stops at the wanted position, at most `max_velocity`, and
  changes by at most `max_acceleration`. The jog sent to Servo, stamped on the ROS clock, is that
  velocity plus `tracking_gain` (5/s) times the gap between the command and the measured
  position, at most `max_velocity`: Servo moves on from the measured state, so without it a
  tracking lag would stay as a shortfall.
- A target in another frame, or with a non-finite position or no orientation, is ignored. If
  inference fails, or an action is not finite, the joints come to rest where they are.
  `~/set_active` false brings them to rest under the caps, then the runner stops sending.
- The Isaac Lab task trains with the same law (`lab/deft_lab/actions.py`) and reads its values
  from this node's parameters, so the two never disagree.

### Topics and services

| Name | Type | Direction |
|---|---|---|
| `/joint_states` | `sensor_msgs/JointState` | In, sensor data QoS |
| `~/target_pose` | `geometry_msgs/PoseStamped` | In, reliable, depth 1 |
| `/servo_node/delta_joint_cmds` | `control_msgs/JointJog` | Out, at `jog_rate_hz` while active |
| `~/set_active` | `std_srvs/SetBool` | Service |
| `/servo_node/switch_command_type` | `moveit_msgs/ServoCommandType` | Called on activation |

### Parameters

In `config/policy_runner.yaml`: `joints`, `model_path` (set by the launch), `frame`
(`base_link`), `policy_rate_hz` (50), `jog_rate_hz` (200, the training's physics rate),
`action_offset` (`ready`), `action_scale` (0.5 rad), `max_velocity` (1 rad/s, a third of the
firmware's cap), `max_acceleration` (0.5 rad/s^2, the firmware's cap), `tracking_gain` (5/s), and
Servo's topic and service. The joint limits come from `robot_description` (the launch expands
`<robot>_description`). A policy works only with the values it was trained with: retrain after
changing any of them.

### Dependencies

ONNX Runtime 1.24 (CPU) from `onnxruntime_vendor`. Inference runs single-threaded on buffers bound
at start.

## Tests

```bash
./scripts/manage.sh test deft_controllers
```

- `test_guarded_motion` plays a 6-joint and a 7-joint arm (gravity plus a spring wall) against
  the guarded motion's logic: the line and its speed cap, the stop soon after the force crosses
  its threshold, the tare, keeping the tare to stop when contact is lost, cancel, the faults
  (bad reading, an arm that does not follow, joint limits), refused goals, and that the control
  loop's calls allocate nothing. Against a simulated thread (a helix with a start, a shoulder and
  centring flanks) it checks that a screw finds the start, runs down, seats and centres a part
  held off the tool's axis whose thread missed the post's, that a twist turns its angle and stops
  there and ends stuck when held back, that a 7-joint arm keeps its spare joint over the turns, that a jam is
  backed off and ends stuck, as do a face without a thread and nothing to touch, and cancel.
- `test_load_guarded_motion_controller` loads the controller through the controller manager.
- `test_joint_ramp` checks the policy's motion law step by step against the training action, its
  caps, that it arrives without overshooting by more than about 2 mrad, the joint limits, stopping
  on a non-finite action, the velocities it reports, and that it refuses inconsistent limits and
  caps.
