# deft_skills

The robot's manipulation skills on one table: move to a named pose, look at the workspace, find
objects by name, pick one and place it. Each skill is an action; a behaviour tree or a person
calls them one at a time. `task_scene` keeps a contact task's parts in MoveIt's planning scene.

## Run

With the stack (the robot's bringup (`<robot>_bringup`) with `moveit:=true`), `segment_objects` and `compute_grasps`
(`deft_perception`) running:

```bash
ros2 launch deft_skills skills.launch.py
ros2 action send_goal /pick_object deft_msgs/action/PickObject "{prompt: red cube}"
ros2 action send_goal /place_object deft_msgs/action/PlaceObject "{mode: free, region: left}"
```

Against Isaac Sim, add `use_sim_time:=true` (`./scripts/run/sim.sh moveit` starts the simulator and
the stack). `robot:=<prefix>` (required) picks the robot: its `<prefix>_description`,
`<prefix>_moveit_config` and `<prefix>_bringup` packages supply MoveIt's description and both
robot files below, as `robot:=kinova_gen3` does for the Kinova Gen3.

Waits for the arm, the gripper, the camera and settling parts count on the node's clock: the
simulator's with `use_sim_time:=true`, which runs as slow as a twentieth of real time while parts
touch. A clock that stands still for 10 s of wall time (a stopped simulator) ends every such wait.

## Interfaces

| Name | Type | What it does |
|---|---|---|
| `move_arm_to_named_pose` | `deft_msgs/action/MoveArmToNamedPose` | Moves to an SRDF state (`rest`, `ready`, `view_left`, `view_right`) |
| `view_workspace` | `deft_msgs/action/ViewWorkspace` | Points the wrist camera at `full`, `left`, `middle` or `right` |
| `find_objects` | `deft_msgs/action/FindObjects` | Segments a prompt in each view in turn; returns the first view's objects (pose, size, score) |
| `pick_object` | `deft_msgs/action/PickObject` | Finds the best match of a prompt, asks GraspGenX for grasps, ranks and tries them |
| `place_object` | `deft_msgs/action/PlaceObject` | Puts the held object on a free spot: in a region (`free`), at `relative` (-1 to 1) or `metric` coordinates, or next to an `anchor` object |
| `place_target` | `deft_msgs/srv/PlaceTarget` | Where a place goal's target lies, and whether the arm reaches above it |
| `run_stage` | `deft_msgs/action/RunStage` | Runs one stage of a contact task (`task.file`): grasps its part, puts it on its mate, screws or twists it home, or with `take_apart` takes it back off (below) |

One skill runs at a time: a goal sent while one runs is rejected. A cancel stops the arm's move
and ends the skill between its steps. Picks and places report their phase (`finding`,
`planning_grasps`, `moving_above`, `descending`, `closing`, `lifting`, `releasing`, ...) as
feedback.

Topics in: the wrist camera's `/wrist_camera/color/image_raw`, `/wrist_camera/depth/image_raw`
(16UC1 millimetres or 32FC1 metres, aligned to colour) and `/wrist_camera/color/camera_info`, and
TF. Calls: `segment_objects`, `compute_grasps`, MoveIt's `compute_ik` and `move_group`, and the
gripper controller's `ParallelGripperCommand` action.

Topics out, for RViz (the robot's bringup (`<robot>_bringup`)'s `rviz/mission.rviz`), each latched (the last stays for a
late viewer):

| Topic | Type | What |
|---|---|---|
| `~/segmentation` | `sensor_msgs/msg/Image` | The last segmented image with its masks, prompts and scores |
| `~/object_points` | `sensor_msgs/msg/PointCloud2` | The kept objects' own points, in the planning frame |
| `~/objects` | `visualization_msgs/msg/MarkerArray` | Each kept object's box and its label with its score |
| `~/grasps` | `visualization_msgs/msg/MarkerArray` | The ranked grasps as gripper outlines (the first `visualization.max_grasps`, yellow best to red), the one being tried green |

## Task scene

`task_scene` keeps MoveIt's planning scene in step with a task's parts (`tasks/<task>/task.yaml`),
so planning and MoveIt Servo know where the fixture and every part are. Each part with collision
shapes becomes a collision object of its meshes. Its pose comes from `/sim/objects`
(`tf2_msgs/TFMessage`, child frame = the part's name, in `world`): Isaac Sim's ground truth, or a
publisher of the fixture's calibrated pose on the real arm. A part that moves more than 0.1 mm
or 0.002 rad is moved in the scene within `update_period_s` (0.1 s).

```bash
ros2 launch deft_skills task_scene.launch.py task_file:=/deft/tasks/assembly/task.yaml \
    use_sim_time:=true
ros2 service call /task_scene/attach deft_msgs/srv/AttachPart "{part: ring, attach: true}"
ros2 service call /task_scene/allow_contacts deft_msgs/srv/AllowContacts \
    "{first: [collar], second: [base], allowed: true}"
```

| Service | Type | What it does |
|---|---|---|
| `~/attach` | `deft_msgs/srv/AttachPart` | Attaches a part to the arm's TCP (it may touch the gripper's touch links, both from the robot's profile), or detaches it back into the world |
| `~/allow_contacts` | `deft_msgs/srv/AllowContacts` | Allows or forbids contacts between pairs of parts or links (`first[i]` with `second[i]`) in the allowed collision matrix |

A stage that mates two parts allows their contact for its duration: MoveIt Servo halts the arm
before a contact the matrix forbids. `bringup.launch.py task_file:=...` starts the node with the
stack; its parameters are in `config/task_scene.yaml`.

## Task stages

Started with the same task (`skills.launch.py task_file:=...`), the skills run the stages of its
`task.yaml` (see [tasks/README.md](../../../../tasks/README.md)) through `run_stage`:

```bash
ros2 action send_goal --feedback /run_stage deft_msgs/action/RunStage "{stage: ring}"
```

A stage takes its part where MoveIt's scene has it and grasps it with the grasp (of the part's
symmetry) that the arm reaches both there and above the part's mate. It lifts the part (attached
in the scene) and looks where it sits in the fingers: let go of in the scene for
`task.scene_settle_s`, the part shows where it was last measured. It then brings the part, not the
grasp, above its mate and down in a straight line (Pilz LIN at `task.insert_velocity_scale`),
then:

- `insert`: lets go where the goal is. With a `guide` (`tasks/README.md`) the part is first
  aligned out of contact from where the scene sees it, then goes its last millimetres in moves
  pressed a little further; where a move gains no depth it backs out, aligns again and comes in at
  the next point of a spiral round the axis. On a robot with guarded moves (its overlay names
  `guarded.controller`) those moves are guarded: each stops once the part presses along it with
  more than `task.insert_force_n`, at `task.insert_speed_m_s`, and the descent's later moves keep
  its first tare, taken out of contact, so the threshold bounds the whole force on the part.
- `screw`: turns the part `task.screw_step_deg` a move from where the scene sees it, pressed
  `task.screw_preload_m` below the height its thread gives it, so the thread sets how far it goes
  down, until it is within `task.screw_seated_m` of its seat. When `joint6` comes within
  `task.wrist_margin_rad` of its limit the fingers let go, the wrist turns back half a turn and
  the fingers close on the part's flats again at the grasp's height on it. A thread that has not
  taken the part after its turns and `task.screw_search_turns` more fails the stage.
- `twist`: turns the part in place by the stage's twist, in moves of at most
  `task.max_turn_step_deg`.

A stage named in `task.policy_stages` (comma separated, empty by default) is inserted by its
trained policy instead: the part goes in a straight line to where the policy's episodes started
(the goal turned back by the stage's turn, backed off to a guided insert's guide start or by
`approach_m`), then `deft_lerobot`'s `run_policy.py --serve` at `task.policy_endpoint` runs the
policy until it has let go, for at most `task.policy_timeout_s` of the robot's clock (the
simulator's in simulation). A cancel, or that time passing, sends the bridge at
`task.policy_bridge` `stop`, which takes the arm back from the policy.

The fingers then open, the arm rises and the part's pose in the scene is checked against its
goal (`task.goal_tolerance_m`, `task.goal_tolerance_deg`). After a learned insertion the arm
rises with the fingers (`touch_links`) allowed to touch what the part went into: a policy can end
with the fingertips on it, a nut run down to its base. The fingers may touch the part, and the
stage's contacts are allowed, only while the stage runs. The part's goal and the path to it come
from the task, its pose and its mate's from the scene: ground truth in the simulator.

With `take_apart: true` the stage runs backwards, and a task's stages taken apart in reverse order
undo it (`deft_bt`'s `DisassembleStages`): the fingers take the part where it sits, with a grasp the
arm reaches there and above where the part lay before the stage (`scene.start`). On a robot with
guarded moves the arm then gives way across the part's axis so it centres over the part: closing on
a part in a close fit, the fingers push it into the fit's wall. A screw is turned up its thread and
a twist back to its entry, in moves of at most `task.max_turn_step_deg`, each from where the part is
measured with the arm at rest, so a turn the fingers slip on is made up, until the part is where its
motion started or its moves stop gaining on it. On a robot with guarded moves the turns go through
the guarded motion controller, about the part's own axis as measured and free across it (a twist
pressed lightly onto its seat, a screw drawn lightly out, either turned with up to
`task.breakaway_torque_nm`), as a stiff turn tilts a part in its mate's play until it binds and a
turn about the mate's axis levers a part that sits off it; elsewhere they are stiff, about the
mate's axis. The part backs off along the axis its goal gives it on its mate (on a robot with
guarded moves, a guarded pull that a force past `task.pull_force_n` stops, free across the axis for
a part that turned on), rises by `pick.lift_m`, and fails the stage if it left the fingers. It is
carried above its start, lowered to `task.drop_m` above it and let go, and must end within
`task.start_tolerance_m` of its start.

```bash
ros2 action send_goal --feedback /run_stage deft_msgs/action/RunStage "{stage: cap, take_apart: true}"
```

## How a pick works

1. Look at the table from the first view that shows the prompt; turn each mask into the object's
   points from the depth image, keeping only what stands on the table.
2. Send the points to `compute_grasps`; rank the grasps by score, uprightness, depth over the
   object, opening and contact spread, within the pads' and the table's limits.
3. For the best grasps (each also turned half a turn about its approach): move above, go down in
   a straight line (Pilz LIN), close, check that the fingers stopped at the object's width, lift.
4. Attach the object to the TCP in MoveIt's planning scene and return to `ready`.

A place looks at the region from its own view, then from the other views when the gripper and the
held object hide the free table under the camera. It takes the free spot (no object within
`free_radius_m` or the object's own radius, at most `max_reach_m` from the arm's base) nearest the
region's centre and the robot, and puts the object down there with the attitude it was picked in,
turned as needed.

## Parameters

Three files, the later ones winning, and no defaults in code (a key none of them sets stops the
node and names the key):

1. `config/skills.yaml`: the skills' own settings, with units and reasons.
2. The robot's profile (`robot_config`, by default `<robot>_bringup/config/robot.yaml`): the arm's
   planning group, TCP and ready state, the gripper's action, joint, opening table, pads and touch
   links, and the camera's frame, topics and fields of view (`deft_robot` reads it).
3. The robot's values for the skills (`robot_overrides`, by default
   `<robot>_bringup/config/overrides/deft_skills.yaml`).

The ones to know:

- `arm`, `camera.name`: the arm and camera in the profile this node uses (empty: the only one).
- `table.*`, `workspace.*` (overlay): the table's top in the planning frame, which must agree with
  the simulator's `sim/config/sim.yaml`, and the part of it the skills find on and place on (its
  thirds across are the regions `left`, `middle` and `right`).
- `gripper.*`: the effort sent with gripper goals (overlay) and the held-object checks, in metres
  between the pads; the profile's opening table turns them into the gripper joint.
- `grasp.*`: the grasp limits and ranking weights; the widths the fingers take and their reach
  over an object are the robot's (overlay).
- `view.*`: the views and the SRDF states that show the workspace (overlay).
- `pick.*`, `place.*`: approach and lift heights (overlay), and `place.max_reach_m`, beyond which
  the arm cannot come down from above (with the robot's gripper straight down it reaches 0.08 to
  0.12 m above the top within 0.33 m of its base).
- `guarded.*` (overlay): the guarded motion controller (`deft_controllers`) and the frame its
  lines are in, and the trajectory controller it takes the arm over from. `ArmMotion` switches the
  arm to it for a guarded move and back before the next MoveIt move.
- `task.*`: the contact task (`task.file`), the speeds of its insertions and turns, the force that
  stops a guarded insert, the wrist's margin before a screw regrasps, and how far a stage's part
  may end from its goal (taken apart: from its start, let go `task.drop_m` above it). A task's
  `opening_m` and `task.held_min_m`, `task.squeeze_m` are each finger's opening from closed, in
  metres; the profile's opening table turns them into the gripper joint.

## Tests

```bash
./scripts/manage.sh test deft_skills
```

`test_skills_core` covers the geometry without ROS: grasp ranking, object clouds, free spots, place
targets, view planning, SRDF states and a task's stages (parsing, grasps, the screw's and twist's
paths).
