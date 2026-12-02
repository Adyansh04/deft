# AgileX Piper

The AgileX Piper on deft: a 6-DoF arm with a parallel gripper, driven over CAN, with a Percipio
GM461-E1 wrist camera. It runs in `ros2_control`'s mock, in Isaac Sim and on the real arm.

| Folder | What it holds |
|---|---|
| [`piper_description`](piper_description/README.md) | The URDF and meshes, with `ros2_control` for the mock, Isaac Sim and the real arm |
| [`piper_moveit_config`](piper_moveit_config/README.md) | MoveIt: the SRDF, kinematics, joint limits and planning |
| [`piper_bringup`](piper_bringup/README.md) | The launch files, controllers, the robot's profile (`config/robot.yaml`), the overrides for the core's nodes and the Isaac Sim config (`config/sim.yaml`) |
| [`piper_driver`](piper_driver/README.md) | The CAN protocol and tools for the real arm |
| [`piper_hardware`](piper_hardware/README.md) | The `ros2_control` hardware interface for the real arm |
| [`piper_lab`](piper_lab/README.md) | The Isaac Lab reach task (`Piper-Reach`) |
| `scripts/` | The run scripts (`scripts/run/`) and the host's CAN setup (`setup-host.sh`) |
| `sim_test/` | Tests of the Piper's simulator config |

The core's packages are on `main` and in every robot branch
([Architecture](../../../../docs/ARCHITECTURE.md)).

## Run

On the host, from the repository root:

```bash
cp .env.example .env
./scripts/manage.sh start
./scripts/manage.sh build
./scripts/manage.sh test
./scripts/manage.sh exec
```

`start` builds the dev image (`docker/dev/Dockerfile`) on first use and starts the container;
`exec` opens a shell in it with the workspace sourced.

### In simulation

```bash
./ros_ws/src/robots/piper/scripts/run/sim.sh moveit
```

This starts Isaac Sim headless in the sim container (`docker/sim/Dockerfile`, built on first use
with `docker compose --profile sim build sim`) with the arm on a table, four 5 cm cubes (or a
task's parts: [tasks/](../../../../tasks/README.md)) and the wrist camera, then the stack on
`hardware:=isaac`, on the simulator's clock. The first start compiles shaders for a few minutes.
`piper_bringup/config/sim.yaml` sets the physics and render rates, the world and the camera.

```bash
./ros_ws/src/robots/piper/scripts/run/sim.sh mission
```

adds SAM 3.1, GraspGenX, the pick and place skills (`deft_skills`) and the behaviour tree executor
(`deft_bt`), with a pane that sends a `PickAndPlace` run (the red cube to the table's left third)
each time Enter is pressed. `./ros_ws/src/robots/piper/scripts/run/real.sh mission enable:=true`
does the same on the real arm; any motion there needs the operator at the arm.

With a stack on the real arm running (`./ros_ws/src/robots/piper/scripts/run/real.sh arm`),
`./ros_ws/src/robots/piper/scripts/run/sim.sh shadow` starts Isaac Sim as its digital twin: the
simulated arm follows `/joint_states`, publishes its own state on `/shadow/joint_states` and
renders its wrist camera under `/shadow/wrist_camera`, next to the real camera's images. The twin
publishes no `/clock` and has no cubes.

For a simulator on another machine (a GPU server),
`LIVESTREAM=true ./ros_ws/src/robots/piper/scripts/run/sim.sh moveit` streams Isaac Sim's UI over
WebRTC instead of rendering to a window: connect NVIDIA's Isaac Sim WebRTC Streaming Client to
that machine (49100/tcp and 47998/udp). The stream has no authentication, so keep it on a trusted
network. On the real arm everything runs on the local PC.

### Datasets with LeRobot

[`deft_lerobot`](../../core/deft_lerobot/README.md) connects LeRobot to the stack: an operator
drives the arm with the keyboard jog while `lerobot-record` records the joint positions, the
commanded positions and the wrist image into a local LeRobot dataset; a LeRobot policy's joint
targets go through MoveIt Servo, which checks them for collisions and joint limits.

### Training a policy

[`piper_lab`](piper_lab/README.md) trains a reach policy in Isaac Lab on the simulator's own arm
and exports it to ONNX; `bringup.launch.py policy:=<file>` loads it into `deft_controllers`'
policy controller, which takes over from the trajectory controller and moves the tool to target
poses.

### Recording and plots

```bash
ros2 launch piper_bringup record.launch.py profile:=mission
plotjuggler4
```

`record.launch.py` writes MCAP bags to `data/bags/` (profiles in `piper_bringup`'s README);
PlotJuggler 4, in the dev image with its ROS 2 extensions, plots live topics and bags.

## Guides

- [The real arm](docs/real-arm.md): setup, read-only first, moving it, ending safely.
- [Simulation](docs/simulation.md): Isaac Sim's variants, options and topics.
- [Missions](docs/missions.md): behaviour trees over the pick and place skills.
- [The mock arm and the camera alone](docs/mock-and-camera.md).

Each package's README lists its nodes, topics, parameters and tests.

## Credits

- [piper_sdk](https://github.com/agilexrobotics/piper_sdk) by AgileX Robotics (MIT): the CAN
  protocol reference for `piper_driver`.
- [piper_ros](https://github.com/agilexrobotics/piper_ros) by AgileX Robotics (MIT): the robot
  description and its collision meshes.
- [MuJoCo Menagerie's agilex_piper](https://github.com/google-deepmind/mujoco_menagerie/tree/main/agilex_piper)
  by RosenYin (MIT): the coloured visual meshes, merged per link and colour.
