# lab: Isaac Lab tasks for deft's robots

Isaac Lab 3.0 tasks on the same arms the simulator runs, and the policies they train for the stack.
`Piper-Reach` brings the Piper's tool centre point (`tcp`) to a target pose over the table; its
exported policy runs in the stack as `deft_controllers`' policy controller. `Gen3-PegInsert` puts a
peg in its hole with the Kinova Gen3, guided by the force at its wrist (below). Python because
Isaac Lab is Python.

## Train and export

In the sim container (`docker compose --profile sim up -d sim`), which carries Isaac Lab at
`/isaaclab`. Runs go to `data/lab/logs/rsl_rl/piper_reach/<date>_<time>/`. Training is headless
(Isaac Lab 3.0 opens a window only with `--viz kit`); stop the simulator first, one GPU job at a
time.

```bash
mkdir -p data/lab
docker exec -w /deft/data/lab -e PYTHONPATH=/deft/lab deft-sim \
    /isaaclab/isaaclab.sh -p /isaaclab/scripts/reinforcement_learning/train.py \
    --rl_library rsl_rl --task Piper-Reach --external_callback deft_lab.register \
    --num_envs 2048 --max_iterations 1000
```

Play loads the newest run's last checkpoint, exports it next to the run as
`exported/policy.onnx` (with its weights in `policy.onnx.data`) and then keeps playing; Ctrl-C it
once the file is there, or add `--viz kit` to watch the arms:

```bash
docker exec -w /deft/data/lab -e PYTHONPATH=/deft/lab deft-sim \
    /isaaclab/isaaclab.sh -p /isaaclab/scripts/reinforcement_learning/play.py \
    --rl_library rsl_rl --task Piper-Reach --external_callback deft_lab.register --num_envs 16
```

Then run it in the stack with `bringup.launch.py policy:=<run>/exported/policy.onnx` (see
`deft_controllers`' README). On an RTX 5090, 2048 arms for 1000 iterations take 22 minutes. That
policy brings the TCP within about 3 cm of its targets in Isaac Sim, through the stack's policy
controller, as in training; its orientation is still loose (about 40 degrees off), which longer
training or a heavier orientation reward should improve.

## The reach task

- The arm: the simulator's own robot USD (`sim/robot.py` converts the URDF, with `sim.yaml`'s joint
  drives) on its table, physics at 200 Hz. Each environment's arm is parsed on its own: the
  importer anchors the base with a fixed joint to the robot's own prim, which Isaac Lab's
  replication of the first environment does not carry over.
- Observations: joints 1 to 6 (positions in rad, velocities in rad/s, with noise of 5 mrad and
  0.02 rad/s, and up to one policy step late) and the target in the base frame (position in m,
  then the quaternion x, y, z, w).
- Actions, at 50 Hz: each joint's wanted position, which `deft_lab.actions` approaches under the
  velocity and acceleration caps, as the stack's policy runner does through MoveIt Servo. The
  joints, offsets, scale, caps and rates come from `deft_controllers/config/policy_runner.yaml`,
  so a trained policy always matches its runner.
- Targets: 15 to 30 cm in front of the base, up to 15 cm to either side, 3 to 10 cm above the
  table, the tool pointing down within 15 degrees and turned up to 90 degrees about the vertical;
  two targets in an episode of 12 s, starting from `ready`.
- Rewards: Isaac Lab's deployed reach task's keypoint tracking (keypoints 15 cm from the tool), and
  small penalties on the actions and their changes.
- Randomisation: the joints' start (0.125 rad around `ready`), the drives' stiffness (0.9 to 1.1
  times) and damping (0.75 to 1.5 times), joint friction, and the links' masses (0.8 to 1.2 times).

## The Gen3's peg insertion

`Gen3-PegInsert` is Isaac Lab's FORGE peg insertion (`isaaclab_tasks.contrib.forge`; Noseworthy
et al., [FORGE](https://arxiv.org/abs/2408.04587)) on the Kinova Gen3 and its 2F-85 instead of
the Franka: the last stage of an insertion, with the peg already in the gripper a few centimetres
over its hole. `Franka-Forge-PegInsert` is FORGE's own task, trained the same way, as the
reference. Both train with RSL-RL's PPO (`agents.py`: a two-layer LSTM before a 512-128-64 MLP).

```bash
docker exec -w /deft/data/lab -e PYTHONPATH=/deft/lab deft-sim \
    /isaaclab/isaaclab.sh -p /isaaclab/scripts/reinforcement_learning/train.py \
    --rl_library rsl_rl --task Gen3-PegInsert --external_callback deft_lab.register \
    --num_envs 256 --max_iterations 300
```

It needs the simulator's robot files first, as the simulator does (`kinova_gen3_bringup`'s
README): `data/sim/kinova_gen3.urdf` and `data/sim/robotiq_description`.

- The arm: the URDF the stack and the simulator use, imported with its fixed links kept so `tcp`
  is a body, without the camera frames, with a `force_sensor` frame between the flange and the
  gripper. Torque-controlled through FORGE's task-space impedance controller, capped at Kinova's
  39 N m (joints 1 to 4) and 9 N m (5 to 7). The 2F-85's linkage joints are driven to their mimic
  of the knuckle, whose spring grips the 8 mm peg with about 50 N.
- Observations: the tool's pose relative to a noisy estimate of the hole (as perception would
  give it), its velocities, the wrench at `force_sensor` with 2 N of noise (where Kortex reports
  its tool wrench estimate on the real arm) and the force limit of the episode.
- Actions, at 15 Hz: the tool's target relative to the hole, clipped to +-1 and scaled to
  FORGE's bounds, followed by the impedance controller; and FORGE's success prediction.
- Randomisation: FORGE's (the hole's pose, the peg in the hand, the controller's gains and dead
  zone, friction, mass, the force limit).
- Each environment's arm is parsed on its own, as in the reach task. The imported arm is a
  floating-base articulation held by a joint to the world, so its Jacobian carries six base
  columns, which `Gen3ForgeEnv` skips.
- A few environments in a thousand steps reach a NaN state (cause not found yet). Their torques,
  observations and rewards are zeroed until the next reset rewrites them (`Episode/nan_obs` counts
  them): Factory's action penalty is one norm over every environment's actions, so a single NaN
  would otherwise zero every reward.

## Files

| File | Holds |
|---|---|
| `deft_lab/__init__.py` | `register()`, the gym registration that `--external_callback` calls |
| `deft_lab/reach_env_cfg.py` | The reach task, on Isaac Lab's deployed reach task |
| `deft_lab/actions.py` | The ramped joint position action |
| `deft_lab/gen3_insertion.py` | The Gen3's peg insertion, on FORGE's environment |
| `deft_lab/agents.py` | RSL-RL's PPO settings: the reach task's MLP, the insertion tasks' LSTM |

The reach task is after Isaac Lab's deployed UR10e reach task, the insertion task its FORGE task
([isaac-sim/IsaacLab](https://github.com/isaac-sim/IsaacLab), `isaaclab_tasks/contrib/deploy/reach`
and `isaaclab_tasks/contrib/forge`).
