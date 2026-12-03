# kinova_gen3_lab: the Gen3's Isaac Lab tasks

`Gen3-PegInsert` is Isaac Lab's FORGE peg insertion (`isaaclab_tasks.contrib.forge`; Noseworthy
et al., [FORGE](https://arxiv.org/abs/2408.04587)) on the Kinova Gen3 and its 2F-85 instead of
the Franka: the last stage of an insertion, with the peg already in the gripper a few centimetres
over its hole. `Franka-Forge-PegInsert` is FORGE's own task, trained the same way, as the
reference. Both train with RSL-RL's PPO (`agents.py`: a two-layer LSTM before a 512-128-64 MLP).

```bash
docker exec -w /deft/data/lab -e PYTHONPATH=/deft/lab:/deft/ros_ws/src/robots/kinova_gen3 deft-sim \
    /isaaclab/isaaclab.sh -p /isaaclab/scripts/reinforcement_learning/train.py \
    --rl_library rsl_rl --task Gen3-PegInsert --external_callback kinova_gen3_lab.register \
    --num_envs 256 --max_iterations 300
```

It needs the simulator's robot files first, as the simulator does (`kinova_gen3_bringup`'s
README): `data/sim/kinova_gen3.urdf` and `data/sim/robotiq_description`.

`Gen3-Gearbox-Shaft`, `-GearA`, `-GearB`, `-Cap` and `-Slider` are the gearbox's stages
(`deft_lab.assembly`, `gen3_assembly.py`): the stage's part in the 2F-85 a little off its mate,
the arm under the simulator's joint position drives with its links' weight
(`kinova_gen3_bringup`'s `sim.yaml`), the vision module's colour camera at 640 x 360 on
`end_effector_link`. Gear B turns back and forth to find gear A's teeth, the cap twists 45 degrees
into its lock, and the cover starts 10 cm out along its rail with 40 s to slide in. The scripted
expert runs in many environments at once:

```bash
docker exec -w /deft/data/lab -e PYTHONPATH=/deft/lab:/deft/ros_ws/src/robots/kinova_gen3 deft-sim \
    /isaaclab/isaaclab.sh -p /deft/lab/run_stage_expert.py --task Gen3-Gearbox-Shaft \
    --num_envs 32 --rounds 3 --register kinova_gen3_lab.register
```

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

