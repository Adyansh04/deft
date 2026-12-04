# lab: deft's shared Isaac Lab helpers

Isaac Lab 3.0 helpers every robot's training tasks build on. Each robot's tasks live in its own
folder on its branch (`ros_ws/src/robots/<robot>/<robot>_lab/`, with a `register()` that
`--external_callback <robot>_lab.register` calls), so a robot's training never touches another's.
Python because Isaac Lab is Python.

| File | Holds |
|---|---|
| `deft_lab/actions.py` | The ramped joint position action: a policy's joint targets approached under the velocity and acceleration caps of `deft_controllers`' policy runner, as the stack runs it |
| `deft_lab/assembly.py` | A contact task's stage as vectorized environments: the scene from `tasks/<task>/task.yaml` (the simulator's part USDs), the part held off its mate, joint-target actions as the stack records them, domain randomization (friction, masses, drive gains, lighting, part colours) and a scripted expert (`StageExpert`) |
| `run_stage_expert.py` | Runs a stage's expert in many environments: successes and episodes a wall hour; `--record` writes each successful episode as numpy, `--overview` a clip of every environment from a headless viewport |
| `episodes_to_lerobot.py` | Turns those episodes into a LeRobot dataset with a stack dataset's features (`--like`), in LeRobot's environment |
| `eval_policy.py` | Runs a trained policy in a stage's environments, the policy in the loop: episodes seated, let go and still seated |
| `policy_server.py` | Serves the trained LeRobot policy to `eval_policy.py` for every environment at once, in LeRobot's environment (the sim image has no LeRobot) |
| `policy_link.py` | The two's messages over a local socket: numpy archives (no pickles), each after its length |

Training runs in the sim container (`docker compose --profile sim up -d sim`), headless, one GPU job
at a time, with `/deft/lab` and the robot's folder on `PYTHONPATH`, for example on robot/piper:

```bash
docker exec -w /deft/data/lab -e PYTHONPATH=/deft/lab:/deft/ros_ws/src/robots/piper deft-sim \
    /isaaclab/isaaclab.sh -p /isaaclab/scripts/reinforcement_learning/train.py \
    --rl_library rsl_rl --task Piper-Reach --external_callback piper_lab.register
```
