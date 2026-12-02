# lab: deft's shared Isaac Lab helpers

Isaac Lab 3.0 helpers every robot's training tasks build on. Each robot's tasks live in its own
folder on its branch (`ros_ws/src/robots/<robot>/<robot>_lab/`, with a `register()` that
`--external_callback <robot>_lab.register` calls), so a robot's training never touches another's.
Python because Isaac Lab is Python.

| File | Holds |
|---|---|
| `deft_lab/actions.py` | The ramped joint position action: a policy's joint targets approached under the velocity and acceleration caps of `deft_controllers`' policy runner, as the stack runs it |

Training runs in the sim container (`docker compose --profile sim up -d sim`), headless, one GPU job
at a time, with `/deft/lab` and the robot's folder on `PYTHONPATH`, for example on robot/piper:

```bash
docker exec -w /deft/data/lab -e PYTHONPATH=/deft/lab:/deft/ros_ws/src/robots/piper deft-sim \
    /isaaclab/isaaclab.sh -p /isaaclab/scripts/reinforcement_learning/train.py \
    --rl_library rsl_rl --task Piper-Reach --external_callback piper_lab.register
```
