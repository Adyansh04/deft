# kinova_gen3_moveit_config

MoveIt 2 for the Kinova Gen3 7-DoF with a Robotiq 2F-85: the semantic description, pick_ik, OMPL
and Pilz, MoveIt Servo, and RViz. `kinova_gen3_bringup` starts it with `moveit:=true`.

```bash
ros2 launch kinova_gen3_bringup bringup.launch.py hardware:=mock motion:=true moveit:=true rviz:=true
```

## Groups and named poses

| Group | Joints | States |
|---|---|---|
| `arm` | `joint_1` to `joint_7`, chain `base_link` to `tcp` | `rest` (Kinova's Retract), `ready`, `view_left`, `view_right` |
| `gripper` | `robotiq_85_left_knuckle_joint` and its mimics | `open` (0 rad), `closed` (0.8 rad) |

`ready` holds the `tcp` 0.45 m ahead of the base and 0.30 m above it, pointing down and closing
across the table; the wrist camera then looks straight down from 0.43 m. `view_left` and
`view_right` turn it 0.3 rad about `joint_1`. Every state keeps the joints that turn without limit
away from +-pi, where MoveIt's bounds for them end (Kinova's Retract is mirrored to `joint_3` at 0).

## Limits

`config/joint_limits.yaml` holds Kinova's specification: 1.3963 rad/s on joints 1 to 4,
1.2218 rad/s on joints 5 to 7 and 8.6 rad/s^2, run at 0.2 of both unless a request sets other
scalings. Pilz's straight lines go at most 0.25 m/s, half the arm's 0.5 m/s Cartesian maximum.

## Credits

The pairs of links never checked for collision come from Kinova's
[kinova_gen3_7dof_robotiq_2f_85_moveit_config](https://github.com/Kinovarobotics/ros2_kortex/tree/main/kortex_moveit_config)
(BSD-3-Clause), commit `b2aa46b`.
