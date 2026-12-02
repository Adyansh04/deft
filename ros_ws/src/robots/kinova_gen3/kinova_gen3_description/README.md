# kinova_gen3_description

The Kinova Gen3 7-DoF with its vision module and a Robotiq 2F-85, for deft: the URDF with the
wrist camera's frames and the `ros2_control` system chosen by `hardware`.

```bash
xacro "$(ros2 pkg prefix kinova_gen3_description)/share/kinova_gen3_description/urdf/kinova_gen3.urdf.xacro" hardware:=mock
```

| Argument | Default | Meaning |
|---|---|---|
| `hardware` | `mock` | `mock` (ros2_control's mock), `isaac` (Isaac Sim's joint topics) or `real` (Kinova's `kortex_driver`, not built for Lyrical yet) |
| `robot_ip` | `192.168.1.10` | The arm's address (`hardware:=real`) |
| `gripper_link` | `arm` | `arm`: the 2F-85 on the wrist's interface module, driven through the arm; `usb`: its own RS-485 link |
| `prefix` | empty | Prefix of every link and joint name |

Joints 1, 3, 5 and 7 turn without limit; 2, 4 and 6 stay within +-2.24, +-2.57 and +-2.09 rad.
The gripper's controlled joint is `robotiq_85_left_knuckle_joint` (0 open, 0.8 closed); its other
joints are URDF mimics. The stack's `tcp` sits between the pads, 0.130 m out of
`end_effector_link`. The vision module's frames are `camera_link`, `camera_color_frame` and
`camera_depth_frame`.

## Credits

- `urdf/kortex/` and `meshes/gen3_7dof/`: Kinova's
  [kortex_description](https://github.com/Kinovarobotics/ros2_kortex/tree/main/kortex_description)
  (BSD-3-Clause, `LICENSE.kinova`), copied from commit `b2aa46b` with their package paths and the
  `ros2_control` block replaced by this package's.
- The 2F-85: PickNik's
  [robotiq_description](https://github.com/PickNikRobotics/ros2_robotiq_gripper) (BSD-3-Clause),
  installed as a package.
