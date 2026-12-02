# deft_robot

The robot as the stack's nodes see it, so the same nodes drive any arm: a validated profile of its
arms, grippers and cameras, read from parameters; a parallel gripper's opening as a function of
the joint its controller commands; and parameters without defaults in code.

## The profile

Each robot's bringup package holds `config/robot.yaml`, a ROS 2 parameter file for every node
(`/**`) with the facts more than one node, the simulator or the trainer need. Values tuned for one
node go in that node's overlay (`config/overrides/<node>.yaml`) instead. ROS parameters hold no
lists of maps, so each named list is a list of names plus one group per name; parameter files hold
no empty lists, so a robot without cameras leaves `cameras` out. Write a list's numbers alike
(`0.0`, not `0`).

| Key | Holds |
|---|---|
| `robot.name`, `robot.planning_frame` | The robot's name; MoveIt's planning frame |
| `robot.arms`, `robot.arm.<arm>.*` | Per arm: `group`, `base_frame`, `tcp_frame`, `joints`, `end_effector`, `ready_state`, `rest_state`, `wrist_turn_joint`, `trajectory_controller` |
| `robot.end_effectors`, `robot.end_effector.<gripper>.*` | Per gripper: `kind` (`parallel`), `group`, `action`, `joint`, `opening.joint` and `opening.width_m` (the opening table), `pads.length_m`, `pads.width_m`, `pads.thickness_m`, `touch_links` |
| `robot.cameras`, `robot.camera.<camera>.*` | Per camera: `frame` (colour optical; depth registered to it), `colour_topic`, `depth_topic`, `info_topic`, `hfov_deg`, `vfov_deg` |

Every TCP follows one convention: its origin between the finger pads, +z the approach out of the
palm, +y the closing axis.

## The gripper model

`GripperModel` turns the gripper joint into the opening between the pads and back through a
piecewise-linear table, so a prismatic finger (the robot's `joint7`, 0 to 0.035 m, opens the pads
0 to 70 mm) and a linkage that closes as its joint grows (a 2F-85) are described alike. Nodes work
in openings and convert only where they talk to the gripper's controller.

## In a node

```cpp
#include "deft_robot/robot_profile.hpp"

const deft_robot::RobotProfile profile = deft_robot::readProfile(*this);
const deft_robot::Arm & arm = profile.arm("");  // the only arm
const double effort = deft_robot::required<double>(*this, "gripper.effort");
```

`readDrivenArm(*this)` gives a node that drives one arm its planning frame, that arm (its `arm`
parameter, empty for the only one) and the arm's gripper. `required<T>` declares a parameter
without a default and throws `std::invalid_argument` naming it when no file sets it.

## In Python outside ROS

The simulator, Isaac Lab, the GraspGenX server and LeRobot's plugins run in their own Python
environments, so they load `python/robot_profile.py` by path (installed to
`share/deft_robot/python/`): `load(path)`, `arm(profile, name)`, `gripper(profile, name)` and
`open_joint(gripper)`.

## The robot contract

`python/robot_contract.py`'s `problems(profile, urdf, srdf, controllers)` lists what in a profile
does not match the robot's URDF, SRDF and `controllers.yaml`: joints, frames, groups and states,
the opening table against the gripper joint's limits, touch links and camera frames, and the
controllers' joints. Each robot's bringup package runs it in a test (the robot's bringup (`<robot>_bringup`)'s
`test/test_robot_profile.py`).

## Tests

```bash
./scripts/manage.sh test deft_robot
```

The gripper table (prismatic and linkage, clamping, bad tables), the profile readers in C++ and
Python (missing keys, wrong types, two arms), and the robot contract. `test/test_robot/` is a
second robot that is not the arm (seven joints named otherwise, two of them continuous, a gripper
on a revolute joint that closes non-linearly) with its URDF, SRDF, controllers and profile: the
readers and the contract run on it, so nothing in the core can quietly assume the arm.
