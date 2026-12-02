# deft

A ROS 2 Lyrical manipulation stack for any arm, built for performance and developed
simulation-first: the same nodes drive an arm in Isaac Sim 6.2, in `ros2_control`'s mock and on the
real robot, and Isaac Lab 3.0 trains its policies.

## Branches: one per robot

`main` holds only the shared code: the core packages (`ros_ws/src/core/deft_*`: skills,
perception, estimation, controllers, behaviour trees, LeRobot, the robot profile), the simulator
app (`sim/`), the shared Isaac Lab helpers (`lab/`), task data (`tasks/`), vendor drivers, the
Docker images and the tools. Each robot lives on its own branch, which adds only its folder
`ros_ws/src/robots/<robot>/`: its description, MoveIt config, bringup with its profile and
settings, sim config, Isaac Lab tasks, scripts and guides.

| Branch | Robot |
|---|---|
| [`robot/piper`](https://github.com/Adyansh04/deft/tree/robot/piper) | AgileX Piper with a Percipio GM461-E1 wrist camera |
| [`robot/kinova-gen3`](https://github.com/Adyansh04/deft/tree/robot/kinova-gen3) | Kinova Gen3 7-DoF with a Robotiq 2F-85 and Kinova's vision module |

Check out a robot's branch to work with that robot; its README there has the quick start.

## How changes move

- Shared code changes only on `main`, through a pull request. A pull request into a robot branch
  may change only that robot's folder (`.github/workflows/guard.yml` checks it).
- Every merge into `main` is carried into each robot branch (`.github/workflows/sync.yml`): it
  merges `main`, builds and tests that robot, and pushes when they pass; otherwise it opens an
  issue.
- Pull requests to `main` also build and test every robot with its folder taken from its branch
  (`.github/workflows/ci.yml`), so a shared change that breaks a robot shows before it merges.
- A robot takes up a shared feature in its own folder (its `robot.yaml` profile and
  `config/overrides/`), never by changing the shared code for itself.

## Adding a robot

Branch `robot/<robot>` from `main` and add `ros_ws/src/robots/<robot>/` with
`<robot>_description` (`urdf/<robot>.urdf.xacro`), `<robot>_moveit_config` (`config/<robot>.srdf`)
and `<robot>_bringup` (`config/robot.yaml`, `config/overrides/`, `config/sim.yaml` and the robot
contract test). The core launches take `robot:=<robot>`. The layers and the data flow are in
[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## Build and test

In the dev container (`./scripts/manage.sh start`):

```bash
./scripts/manage.sh build
./scripts/manage.sh test
```

## Licence

BSD-3-Clause ([LICENSE](LICENSE)). Third-party code, models and assets are credited in each
robot's README and package.
