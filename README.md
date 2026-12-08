<!-- Banner: generated with tools/make_integration_banner.py from https://github.com/AutoAPMS/auto-apms, run from this repository root:
python3 <auto-apms>/tools/make_integration_banner.py \
  --title 'PX4 Missions' --subtitle 'A modular mission architecture for PX4 using ROS 2' \
  --chip 'Custom PX4 modes' --chip 'Mode executor' --chip 'BT nodes' \
  --icon https://raw.githubusercontent.com/PX4/PX4-graphics/master/PX4_Logo_Black_RGB.svg -o docs/banner.svg
-->
<p align="center"><img src="docs/banner.svg" alt="AutoAPMS PX4 Missions: A modular mission architecture for PX4 using ROS 2" width="100%"></p>

<p align="center">
  <a href="https://github.com/AutoAPMS/auto-apms-px4/actions/workflows/jazzy-source.yaml?query=branch%3Arelease%2F1.17"><img alt="Jazzy (source)" src="https://github.com/AutoAPMS/auto-apms-px4/actions/workflows/jazzy-source.yaml/badge.svg?branch=release/1.17"></a>
  <a href="https://github.com/AutoAPMS/auto-apms-px4/actions/workflows/kilted-source.yaml?query=branch%3Arelease%2F1.17"><img alt="Kilted (source)" src="https://github.com/AutoAPMS/auto-apms-px4/actions/workflows/kilted-source.yaml/badge.svg?branch=release/1.17"></a>
  <a href="https://github.com/AutoAPMS/auto-apms-px4/actions/workflows/lyrical-source.yaml?query=branch%3Arelease%2F1.17"><img alt="Lyrical (source)" src="https://github.com/AutoAPMS/auto-apms-px4/actions/workflows/lyrical-source.yaml/badge.svg?branch=release/1.17"></a>
  <a href="https://github.com/AutoAPMS/auto-apms-px4/actions/workflows/rolling-source.yaml?query=branch%3Arelease%2F1.17"><img alt="Rolling (source)" src="https://github.com/AutoAPMS/auto-apms-px4/actions/workflows/rolling-source.yaml/badge.svg?branch=release/1.17"></a>
</p>

This package connects [PX4 Autopilot](https://px4.io/) with [AutoAPMS](https://github.com/AutoAPMS/auto-apms). A companion computer orchestrates the vehicle from behavior trees and can register its own PX4 modes, while PX4 keeps the last word: failsafes, RC override and the GCS work as without AutoAPMS. Everything builds on the [PX4 ROS 2 Control Interface](https://docs.px4.io/main/en/ros2/px4_ros2_control_interface.html), so no firmware changes are needed.

The full documentation is in the [PX4 integration guide](https://autoapms.github.io/auto-apms-guide/integration/px4).

## How it fits together

```mermaid
flowchart LR
  tree["AutoAPMS behavior tree"] --> cmd["Vehicle command nodes"]
  tree --> skills["Skills<br>(action servers)"]
  gcs["RC switch / GCS"] --> bme["Behavior mode executor"]
  bme --> tree
  cmd --> fmu["PX4 FMU"]
  skills --> fmu
  modes["Your custom modes"] --> fmu
```

## What's inside

| Component | What it does |
| :--- | :--- |
| **Vehicle command nodes** | Send `VehicleCommand` messages to the FMU and check its state, plus reusable trees such as `DoTakeoff`, `DoLanding` and `SwitchToNamedModeAndWait` under `auto_apms_px4::vehicle_command`. |
| **Skills** | ROS 2 action servers (`takeoff`, `go_to_local`, `land`, `rtl`, ...) that run a PX4 mode per goal, with matching behavior tree nodes. |
| **Custom modes** | `ModeRegistrationFactory` and `ModeProxyActionFactory` register your `px4_ros2` modes with PX4 and announce them, so behaviors switch to them by name. |
| **Behavior mode executor** | A PX4 mode that runs an AutoAPMS behavior when selected by RC switch, GCS or on startup. |

All nodes are registered under the node manifest `auto_apms_px4::behavior_tree_nodes`. The ports of every node are listed in the [node reference](https://autoapms.github.io/auto-apms-guide/reference/behavior-tree-nodes#overview-auto-apms-px4).

## Usage

The branches follow the PX4 release branches (`release/1.17`, ...). Use the branch that matches your firmware, and the same branch of [px4_msgs](https://github.com/PX4/px4_msgs) and [px4-ros2-interface-lib](https://github.com/Auterion/px4-ros2-interface-lib). [dependencies.repos](dependencies.repos) pins them:

```bash
cd ~/ros2_ws/src
git clone -b release/1.17 https://github.com/AutoAPMS/auto-apms-px4.git
vcs import < auto-apms-px4/dependencies.repos
cd .. && colcon build --packages-up-to auto_apms_px4 --symlink-install
```

With PX4 (or PX4 SITL) connected to ROS 2, start the skills, or let PX4 run a behavior through the behavior mode executor:

```bash
ros2 launch auto_apms_px4 skills_launch.py
ros2 launch auto_apms_px4 behavior_mode_executor_launch.py behavior:=auto_apms_px4::example::TakeoffAndLand
```

Arm the vehicle and select the mode *AutoAPMS Behavior* in the GCS to run the behavior. The [guide](https://autoapms.github.io/auto-apms-guide/integration/px4) explains every building block and how to write your own modes.

## Supported distributions

Jazzy, Kilted, Lyrical and Rolling. The workflows build against AutoAPMS `master` from source, together with the PX4 dependencies from [dependencies.repos](dependencies.repos).

## License

Apache-2.0, see [LICENSE](LICENSE).
