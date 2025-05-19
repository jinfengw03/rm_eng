# rm_eng

ROS 2 Humble workspace for a 6-DOF RoboMaster Engineer robotic arm. It covers monocular exchange-slot localization, MoveIt2 motion planning with collision scene updates, and a serial bridge to the onboard MCU.

## Architecture

### Intended Architecture

```mermaid
flowchart LR
    Cam[hik_camera<br/>optional third_party] --> Det[front_sign_detector<br/>SQPnP localization]
    Det -->|/slot_state| Plan[rm_eng_auto_control<br/>MoveIt2 + Planning Scene]
    Det -->|/sucker_goal| Goal[goal_state_publisher<br/>throttled forwarder]
    Goal -->|/goal_state| Plan
    Plan -->|FollowJointTrajectory| Act[rm_eng_action_server]
    Act -->|/goal_joint_states| Ser[serial_port<br/>14-byte MCU frames]
    Ser -.->|/joint_states hardware| Plan
    Act -.->|/joint_states sim| Plan
```

### Packages

Core pipeline (`src/`, built by default):

| Package | Role |
|---|---|
| [msg_interfaces](src/msg_interfaces) | `SlotState.msg` (`slot_stabled` + `geometry_msgs/PoseStamped`) |
| [robotic_arm](src/robotic_arm) | 6-DOF URDF and STL meshes |
| [robotic_arm_moveit_config](src/robotic_arm_moveit_config) | MoveIt2 SRDF, KDL kinematics, OMPL, and controller configs (BSD) |
| [front_sign_detector](src/front_sign_detector) | Monocular SQPnP detector for front exchange-slot pose |
| [goal_state_publisher](src/goal_state_publisher) | Rate-limits `/sucker_goal` onto `/goal_state` |
| [rm_eng_auto_control](src/rm_eng_auto_control) | MoveIt2 planning node and `SlotObstacle` scene updates |
| [rm_eng_action_server](src/rm_eng_action_server) | `FollowJointTrajectory` server with name-based 6-DOF mapping |
| [serial_port](src/serial_port) | Boost.Asio serial bridge for 14-byte MCU frames |
| [global_launch](src/global_launch) | Top-level launch file |

Experimental packages (`src/experimental/`, excluded via `COLCON_IGNORE`): `side_sign_detector`, `mine_detector` (includes `best.onnx` and `best.pt`), `mine_detector_python`, `arm_control_test`, `d435i_test`, and `t265_pose_publisher`.

Optional third-party driver (`src/third_party/hik_camera/`, excluded via `COLCON_IGNORE`): vendored `ros2_hik_camera` wrapper for Hikvision USB3 cameras. It requires a locally installed official Hikvision/Hikrobot MVS SDK (`/opt/MVS` or `-DHIK_MVS_ROOT=/path/to/MVS`); see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

### Default Launch Behavior

Running `global.launch.py` without arguments starts planning and simulation only:

- Started by default: `robotic_arm_moveit_config/launch/demo.launch.py`, `rm_eng_action_server` (`publish_simulated_joint_states:=true`), `rm_eng_auto_control`, and `goal_state_publisher`.
- Off by default: `hik_camera`, `front_sign_detector`, and `serial_port`.
- Safety defaults: `execute_trajectory:=false` and `publish_default_slot:=false`. Planned trajectories are logged without commanding arm motion unless `execute_trajectory:=true` is set explicitly.
- Mine collision attachment (`publish_mine()`) is not triggered automatically on startup.

## Core Modules

**Slot Localization** — `front_sign_detector` segments the four slot corner markers and small indicator squares from `image_topic` (default `/camera1/image_raw`), then solves the slot and sucker poses with `SOLVEPNP_SQPNP` using `config/camera.yaml`. Stabilized poses on `/sucker_goal` are rate-limited by `goal_state_publisher` (default 10 s) before reaching `/goal_state`.

**MoveIt2 & Planning Scene** — The arm uses KDL inverse kinematics and OMPL (`RRTstarkConfigDefault`). When `rm_eng_auto_control` receives a stabilized `/slot_state`, `SlotObstacle` updates the five box walls of the exchange slot in MoveIt2's `planning_scene`. Optional routines are included for a fixed test slot (`publish_default_slot:=true`), resource island obstacles, and attaching a mine box (`publish_mine()`).

**Joint Mapping & Serial Protocol** — `rm_eng_action_server` maps incoming `FollowJointTrajectory` waypoints by joint name onto the canonical 6-DOF order and publishes `/goal_joint_states`. `serial_port` exchanges packed 14-byte frames with the MCU (default `115200 8N1`):

- TX (`joint_states_for_send`): `0xFF`, 6 x `int16`, `0xFE`
- RX (`joint_states_`): `int16 mode`, 6 x `int16`

| Index | Joint | TX Scale (`rad -> int16`) | Sign | RX Scale (`int16 -> rad`) |
|---|---|---|---|---|
| 0 | `yaw_joint_1` | `65536 / 2pi` | `+` | `2pi / 65536` |
| 1 | `pitch_joint_1` | `65536 / 2pi` | `+` | `2pi / 65536` |
| 2 | `pitch_joint_2` | `65536 / 2pi` | `-` | `-2pi / 65536` |
| 3 | `roll_joint_1` | `65536 / 2pi` | `-` | `-2pi / 65536` |
| 4 | `pitch_joint_3` | `8192 / 2pi` | `-` | `-2pi / 8192` |
| 5 | `roll_joint_2` | `8192 / 2pi` | `+` | `(raw % 8192) * 2pi / 8192` |

## Build & Launch (ROS 2 Humble)

```bash
export ROS_DISTRO=humble
source /opt/ros/${ROS_DISTRO}/setup.bash

mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/jinfengw03/rm_eng.git

cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
```

To include the Hikvision camera driver, install the official MVS SDK and remove `src/third_party/hik_camera/COLCON_IGNORE` before running `colcon build`.

Default launch:

```bash
ros2 launch global_launch global.launch.py
```

Launch arguments:

| Argument | Default | Description |
|---|---|---|
| `use_hik_camera` | `false` | Launch `hik_camera` |
| `use_front_sign_detector` | `false` | Launch `front_sign_detector` |
| `use_serial_port` | `false` | Launch `serial_port` |
| `execute_trajectory` | `false` | Execute planned MoveIt2 trajectories |
| `publish_default_slot` | `false` | Publish fixed test slot at startup |
| `publish_simulated_joint_states` | `true` | Publish `/joint_states` from `rm_eng_action_server` (set `false` with `serial_port`) |
| `image_topic` | `/camera1/image_raw` | Input image topic for `front_sign_detector` |
| `show_debug_windows` | `false` | Show OpenCV debug windows |

Sample `/goal_joint_states` bags are stored under [examples/bags](examples/bags/README.md).

## Testing

Standalone host checks (no ROS 2 installation required):

```bash
mkdir -p tests/build
g++ -std=c++17 -Wall -Wextra -Werror -Isrc/serial_port/include tests/cpp/test_serial_protocol.cpp -o tests/build/test_serial_protocol
g++ -std=c++17 -Wall -Wextra -Werror -Isrc/rm_eng_action_server/include tests/cpp/test_trajectory_utils.cpp -o tests/build/test_trajectory_utils
g++ -std=c++17 -Wall -Wextra -Werror -Isrc/front_sign_detector/include tests/cpp/test_sign_geometry.cpp -lyaml-cpp -o tests/build/test_sign_geometry
g++ -std=c++17 -Wall -Wextra -Werror -Isrc/rm_eng_auto_control/include tests/cpp/test_slot_geometry.cpp -o tests/build/test_slot_geometry
for t in tests/build/test_*; do "./$t"; done

pytest -v tests/test_workspace_integrity.py
```

## License

Original code by Jinfeng Wang is under the [MIT License](LICENSE). MoveIt2-generated configs, OSRF test files, and `hik_camera` retain their respective upstream terms; see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
