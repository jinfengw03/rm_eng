# rm_eng — Vision-Guided Robotic Arm Workspace

ROS 2 Humble workspace for the RoboMaster Engineer 6-DOF robotic arm: URDF/MoveIt2 configuration, motion planning, trajectory action bridging, monocular exchange-slot pose detection, and serial hardware interface.

The workspace separates the **intended closed-loop architecture**, the **implemented modules**, and the **current default launch behavior** so that optional hardware and unverified components are never enabled implicitly.

## Intended System Architecture

```mermaid
flowchart LR
    Cam[Hikvision Camera Driver<br/>optional third_party] --> Det[front_sign_detector<br/>optional]
    Det -->|/slot_state| Plan[rm_eng_auto_control<br/>MoveIt2 Planning]
    Det -->|/sucker_goal| Goal[goal_state_publisher<br/>10s throttle]
    Goal -->|/goal_state| Plan
    Plan -->|FollowJointTrajectory| Act[rm_eng_action_server]
    Act -->|/goal_joint_states| Ser[serial_port<br/>optional hardware]
    Ser -.->|/joint_states| Plan
    Act -.->|/joint_states sim| Plan
```

## Current Default Launch Behavior

Running `global.launch.py` with default arguments starts **planning and simulation only**:

- Launched by default: `robotic_arm_moveit_config/launch/demo.launch.py`, `rm_eng_action_server`, `rm_eng_auto_control`, and `goal_state_publisher`.
- Disabled by default: `hik_camera` (`use_hik_camera:=false`), `front_sign_detector` (`use_front_sign_detector:=false`), and `serial_port` (`use_serial_port:=false`).
- Execution safety: `rm_eng_auto_control` defaults to `execute_trajectory:=false` and `publish_default_slot:=false`. Planning results are logged without commanding arm motion unless `execute_trajectory:=true` is passed explicitly.
- Mine attachment (`publish_mine()`) and hardware execution are not triggered automatically on startup.

## Implemented Modules

### Core Pipeline (`src/`)

| Package | Role | Source |
|---|---|---|
| `msg_interfaces` | `SlotState.msg` (`slot_stabled` + `PoseStamped`) | [src/msg_interfaces](src/msg_interfaces) |
| `robotic_arm` | 6-DOF URDF and STL meshes | [src/robotic_arm](src/robotic_arm) |
| `robotic_arm_moveit_config` | MoveIt2 SRDF, kinematics, OMPL, and controller configs (BSD) | [src/robotic_arm_moveit_config](src/robotic_arm_moveit_config) |
| `rm_eng_auto_control` | MoveIt2 planning node and `SlotObstacle` scene publisher | [src/rm_eng_auto_control](src/rm_eng_auto_control) |
| `rm_eng_action_server` | `FollowJointTrajectory` server with name-based 6-DOF mapping | [src/rm_eng_action_server](src/rm_eng_action_server) |
| `serial_port` | Boost.Asio serial bridge (`0xFF ... 0xFE` 14-byte frames) | [src/serial_port](src/serial_port) |
| `front_sign_detector` | Monocular SQPnP detector for front exchange slot | [src/front_sign_detector](src/front_sign_detector) |
| `goal_state_publisher` | Time-throttled `/sucker_goal` → `/goal_state` forwarder | [src/goal_state_publisher](src/goal_state_publisher) |
| `global_launch` | Top-level launch file with explicit feature flags | [src/global_launch](src/global_launch) |

### Experimental / Auxiliary (`src/experimental/`, `COLCON_IGNORE`)

| Package | Notes |
|---|---|
| `side_sign_detector` | RGB-D side slot detector (Phase 3 pending) |
| `mine_detector` | C++ OpenCV DNN ONNX detector + model weights (`best.onnx`, `best.pt`; Phase 3 pending) |
| `mine_detector_python` | Python Ultralytics YOLO detector (uses shared `best.pt`; Phase 3 pending) |
| `arm_control_test` | Early minimal MoveIt2 pose-target test node |
| `d435i_test` | D435i `PointCloud2` center-pixel inspection script |
| `t265_pose_publisher` | RealSense T265 pose publisher |

### Third-Party Driver (`src/third_party/`, `COLCON_IGNORE`)

- `hik_camera`: vendored `ros2_hik_camera` wrapper. Proprietary Hikvision MVS SDK binaries were removed; see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

## Build (ROS 2 Humble)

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

Default `colcon build` compiles only the 9 Core Pipeline packages. To build `hik_camera`, install the official Hikvision/Hikrobot MVS SDK (default lookup `/opt/MVS` or `-DHIK_MVS_ROOT=/path/to/MVS`) and remove `src/third_party/hik_camera/COLCON_IGNORE`.

## Launch

Default planning/simulation mode:

```bash
ros2 launch global_launch global.launch.py
```

Key launch arguments:

| Argument | Default | Description |
|---|---|---|
| `use_hik_camera` | `false` | Launch `hik_camera` driver |
| `use_front_sign_detector` | `false` | Launch `front_sign_detector` |
| `use_serial_port` | `false` | Launch `serial_port` bridge |
| `execute_trajectory` | `false` | Allow `rm_eng_auto_control` to execute planned trajectories |
| `publish_default_slot` | `false` | Publish hardcoded test slot obstacle at startup |
| `publish_simulated_joint_states` | `true` | Publish `/joint_states` from `rm_eng_action_server` (set `false` with `serial_port`) |
| `image_topic` | `/camera1/image_raw` | Input image topic for `front_sign_detector` |
| `show_debug_windows` | `false` | Enable OpenCV `imshow` windows |

Sample `/goal_joint_states` bags are stored under [examples/bags](examples/bags/README.md).

## Joint Mapping & Serial Protocol

Canonical 6-DOF joint order across URDF, MoveIt2, `rm_eng_action_server`, and `serial_port`:

| Index | Joint | TX Scale (`rad → int16`) | Sign | RX Scale (`int16 → rad`) |
|---|---|---|---|---|
| 0 | `yaw_joint_1` | `65536 / 2π` | `+` | `2π / 65536` |
| 1 | `pitch_joint_1` | `65536 / 2π` | `+` | `2π / 65536` |
| 2 | `pitch_joint_2` | `65536 / 2π` | `-` | `-2π / 65536` |
| 3 | `roll_joint_1` | `65536 / 2π` | `-` | `-2π / 65536` |
| 4 | `pitch_joint_3` | `8192 / 2π` | `-` | `-2π / 8192` |
| 5 | `roll_joint_2` | `8192 / 2π` | `+` | `(raw % 8192) * 2π / 8192` |

Both TX (`joint_states_for_send`: `0xFF`, 6×`int16`, `0xFE`) and RX (`joint_states_`: `int16 mode`, 6×`int16`) are packed 14-byte structs.

## Tests

Standalone host checks (no ROS 2 required):

```bash
mkdir -p tests/build
g++ -std=c++17 -Wall -Wextra -Werror -Isrc/serial_port/include tests/cpp/test_serial_protocol.cpp -o tests/build/test_serial_protocol
g++ -std=c++17 -Wall -Wextra -Werror -Isrc/rm_eng_action_server/include tests/cpp/test_trajectory_utils.cpp -o tests/build/test_trajectory_utils
g++ -std=c++17 -Wall -Wextra -Werror -Isrc/front_sign_detector/include tests/cpp/test_sign_geometry.cpp -lyaml-cpp -o tests/build/test_sign_geometry
g++ -std=c++17 -Wall -Wextra -Werror -Isrc/rm_eng_auto_control/include tests/cpp/test_slot_geometry.cpp -o tests/build/test_slot_geometry
for t in tests/build/test_*; do "./$t"; done

pytest -v tests/test_workspace_integrity.py
```

## Pending Verification Items

- Full ROS 2 Humble `colcon build`, MoveIt2 launch, and runtime integration tests.
- `front_sign_detector` camera-to-reference extrinsic rotation convention and units (kept as existing Rodrigues assignment until verified).
- Hardware serial baud rate confirmation (default `115200`) and MCU protocol validation.
- Upstream license confirmation for the vendored `hik_camera` snapshot.
- Phase 3 algorithm review for packages in `src/experimental/`.

## License

Original code authored by Jinfeng Wang is released under the [MIT License](LICENSE). Third-party packages, MoveIt2-generated configs, and OSRF test templates retain their respective licenses; see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
