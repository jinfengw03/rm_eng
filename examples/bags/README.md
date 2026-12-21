# Example ROS 2 Bags

This directory contains 12 small `rosbag2` (SQLite3, `cdr` serialization) recordings captured during February 2025 arm bring-up tests (total size ~556 KB). Each bag records `/goal_joint_states` (`sensor_msgs/msg/JointState`).

## Contents

- Named pose snippets: `first_pose/`, `second_pose/`, `pose1/`, `pose2/`, `result/`
- Timestamped test captures: `rosbag2_2025_02_18-*`, `rosbag2_2025_02_19-*`, `rosbag2_2025_02_23-*`
- Helper scripts: `first_pose.sh`, `second_pose.sh` (invoke `ros2 bag play pose1` / `pose2` from this directory)

## Usage

From the repository root:

```bash
ros2 bag info examples/bags/first_pose
ros2 bag play examples/bags/first_pose
```

> **Note:** Earlier recordings used the historical 7-joint message order (including `shift_joint`). Current `serial_port` maps joints by `msg->name`, so inspect `joint_names` in each bag before replaying against hardware.
