# `linorobot2_mapping` (`UNSAFE_DIRECT`)

Modular SLAM, autonomous frontier auto-mapping, and one-click map saving package.

## Prerequisites

Stop conflicting navigation / fleet bridge processes first (enforced by `mode_guard`):

```bash
sudo systemctl stop agv-navigation
# Make sure fleet.launch.py is also stopped
```

## Build & Launch

```bash
colcon build --packages-select linorobot2_mapping
source install/setup.bash
# Default (agv-bringup.service already runs rosbridge on :9090):
ros2 launch linorobot2_mapping mapping.launch.py resolution:=0.05
# If you stopped agv-bringup or launched robot.launch.py with rosbridge:=false:
ros2 launch linorobot2_mapping mapping.launch.py resolution:=0.05 start_rosbridge:=true
```

- Starts paused (`auto_start_explore:=false`). Trigger exploration from `agvapp/direct.html` or via `/agv/explore/enable` (`std_msgs/Bool`).
- Save current map from `direct.html` or `ros2 service call /agv/save_map std_srvs/srv/Trigger {}`.
