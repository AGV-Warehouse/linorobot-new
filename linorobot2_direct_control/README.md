# linorobot2_direct_control (`UNSAFE_DIRECT`)

Standalone ROS 2 package providing direct browser teleoperation and single-robot
map/goal control over `rosbridge_server` (`ws://<robot-ip>:9090`) for `agvapp/direct.html`.

## Safety Classification & Mutual Exclusion

- **Safety Class**: `UNSAFE_DIRECT` — bypasses openTCS traffic locks, VDA 5050
  corridor authorization, and `/fleet/safety_state` gating; publishes directly to
  `/cmd_vel` and `/goal_pose`.
- **Mutually Exclusive With**: `linorobot2_fleet_bridge` (`fleet.launch.py`).
  `mode_guard` monitors the ROS graph and aborts if `fleet_bridge` is running.
- **Mode Contract Topic**: `/agv/control_mode` (`std_msgs/msg/String`, JSON,
  `TRANSIENT_LOCAL`).

## Independent Build & Launch

```bash
colcon build --packages-select linorobot2_direct_control
source install/setup.bash
ros2 launch linorobot2_direct_control direct_control.launch.py
```

Connect from `agvapp/direct.html?ros=ws://<robot-ip>:9090` over HTTP (not HTTPS).
