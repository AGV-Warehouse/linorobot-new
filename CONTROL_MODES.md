# AGV Robot Control Modes & Modular Packages (`linorobot-new`)

`linorobot-new` separates the robot software into a **minimal Core Kernel** and
**independently buildable ROS 2 modular packages**, explicitly tagging every
control and operating mode by safety class.

## Core Kernel Packages (Always Present on Robot)

| Package | Role | Key Interfaces |
|---|---|---|
| `linorobot2_base` / `firmware` | Differential drive kinematics, EKF (`/odom`), MCU micro-ROS | `/cmd_vel`, `/odom`, `odom -> base_footprint` |
| `linorobot2_bringup` | Two lidar drivers + body mask, merged (`/scan`), IMU, `robot.launch.py` | `/scan`, `/imu/data`, `/tf_static` |
| `linorobot2_navigation` | Nav2 stack, AMCL, `object_boxes` (`/map_nav`), stored `.yaml/.pgm` maps | `/map`, `/map_nav`, `/amcl_pose`, `/initialpose` |

## Modular Capability & Control Packages

| Package | Safety Class | Standard Interface | Mutually Exclusive With |
|---|---|---|---|
| `linorobot2_fleet_bridge` | `SAFE_FLEET` | VDA 5050 2.0.0 over MQTT/TLS `:8883`; `fleet/cmd_vel_requested` -> `fleet/cmd_vel_authorized`; requires fresh `/odom`, `map -> base_footprint`, `/battery_state`, `/fleet/safety_state`, `/fleet/reconcile` | `linorobot2_direct_control`, `navigation.launch.py`, `teleop_keyboard.py` |
| `linorobot2_direct_control` | `UNSAFE_DIRECT` | WebSocket `rosbridge` `:9090` for `agvapp/direct.html` + `/agv/control_mode`; publishes directly to `/cmd_vel`, `/goal_pose`, `/initialpose` | `linorobot2_fleet_bridge` (`mode_guard` aborts if `fleet_bridge` is active) |
| `linorobot2_mapping` | `UNSAFE_DIRECT` | `slam_toolbox` + `frontier_explorer` (`/agv/explore/enable`, `/agv/explore/status`) + `map_saver_node` (`/agv/save_map/request`, `/agv/save_map/result`) + `rosbridge` `:9090` | `linorobot2_fleet_bridge`, `amcl`, `map_server` (`mode_guard` enforces single `map->odom` owner) |
| `linorobot2_bench_inputs` | `UNSAFE_BENCH_ONLY` | CLI `--i-confirm-wheels-up-bench-test` publishing `battery_state`, `fleet/safety_state`, `/agv/bench_inputs_active` for wheels-up bench tests only | Production floor operation (`touch COLCON_IGNORE` to exclude from builds) |
| `linorobot2_bringup` (`camera.launch.py`) | **Required for `SAFE_FLEET` motion** | D435i YOLOX-s detector publishing `/detections`, `/detected_objects` (`map` frame), planning-map boxes, and `detections/points` for the fleet collision monitor's camera stop zone | Does not publish `/cmd_vel`, but gates it: with no `detections/points` for 1 s the fleet collision monitor stops the robot (fail-safe). Boot: `agv-camera.service` |

## Independent Build Examples

```bash
# 1. Core + SAFE_FLEET only (production/SIM target; exclude bench inputs)
touch linorobot2_bench_inputs/COLCON_IGNORE
colcon build --packages-up-to linorobot2_fleet_bridge

# 2. Standalone UNSAFE_DIRECT rosbridge control package
colcon build --packages-select linorobot2_direct_control

# 3. Standalone UNSAFE_BENCH_ONLY wheels-up test publisher
colcon build --packages-select linorobot2_bench_inputs
```

## Safe Switching Procedure

1. **Direct / Teleop (`UNSAFE_DIRECT`)**: ensure `fleet.launch.py` is stopped, run base + `navigation.launch.py` + `ros2 launch linorobot2_direct_control direct_control.launch.py`, connect `agvapp/direct.html?ros=ws://<robot-ip>:9090` over HTTP.
2. **Fleet Dispatch (`SAFE_FLEET`)**: stop `agv-navigation` / `direct_control` / `teleop_keyboard.py`, launch `ros2 launch linorobot2_fleet_bridge fleet.launch.py start_hardware:=false map:=... bridge_config:=...` (add `use_object_boxes:=false` when running isolated SIM without `object_boxes.py`), confirm `/fleet/reconcile`.
