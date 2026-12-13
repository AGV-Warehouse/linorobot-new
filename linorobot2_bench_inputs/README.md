# linorobot2_bench_inputs (`UNSAFE_BENCH_ONLY`)

Isolated opt-in bench-test package for publishing `battery_state` and
`fleet/safety_state` during **wheels-up** VDA 5050 / `linorobot2_fleet_bridge`
communication bring-up.

## Safety Boundary

- **NEVER** auto-started by `fleet.launch.py`, `robot.launch.py`, or systemd.
- **NEVER** weakens `linorobot2_fleet_bridge` safety checks.
- **NOT FOR FLOOR OR PRODUCTION SAFETY**: real robots driving on the floor MUST
  connect genuine hardware e-stop relays and BMS readings to `fleet/safety_state`
  and `battery_state`.
- On production robots, place an empty `COLCON_IGNORE` file inside this folder to
  exclude it completely from `colcon build`.

## Independent Build & Run

```bash
colcon build --packages-select linorobot2_bench_inputs
source install/setup.bash
ros2 run linorobot2_bench_inputs bench_inputs_publisher --i-confirm-wheels-up-bench-test
```
