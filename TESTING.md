# TESTING — hands-on verification of the consolidated changes

Step-by-step checks for every change merged from the `claude/*` branches and
added on top of them. Each section says **what changed**, **what pass looks
like**, and the exact commands.

Every robot terminal needs ROS sourced first:

```bash
source /opt/ros/jazzy/setup.bash
source ~/linorobot2_ws/install/setup.bash
```

After pulling this branch, rebuild the workspace once so launch/config changes
are installed (firmware changes additionally need a flash, covered below):

```bash
cd ~/linorobot2_ws && colcon build --symlink-install && source install/setup.bash
```

---

## 1. Boot behavior (firmware)

**What changed (revised 2026-07-09 after hardware testing):** the Teensy
sends the MIT "enter motor mode" handshake to both motors **unconditionally**
at boot, braked immediately. The original probe-and-skip design (skip the
handshake if the motor already streams feedback) turned out to be unsafe on
real hardware: the AK10-9s stream their status frame even when NOT in MIT
mode, so the probe skipped the handshake after a motor-battery power-cycle
and the robot silently ignored every drive command. A small boot twitch is
expected and accepted.

**Revised 2026-07-20 (robot moved at boot):** the old sequence enabled both
motors, waited 50 ms, then sent a single brake — so for 50 ms each motor ran
whatever MIT command it had latched, unopposed, and the robot visibly rolled
during boot. Now each motor's brake frame goes out in the **same millisecond**
as its enable handshake, and the brake is re-sent every `BOOT_BRAKE_PERIOD_MS`
(10 ms) for `BOOT_BRAKE_HOLD_MS` (300 ms) while the enable transient damps
out (constants in `firmware/include/config.h`). The host sim
(`firmware/host_sim/`) now fails if any enable is not braked in the same
millisecond or the hold window shrinks.

**Flash the firmware** (from the Jetson, Teensy on USB):

```bash
cd ~/Desktop/linorobot2/firmware
pio run -e teensy41 -t upload
```

> **Flash quirk:** the first upload attempt frequently fails with
> `error writing to Teensy` — just run the command again; the retry succeeds.
> ALWAYS confirm the output ends `[SUCCESS]`: a failed upload can leave the
> Teensy stranded in its bootloader (no /dev/ttyACM0, no micro-ROS, robot
> dead until a successful flash).

**Pass criteria:**

1. *Any Teensy boot with the motor battery on:* at most a barely perceptible
   per-wheel twitch (the enable transient, braked in the same millisecond) —
   the robot must NOT roll or visibly move during boot. Then it holds braked.
   Feedback flows:

   ```bash
   ros2 launch linorobot2_bringup robot.launch.py   # terminal 1
   ros2 topic echo /odom/unfiltered --once           # terminal 2: prints a message
   ```

2. *Motor battery power-cycled while the Teensy stays up:* **also reboot the
   Teensy afterwards** (reset button or re-flash). The motors resume streaming
   on their own, which the firmware cannot distinguish from "still in MIT
   mode" — without the reboot they may ignore all drive commands.

3. *Reboot mid-drive:* drive with teleop, then reset the Teensy. The robot
   must brake immediately (within tens of ms), not coast.

4. *Drive check:* teleop `i` moves the robot. If it doesn't, see section 13
   (CAN link health) before suspecting software.

## 2. Host simulation (no hardware needed)

**What changed:** `firmware/host_sim/` compiles the real driver headers on any
PC and replays boot, stall, and wheel-trim scenarios (A–F).

```bash
cd firmware/host_sim
g++ -std=c++14 -Wall -Wextra -Istub -I../include sim_boot.cpp -o sim_boot && ./sim_boot
```

**Pass:** output ends with `ALL SCENARIOS PASS`. Run this after ANY change to
`ak10_mit.h`, `config.h`, or the boot/stall logic in `main.cpp`.

## 3. EKF odometry fusion

**What changed:** robot_localization now fuses the Teensy's 50 Hz wheel
odometry with the IMU and owns `odom->base_footprint`; rf2o is a diagnostic
cross-check on `/odom_rf2o` only. Requires the firmware from section 1 (the
`ERPM_TO_WHEEL_RADPS = 0.01237` calibration).

```bash
ros2 launch linorobot2_bringup robot.launch.py        # terminal 1
```

**Pass criteria** (terminal 2):

```bash
# Exactly one publisher of odom->base_footprint, and it's the EKF:
ros2 run tf2_tools view_frames    # inspect frames.pdf: odom->base_footprint broadcaster = ekf_filter_node

# Fused odometry at ~50 Hz:
ros2 topic hz /odom

# rf2o still alive but NOT publishing TF:
ros2 topic hz /odom_rf2o
```

Then drive a taped straight line (~2 m) and a 360° spin with teleop while
recording (see section 6):

```bash
python3 speed_recorder.py
```

**Pass:** `wheel_vx` tracks `cmd_vx` during the straight; `imu_wz` and
`rf2o_wz` agree with `wheel_wz` during the spin (within ~10%). Large steady
disagreement between wheel and rf2o linear speed means the ERPM calibration is
off — do section 4.

Fallback check: `ros2 launch linorobot2_bringup robot.launch.py use_ekf:=false`
must restore rf2o-owned TF (view_frames shows rf2o as the broadcaster).

## 4. ERPM calibration tape test

**What changed:** `ERPM_TO_WHEEL_RADPS` history: 0.00677 → 0.00842 → 0.01138 →
**0.01237** (2026-07-20, two tape-test passes: 1.11 m reported over ~1.50 m
actual with 0.00842, then 1.38 m over 1.50 m with 0.01138). Confirm on your
floor:

1. Tape a start line, measure exactly 2.00 m, tape a finish line.
2. Reset odometry by restarting the launch, align the robot on the start line.
3. Drive forward at the 0.05 m/s default over the finish line, stop, and read
   the integrated position:

   ```bash
   ros2 topic echo /odom --field pose.pose.position.x
   ```

**Pass:** reported x within ±0.05 m of 2.00. If it reads `2.00 * k`, divide
`ERPM_TO_WHEEL_RADPS` in `firmware/include/config.h` by `k`, re-flash
(section 1), repeat.

## 5. Obstacle avoidance (autonomous navigation) — ✅ PASSED 2026-07-19

**What changed:** the local controller is RotationShim + **RegulatedPurePursuit**
again. MPPI was tried and reverted: at the 0.05 m/s cap its optimizer output
vx=0 permanently while starving the Jetson CPU (see git history and
navigation.yaml comments). Avoidance = 1 Hz global replan around costmap
obstacles + RPP collision braking + collision monitor (0.5 s envelope).
Inflation radius 0.4 m; the stock 0.30 m BackUp recovery is replaced by a
short 0.15 m retreat (rear lidar blind zone — only re-enters just-traversed
space), used to back off and re-approach when stuck at doorways;
pose_keeper auto-restores AMCL's pose on startup.

```bash
ros2 launch linorobot2_bringup robot.launch.py slam:=false    # terminal 1
ros2 launch linorobot2_navigation navigation.launch.py        # terminal 2
```

Set the initial pose via the map page (`http://<robot-ip>:8000` → set robot
pose), then sanity-check the controller actually loaded:

```bash
ros2 param get /controller_server FollowPath.primary_controller
# expect: nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController
```

Send a goal a few meters across open floor (click the map page, paste the
generated `ros2 action send_goal /navigate_to_pose ...` command), then place a
box in the robot's path mid-drive.

**Pass** (verified 2026-07-19): the robot brakes if the box is close, the 1 Hz
global replan routes around it, and the robot resumes without help; a too-close
box triggers the collision monitor stop, and removing it lets the robot resume
on its own.

## 6. speed_recorder.py

**What changed:** new tool logging commanded vs measured motion to CSV at
20 Hz.

```bash
# with robot.launch.py running; drive with teleop in another terminal
python3 speed_recorder.py --dir ~/speed_logs
# Enter = start, Enter = stop (writes speed_log_<timestamp>.csv), q+Enter = quit
```

**Pass:** the CSV has columns `t_s, dt_s, rf2o_vx, rf2o_wz, wheel_vx,
wheel_wz, imu_wz, cmd_vx, cmd_wz`; cells go EMPTY (not stale-repeated) if you
kill a source mid-recording (e.g. Ctrl-C the launch briefly).

## 7. Box laser filter (battery mask replaces the 180° crop)

> Robot 1.0 (one A3) only. Robot 2.0: section 60.

**What changed:** `/scan` now keeps the full 360° minus a box over the battery
(`linorobot2_bringup/config/box_laser_filter.yaml`, box in `base_footprint`
frame: x −1.0..−0.10 m, y ±0.5 m). The old crop is still available with
`laser_filter_config:=<path>/angle_laser_filter.yaml`.

```bash
ros2 launch linorobot2_bringup robot.launch.py rviz:=true   # or view /scan remotely
```

**Pass criteria:**

- In rviz the scan shows points BEHIND the robot (walls to the rear are
  visible) but nothing where the battery sits — no phantom blob trailing the
  robot on the map.
- Quick numeric check that the rear isn't all dropped anymore:

  ```bash
  ros2 topic echo /scan --once --field ranges | tr ',' '\n' | grep -cv 'inf\|nan'
  # count of valid points; should be well above the ~half you got with the old crop
  ```

- Drive a lap and confirm rf2o stays healthy (no "Pose is not updated" spam in
  the launch terminal) and SLAM maps rear walls it previously couldn't see.

**Tune the box:** measure the battery's actual footprint relative to the robot
center and shrink `min_x/max_x/min_y/max_y` — everything inside the box is a
permanent blind spot.

Also raised `max_laser_range` 10 → 20 m in `slam.yaml`: remap a long corridor
and check the far end registers before you've driven half of it.

## 8. Overcurrent / stall cutoff (firmware)

**What changed:** if either motor draws more than `OVERCURRENT_AMPS` (8 A
default) continuously for `OVERCURRENT_MS` (1 s), the firmware latches a brake
and ignores cmd_vel until a zero command releases it.

With the robot's drive wheels off the ground or on a slippery mat:

```bash
ros2 topic echo /motor_current    # terminal 2: watch [left, right] amps
```

1. Drive slowly with teleop and firmly hold one wheel (glove/rag — low speed
   cap makes this safe, but mind pinch points). Current on that side climbs.
2. **Pass:** after ~1 s above threshold, BOTH motors brake and stay braked
   even while you keep commanding motion with teleop.
3. Release the wheel, hit space (teleop hard stop → zero cmd_vel).
   **Pass:** the latch releases; normal driving resumes on the next keypress.
4. Calibrate: log `/motor_current` during a normal drive; if your worst normal
   draw approaches 8 A, raise `OVERCURRENT_AMPS` in `firmware/include/config.h`
   to ~2× normal peak and re-flash.

## 9. Periodic micro-ROS time resync (firmware)

**What changed:** the Teensy re-syncs its epoch with the agent every 60 s
(`TIME_SYNC_PERIOD_MS`) instead of once per connection.

Leave the stack running for 30+ minutes, then:

```bash
ros2 topic delay /odom/unfiltered
```

**Pass:** the reported delay stays small and bounded (tens of ms) instead of
growing steadily with uptime.

## 10. map_viewer packaged with linorobot2_bringup + graceful skip

**What changed:** `map_viewer.py` now lives in the repo at
`linorobot2_bringup/scripts/map_viewer.py` and is installed to the package
share directory; `robot.launch.py`'s `map_viewer_path` defaults to the
installed copy instead of the old machine-local `~/Desktop/map_viewer.py`.
If the script is missing (stale install, bad `map_viewer_path` override),
the launch logs `[map_viewer] ... not found -- skipping` and everything else
still comes up (previously the whole launch died).

```bash
# Packaged default serves the page:
cd ~/linorobot2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch linorobot2_bringup robot.launch.py
# then: curl -s -o /dev/null -w '%{http_code}\n' http://localhost:8000  -> 200

# Graceful skip still works:
ros2 launch linorobot2_bringup robot.launch.py map_viewer_path:=/nonexistent.py
```

**Pass:** with the default, port 8000 answers (HTTP 200); with the bogus
override, the skip message appears and `ros2 topic hz /scan` still works.

## 11. graphify hook guard (Claude tooling)

**What changed:** `.claude/settings.json` hooks exit 0 when graphify isn't
installed; `CLAUDE.md` tells Claude to skip graphify when absent.

**Pass:** start a Claude Code session on any machine WITHOUT graphify (e.g. a
web session) and run any command/file-read — no hook error appears. On the
Jetson, the hooks still invoke `~/.local/bin/graphify` as before.

## 12. Firmware CI

**What changed:** `.github/workflows/firmware.yml` builds the host sim
(scenarios A–E, `-Werror`) and the full Teensy firmware via PlatformIO on
every push/PR touching `firmware/`.

```bash
git commit --allow-empty -m "ci: exercise firmware workflow" && git push
```

**Pass:** both `host-sim` and `pio-build` jobs green in the repo's Actions tab
(first `pio-build` run is slow while the micro-ROS lib compiles; cached after).

## 13. CAN link health (debugging "robot won't move")

Hard-won on 2026-07-09: the robot went completely deaf to commands while all
software looked healthy. Root cause was an **intermittent CAN transmit
fault** — receive kept working perfectly (odometry streamed) while transmit
frames died on the wire, so nothing commanded the motors and boot handshakes
were lost. `/motor_current` now carries link diagnostics:

```bash
ros2 topic echo /motor_current --once --field data
# [0] left amps   [1] right amps   [2] CAN frames received since boot
# [3] last raw CAN id              [4] TX error counter  [5] RX error counter
```

**Healthy:** `[4]` and `[5]` sit at 0 and `[2]` climbs steadily.
**TX wiring fault:** `[4]` bouncing high (tens to ~250) with `[5]` = 0 —
commands are dying between the Teensy and the bus. Check, with the motor
battery OFF: the Teensy pin 1 (CTX2) → transceiver TXD wire, the
transceiver's Rs/S mode pin (must be tied low — floating = silent mode =
receive-only!), its VCC/GND, and CANH/CANL + termination. CAN auto-retry can
mask a sick link for a while (driving "works"), so a nonzero `[4]` deserves
attention even when the robot moves.

## 14. Exactly ONE micro-ROS agent

`robot.launch.py` starts the agent. **Never start a second one** (manually or
via a second launch): two agents on `/dev/ttyACM0` corrupt each other's
sessions — symptoms are the Teensy connecting/disconnecting every ~2 s,
topics flickering in and out, and cmd_vel doing nothing or acting delayed.
If the robot behaves strangely, check first:

```bash
ps aux | grep micro_ros_agent | grep -v grep    # must show exactly one
```

Also note the agent does NOT respawn if it dies (e.g. the Teensy's USB device
vanishing during a flash kills it) — if `/odom/unfiltered` is silent but
`/dev/ttyACM0` exists, restart the launch.

## 15. Straight-line drive (per-wheel speed trim)

**What changed (2026-07-20):** the robot always veered when driving straight.
`/odom/unfiltered angular.z` captured during a straight teleop run showed a
sustained yaw bias (+0.005..+0.027 rad/s in 0.0018 rad/s = 1-ERPM steps), i.e.
the wheels genuinely spin at different speeds: each AK10 runs effectively
open-loop from the robot's side (internal KD damping + a torque feedforward
shared by both wheels), so a left/right friction mismatch becomes a
wheel-speed mismatch of up to ~20% at the 0.05 m/s crawl. The firmware now
closes the loop: `moveBase()` integrates each wheel's commanded-vs-measured
speed error (`WHEEL_TRIM_KI`) and offsets that wheel's command until measured
speed converges, clamped at `WHEEL_TRIM_MAX` and reset whenever the command is
(near) zero so a stale trim can never lurch the robot from rest. Constants in
`firmware/include/config.h`; host-sim scenario F covers ramp, clamp, no-touch
on the on-speed wheel, and reset-at-zero.

**Flash** (section 1), then verify:

1. Wheels-up sanity: command a straight drive and confirm both wheels converge
   to the same speed within ~2 s (watch `/odom/unfiltered angular.z` → should
   decay toward 0).
2. Floor test: drive straight for 3+ m with teleop.

   ```bash
   ros2 topic echo /odom/unfiltered --field twist.twist.angular.z
   ```

**Pass:** after the first ~2 s of a straight run, angular.z hovers around zero
(±0.005 rad/s average, single 1-count samples of ±0.0018+ are fine) in BOTH
drive directions, and the robot visibly tracks straight — lateral drift under
~10 cm over 3 m. If it still veers with angular.z ≈ 0, the residual is
mechanical (wheel diameter mismatch / slip) — measure the wheels, don't retune
the trim.

## 16. Nucleo-H753ZI base controller (replaces the Teensy)

**What changed (2026-10):** the firmware builds for a Nucleo-H753ZI as well as
the Teensy (`-e nucleo_h753zi`). `include/fdcan_h7.h` drives FDCAN1 on PD0/PD1
at 1 Mbps with the bit timing verified on this board; micro-ROS runs over the
ST-LINK virtual COM port at 921600. Motor logic, `config.h` constants and
topics are unchanged. New on the Nucleo: a bus-off is cleared on the next CAN
poll (the Teensy's FlexCAN already did this). Wiring: HARDWARE.md → "CAN bus
(Nucleo-H753ZI)". The first port (`claude/teensy-nucleo-migration-b9g26c`)
was never pushed; this is a fresh port from `main`.

Do these in order. Don't move on until each passes.

1. **Host sim** (section 2). Pass: `ALL SCENARIOS PASS`.
2. **Build:** `cd firmware && ~/.platformio/penv/bin/pio run -e nucleo_h753zi`.
   Pass: `[SUCCESS]`. The first build compiles micro-ROS and is slow.
3. **Wiring, everything unpowered:** meter in continuity mode. Pass: CN9 pin 23
   beeps to GND; CN9-25 beeps to the transceiver RXD and CN9-27 to TXD;
   transceiver RS/S beeps to GND; about 60 Ω across CANH–CANL.
4. **Flash, motor battery OFF, wheels up:**
   ```bash
   pkill -f micro_ros_agent    # or stop robot.launch.py
   cd firmware && ~/.platformio/penv/bin/pio run -e nucleo_h753zi -t upload
   ```
   Pass: `** Verified OK **` and `[SUCCESS]`.
5. **micro-ROS link:** start `robot.launch.py` (it starts the one agent).
   Pass: LD1 green on within ~5 s, and
   `ros2 topic hz /odom/unfiltered` reads about 50 Hz.
6. **CAN link, wheels still up:** motor battery ON, then press the Nucleo's
   black reset button (B2). Pass: one small enable twitch per motor then a held
   brake (section 1), and in
   `ros2 topic echo /motor_current --once --field data`, `[4]` = `[5]` = 0 with
   `[2]` higher on each read. `[4]` climbing with `[5]` = 0 → TX path (CN9-27
   wire, mode pin), see TROUBLESHOOTING.md → "CAN link health".
7. **Wheels-up drive** with `teleop_keyboard.py`. Pass: forward drives both
   wheels in the forward direction and `/odom/unfiltered` `twist.linear.x` is
   positive; turning works both ways; releasing the key stops the wheels within
   about 0.4 s (`CMD_VEL_TIMEOUT_MS`).
8. **Bus-off recovery, wheels up, zero command:** pull the CN9-27 (TX) wire
   for ~5 s, then plug it back in. Pass: `[4]` climbs while it's out, falls
   back to 0 within a few seconds after, and teleop drives again **without a
   reset**.
9. **Serial soak:** leave it connected for 10 minutes. Pass: `/odom/unfiltered`
   holds about 50 Hz and the launch log shows no agent reconnects. If it
   flaps, drop to 460800 on both sides (`Serial.begin()` in `main.cpp` and the
   `micro_ros_baudrate` launch argument) and retest.
10. **Tape test** (section 4), once. Pass: within ±0.05 m with
    `ERPM_TO_WHEEL_RADPS` unchanged. The constant is motor-side; if it needs
    changing, something else moved.

## 17. mpu6050_imu driver (Jetson I2C bus 7)

`robot.launch.py` includes `mpu6050_imu/launch/imu.launch.py`, but the package
was never in this repo. `mpu6050_imu/` is a from-scratch replacement: reads the
MPU6050 at 0x68 on `/dev/i2c-7` directly (no smbus dependency), publishes
`sensor_msgs/Imu` on `imu/data` at 100 Hz in `imu_link`, reliable QoS. No
orientation (`orientation_covariance[0] = -1`) and no TF; the EKF fuses only
`angular_velocity.z`. Gyro bias is measured over the first 2 s — **keep the
robot still while it starts**; motion is detected and logged as a WARN.
`imu_logger` from the old package is not reimplemented.

```bash
ros2 launch mpu6050_imu imu.launch.py i2c_bus:=7 i2c_addr:=104
# log: "Gyro bias [...] dps ... (noise std <0.5 dps)" with no motion WARN
ros2 topic hz /imu/data                          # ~100 Hz
ros2 topic echo /imu/data --once                 # linear_acceleration.z ~ +9.8
```

Pass criteria (measured 2026-10-15, robot at rest): 100.0 Hz, accel z
9.77 m/s², gyro z mean +0.004 dps, std 0.087 dps. Sign check: rotating left
(teleop `j`, CCW from above) must give **positive** `angular_velocity.z`,
matching `odom/unfiltered` `twist.angular.z`.

Note: the Nucleo firmware also advertises `/imu/data` (publisher count 2) but
publishes nothing unless an MPU6050 is wired to the MCU — harmless.

## 18. SLAM updates while spinning in place

`slam.yaml`: `check_min_dist_and_heading_precisely: true`. slam_toolbox's
scan gate (`shouldProcessScan`, 2.8.x) otherwise rejects every scan until the
robot has moved >= 0.8 * `minimum_travel_distance` and ignores heading, so a
pure in-place rotation never adds a scan: `/pose` and the map page arrow freeze
and the map doesn't change. Odometry was verified correct during the spin
(2026-10-21: imu / wheel / EKF / rf2o yaw rates all agree, ~±1.0 rad/s), so
this was purely the gate.

```bash
ros2 param get /slam_toolbox check_min_dist_and_heading_precisely   # True
ros2 topic hz /pose     # spin in place with teleop j/l: ~5 Hz (one per 0.1 rad
                        # at 1 rad/s, capped by minimum_time_interval 0.2 s);
                        # 0 Hz before the fix
```

Pass: while spinning in place, `/pose` publishes and the robot arrow on
`http://<robot-ip>:8000` rotates with the robot; stationary, `/pose` is silent.

## 19. Wheel turn-rate calibration (effective track width)

`config.h`: `LR_WHEELS_DISTANCE` 0.37921 -> 0.3963 (effective, not the tape
measurement). With 0.37921, wheel odometry over-reported in-place rotation
by 4.5% vs SLAM scan matching (and rf2o / IMU), and commanded turns ran
~4% slow, since the same track is used for cmd_vel -> wheel speeds.

Procedure: record wheel `odom/unfiltered` twist.angular.z, rf2o, and the
SLAM `map->base_footprint` yaw while spinning in place 2+ turns at
~0.4 rad/s (teleop `turn:=0.4`), integrate each, and scale the track by
wheel/SLAM.

Pass criteria (measured 2026-10-22 after flashing, ~6 turns at 0.39 rad/s):
wheel 2213.0 deg vs SLAM 2221.0 deg (0.996) and rf2o 2214.9 deg. Before:
802.4 vs 766.5 deg (1.047). Host sim passes.

## 20. Nav2 BT path resolved at launch (no hard-coded home dir)

`navigation.yaml` had `default_nav_to_pose_bt_xml` hard-coded to
`/home/jetson1/Desktop/linorobot2/...`. On any other machine bt_navigator
failed to activate ("Couldn't open input XML file"), the lifecycle manager
aborted bringup (waypoint_follower and docking_server also left inactive), and every
goal was rejected with "Action server is inactive". `navigation.launch.py`
now rewrites that param to this package's `share/config/` path via
`RewrittenYaml`.

```bash
ros2 lifecycle get /bt_navigator          # active [3]
# container log must NOT contain "Couldn't open input XML file"
```

## 21. Tighter goal tolerance (0.10 m / 0.15 rad)

`navigation.yaml` `general_goal_checker`: 0.35 m / 0.35 rad -> 0.10 m /
0.15 rad. The robot visibly stopped short of goals although AMCL was well
localized (2026-10-22: 82% of scan points within 5 cm of map walls at the
AMCL pose, sigma ~0.09 m / 5 deg). Live-settable without restart:

```bash
ros2 param set /controller_server general_goal_checker.xy_goal_tolerance 0.10
ros2 param set /controller_server general_goal_checker.yaw_goal_tolerance 0.15
```

Pass: on arrival, the robot is within ~10 cm / ~9 deg of the goal marker and
the goal returns SUCCEEDED without back-and-forth creeping. If it creeps or
the goal times out near the end, relax xy to 0.15.

## 22. EKF: wheel-only yaw rate (IMU removed from fusion)

`ekf.yaml`: `imu0` commented out. The EKF previously fused only the IMU's
yaw rate, weighted ~10x over the wheels. Over three in-place spin tests
the MPU6050 gyro-z scale vs SLAM/rf2o was -2.5% (1 rad/s), -1%, then
-8.6% (both 0.39 rad/s), with config registers verified (0x1B=0x08
+/-500 dps, 0x1A=0x03). Unstable scale = under-reported turns = doubled
walls in SLAM maps. Wheel yaw (section 19) matches SLAM within 0.4%.

```bash
ros2 param get /ekf_filter_node imu0        # parameter not set
```

Pass: spin in place ~2 turns at 0.4 rad/s; integrated `/odom` yaw rate
within ~1% of SLAM `map->base_footprint` yaw. A fresh SLAM map shows
single (not doubled) walls.

## 23. rosbridge for the AGV fleet web app

**What changed (2026-08-03, ported from the old repo's
`claude/agv-robot-control-integration-os9no6` branch):** `robot.launch.py`
now starts `rosbridge_server` (WebSocket, port 9090) and `rosapi` so the
agvapp web UI can drive the robot and stream its position — `/amcl_pose`,
`/map`, `/cmd_vel`, `/goal_pose` and the Nav2 cancel service flow through
it. Disable with `rosbridge:=false`; port via `rosbridge_port:=<n>`.
Also: `rosbridge_server`/`rosapi` exec_depends in `linorobot2_bringup`,
`ros-$ROS_DISTRO-rosbridge-suite` in `install.bash`, a standalone
`rosbridge` service in `docker/docker-compose.yaml`, and a README section
("Web fleet app (rosbridge)") with the start order and the 30-second
`/initialpose` rule.

Verify (needs `sudo apt install ros-jazzy-rosbridge-suite` once):

```bash
ros2 launch linorobot2_bringup robot.launch.py
# from a laptop on the LAN:
python3 -c "import websocket; ws=websocket.create_connection('ws://<robot-ip>:9090'); \
ws.send('{\"op\":\"subscribe\",\"topic\":\"/scan\"}'); print(ws.recv()[:120])"
```

**Pass:** the WebSocket connects and the subscribe returns `/scan` messages;
with `rosbridge:=false`, `ros2 node list` shows neither
`rosbridge_websocket` nor `rosapi`, and nothing listens on 9090
(`ss -tlnp | grep 9090`). Jetson CPU note: rosbridge is idle-cheap but
serializing `/map` or high-rate `/scan` subscriptions costs CPU — the web
app should throttle its subscriptions (see `agvapp/docs/ros-bridge-contract.md`).

## 24. Object boxes from the operator app in the global costmap

New node `linorobot2_navigation/scripts/object_boxes.py`, started by
`navigation.launch.py`. It republishes `/map` as `/map_nav` (latched) with the
operator app's object boxes (`/object_boxes`, `std_msgs/Float32MultiArray`,
flat `[xmin, ymin, xmax, ymax, ...]` in map-frame meters) stamped in as
occupied. `navigation.yaml`: the global costmap's `static_layer.map_topic` is
now `/map_nav`. AMCL and the local costmap are unchanged, so localization
still uses the raw `/map`. Effect: the planner routes around a whole table or
chair instead of between its legs.

With no app connected `/map_nav` equals `/map`. Boxes are kept until replaced
or until navigation restarts. If the node is not running the global costmap
has no map and every goal fails to plan.

```bash
# Mac or Jetson, no ROS needed
python3 linorobot2_navigation/scripts/object_boxes.py --selftest   # PASS

# Jetson, after colcon build and launching navigation
ros2 node list | grep object_boxes
ros2 topic info /map_nav -v | grep -c "Node name:"     # 2: object_boxes + global_costmap
# One 0.5 m box at the map origin (robot stationary; this moves nothing).
# The QoS flags are REQUIRED: object_boxes subscribes TRANSIENT_LOCAL, and
# the CLI's default VOLATILE publisher never matches it (pub waits forever).
ros2 topic pub --once --qos-durability transient_local --qos-reliability reliable \
  /object_boxes std_msgs/msg/Float32MultiArray "{data: [0.0, 0.0, 0.5, 0.5]}"
```

Pass: the node logs `1 object boxes from the app`; in RViz the global costmap
shows a new inflated square at (0..0.5, 0..0.5). With the app open
(agvapp `TESTING.md` section 4), a goal behind a boxed object produces a
`/plan` that goes around the box. Publishing `{data: []}` removes the boxes.

Run on the robot 2026-11-11 (stationary checks only): object_boxes,
amcl, map_server once each, no slam_toolbox; `/map_nav` 1 publisher +
1 subscriber; box and clear logged `1` / `0 object boxes from the app`; the
app connected via rosbridge and its latched `/object_boxes` matched (rosbridge
publishes TRANSIENT_LOCAL by default). Planning around a box is **not yet
verified**: the only goal sent failed because AMCL was mislocalized
(TROUBLESHOOTING.md, "stuck in a corner"). If goals fail with a planner "start occupied"
error, the robot is standing inside a box: shrink it with the app's sliders.
To revert: delete the `map_topic: /map_nav` line.

## 25. Start bringup, navigation and Claude Remote Control at boot

What changed: `linorobot2_bringup/systemd/` adds three systemd units, a launcher
script and a udev rule. `agv-bringup` runs `robot.launch.py slam:=false` once
`/dev/ttyACM0` and the lidar exist (it refuses to start a second micro-ROS agent
if the port is busy). `agv-navigation` waits for `/odom/unfiltered`, then starts
`navigation.launch.py` on `maps/map_new.yaml` (override with `AGV_MAP=`).
`claude-remote` runs `claude remote-control --name agv-jetson` in this repo.
`99-rplidar.rules` creates `/dev/rplidar`.

Install (once): `sudo linorobot2_bringup/systemd/install.sh`

Also once: run `claude` in this repo and accept the workspace trust prompt.
Otherwise `claude-remote` loops on `Error: Workspace not trusted` (systemd has
no terminal to show the dialog). The Remote Control link is printed in
`journalctl -u claude-remote`.

Pass criteria, after `sudo reboot` with nothing started by hand:
- `ls -l /dev/rplidar` points at the CP2102 tty.
- `systemctl status agv-bringup agv-navigation claude-remote` are all `active (running)`.
- `fuser -v /dev/ttyACM0` shows exactly one micro_ros_agent.
- `ros2 topic hz /odom/unfiltered` and `/scan` both publish; Nav2 nodes are active
  (`ros2 lifecycle get /bt_navigator` = active).
- The AGV app connects on :9090 and the robot pose is on the map (re-set the pose if not).
- claude.ai/code (or the Claude app) lists the session `agv-jetson`.
- The robot does not move until a goal is sent.

Logs: `journalctl -u agv-bringup -u agv-navigation -u claude-remote -f`.
Manual work: `sudo systemctl stop agv-navigation agv-bringup` before launching by hand.

## 26. Fleet bridge integration (2026-10-24)

The new linorobot2_fleet_bridge package is separate from single-robot navigation.
The launch defaults start_hardware=false and commissioned=false. Existing firmware,
CAN constants and hardware wiring are unchanged. Do not run hardware movement tests
without explicit authorization and a controlled test area.

Platform-neutral logic checks (no robot connection):

```bash
cmake -S linorobot2_fleet_bridge -B /tmp/fleet-core -DFLEET_CORE_ONLY=ON
cmake --build /tmp/fleet-core -j2
ctest --test-dir /tmp/fleet-core --output-on-failure
```

Pass: all order/recovery/state/route tests pass. They cover horizon rejection,
immutable update IDs, in-flight base extension, old completed order replay,
unknown/stale sensors and persistent journal behavior. They do not verify Nav2,
MQTT or traffic scheduling. Linux CI also builds the bridge against Jazzy and
pinned vda5050_core; inspect the CI result rather than assuming it passed.

Physical acceptance, when separately authorized: verify one micro-ROS agent,
exactly one /cmd_vel publisher (collision_monitor), controller -> authorization
gate -> smoother -> monitor wiring; no keyboard teleop or parallel old Nav2 launch.
Provide actual battery and safety-permission inputs and verify stale inputs revoke
motion. Confirm actual stop before pause/cancel acknowledgement. Check path
containment and stopping margin with the real footprint. Import the commissioned
openTCS model and verify two-car mutual exclusion, Broker reconnect and independent
robot/Adapter/openTCS restart before operating a fleet.

## 27. Fleet framework protocol and recovery update (2026-10-25)

Server/UI/robot now live in three independent repositories: Fleetserver, agvapp,
and linorobot-new. Robot changes are confined to linorobot2_fleet_bridge; no
firmware calibration constants changed and no physical commands were sent.

Changes: MQTT transport extracted with TLS hostname verification, retained-command
rejection, 256 KiB ingress limit and 32-message bounded queue. Connection loss,
overflow and execution timeout latch motion blocked; reconnect never clears the
latch. Pending actions become FAILED after process restart; cancel cannot clear
a fault latch. initPosition requires AMCL and TF newer than the request, bounded
covariance and matching actual position/heading. JSON diagnostic events include
category, code, robotId, orderId and actionId when applicable.

Startup always latches blocked, including an empty journal. Cancellation targets
owned Nav2 goal IDs and waits for cancellation replies/late goal replies rather
than cancelling all goals. Pause/cancel completion requires odometry received
after the request; a new order cannot erase a pending instant action.

Hardware-isolated checks:

```bash
cmake -S linorobot2_fleet_bridge -B /tmp/fleet-core -DFLEET_CORE_ONLY=ON
cmake --build /tmp/fleet-core -j2
ctest --test-dir /tmp/fleet-core --output-on-failure
```

Pass criteria: old/fractional/overflow sequences rejected; old matching TF cannot
confirm a new localization request; new AMCL + new TF with acceptable covariance
can confirm; restart never authorizes motion or re-executes an unresolved action.

Required Linux/ROS + authorized hardware acceptance (not executed on Windows):
build the full package with the pinned protocol library, verify MQTT ACL/TLS and
disconnect/reconnect behavior, drop sensor inputs, request an unconfirmable pause,
restart during a pending action, and verify output remains zero until local
reconciliation. Confirm there is only one actuator command path and that its
controller/base watchdog stops output after process death. Triggering real motion
requires explicit safe-to-move authorization. An openTCS-only failure with Broker
alive permits the previously released base to finish; this profile has no master
heartbeat lease. See Fleetserver/docs/OPERATIONS.zh-CN.md for the recovery matrix.

## 28. Fleet bridge station actions (2026-11-20)

**What changed.** Order nodes may carry typed VDA 2.0 actions (openTCS sends them
for a destination operation other than NOP): `waitForTrigger`, `pick`, `drop`
(finish only when an operator confirms) and `startCharging` / `stopCharging`.
Motion waits until the reached node's actions are FINISHED/FAILED. Confirmation
arrives as the `operatorConfirm` instant action (portal → gateway → openTCS) or
the `fleet/operator_confirm` service (for a physical button). Charging publishes
`fleet/charging_request` (std_msgs/Bool, transient local) and finishes once
`battery_state` reports CHARGING (`charging_timeout_s`, default 30 s). On the
real robot nothing serves the charger request yet, so `startCharging` FAILS
after the timeout; no lift or docking actions exist.

**Pass criteria.**
- `colcon test --packages-select linorobot2_fleet_bridge`: all tests pass,
  including `test_node_actions` (unsupported/duplicate actions rejected, actions
  WAITING until arrival, reused openTCS action IDs start WAITING).
- SIM: a pick→drop task stops at each station until confirmed; a charge task at a
  charging station turns the openTCS vehicle state to CHARGING.

**Commands (robot, wheels up, only when asked):**
```bash
ros2 service call /fleet/operator_confirm std_srvs/srv/Trigger   # confirm a waiting station action
ros2 topic echo /fleet/charging_request                           # what the bridge asks the charger
```

## 29. Fleet Nav2 config synced with main: object boxes, tighter goal (2026-12-03)

**What changed.** `fleet_navigation.yaml` was copied from an August
`navigation.yaml`. After merging main into develop it now matches main's
§21 and §24: the global costmap plans on `map_nav` (operator-app object
boxes stamped in), and the goal checker is 0.10 m / 0.15 rad (was
0.35 / 0.35). `fleet.launch.py` now starts `object_boxes.py` (namespaced),
since without it `map_nav` never appears and no route can plan. The
doorway-recovery BT was **not** ported: the fleet launch runs no
bt_navigator or behavior_server, and backup/spin are excluded by design.
`arrival_tolerance_m` (0.12) in `bridge.yaml` is unchanged and still looser
than the goal checker.

**Pass criteria.**
- `pytest linorobot2_fleet_bridge/test/test_namespace_launch.py` passes (it
  is not registered with `colcon test`; run it directly with ROS sourced).
- Fleet launch running: `ros2 topic info /map_nav -v` shows one publisher
  (`object_boxes`) and the global costmap as a subscriber; with a namespace,
  the same under `/<ns>/map_nav`.
- A fleet order to a node ends within 0.10 m / 0.15 rad of it (SIM first).

**Commands (Jetson; nothing here moves the robot):**
```bash
source /opt/ros/jazzy/setup.bash && source ~/linorobot2_ws/install/setup.bash
cd ~/linorobot2_ws && colcon build --symlink-install --packages-up-to linorobot2_fleet_bridge
python3 -m pytest src/linorobot2/linorobot2_fleet_bridge/test/test_namespace_launch.py -q
# with the main navigation stack stopped (no parallel Nav2), robot bringup already running:
ros2 launch linorobot2_fleet_bridge fleet.launch.py map:=$HOME/<map>.yaml start_hardware:=false
ros2 topic info /map_nav -v
```

## 30. D435i object detection, located in the map

What changed: `linorobot2_bringup/launch/camera.launch.py` starts the D435i
(color + depth aligned to color, 640x480 @ 15 fps requested, IMU and
pointcloud off), a static `base_footprint -> camera_link` mount transform
(`cam_x/y/z/yaw/pitch` args, **defaults are placeholders until the mount is
measured**) and `scripts/object_detector.py`. The detector runs YOLOX-s
(COCO 80 classes, Apache-2.0) with TensorRT FP16 on the GPU (OpenCV DNN on
the CPU if TensorRT is missing), takes the median
aligned depth in the middle of each box, deprojects it and transforms it into
`map` through TF (so it works under slam_toolbox or AMCL), then merges repeated
sightings into tracked objects. Outputs: `/detections`
(`vision_msgs/Detection2DArray`, pixels + camera-frame position),
`/detected_objects` (`Detection3DArray`, map frame, confirmed after 3 sightings,
forgotten after 30 s unseen), `/detected_objects/markers` (RViz) and, with
`debug_image:=true`, `/detections/image`. It is NOT started by `robot.launch.py`
or at boot, and it does not feed Nav2 (the lidar costmaps already see obstacles).

Model (once): `mkdir -p ~/models && curl -L -o ~/models/yolox_s.onnx
https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_s.onnx`
(sha256 `c5c2d13e...8063`; nano/tiny/m are the same URL with their names).

GPU (once, installed 2026-12-03): TensorRT 10.16 + CUDA 13.2 runtime, pinned so
apt does not pick TensorRT 11 (built for CUDA 13.4, no matching runtime here),
and NOT `nvidia-jetpack`, whose nvidia-opencv conflicts with ROS's OpenCV:
```bash
V=10.16.2.10-1+cuda13.2
sudo apt-get install -y python3-libnvinfer=$V libnvinfer10=$V libnvinfer-plugin10=$V \
  libnvinfer-vc-plugin10=$V libnvonnxparsers10=$V libnvinfer-bin=$V cuda-cudart-13-2
```
The detector uses TensorRT automatically when `import tensorrt` works (else
OpenCV DNN on the CPU). First start per model builds an FP16 engine, cached as
`~/models/<model>.fp16.trt<version>.engine`: ~8 min for nano/s on the loaded
Jetson; the node publishes nothing until it is done. Delete the `.engine` after
a TensorRT upgrade (the version is in the name, so a stale one is just unused).

```bash
python3 linorobot2_bringup/scripts/object_detector.py --selftest            # PASS
python3 linorobot2_bringup/scripts/object_detector.py --bench ~/models/yolox_nano.onnx some.jpg
ros2 launch linorobot2_bringup camera.launch.py                              # needs map TF
ros2 launch linorobot2_bringup camera.launch.py map_frame:=base_footprint    # no SLAM/AMCL
```

Pass criteria: the detector logs `tensorrt fp16 gpu` and every 30 s a rate of
5-8 Hz; `ros2 topic echo /detected_objects` lists objects whose positions match
reality (tape-measure one object: within ~0.2 m at 2 m once the mount TF is
measured); an object stays put in RViz (`map` fixed frame) while the robot turns.

Run on the robot 2026-12-03 (camera on a USB 2 port, robot stationary, no
`map`/`odom` TF because `/odom/unfiltered` was down): selftest PASS; YOLOX
reference image bench 112 ms (dog/bicycle/car found); camera delivered ~9-11
fps; detector 5.8 Hz at 106 ms/inference, ~2.2 cores (`threads:=4`); in
`base_footprint` a door 1.6-2 m ahead-right was placed correctly but classed
`refrigerator` (COCO has no door) and split into two tracks. Not yet checked:
the `map` frame, a measured mount TF, accuracy with a tape measure.

Re-run 2026-12-03 after the Nucleo replug (odom 42 Hz, AMCL and Nav2
active): the first version never got a `map` TF (`extrapolation into the
future`: EKF odom TF lags the camera ~50-100 ms and the TF listener cannot
receive while the single-threaded node blocks). Fixed by falling back to the
newest transform within `max_tf_age` (0.3 s); warnings dropped to one per
~30 s. With Nav2 running the detector does 3.3-3.9 Hz (131-137 ms/inference),
below the 5-8 Hz target. Nothing detectable was in view, so map-frame
positions are still unverified.

GPU run 2026-12-03 (TensorRT 10.16 FP16, Nav2 + AMCL running, robot
stationary at map (-1.38, 0.27), yaw ~1 deg). Bench on the folding-stool frame:
nano 14.7 ms (stool missed, as on CPU), **s 25 ms, `chair` 0.92**, m 36 ms,
`chair` 0.95; s chosen as the default. Live with s: 6.1-6.6 Hz at the 8 Hz cap
(camera ~10 fps on USB 2), 35-37 ms/inference, detector ~27% of one core (was
~225% on CPU). Stool seen at 1.24 m ahead, 0.23 m right -> tracked in `map` at
(0.12, 0.08); expected from the robot pose + placeholder cam_x 0.25:
(0.11, 0.04). A person walking in view was tracked (split into two tracks while
moving); the door is still a `refrigerator`; one-frame junk (cat, dog,
sports ball) never reached min_hits. Still open: measured mount TF, tape-measure
accuracy, objects staying put while the robot turns.

Known limits: COCO classes only (doors and white panels read as
`refrigerator`; restrict with the `classes` parameter); the D435i IMU does not
start on USB 2 (unused). TensorRT/CUDA for the GPU path
is installed as above.

## 31. Modular control packages & wheels-up bench inputs (2026-12-03)

**What changed.** Control modes are isolated as separate ROS 2 packages (see `CONTROL_MODES.md`):
- `linorobot2_fleet_bridge` (`SAFE_FLEET`): adds `use_object_boxes:=false` (rewrites `map_topic` to `map` for isolated SIM environments without `object_boxes.py`).
- `linorobot2_direct_control` (`UNSAFE_DIRECT`): standalone `rosbridge` (:9090) + `mode_guard` package publishing `/agv/control_mode` and aborting if `fleet_bridge` is active in the ROS graph.
- `linorobot2_bench_inputs` (`UNSAFE_BENCH_ONLY`): standalone opt-in CLI `bench_inputs_publisher` requiring `--i-confirm-wheels-up-bench-test` to publish `battery_state` and `fleet/safety_state` during wheels-up bench communication tests only. Never auto-started; `bridge_node.cpp` safety gates remain unmodified.

**Pass criteria.**
- `python3 linorobot2_bench_inputs/linorobot2_bench_inputs/bench_inputs_publisher.py` without `--i-confirm-wheels-up-bench-test` exits with code 2 and refuses to publish.
- `colcon build --packages-select linorobot2_direct_control linorobot2_bench_inputs` builds independently on ROS 2 Jazzy.
- `pytest linorobot2_fleet_bridge/test/test_namespace_launch.py -q` passes both `use_object_boxes:=true` (default) and `use_object_boxes:=false`.

## 32. Modular SLAM + autonomous frontier mapping (`linorobot2_mapping`, 2026-12-04)

**What changed.**
- Fixed `linorobot2_navigation/launch/slam.launch.py` using `RewrittenYaml` so `global_costmap.global_costmap.ros__parameters.static_layer.map_topic` uses `/map` during SLAM instead of `/map_nav` (which does not exist without `object_boxes.py`).
- Added standalone package `linorobot2_mapping` (`UNSAFE_DIRECT`):
  - `mode_guard.py`: refuses launch if `fleet_bridge`, `linorobot2_fleet_bridge`, `amcl`, or `map_server` is running.
  - `frontier_explorer.py`: starts paused (`auto_start:=false`), clusters reachable free-to-unknown frontiers (`clearance_m:=0.35`), drives via Nav2 `/navigate_to_pose` with blacklisting & pause support via `/agv/explore/enable` and `/agv/explore/status`.
  - `map_saver_node.py`: saves validated basenames via `nav2_map_server map_saver_cli` on `/agv/save_map/request` or `/agv/save_map` (`Trigger`).
  - `launch/mapping.launch.py`: defaults `resolution:=0.05` and caps Nav2 `FollowPath.max_vel_x:=0.15` for safe autonomous mapping.

**Pass criteria.**
- `pytest linorobot2_mapping/test/test_mapping_logic.py -q` verifies frontier detection, blacklisting, conflict guard, `sanitize_map_name`, and `slam.launch.py` `/map` rewrite offline.

## 33. Camera objects in the planning map (things the lidar misses)

What changed: `object_detector.py` now keeps confirmed STATIC objects
(furniture, boxes, bottles...) on the map while the robot looks away, and only
forgets one after `miss_limit` (10) frames in which its spot was in view,
unoccluded by the depth image, and it was not detected. Dynamic classes
(people, animals, vehicles) are tracked and labelled but never stamped and
still expire 30 s after the last sighting. Footprints of static objects (a
square of the object's width, min 0.2 m, 5 cm grid) go out latched on
`/detected_object_boxes` at most every 2 s and only on change;
`object_boxes.py` stamps them into `/map_nav` next to the operator app's boxes
(each source replaces only its own list), so both the normal and the fleet
global costmap plan around them. Skipped: objects whose bottom is above
`max_obstacle_bottom` (0.6 m) and `map_exclude` classes (default
`refrigerator`, what white doors get labelled here: stamping one would close a
doorway). The map page on :8000 draws the stamped boxes in orange and labels
every tracked object. The local costmap is unchanged (lidar only), so this
steers the PLANNER around the object; it is not a close-range safety stop.

```bash
python3 linorobot2_bringup/scripts/object_detector.py --selftest     # PASS
python3 linorobot2_navigation/scripts/object_boxes.py --selftest     # PASS
ros2 topic echo /detected_object_boxes --once --qos-durability transient_local
```

Pass criteria (robot localized, `camera.launch.py` + navigation running):
put a chair/box the lidar cannot see well (e.g. table, stool) in view; within a
few seconds the detector logs `1 camera objects in the planning map`,
object_boxes logs `1 object boxes from the camera`, the map page shows an orange
box there, and a goal behind it plans around it. Turn the robot away: the box
stays. Remove the object and look at the spot: the box disappears in ~2 s.

Run 2026-12-06: both selftests PASS. Isolated (ROS_DOMAIN_ID=77, fake map):
`/map_nav` went 0 -> 100 (app box) -> 200 (app + camera box) -> 100 after the
camera list was cleared; the map page's meta.json carried the camera box and a
`chair` label. Live on the robot (map_frame:=base_footprint, because the Nucleo
was off USB so there was no odom/map): YOLOX-s TensorRT 7.8 Hz, one object
~2 m ahead published as a 0.7 m box.

Re-run 2026-12-06 with the fleet stack (fleet.launch.py, AMCL at (-1.27, 0.17)):
the stool was tracked as `chair` at map (0.95, 0.12) and stamped as the box
[0.6, -0.25, 1.3, 0.45]; the fleet stack's object_boxes logged `1 object boxes
from the camera`; a `cat` at (2.77, -0.90) was labelled but not stamped
(dynamic class). First version republished the box every 2 s from depth
jitter, each one a full /map_nav reload for the global costmap; fixed with a
10 cm hysteresis (republish only on appear/vanish or >10 cm moves): 4 updates
in ~60 s, all count changes. Detector 5.7-6.6 Hz, 36 ms/inference. Not yet
checked: planning around the box (needs a goal), forgetting on removal.

Camera view on the map page (2026-12-06): `http://<robot-ip>:8000` now shows
the detector's annotated image (boxes + labels) under the map. `map_viewer.py`
subscribes to `/detections/image` only while a browser requests `/camera.jpg`
(dropped 10 s after the last request) and serves it as JPEG (~31 KB);
`object_detector.py` only draws/publishes that image while something is
subscribed, so `debug_image` now defaults to true at no idle cost. Pass: open
the page with `camera.launch.py` running; the camera panel updates a few times
a second; with no detector, it says "waiting for the camera". Run: endpoint
returned 204 on the first request (subscription starting), then 200 with
30-32 KB frames; detector 5.5 Hz. Not screenshot-checked (headless chromium is
a snap here and failed to write the screenshot).

## 34. Camera stop zone in the fleet collision monitor

What changed: `object_detector.py` publishes `/detections/points`
(`sensor_msgs/PointCloud2`, camera optical frame, image stamp): a 10x10 sample
of the depth inside every detection box, keeping only pixels within 0.4 m of
the box's median depth, every processed frame (an empty cloud when nothing is
seen). The fleet branch `claude/fleet-camera-stop` (fleet_navigation.yaml) adds
it to the collision monitor as source `camera` (heights 0.03-0.6 m in
base_footprint) feeding a new `CameraStop` stop polygon from the front edge
(x 0.275) to 0.35 m ahead, 0.6 m wide; the lidar keeps `FootprintApproach`.
Fail-safe: no cloud for 1 s stops the robot, so fleet motion needs
`camera.launch.py` running. Detections mid-edge now stop the robot even when
the lidar plane misses the object (it still does not replan around it).

Isolated test 2026-12-06 (ROS_DOMAIN_ID=78, the installed fleet config, fake
scan/footprint/cloud, 0.05 m/s commanded): empty cloud passes 0.05; object
0.15 m ahead of the front edge -> 0.0; object 1.25 m ahead passes; floor-height
points ignored; cloud stopped -> 0.0 after 1 s. Live: cloud 8 Hz, subscribed by
the fleet collision_monitor (active); 94 real points 1.65-2.39 m ahead, none in
the zone. Mount then measured (0.30 m high, x 0.075, 15 deg down; HARDWARE.md):
floor pixels 0.6-0.9 m ahead project to -0.6..-1.3 cm, so the 0.03-0.6 m
height band is trustworthy.
Not yet done: a live stop with the robot driving (needs safe-to-move).

## 35. Camera map boxes from measured depth points (2026-12-07)

What changed: the planning-map footprint of a camera object used to be a square
of its 2D-box width (min 0.2 m, 5 cm grid). Now `points_footprint()` takes the
detection's depth samples near the object's OWN centre depth (+-0.3 m, so a
nearer object inside the 2D box cannot capture it), transforms them to `map`,
keeps those 0.03 m..`max_obstacle_bottom` (0.6) above the floor, and boxes
their x/y bounds + `map_box_margin` (0.05), on a 2.5 cm grid. No points in that
band -> not stamped. The tracker smooths the footprint like the position.

Why: route R2 failed against a 0.43 m camera box near P1/S2. Checked on the
robot: the object is a large teal ottoman / couch end right in front of the
robot (labelled `suitcase`; the lidar hits it at (-0.13, 1.19), inside the box),
not in the base map. The box was not too big -- with measured points it is
0.38 x 0.42 m, i.e. the furniture really blocks R2. The old method did produce
a wrong box elsewhere: a chair's footprint landed 1.4 m away on the foreground
ottoman; with the own-depth band it is gone.

`python3 linorobot2_bringup/scripts/object_detector.py --selftest` (PASS) covers
points_footprint (height band, margin, None), quat_matrix, the own-depth band
and footprint-based map_boxes. Live: map page boxes
`[-0.4, 0.975, -0.025, 1.4]` (ottoman), chair at 3 m not stamped (too few low
points at that range).

## 36. Camera starts at boot (agv-camera.service)

What changed: `linorobot2_bringup/systemd/agv-camera.service` runs
`agv-start.sh camera` -> `camera.launch.py` (D435i + object detector) after
`agv-bringup` (Requires/PartOf it, like agv-navigation). The launcher waits up
to 120 s for the D435i on USB (`lsusb -d 8086:0b3a`), requires
`~/models/yolox_s.onnx` (its cached TensorRT engine makes startup fast; without
it the first start builds one for ~8 min), and refuses to start if a RealSense
node is already running (a manual `camera.launch.py`). `install.sh` installs
and enables it. Needed by the fleet collision monitor's camera source (no
camera cloud = robot stops) and for camera boxes in `/map_nav`.

Install (once): `sudo linorobot2_bringup/systemd/install.sh` (idempotent; stop
any manual camera.launch.py first).

Pass, after `sudo reboot` with nothing started by hand:
`systemctl is-active agv-camera` = active; the detector logs
`tensorrt fp16 gpu` and a rate every 30 s (`journalctl -u agv-camera`);
`ros2 topic hz /detections/points` ~6 Hz; the :8000 page shows the camera view.

## 37. Fleet stack at boot (agv-fleet.service)

What changed: `agv-fleet.service` runs `agv-start.sh fleet` -> `fleet.launch.py`
(VDA5050 bridge + fleet Nav2) on `AGV_MAP` (default map_new) after agv-bringup.
It `Conflicts=` agv-navigation (never two Nav2 stacks). Credentials and options
come from root-only `/etc/agv/fleet.env` (created by `install.sh`, never in the
repo): FLEET_MQTT_USERNAME, FLEET_MQTT_PASSWORD, optional FLEET_MQTT_CA (default
~/fleet-ca.crt), AGV_FLEET_CONFIG (~/agv01.yaml), AGV_MAP, and
AGV_FLEET_TEST_INPUTS=1 to also start `scripts/fleet_test_inputs.py` (FAKE
battery 80 % / no e-stop -- the bridge does not go ONLINE without battery and
safety inputs; test only). The launcher waits for /odom/unfiltered, refuses to
start next to a running bridge, starts `pose_keeper.py` (restores the last saved
AMCL pose) and a watchdog that re-runs fleet Nav2 `manage_nodes startup` once a
map pose exists (it aborts and never retries otherwise). The bridge still boots
BLOCKED: `ros2 service call /fleet/reconcile std_srvs/srv/Trigger` stays a
deliberate, local step -- after checking the pose.

Install: `sudo linorobot2_bringup/systemd/install.sh fleet` (enables agv-fleet,
disables agv-navigation; `install.sh navigation` switches back), then set
FLEET_MQTT_PASSWORD (and AGV_FLEET_TEST_INPUTS) in /etc/agv/fleet.env.

Pass, after `sudo reboot`: `systemctl is-active agv-bringup agv-camera agv-fleet`
all active, agv-navigation inactive; `journalctl -u agv-fleet` shows
`MQTT_CONNECTED`, `pose_keeper ... restoring saved pose`, fleet Nav2 "Managed
nodes are active"; the server shows AGV-01 ONLINE; `python3 scan_map_fit.py`
scores high (well-localized 66-86 %) before reconciling.

Run 2026-12-09 (launcher by hand with the same env, agv-navigation stopped):
odom wait, stub, pose_keeper restore, localization + fleet Nav2 active on the
first try (no watchdog needed), bridge MQTT_CONNECTED. The restored pose was
STALE (scan fit 19 %): pose_keeper only saves on /amcl_pose, which AMCL
publishes only after motion, and the robot had been moved. A global scan-to-map
search found no clear pose (best ~57 % at several places; furniture moved since
map_new) -> set the pose by hand on the :8000 page. Not yet done: install +
reboot (needs sudo).

## 38. Camera remount check: floor-plane fit (2026-12-09)

The camera was knocked (it looked down at the lidar dome), then re-fixed at a
new angle. `python3 camera_floor_check.py` fits a plane to the bottom image
rows' depth and prints the camera height and downward pitch, independent of
any TF. Result: 0.21 m, 7.1 deg (residual 1.2 cm) -> camera.launch.py
`cam_z` 0.21, `cam_pitch` 0.124 (was 0.30 / 15 deg). Pass: after restarting the
camera, re-running the earlier base-frame floor projection puts floor points at
|height| < 2 cm. Run it after any knock or remount.

## 39. relocalize.py + pose_keeper ignores off-map poses (2026-12-09)

`relocalize.py` (repo root): whole-map search for the pose that best fits the
current scan (10 cm x 5 deg, refined), prints the top 5; `--set` publishes
/initialpose (unit quaternion) only for a clear winner (top >= 50 % and no rival
pose within 5 points elsewhere). `pose_keeper.py` now subscribes to /map and
neither saves nor restores a pose that is not on a free cell (off the map,
in a wall, unknown), logging why.

Run 2026-12-09 after the EKF runaway + reboot (pose_keeper had restored
(1.43, 190.67)): relocalize.py --set -> 84 % at (0.41, -0.71, -3 deg), all top 5
within 6 cm / 2 deg -> set; scan_map_fit 77 %; fleet reconciled. on_free_cell
checked on a 4x4 grid (free, wall, unknown, the runaway pose). The pose_keeper
change takes effect on the next agv-fleet / agv-navigation start.

## 40. Unattended boot: confirm the pose, then (opt-in) reconcile

Why: after every power loss (2026-12-09 20:20, 12-10 19:57, 12-11 01:03 -- none
ended with a clean shutdown) the robot came back blocked (`ROBOT_NOT_READY`,
shown Offline in the portal) and usually mislocalized (pose_keeper restores the
last SAVED pose; the robot had been moved): someone had to relocalize and run
/fleet/reconcile each time.

What changed: `agv-start.sh fleet` starts `systemd/agv-fleet-ready.sh` in the
background. It waits for fleet Nav2 and a map pose, scores the pose with
`scan_map_fit.py`, runs `relocalize.py --set` if the fit is below
`AGV_FLEET_MIN_FIT` (60 %; relocalize only sets a single clear winner), and --
only if the fit is then >= 60 % and `AGV_FLEET_AUTO_RECONCILE=1` in
/etc/agv/fleet.env -- calls /fleet/reconcile, retrying every 30 s for up to 1 h
(it needs the broker, which may still be booting). If the pose cannot be
confirmed it does NOT reconcile and logs why (`journalctl -u agv-fleet | grep
agv-fleet-ready`). Boot only: faults during operation still latch and need a
manual reconcile.

Enable (once): `echo AGV_FLEET_AUTO_RECONCILE=1 | sudo tee -a /etc/agv/fleet.env`

Run 2026-12-11 (helper by hand, AGV_FLEET_AUTO_RECONCILE=1, robot idle): "restored
pose fits the scan at 64% (need 60%)" -> "reconciled after boot". The
relocalize branch is relocalize.py --set, run successfully the same night
(84 %, 70 % clear winners) and correctly refusing an ambiguous scene (five
74-76 % candidates). Not yet seen across a real reboot.

## 41. Camera stop zone (collision monitor) (2026-12-06)

`fleet_navigation.yaml`: collision monitor source `camera` (PointCloud2
`detections/points` from linorobot2_bringup `object_detector.py`, heights
0.03-0.6 m) feeding a new `CameraStop` stop polygon, 0.275-0.625 m ahead,
+-0.30 m wide; `FootprintApproach` is now lidar-only (`sources_names: [scan]`).
The approach polygon stops ~2.5 cm before contact at 0.05 m/s, inside the
D435i's ~0.2 m minimum depth, hence a separate zone. Fail-safe: the camera
cloud missing for `source_timeout` (1 s) stops the robot, so
`ros2 launch linorobot2_bringup camera.launch.py` must run for fleet motion.

Isolated check (no robot): run collision_monitor with this file under a spare
ROS_DOMAIN_ID, publish a static odom->base_footprint->camera_color_optical_frame
TF, a far LaserScan, the footprint and a 0.05 m/s `cmd_vel_smoothed`; pass:
empty cloud -> `cmd_vel` 0.05, points 0.15 m ahead of the front edge -> 0.0,
points 1.25 m ahead -> 0.05, floor points (z < 0.03) -> 0.05, cloud stops ->
0.0 after 1 s. All five passed 2026-12-06. Live stop with the robot driving
still needs safe-to-move authorization.

## 42. Rejections are never silent (2026-12-06)

Order/instantAction rejections used to log only the first `ORDER_REJECTED`
code (no reason) and then nothing while the fault stayed latched, so a fleet
server resending a bad order every second looked like silence. Now:
- every rejection logs `ORDER_REJECTED_REASON` / `ACTION_REJECTED_REASON` with
  the reason, `rejectedOrderId`, `orderUpdateId`; identical repeats are
  summarised every 30 s (`repeatsSinceLastLog`);
- reasons are specific: the start-node check prints the node, both positions,
  the distance and `arrival_tolerance_m`; "not ready" lists what is missing
  (commissioning, MQTT, initPosition running, map TF, battery_state,
  fleet/safety_state, odom);
- the VDA5050 state's error carries `errorDescription` (latest reason for the
  latched code; "Blocked after (re)start: run fleet/reconcile" or the
  not-ready list otherwise).

Checks: unit test `VdaState.ErrorDescriptionReachesTheServer`; all 31 gtests
pass when run with `LD_LIBRARY_PATH=$HOME/.local/vda5050/lib` (plain `ctest`
fails all six for want of that path). Live 2026-12-06 (openTCS resending
`fleet-55966ea6...-0` at 1 Hz): log showed `First node P-START at (0.556,
-0.471) is 0.159 m from the robot at (0.398, -0.489); limit arrival_tolerance_m
0.120`, after two startup reasons (no map TF / odom stale) in the first
second after the bridge started.

## 43. Fleet costmaps had no map and no lidar (2026-12-07)

`fleet_navigation.yaml` keeps costmap layer topics relative (`map_topic: map_nav`,
`topic: scan`) so a namespace applies, but relative names resolve under the
costmap node's namespace: the fleet planner subscribed to
`/global_costmap/map_nav` and `/global_costmap/scan`, the controller to
`/local_costmap/scan` -- all with no publisher. The fleet global costmap had no
static map (no walls, no object boxes) and neither costmap saw the lidar; only
the collision monitor (which resolves `scan` at the root) did.

Fix: `fleet.launch.py` remaps `/<ns>/global_costmap/{map_nav,scan}` and
`/<ns>/local_costmap/scan` onto `/<ns>/map_nav` and `/<ns>/scan`
(`costmap_remaps()`); the YAML stays relative, so namespaced robots still work.
Absolute `/map_nav` + `/scan` in the YAML would have broken `lab01`/`lab02`.

```bash
python3 -m pytest -q linorobot2_fleet_bridge/test/test_namespace_launch.py   # 10 passed
ros2 topic info /map_nav -v | grep "Node name:"      # global_costmap + object_boxes
ros2 topic info /scan -v | grep "Node name:"         # includes global_costmap, local_costmap
```

Pass: `/global_costmap/costmap` has the same size as `/map_nav`. Run 2026-12-07:
both 296x536 @ 0.025 m, origin (-4.23, -7.61); `/global_costmap/map_nav`,
`/global_costmap/scan`, `/local_costmap/scan` no longer exist. Before this fix
the camera's object boxes (and the app's) never reached the fleet planner.

## 44. Rejoin the route at order start + rotation counts as progress (2026-12-07)

**Rejoin.** New bridge parameters `rejoin_radius_m` (0.6) and
`rejoin_corridor_half_width_m` (0.3). Distance `d` from the AMCL pose to the
first node at order arrival: `d <= arrival_tolerance_m` runs as before;
`arrival_tolerance_m < d <= rejoin_radius_m` accepts (`ORDER_REJOIN` event) and
starts with an approach leg; farther is rejected (`ORDER_REJECTED_REASON` names
`rejoin_radius_m`). `rejoin_radius_m: <arrival_tolerance_m>` restores the old
behaviour.

Approach leg (`BridgeNode::start_approach`): same `Nav2Executor` as an edge
(`compute_path_to_pose` -> `follow_path`), so the cmd_vel gate, pause/cancel,
sensor-age, e-stop and collision monitor apply unchanged; the route guard is a
capsule from the robot to the node of `rejoin_corridor_half_width_m` instead of
the edge corridor. Goal heading: the node's theta, else facing the second node,
else robot -> node. Speed: the first edge's `maxSpeed` / `maxRotationSpeed`
capped by `max_speed`/`max_turn` (`rotationAllowed` is not applied: turning onto
the node is the approach). Arrival = within `arrival_tolerance_m` and stopped ->
the existing first-node completion (`lastNodeId`, `lastNodeSequenceId`, node
leaves `nodeStates`), then edges as normal. During the approach the state shows
`driving` from odometry, the old `lastNodeId` and the first node in `nodeStates`.
Failures: planning failure / path outside the capsule / arriving off the node ->
`NAVIGATION_FAILED`; overrun -> `NAVIGATION_TIMEOUT` (as mid-edge). One approach
per order: a second miss blocks with `NAVIGATION_FAILED`.

**Progress checker.** `fleet_navigation.yaml` now uses
`nav2_controller::PoseProgressChecker` (`required_movement_angle: 0.3`): the
SimpleProgressChecker ignored turning, so `fleet-97f3fb29...` (an 80 deg turn at
0.25 rad/s) failed with "Failed to make progress" after 8 s.

Unit tests (run binaries with `LD_LIBRARY_PATH=$HOME/.local/vda5050/lib`):
`Rejoin.StartDecisionBands`, `Rejoin.ApproachHeadingThetaThenSecondNodeThenRobotToNode`,
`Route.ApproachLegUsesItsOwnCapsuleWidth`; 34 gtests + 10 launch tests pass.
Deployed 2026-12-07: controller logs `PoseProgressChecker`, bridge
`rejoin_radius_m` = 0.6. NOT yet run on the robot (needs dispatch from the fleet
side with the gateway's `start_offset_limit_m` raised to 0.6):
1. robot ~0.3 m off a node, dispatch -> `ORDER_REJOIN`, `APPROACH_STARTED`,
   `APPROACH_ARRIVED`, node reached, edges run;
2. ~0.8 m off -> rejected (`limit rejoin_radius_m 0.600`) or refused by the gateway;
3. `cancelOrder` during the approach -> robot stops, order ends, no fault;
4. object blocking the approach -> `NAVIGATION_FAILED` before/without leaving
   free space (planner fails or the path leaves the capsule).

## 45. SENSOR_OR_SAFETY_LOST says which input failed (2026-12-07)

`SENSOR_OR_SAFETY_LOST` was logged with no reason, so a stop at the start of a
rejoin approach (`fleet-5bed5d2c...`, 01:08:11) was blamed on `/amcl_pose`
being 618 s old. The bridge never uses `/amcl_pose` for readiness (only to
confirm initPosition); it reads the pose from TF `map`->`base_footprint` every
tick and checks that TF's age. Actual cause: the Nucleo serial link went silent the
moment the motors were driven (last I/O on `/dev/ttyACM0` at 01:08:11), the
micro-ROS agent kept the dead port, `/odom/unfiltered` stopped, and the
`odom`->`base_footprint` TF froze at 1796623691.943 -> collision monitor and
controller TF extrapolation errors, robot stopped. (Root cause: a loose power
wire on the robot, fixed by hand.) Now the fault carries
`not_ready_reason()` (e.g. "no fresh map->base_footprint TF (stale
odom->base_footprint or AMCL map->odom); odom stale").

## 46. Long rejoin: approach follows the Nav2 plan (2026-12-09)

`rejoin_radius_m` may now be metres ("auto-rejoin from anywhere"; AGV-01 runs
5.0). A straight robot->node capsule from far away crosses walls, so once
`compute_path_to_pose` returns, `Nav2Executor` re-authorizes the guard as a
corridor of `rejoin_corridor_half_width_m` around THAT plan
(`RouteGuard::authorize_path`, polyline) and the cmd_vel gate checks every
command against it. No/empty plan -> `NAVIGATION_FAILED` before any motion
(the gate requires following). The approach deadline is
`navigation_timeout_s + plan length / approach speed` (`APPROACH_PLANNED` event
logs both); a 5 m route at 0.05 m/s needs ~100 s plus turns. Normal edges are
unchanged (straight corridor, plan must lie inside it). Costmaps, collision
monitor and sensor checks unchanged.

Unit test `Route.PlannedPathCorridorFollowsTheRouteNotTheShortcut` (L-shaped
plan: both legs inside, the straight shortcut and off-corridor points outside,
next edge straight again); `Rejoin.StartDecisionBands` covers 4.8 m with a 5 m
radius. 35 gtests + 10 launch tests pass. Deployed 2026-12-09, bridge
`rejoin_radius_m` = 5.0. Not yet run on the robot: a dispatch whose first node
is a few metres away behind a wall corner -> `ORDER_REJOIN`,
`APPROACH_PLANNED` (path length > straight distance), robot follows the route
around the corner, `APPROACH_ARRIVED`, edges run; block every route -> 
`NAVIGATION_FAILED` with no motion.

## 47. lastNodeId no longer sticks to an old point (2026-12-11)

Bug: `lastNodeId` was journalled, restored on every bridge start, never cleared
by cancel/reconcile, and always reported -- so after a reboot, a reconcile, a
reconnect or the robot being carried away, the fleet server kept placing AGV-01
at the old node (P1 / P-START) while it stood at (0.33, -0.41). The server side
worked around it.

Fix: `OrderBook` stores the last node's position (`lastNodePose`, from the
order's nodePosition on `complete()` or from initPosition) and journals it.
`publish_state()` reports `lastNodeId` only via `report_last_node()`: always
while an order is active (VDA5050: last TRAVERSED node, even mid-edge); idle,
only if the robot is localized and within `arrival_tolerance_m` of that node,
else `""` with sequence 0. Journals without a stored position are treated as
unknown (never re-reported).

Tests: `LastNode.ReportedOnlyWhereTheRobotIsUnlessAnOrderRuns`,
`LastNode.PositionIsStoredAndSurvivesRestartButCancelDoesNotMoveIt`,
`LastNode.JournalWithoutPositionIsUnknown`; 38 gtests pass. Deployed
2026-12-11 (agv-bringup restart -> agv-fleet restart; the boot helper confirmed
the pose at 63 %, then reconciled by hand). On the server: AGV-01 idle away
from any node shows no last node (positioned by agvPosition only); after an
order it shows the node it stopped on while it stays within 0.12 m of it.

## 48. Camera stop zone by motion: in-place turns next to furniture (2026-12-11)

Failure: `fleet-225ea83d...` failed (`Failed to make progress` -> `NAVIGATION_FAILED`)
while turning in place next to the teal couch: the collision monitor logged
"Robot to stop due to CameraStop polygon" on/off for 20 s. The couch (detected
as couch/suitcase, 0.42 m from the camera) sat 0.431 m (5th pct 0.441 m) from
the robot centre -- inside the fixed forward rectangle (0.275-0.625 m ahead), but
outside the circle the square footprint's corners sweep when turning in place
(0.389 m). The lidar's nearest return was 0.50 m. The far cardboard boxes were
not involved.

Fix: `CameraStop` is a `velocity_polygon`: `forward` (linear > 0.005 m/s) keeps the
rectangle; `turning` (|linear| <= 0.005) and `reversing` use a 16-gon circle of
radius 0.42 m (corner sweep + 3 cm). Lidar `FootprintApproach` unchanged.

Isolated test (ROS_DOMAIN_ID=78, installed config, points given in base frame):
A turn in place, points at 0.431 m -> passes (0, 0.25); B turn, points at 0.40 m
-> stop; C forward, points at 0.431 m ahead -> stop (0, 0); D forward, nothing ->
passes; E reverse, points ahead -> passes; F camera cloud stopped -> stop.
Deployed 2026-12-11 (collision monitor logs "Creating VelocityPolygon"). Not yet:
the same turn on the robot.

## 49. cancelOrder no longer leaves the robot paused (2026-12-11)

Bug: `cancelOrder` shared the `startPause` path (`paused=true` to stop the robot)
and, when finished, cleared the order but never `paused`. After any cancel the
robot sat `paused: true` with no error until a `stopPause` came; the next order
(`fleet-58b9ee45...`, accepted 01:53:43 after a cancel at 01:53:33) never started
(no controller goal). /battery_state (4.4 Hz) and /fleet/safety_state (5 Hz) from
fleet_test_inputs were fine.

Fix: `explicit_pause_` is set only by `startPause` and cleared by `stopPause` and
reconcile; a finished `cancelOrder` sets `paused = explicit_pause_` (logs
`CANCEL_DONE_UNPAUSED` when it unpauses). Pass on the robot: send cancelOrder,
wait for FINISHED -> state `paused: false`, a new order starts without
stopPause; startPause, then cancelOrder -> still paused until stopPause.
Built and unit-tested (38 gtests); not yet deployed when written (a bridge
restart would drop the order waiting at the time).

## 50. NAVIGATION_FAILED says why (2026-12-11)

`fleet-57868144...` (P2 -> Parked, edge R5) failed 80 ms after acceptance with a
bare `NAVIGATION_FAILED`, shown Offline in the portal. Cause, found by hand: the
planner could plan R5 but bulged 0.27 m off the edge line around a lidar
obstacle at (-1.12..-0.96, -0.60..-0.44) -- ~0.26-0.3 m from the R5 line, not in
map_new (nearest mapped wall 0.71 m), not a camera box (all >= 1.05 m away) --
and the bridge refuses plans outside the 0.15 m edge corridor. The robot is
0.275 m half-width, so R5 as drawn is not drivable: move the route or object.

Now `Nav2Executor::failure()` records why a leg failed (planner rejected / no
path / "planned path leaves the edge corridor: X m off the edge line at (x, y),
limit W m" / controller rejected / controller aborted), and the bridge puts it
in the `NAVIGATION_FAILED` event's `reason` and the VDA error's
`errorDescription` (approach legs prefixed "approach:"). `RouteGuard::distance()`
/ `half_width()` added; test `Route.DistanceToTheEdgeLineReportsHowFarAPlanStrays`;
39 gtests pass. Deployed 2026-12-11 02:19 together with section 49.

## 51. Sync: main + fleet-camera-stop merged into develop (2026-12-12)

What changed:
- `fleet.launch.py`: `costmap_remaps(namespace, map_topic)` now follows
  `use_object_boxes`. Before, `use_object_boxes:=false` rewrote the static
  layer to `map`, but the remap still pointed at `map_nav`, so the planner
  would have had no map in that mode.
- `test_namespace_launch.py`: the object_boxes checks used
  `isinstance(action, ExecuteProcess)`, which every launch_ros `Node` also
  matches, so `test_use_object_boxes_false_...` failed on develop and the
  "object_boxes is launched" check could never fail. They now match the
  `object_boxes` process by name.
- `CONTROL_MODES.md`: the camera is required for `SAFE_FLEET` motion (the
  collision monitor stops the robot after 1 s without `detections/points`).
- TESTING sections renumbered: main's former 27-34 are 33-40, the fleet
  branch's former 30-39 are 41-50.

Pass criteria:
- `cd linorobot2_fleet_bridge && python3 -m pytest test/ -q`: all pass.
- `colcon test --packages-select linorobot2_fleet_bridge`: all gtests pass.
- On the robot, fleet mode with `agv-camera.service` running: the bridge goes
  ONLINE and an order drives (camera cloud present). Stop the camera: the
  robot stops within ~1 s.

## 52. Park next to a wall: nose, side, back (fleet orders + map page)

Why: a square 0.55 m robot parked 5 cm from a wall has its centre 0.325 m from
it, but its corners sweep 0.389 m when it turns -- so it can never turn at the
spot, the controller (RotationShim + RPP, no reversing) always tries to, and the
camera stop zone (0.35 m ahead) stopped any nose-in approach 30 cm short.

What changed:
- Geometry (`linorobot2_fleet_bridge/include/.../park.hpp`, ported 1:1 to
  `linorobot2_navigation/scripts/wall_park.py`): a destination whose footprint is
  within `park_detect_m` (0.15) of a wall in the STATIC map is a parking spot. The
  nearest footprint side decides the mode (front -> nose, back -> back, left/right
  -> side). Minimum gaps: 5 cm nose/side, 10 cm back (rear lidar view masked by
  the battery box); a nose/back spot placed closer is pulled out, a side spot is
  refused with a reason. A staging pose at the final heading is searched 0.45-0.90
  m back along the approach with 0.40 m turning room and a footprint-clear lane;
  for side parking it is also shifted 5-30 cm away from the wall (the lane beside
  a wall has no turning room anywhere) and the creep merges in (pure pursuit,
  0.3 m lookahead: corner reaches 0.346 m sideways with the wall 0.425 m away).
- Fleet (bridge): when an order's FINAL node is a parking spot, the last edge
  drives (Nav2, plan corridor) to the staging pose, then the bridge creeps at
  `park_creep_speed` (0.03 m/s) through the same cmd_vel gate as Nav2
  (`publish_gated`: commissioned, connected, not paused/blocked, sensors fresh,
  inside the authorized corridor), stops within 1 cm of the spot, waits until
  stationary, marks the node reached. Events PARK_PLANNED / PARK_STAGED /
  PARK_ARRIVED (with clearances); failures are NAVIGATION_FAILED with the reason.
  Pause halts the creep (stopPause resumes it), cancel ends it, sensor loss /
  timeout fault as on an edge. Server side: put the parking point where the
  robot's CENTRE should end (0.325 m from the wall for 5 cm) with theta = final
  heading; no flag is needed.
- Fleet collision monitor: CameraStop gains a `creeping` band (0.005-0.035 m/s)
  that only guards 3.5 cm ahead of the front edge; `forward` starts at 0.035.
  Lidar FootprintApproach unchanged (stops ~1.5 cm before contact at 0.03 m/s).
- Normal stack: `wall_park.py` (started by navigation.launch.py) takes
  `/park_goal` (PoseStamped), sends navigate_to_pose to the staging pose, creeps
  on `cmd_vel_nav` (velocity smoother + lidar collision monitor still apply),
  reports on `/park_status` (latched JSON). Map page: "park here (next to a
  wall)" -- click where the robot's centre should be, then the facing direction;
  the status line shows the result.

Checks (no motion):
```bash
python3 linorobot2_navigation/scripts/wall_park.py --selftest      # PASS
cmake -S linorobot2_fleet_bridge -B /tmp/fc -DFLEET_CORE_ONLY=ON && cmake --build /tmp/fc && /tmp/fc/test_park
```
`test_park` (8): open spot is not parking; nose/side(both walls)/back plans;
too-close nose pulled out to 5 cm; too-close side refused; dead-end with no
turning room refused; heading respected. All bridge gtests (47) + launch tests
(12) pass. Isolated collision monitor (ROS_DOMAIN_ID=78, new config): creep 0.03
with a wall 5 cm ahead -> passes; 2 cm ahead -> stop; normal 0.05 with a wall 5 cm
ahead -> stop; creep with a wall 5 cm beside -> passes.

Not yet done (needs a clear floor and the robot moving), in order:
1. Nose: map-page park spot 0.325 m from a straight wall facing it -> staging,
   creep, `parked`, front gap 4-6 cm (tape). Repeat 3x.
2. Side: spot 0.325 m from a wall, facing along it -> staging shifted out, merge,
   side gap 4-6 cm, no contact during the merge.
3. Back: spot facing away from a wall -> rear gap ~10 cm (pulled out if closer).
4. Fleet: an order ending on such a point -> PARK_PLANNED ... PARK_ARRIVED.
5. Put a box in the creep lane -> the creep stops (collision monitor) and the
   order fails with "parking creep did not reach the spot in time".

## 53. Leaving a parking spot (unpark), by parked orientation

Why: parked 5 cm from a wall (e.g. at a charger) the robot cannot turn, but the
next order's controller (RotationShim) turns in place first -- the corners
would hit the wall.

What changed: before the first motion of an order, the bridge checks (once per
order) whether the robot's current footprint is within `park_detect_m` of a
wall (`plan_park` at the robot's pose). If so it first creeps, through the same
cmd_vel gate, to that spot's staging pose the opposite way it came in: nose-
parked -> reverse out, back-parked -> forward out, side-parked -> reverse out
along the merge. Charging is released before moving (as for any edge). Then the
next leg follows the Nav2 plan from there (corridor around the plan), since the
staging pose is off the edge line. Events UNPARK_STARTED / UNPARKED; failures
NAVIGATION_FAILED "leaving the parking spot: ...". Applies to edges and to a
rejoin approach. Normal stack: `wall_park.py` leaves on `/park_leave` (map page
"leave parking spot") and before running a new `/park_goal` while parked.

Checks: `test_park` LeavingASpotReversesTheWayIn (directions and staging side
for nose/back/side; open floor -> no unpark); wall_park --selftest (reverse out
of a nose spot for the full creep length, forward out of a back spot). 48 bridge
gtests pass. Not yet on the robot: park nose/side/back, then dispatch an order
away -> UNPARK_STARTED, the robot backs/drives straight out, UNPARKED, then
turns and drives normally; no contact with the wall.

## 54. Leaving a spot uses its own planner (map may overlap the robot)

Found before the first live unpark (2026-12-13, robot wedged at S4: lidar 5.5 cm
to the left wall, 18 cm ahead): the map put the robot's footprint INSIDE mapped
walls (clearance 0 front and left), so reusing plan_park for leaving would have
blocked the order ("footprint overlaps the map") instead of backing out.
`plan_unpark` (park.hpp / wall_park.py) treats the start pose as physically
valid: mapped cells inside the current footprint are ignored, the exit lane is
checked with the footprint shrunk 6 cm (map error near walls; the lidar
collision monitor is the real guard during the 3 cm/s creep), staging still
needs 0.40 m of real turning room in the map. It tries the direction away from
the nearer end first, then the other; beside a single wall it may also shift
away from it. Unit tests: Unpark.ExitsTheWayAwayFromTheWall... (nose -> reverse,
back -> forward, side -> shift away, the S4-like 4 cm overlap -> reverse out,
open floor -> none); wall_park --selftest. Live prediction at S4 (no motion):
"nose" wall, REVERSE 0.40 m, no shift, staging (-0.93, -0.29) -- matches the
lidar (nothing within 0.6 m behind).

## 55. Slowest approach speed 0.025 -> 0.04 m/s (both stacks)

`fleet-dc52ebb3...` (19:05, 0.32 m rejoin approach to P-S4) failed with "Failed
to make progress": no collision messages, the robot covered ~9 cm in 13 s
(~0.007 m/s) while RPP commanded its floor of 0.025 m/s. 0.025 m/s = 0.42 rad/s
at the wheel, below the firmware's full-friction-feedforward point
(SPIN_FF_FULL_RADPS 0.5 rad/s): at that crawl the drivetrain's stiction wins and
the PoseProgressChecker (0.1 m / 0.3 rad in 8 s) aborts. Raised
`min_approach_linear_velocity` and `regulated_linear_scaling_min_speed` to 0.04
(0.67 rad/s, full FF) in navigation.yaml and fleet_navigation.yaml;
desired_linear_vel / the 0.05 m/s cap unchanged. Normal approaches now also stay
out of the camera creep band (<= 0.035 m/s, parking creep only). Suggested by
the server-side session. Pass: short approaches (< 0.6 m, all inside
approach_velocity_scaling_dist) reach the node without "Failed to make progress".

## 56. Field fixes from the first parking runs at S4 (2026-12-13, other session)

Committed on the robot by the parallel session (Wea3el), brought onto this
branch unchanged:
- `1946b91` Unpark backs out at least `park_unpark_min_m` (0.30): the shortest
  exit (0.15 m) left the couch inside the camera turn-stop circle (0.42 m), so the
  robot still could not turn and Nav2 aborted for no progress. Ported to
  `wall_park.py` (UNPARK_MIN) so both stacks behave the same.
- `ccfb027` CameraStop `reversing` polygon: the 0.42 m circle stopped the robot
  from backing AWAY from the couch it saw ahead (unpark never moved). Now the same
  3.5 cm band ahead of the front edge as `creeping`; the rear is the lidar's.
- `95fdab6` Fleet costmaps at 2.5 cm cells (= map_new) and footprint_padding 0:
  with 5 cm cells + 1 cm padding a wall cell could touch the footprint outline
  5 cm from a wall, so RPP reported "collision ahead" on the way to the S4
  staging pose. The global costmap already took the map's 2.5 cm via the static
  layer; the LOCAL costmap now has 4x the cells (120x120 at 5 Hz) -- watch the
  controller's "Control loop missed its desired rate" warnings and CPU.
Checks: test_park 10/10, wall_park --selftest PASS with UNPARK_MIN. Still to do
on the robot: a full park -> next order -> unpark run at S4 with these settings.

## 57. Parking under a cart (fleet bridge, `parkUnderCart`)

**What changed:** the fleet bridge can drive in UNDER a cart and stop on its
centre. Geometry in `linorobot2_fleet_bridge/include/linorobot2_fleet_bridge/cart.hpp`
(unit tests `test/test_cart.cpp`), state machine `step_cart()` in
`src/bridge_node.cpp`, parameters `cart_*` in `config/bridge.yaml`.

- Trigger: an order whose LAST node has a `parkUnderCart` action. openTCS:
  give the cart location the operation `parkUnderCart`, linked to the point
  that stands ~1 m in front of the cart facing it (e.g. `C1-in`). No point at
  the cart centre. Refused on a non-last node or without theta. (First
  version, 2026-12-14, wanted the node AT the cart centre; changed 12-15: the
  robot finds the cart itself, so the openTCS model needs nothing new.)
- The robot drives to that node normally (never wall-parking). The action
  then runs (RUNNING, no 10 s deadline): the cart is expected
  `cart_entry_distance_m` (1.0 m) ahead, within 0.30 m / 20 deg. Docking:
  legs found in `/scan` (the same
  masked scan the collision monitor uses), cart pose kept in `odom` (AMCL
  jumps cannot move the goal), nose-first creep at 0.03 m/s steering onto the
  cart axis.
- Entry gate when the nose reaches the near legs: the widest body point
  (centre offset + front-corner swing from the heading error) <= 1.5 cm off
  and |heading| <= ~3 deg (gating the centre alone let 1.5 cm + 2.9 deg put
  the corner 2.9 cm out, past the real cart's 2.5 cm gap), else it backs out to staging and retries (2x), then
  refuses with the numbers. Past the gate turning is capped at 0.04 rad/s.
- Final stop is placed from the FAR legs (near legs are behind the lidar's
  blind line, x < -0.10 m, once inside); must land within 2 cm of centre.
- While docking, commands go straight to `cmd_vel` (velocity smoother and
  collision monitor bypassed: they would stop for the legs). Own guard:
  stop if anything is < 8 mm beside the body, or a non-leg return is ahead
  in the lane closer than 6 cm (near the end: closer than the stop point +
  1.5 cm). Pause, cancel, e-stop, stale sensors and the route corridor still
  apply. NOTE: the camera stop zone is NOT active while docking.
- The action FINISHES once parked (FAILED + NAVIGATION_FAILED with the reason
  otherwise). While docked the bridge keeps reporting that node as
  lastNodeId although the robot is ~1 m past it, so openTCS keeps its position.
- Leaving: at the start of the next order, if the lidar shows the robot
  centred under a cart, it reverses straight out along the cart axis to the
  staging distance, then drives normally.
- `cart_motion_enable: false` (default) = detection only: the cart node is
  refused before any docking motion. `fleet/cart_check` never moves.

**Cart geometry** (`cart_depth_m`, `cart_width_m`, `cart_leg_m`): leg CENTRE
spacings at lidar height. Measured 2026-12-15 with the robot's lidar: square
0.635 x 0.635 m (sides 0.632-0.637, diagonals 0.898/0.900), legs ~3.5 cm, fit
rms 5.6 mm -> defaults and `~/agv01.yaml`. A square cart can be entered from
any side; the fleet node's theta must be within 20 deg of a side.
`fleet/cart_check` also searches all around the robot (`CART NEARBY`) and
prints the map pose + theta to draw the cart's fleet node with. The bridge refuses to start if the robot (0.55 m) does not fit
between the legs with 2 x `cart_min_side_gap_m` to spare.

**Unit tests** (no robot):
```bash
cd linorobot2_fleet_bridge && cmake -S . -B /tmp/fc -DFLEET_CORE_ONLY=ON && cmake --build /tmp/fc -j3 && (cd /tmp/fc && ctest)
```
Pass: all 7 suites; `test_cart` covers: 4 legs from staging, far pair only
when centred, square-cart heading snap, a look-alike cart 0.8 m away and a
diagonal-only pair refused, the gate refusing 3 cm / 5 deg, convergence from
5 cm / 7 deg off at staging to < 1 cm on centre with the body corners inside
the legs' inner faces, and the reverse exit.

**Stage 1 -- detection only (nothing moves).** Robot ~1 m in front of the
cart, roughly facing it; fleet stack running with this bridge.
```bash
ros2 service call /fleet/cart_check std_srvs/srv/Trigger
```
Pass: `CART AHEAD: centre ~1.0 m ahead ... 4 legs, fit rms < 10 mm`, the
centre matches a tape measure within 2 cm, repeated calls agree within 1 cm.
Shift the robot 3 cm sideways / turn it 5 deg: the reported lateral/heading
follow. Push the robot (by hand, agent running) under the cart centre:
`CART OVERHEAD`, 2 legs (the far pair), lateral within 1 cm of a tape
measurement, clearance left/right both > 1 cm. Move the cart away: `NO FIX`.

**Stage 2 -- cardboard legs** (four 4 cm tubes at the measured spacing, no
deck): set `cart_motion_enable: true`, give the location whose point is ~1 m
in front of the legs (facing them) the operation `parkUnderCart`, send an
order to it with that operation. Watch `journalctl -u agv-fleet -f | grep CART_`:
`CART_PLANNED -> CART_PHASE acquire -> CART_FOUND -> enter ->
CART_GATE_PASSED -> settle -> CART_PARKED`. Pass: no leg touched, final
`CART_PARKED` lateral/along within 2 cm, matches a tape measure. Then:
misplace one tube 3 cm -> `CART_REALIGN` or a refusal, never a push-through;
a box in the lane -> "obstacle ... ahead" stop; next order -> `CART_EXIT_STARTED`
-> `CART_EXITED` and normal driving.

**Stage 3 -- the real cart:** stage 2 again, plus check the deck/crossbars
are above the lidar plane (`fleet/cart_check` lane ahead > 0.4 m when lined
up) and the camera does not see something the lidar misses under the deck.
## 58. Fleet Nav2: turn in place onto the path above ~20 deg (was 45)

**What changed:** `linorobot2_fleet_bridge/config/fleet_navigation.yaml`,
`FollowPath` (RotationShimController): `angular_dist_threshold` 0.785 -> 0.35,
`angular_disengage_threshold` 0.3925 -> 0.175. At the start of a new path the
robot now rotates in place whenever the path heading is more than ~20 deg off,
and starts driving once within ~10 deg. Before, a robot leaving a spot facing
furniture with a route heading off by less than 45 deg drove forward on an arc
toward the furniture until the camera stop zone (0.35 m ahead) halted it. That
stop is unchanged and working as designed.

**Test:** park nose-in at a spot with furniture ahead (e.g. S4), then send an
order whose route leaves at 25-40 deg from the robot's heading.
Pass: after the unpark creep the robot turns in place (`/cmd_vel` linear.x 0,
angular.z ~0.25) until roughly aligned, then drives; no `CameraStop` halt and
no forward arc toward the furniture. Regression: straight routes and edges
whose heading is within 20 deg start driving without a pause; a 90+ deg start
still turns in place as before.

### 57/56 field log 2026-12-15 ~01:50-01:58 (robot run, other session)

- **Cart parking PASSED (first real run, cart C1).** One-node order at C1-in
  (robot already on it): CART_FOUND 4 legs, 20.5 cm off the axis -> one
  CART_REALIGN (backoff) -> CART_GATE_PASSED at 0.3 cm / 1.1 deg ->
  CART_PARKED 0.27 cm along, 0.18 cm sideways, 1.2 deg, 2 (far) legs.
  Next order: CART_EXIT_STARTED -> CART_EXITED 0.999 m straight back.
  openTCS sent actionParameters cartX, cartY, cartWidth 0.80, cartLength
  0.70, cartTheta (strings); the bridge logs but does not use them yet
  (geometry from ~/agv01.yaml: 0.635 m square measured by lidar -- note the
  0.80 x 0.70 sent by openTCS does NOT match the legs).
- **OPEN: wall parking at P-S4 failed** ("parking creep did not reach the
  spot in time (blocked by the collision monitor?)"). Staged fine, crept
  0.32 of 0.45 m, then FootprintApproach ("Robot to approach ... 0.5 s")
  held it 13 cm short for ~35 s until the creep deadline. Lidar afterwards:
  returns 0-7 mm in front of the LEFT FRONT corner (y +0.265) -- something
  real at S4 is ~13 cm closer than map_new says (map_new is stale there,
  couch moved; see 56). Robot left at map (-0.838, 0.094, 139 deg), order
  cancelled, portal shows ERROR/fault. Fix candidates: re-map S4 (or the
  whole area), or move P-S4 out ~15 cm; check what is at the left front
  corner before the next run. Clear the fault + reconcile before new orders.

## 59. AKH70-16 motors (branch akh70-16)

What changed: `firmware/include/config.h` selects the motor with `MOTOR_MODEL`
(default `MOTOR_AKH70_16`; `-DMOTOR_MODEL=MOTOR_AK10_9` builds the old one).
The AKH70-16 uses the same CubeMars V3 CAN protocol as the AK10-9 -- the
manual's `pack_cmd` layout, field widths and extended MIT ID (`0x800|id`) are
identical to `ak10_mit.h` -- so only the MIT ranges change: V +-13 rad/s
(was 28), T +-110 Nm (was 54); P +-12.56, Kp 0-500, Kd 0-5 unchanged (V3 Drive
Software User Manual V1.0.1, MIT "Parameter Range" table). The wheel-speed
scale starts at the manual's formula, 10 ERPM/count / 21 pole pairs / 16:1 =
0.003117 rad/s per count -- UNCALIBRATED (the same formula is 2.23x off the
AK10-9's tape-tested value). The overcurrent threshold is unchanged and must
be re-checked on the new motors.

2026-12-16: the AKH70-16 build no longer uses MIT mode. It sends the servo
speed frame the Taidamnle/AMR-Testing bench firmware spins these motors with:
extended ID `0x300|id`, 4-byte big-endian int32 ERPM (`MOTOR_SERVO_SPEED` in
config.h, `sendServoSpeed` in ak10_mit.h), to CAN IDs 1 (left) / 2 (right),
with no enable handshake. Stop = 0 ERPM (drive holds zero speed). The MIT
gains, ranges and torque FF are unused in this build; the AK10-9 build is
unchanged. The host sim checks the servo frames for the default build.

Bench checks (no hardware):
```bash
cd firmware/host_sim && g++ -std=c++14 -Wall -Wextra -Istub -I../include sim_boot.cpp -o sim_boot && ./sim_boot   # AKH70-16: ALL SCENARIOS PASS
g++ -std=c++14 -Wall -Wextra -DMOTOR_MODEL=MOTOR_AK10_9 -Istub -I../include sim_boot.cpp -o sim_ak10 && ./sim_ak10  # AK10-9: PASS
```
Plus a packing check: ranges V13/T110/P12.56/Kd5, ERPM scale 0.003117, 0.05 m/s
(0.833 rad/s) round-trips within one 12-bit LSB. It also showed that an
AKH70-16 reading AK10-9-range commands would run at 0.46x speed.

On the robot, in order, wheels OFF the floor until step 5:
1. Motor CAN IDs are 1 (left) / 2 (right), as on the AMR-Testing bench (or
   change LEFT/RIGHT_MOTOR_ID in config.h). No mode selection is needed.
2. Flash: `cd firmware && pio run -e nucleo_h753zi -t upload` (confirm [SUCCESS]).
3. Boot: wheels do not move (no handshake is sent); `ros2 topic echo
   /motor_current --once --field data` shows frames rx climbing and CAN errors 0/0.
4. Wheels up, teleop at 0.05 m/s: both wheels turn the right way, break away
   from rest without lurching, /motor_current well under OVERCURRENT_AMPS
   (re-set it to ~2x the normal draw). The firmware ramps the speed command at
   `SERVO_RAMP_RADPS2` (2.1 rad/s^2 = 20 rpm/s = 0.126 m/s^2, up and down; host
   sim scenario G): publish a raw 0.05 m/s step and the wheels should take
   ~0.4 s to reach speed and ~0.4 s to stop, with no current spike. If a wheel does not turn, check `/motor_current` [3] (last raw CAN
   id) reads 0x2901/0x2902 = 10497/10498.
5. Floor, tape test (section 4): drive a measured 1.5 m, divide
   ERPM_TO_WHEEL_RADPS by (reported / actual), re-flash, repeat to +-0.05 m.
   Quick cross-check: compare /odom/unfiltered with /odom_rf2o over a drive.
6. Re-run the turn-rate calibration (section 19) for LR_WHEELS_DISTANCE if the
   wheels or their mounting changed.

## 60. Two RPLIDAR S2s merged into /scan (robot 2.0)

**What changed:** `robot.launch.py` starts two S2 drivers, masks the robot body
on each (`footprint_laser_filter.yaml`) and merges them into one `/scan` in
`base_footprint` (`scan_merger.yaml`). Ports and mounting come from
`linorobot2_bringup/config/lidars.yaml`; the launch refuses to start while a
value there is null. The `lidar_port` / `lidar_baudrate` arguments are gone.
SLAM, AMCL, the costmaps, the collision monitor and cart parking are unchanged:
they still read `/scan`. The old 0.9 m deep rear battery mask no longer applies.

**Install (once, on the Jetson):**

```bash
sudo apt install ros-jazzy-scan-2d-merger
cd ~/linorobot2_ws && colcon build --symlink-install && source install/setup.bash
sudo install -m 644 src/linorobot-new/linorobot2_bringup/systemd/99-rplidar.rules /etc/udev/rules.d/ && sudo udevadm control --reload-rules && sudo udevadm trigger --subsystem-match=tty
```

**Fill in `lidars.yaml` (robot stopped, `robot.launch.py` not running):**

1. **port:** plug in one lidar at a time and note the path that appears in
   `ls -l /dev/serial/by-path/`. Use the full path.
2. **x, y:** tape-measure from the wheel-axle centre to the lidar centre.
3. **yaw:** run one driver alone, hold a hand ~30 cm from that lidar in the
   direction the robot faces, and read the angle. yaw = MINUS that angle, in
   radians. Repeat for the other one.

   ```bash
   ros2 launch sllidar_ros2 sllidar_s2_launch.py serial_port:=<port>   # terminal 1
   python3 lidar_alignment_check.py /scan                              # terminal 2
   ```

**Test, wheels not driving:** `ros2 launch linorobot2_bringup robot.launch.py`

1. `ros2 topic hz /scan` is ~10 Hz.
2. In RViz (fixed frame `base_footprint`) show `/lidar_1/scan_filtered` and
   `/lidar_2/scan_filtered` in two colours. **Pass:** walls and corners seen by
   both overlap within ~2 cm on every side. Offset = fix x/y; rotated = fix yaw.
   Cart parking has 2.5 cm a side, so get this right before trying it.
3. Nothing in `/scan` closer than the body with clear floor all round. A blob
   that turns with the robot is our own hardware sticking out: add a small box
   for it in `footprint_laser_filter.yaml`, else the robot will not move.
4. With navigation up, unplug either lidar: `/scan` stops. Plug it back in and
   restart the launch.

**Then, robot safe to move:** re-run sections 56 and 57 (wall and cart parking)
before trusting them: both were tuned on the old lidar. Make a new map if the
lidar height changed. With an obstacle behind the robot, check where `/scan`
sees it before relaxing the 0.15 m BackUp or `park_min_gap_back_m`.

**Bench result (no hardware, 2026-12-26):** real launch file, filters, merger,
slam_toolbox and collision monitor, with two simulated S2s 40 ms out of step at
opposite corners: `/scan` 10.0 Hz, 1440 points, walls within 1 mm, body hits
removed, slam_toolbox built a map. With one lidar silenced, `/scan` stopped and
the collision monitor's `cmd_vel` was 0 when checked from 1.3 s later on.
