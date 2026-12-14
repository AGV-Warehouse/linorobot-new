#!/usr/bin/env bash
# Boot launcher used by the agv-*.service units (see README.md here).
#   agv-start.sh bringup     -> robot.launch.py slam:=false (waits for USB devices)
#   agv-start.sh navigation  -> navigation.launch.py on map_new (waits for odom)
#   agv-start.sh camera      -> camera.launch.py: D435i + object detector (waits for
#                               the camera on USB and the YOLOX model)
#   agv-start.sh fleet       -> fleet.launch.py (VDA5050 bridge + fleet Nav2) on the
#                               map; credentials from /etc/agv/fleet.env (systemd)
set -eo pipefail

source /opt/ros/jazzy/setup.bash
source "$HOME/linorobot2_ws/install/setup.bash"
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET

REPO="$HOME/linorobot2_ws/src/linorobot-new"
MAP="${AGV_MAP:-$REPO/linorobot2_navigation/maps/map_new.yaml}"
LIDAR=/dev/rplidar
[ -e "$LIDAR" ] || LIDAR=/dev/ttyUSB0   # until the udev rule is installed

wait_for() { # path, label
  for _ in $(seq 120); do [ -e "$1" ] && return 0; sleep 1; done
  echo "agv-start: $2 ($1) never appeared" >&2; exit 1
}

case "$1" in
  bringup)
    wait_for /dev/ttyACM0 "Nucleo"
    wait_for "$LIDAR" "lidar"
    if fuser /dev/ttyACM0 >/dev/null 2>&1; then
      echo "agv-start: /dev/ttyACM0 already in use (manual micro-ROS agent?)" >&2
      fuser -v /dev/ttyACM0 >&2 || true
      exit 1
    fi
    exec ros2 launch linorobot2_bringup robot.launch.py slam:=false lidar_port:="$LIDAR"
    ;;
  navigation)
    # Nav2 aborts its lifecycle bringup if odom isn't there yet, and never retries.
    echo "agv-start: waiting for /odom/unfiltered"
    until timeout 10 ros2 topic echo /odom/unfiltered --once >/dev/null 2>&1; do sleep 2; done
    echo "agv-start: odom flowing, starting navigation with $MAP"
    exec ros2 launch linorobot2_navigation navigation.launch.py map:="$MAP"
    ;;
  camera)
    # D435i (Intel 8086:0b3a) on USB and the model; the TensorRT engine is
    # cached next to it (~/models/*.engine), else the first start builds it
    # (~8 min) before publishing anything.
    for _ in $(seq 120); do lsusb -d 8086:0b3a >/dev/null 2>&1 && break; sleep 1; done
    lsusb -d 8086:0b3a >/dev/null 2>&1 || { echo "agv-start: RealSense D435i not on USB" >&2; exit 1; }
    MODEL="$HOME/models/yolox_s.onnx"
    [ -f "$MODEL" ] || { echo "agv-start: $MODEL missing (TESTING.md section 26)" >&2; exit 1; }
    if pgrep -f "realsense2_camera_n[o]de" >/dev/null; then
      echo "agv-start: a RealSense node is already running (manual camera.launch.py?)" >&2
      exit 1
    fi
    exec ros2 launch linorobot2_bringup camera.launch.py model_path:="$MODEL"
    ;;
  fleet)
    # Fleet stack instead of agv-navigation (the units Conflict). Env from
    # /etc/agv/fleet.env: FLEET_MQTT_USERNAME, FLEET_MQTT_PASSWORD, optional
    # FLEET_MQTT_CA, AGV_FLEET_CONFIG, AGV_MAP, AGV_FLEET_TEST_INPUTS=1.
    : "${FLEET_MQTT_USERNAME:?set in /etc/agv/fleet.env}" "${FLEET_MQTT_PASSWORD:?set in /etc/agv/fleet.env}"
    export FLEET_MQTT_CA="${FLEET_MQTT_CA:-$HOME/fleet-ca.crt}"
    CONFIG="${AGV_FLEET_CONFIG:-$HOME/agv01.yaml}"
    [ -f "$CONFIG" ] || { echo "agv-start: bridge config $CONFIG missing" >&2; exit 1; }
    [ -f "$FLEET_MQTT_CA" ] || { echo "agv-start: CA $FLEET_MQTT_CA missing" >&2; exit 1; }
    if pgrep -f "linorobot2_fleet_bridge/[f]leet_bridge" >/dev/null; then
      echo "agv-start: a fleet bridge is already running (manual fleet.launch.py?)" >&2
      exit 1
    fi
    source "$HOME/fleet_ws/install/setup.bash"
    export LD_LIBRARY_PATH="$HOME/.local/vda5050/lib:${LD_LIBRARY_PATH:-}"
    echo "agv-start: waiting for /odom/unfiltered"
    until timeout 10 ros2 topic echo /odom/unfiltered --once >/dev/null 2>&1; do sleep 2; done
    # Background helpers die with the unit (systemd kills the whole cgroup).
    if [ "${AGV_FLEET_TEST_INPUTS:-0}" = 1 ]; then
      echo "agv-start: AGV_FLEET_TEST_INPUTS=1 -> FAKE battery/safety inputs (test only)"
      python3 "$REPO/linorobot2_bringup/scripts/fleet_test_inputs.py" &
    fi
    # Restores the last AMCL pose (shared with agv-navigation) so the fleet AMCL
    # publishes map->odom without anyone setting the pose.
    python3 "$(ros2 pkg prefix linorobot2_navigation)/share/linorobot2_navigation/scripts/pose_keeper.py" &
    # Fleet Nav2 aborts its bringup if map->base_footprint is not there in time
    # and never retries: retry once the pose exists (up to 5 min).
    (
      for _ in $(seq 30); do
        sleep 10
        case "$(timeout 10 ros2 lifecycle get /planner_server 2>/dev/null)" in active*) exit 0 ;; esac
        if timeout 6 ros2 run tf2_ros tf2_echo map base_footprint 2>/dev/null | grep -q Translation; then
          echo "agv-start: fleet Nav2 not active, map pose present -> manage_nodes startup"
          timeout 60 ros2 service call /lifecycle_manager_fleet/manage_nodes \
            nav2_msgs/srv/ManageLifecycleNodes "{command: 0}" >/dev/null 2>&1 || true
        fi
      done
    ) &
    # Confirm the pose from the lidar and (opt-in) reconcile once after boot.
    "$REPO/linorobot2_bringup/systemd/agv-fleet-ready.sh" &
    echo "agv-start: fleet stack on $MAP (bridge starts BLOCKED; agv-fleet-ready.sh may reconcile)"
    exec ros2 launch linorobot2_fleet_bridge fleet.launch.py map:="$MAP" \
      bridge_config:="$CONFIG" start_hardware:=false
    ;;
  mapping)
    # SLAM + Nav2 + frontier explorer (paused) + map saver: linorobot2_mapping.
    # Instead of agv-fleet / agv-navigation (Conflicts= in the unit); switched
    # to/from by agv_mode_manager.py (/agv/mapping_mode). rosbridge stays in
    # agv-bringup, so the portal keeps its connection across the switch.
    source "$HOME/linorobot2_ws/install/setup.bash"
    echo "agv-start: waiting for /odom/unfiltered"
    until timeout 10 ros2 topic echo /odom/unfiltered --once >/dev/null 2>&1; do sleep 2; done
    echo "agv-start: mapping (SLAM + explorer, paused) -- save with /agv/save_map"
    exec ros2 launch linorobot2_mapping mapping.launch.py resolution:="${AGV_MAPPING_RESOLUTION:-0.025}" \
      publish_mode_contract:=false
    ;;
  *)
    echo "usage: $0 bringup|navigation|camera|fleet|mapping" >&2; exit 2 ;;
esac
