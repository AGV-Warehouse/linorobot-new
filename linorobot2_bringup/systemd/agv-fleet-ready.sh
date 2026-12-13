#!/usr/bin/env bash
# Boot helper for agv-fleet (started in the background by agv-start.sh fleet).
# Makes the robot dispatchable after a (re)boot WITHOUT anyone at it, but only
# when the lidar confirms where it is:
#   1. wait for fleet Nav2 and a map pose (pose_keeper restores the saved one);
#   2. score the pose against the scan (scan_map_fit.py); below MIN_FIT, run
#      relocalize.py --set (whole-map search, sets the pose ONLY for one clear
#      winner) and score again. If the whole map is ambiguous, relocalize breaks
#      the tie with known boot spots: AGV_FLEET_BOOT_SPOTS="x,y;x,y" (fleet.env)
#      or one "x,y" per line in ~/agv-boot-spots (the fleet stations), plus the
#      pose_keeper saved pose. Only one spot fitting >= 70 % and >= 10 % ahead
#      of every other spot is accepted;
#   3. if AGV_FLEET_AUTO_RECONCILE=1 (in /etc/agv/fleet.env) and the fit is
#      >= MIN_FIT, call /fleet/reconcile, retrying until it succeeds (it needs
#      the broker connection and fresh sensors) for up to an hour.
# Boot only: faults during operation still latch and need a manual reconcile.
# If the pose cannot be confirmed, nothing is reconciled: set the pose on the
# :8000 page and reconcile by hand.
REPO="$HOME/linorobot2_ws/src/linorobot-new"
MIN_FIT="${AGV_FLEET_MIN_FIT:-60}"
log() { echo "agv-fleet-ready: $*"; }
fit() {  # prints the scan-to-map fit in percent (0 if unknown)
  local f; f=$(timeout 40 python3 "$REPO/scan_map_fit.py" 2>/dev/null | grep -oE '[0-9]+%$' | tr -d %)
  echo "${f:-0}"
}

for _ in $(seq 60); do  # up to 10 min for fleet Nav2 + a map pose
  case "$(timeout 10 ros2 lifecycle get /planner_server 2>/dev/null)" in
    active*) timeout 6 ros2 run tf2_ros tf2_echo map base_footprint 2>/dev/null | grep -q Translation && break ;;
  esac
  sleep 10
done

F=$(fit); log "restored pose fits the scan at ${F}% (need ${MIN_FIT}%)"
if [ "$F" -lt "$MIN_FIT" ]; then
  log "relocalizing from the scan (relocalize.py --set)"
  SPOTS="${AGV_FLEET_BOOT_SPOTS:-$(grep -vE "^\s*(#|$)" "$HOME/agv-boot-spots" 2>/dev/null | tr "\n" ";")}"
  SAVED=$(python3 -c "import json,os;p=json.load(open(os.path.expanduser('~/.ros/linorobot2_last_pose.json')));print('%.3f,%.3f'%(p['x'],p['y']))" 2>/dev/null)
  [ -n "$SAVED" ] && SPOTS="${SPOTS:+$SPOTS;}$SAVED"
  [ -n "$SPOTS" ] && log "boot spots for the tie-break: $SPOTS"
  if timeout 600 python3 "$REPO/relocalize.py" --set ${SPOTS:+--near "$SPOTS"}; then
    sleep 5; F=$(fit); log "after relocalize: ${F}%"
  else
    log "relocalize found no single clear pose"
  fi
fi
if [ "$F" -lt "$MIN_FIT" ]; then
  log "pose NOT confirmed (${F}%): not reconciling. Set the pose on http://<robot-ip>:8000, then reconcile by hand."
  exit 0
fi
if [ "${AGV_FLEET_AUTO_RECONCILE:-0}" != 1 ]; then
  log "pose confirmed (${F}%). AGV_FLEET_AUTO_RECONCILE is not 1: reconcile by hand."
  exit 0
fi
for i in $(seq 120); do  # up to 1 h: the broker may still be down after a power cut
  R=$(timeout 30 ros2 service call /fleet/reconcile std_srvs/srv/Trigger 2>&1 | grep -oE "success=[A-Za-z]+, message='[^']*'")
  case "$R" in
    success=True*) log "reconciled after boot (fit ${F}%): $R"; exit 0 ;;
  esac
  [ "$i" = 1 ] && log "reconcile not possible yet ($R); retrying every 30 s"
  sleep 30
done
log "gave up reconciling after 1 h: $R"
