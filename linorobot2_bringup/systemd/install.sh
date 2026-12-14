#!/usr/bin/env bash
# Install the boot services. Run with: sudo ./install.sh [navigation|fleet]
#   navigation (default): agv-navigation (single-robot Nav2) at boot
#   fleet:                agv-fleet (VDA5050 bridge + fleet Nav2) at boot instead
# agv-bringup, agv-camera and claude-remote are enabled either way.
set -euo pipefail
cd "$(dirname "$0")"
MODE="${1:-navigation}"
case "$MODE" in navigation|fleet) ;; *) echo "usage: $0 [navigation|fleet]" >&2; exit 2 ;; esac

install -m 644 99-rplidar.rules /etc/udev/rules.d/
udevadm control --reload-rules && udevadm trigger --subsystem-match=tty

install -m 644 agv-bringup.service agv-navigation.service agv-camera.service \
  agv-fleet.service agv-mapping.service claude-remote.service /etc/systemd/system/
install -d -m 755 /etc/agv
if [ ! -f /etc/agv/fleet.env ]; then
  install -m 600 /dev/null /etc/agv/fleet.env
  cat > /etc/agv/fleet.env <<'ENV'
# Fleet bridge credentials and options (root-only, read by agv-fleet.service).
FLEET_MQTT_USERNAME=AGV-01
FLEET_MQTT_PASSWORD=
# FLEET_MQTT_CA=/home/hjt-2/fleet-ca.crt
# AGV_FLEET_CONFIG=/home/hjt-2/agv01.yaml
# AGV_MAP=/home/hjt-2/linorobot2_ws/src/linorobot-new/linorobot2_navigation/maps/map_new.yaml
# 1 = publish FAKE battery/safety (no e-stop!) so the bridge goes ONLINE. Test only.
AGV_FLEET_TEST_INPUTS=0
# 1 = after boot, reconcile automatically IF the lidar confirms the pose
# (scan fit >= 60 %, relocalizing once if needed). Boot only.
AGV_FLEET_AUTO_RECONCILE=0
ENV
  echo "Created /etc/agv/fleet.env -- set FLEET_MQTT_PASSWORD in it (sudo nano /etc/agv/fleet.env)."
fi
systemctl daemon-reload
systemctl enable agv-bringup.service agv-camera.service claude-remote.service
if [ "$MODE" = fleet ]; then
  systemctl disable agv-navigation.service; systemctl enable agv-fleet.service
else
  systemctl disable agv-fleet.service 2>/dev/null || true; systemctl enable agv-navigation.service
fi
echo "agv-mapping is installed but not enabled: agv_mode_manager.py starts it on request."
echo "Installed; agv-$MODE starts at boot. Start now with:"
echo "  sudo systemctl start agv-bringup agv-camera agv-$MODE claude-remote"
