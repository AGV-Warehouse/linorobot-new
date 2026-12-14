#!/usr/bin/env python3
# Switches the robot between FLEET mode (agv-fleet: VDA5050 bridge + fleet Nav2
# on the saved map) and MAPPING mode (agv-mapping: SLAM + Nav2 + frontier
# explorer + map saver, linorobot2_mapping) on request from the portal.
# Started by robot.launch.py (agv-bringup), so it is up in both modes.
#
#   /agv/mapping_mode  std_srvs/SetBool  srv  true = to mapping, false = to fleet.
#                      Answers once the switch has STARTED (success=true) or with
#                      the reason it was refused (success=false).
#   /agv/control_mode  std_msgs/String   out  latched JSON:
#                      {"mode": "fleet"|"mapping_slam"|"switching"|"none",
#                       "target": ... (while switching), "detail": ..., "stamp": s}
#
# The units are mutually exclusive in systemd (Conflicts=), so starting one
# stops the other. Starting a unit needs root: the manager runs
# `sudo -n systemctl start agv-<mode>` and, if no sudo rule allows it, refuses
# with the rule that is needed (never works around it). Refused while the robot
# moves or while another switch runs. Back to fleet = agv-fleet restarts, so its
# boot helper re-checks the pose; the bridge starts blocked as always.
#
# Self-check without ROS:  python3 agv_mode_manager.py --selftest

import json
import subprocess
import sys
import threading
import time

UNITS = {'fleet': 'agv-fleet', 'mapping_slam': 'agv-mapping'}
SWITCH_TIMEOUT_S = 90.0
MOVING_LINEAR, MOVING_ANGULAR = 0.01, 0.02   # odom twist above this = moving
SUDO_HINT = ('needs a one-time sudo rule on the Jetson: hjt-2 ALL=(root) NOPASSWD: '
             '/usr/bin/systemctl start agv-fleet, /usr/bin/systemctl start agv-mapping')


def mode_from_units(active):
    """active: {'fleet': bool, 'mapping_slam': bool} -> current mode name."""
    if active.get('fleet') and active.get('mapping_slam'):
        return 'conflict'   # should not happen (Conflicts=); reported as-is
    if active.get('mapping_slam'):
        return 'mapping_slam'
    if active.get('fleet'):
        return 'fleet'
    return 'none'


def decide(want_mapping, current, switching, moving, odom_fresh):
    """Returns (ok, message, target). ok False = refuse with message."""
    target = 'mapping_slam' if want_mapping else 'fleet'
    if switching:
        return False, 'a mode switch is already in progress', target
    if not odom_fresh:
        return False, 'no fresh odometry: cannot confirm the robot is stopped', target
    if moving:
        return False, 'the robot is moving: stop it (cancel the order / pause exploration) first', target
    if current == target:
        return True, f'already in {target} mode', None
    return True, f'switching {current} -> {target}', target


def selftest():
    assert mode_from_units({'fleet': True}) == 'fleet'
    assert mode_from_units({'mapping_slam': True}) == 'mapping_slam'
    assert mode_from_units({}) == 'none'
    assert mode_from_units({'fleet': True, 'mapping_slam': True}) == 'conflict'
    ok, msg, tgt = decide(True, 'fleet', False, False, True)
    assert ok and tgt == 'mapping_slam', msg
    ok, msg, tgt = decide(False, 'mapping_slam', False, False, True)
    assert ok and tgt == 'fleet', msg
    ok, msg, tgt = decide(True, 'mapping_slam', False, False, True)
    assert ok and tgt is None and 'already' in msg
    assert not decide(True, 'fleet', True, False, True)[0]            # switch running
    ok, msg, _ = decide(True, 'fleet', False, True, True)
    assert not ok and 'moving' in msg
    ok, msg, _ = decide(True, 'fleet', False, False, False)
    assert not ok and 'odometry' in msg
    assert decide(False, 'none', False, False, True)[2] == 'fleet'    # nothing running -> start fleet
    print('agv_mode_manager selftest: PASS')


def unit_active(unit):
    return subprocess.run(['systemctl', 'is-active', '--quiet', unit]).returncode == 0


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from std_srvs.srv import SetBool

    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)

    class ModeManager(Node):
        def __init__(self):
            super().__init__('agv_mode_manager')
            self.lock = threading.Lock()
            self.switching = False
            self.target = None
            self.detail = ''
            self.twist = (0.0, 0.0)
            self.odom_at = 0.0
            self.last_published = None
            self.pub = self.create_publisher(String, '/agv/control_mode', latched)
            self.create_subscription(Odometry, '/odom', self.on_odom, 10)
            self.create_service(SetBool, '/agv/mapping_mode', self.on_request)
            self.create_timer(5.0, self.refresh)
            self.refresh(force=True)

        def on_odom(self, m):
            self.twist = (m.twist.twist.linear.x, m.twist.twist.angular.z)
            self.odom_at = time.monotonic()

        def current(self):
            return mode_from_units({k: unit_active(u) for k, u in UNITS.items()})

        def publish(self, mode, detail):
            body = {'mode': mode, 'detail': detail, 'stamp': round(time.time(), 3)}
            if mode == 'switching':
                body['target'] = self.target
            key = (mode, body.get('target'), detail)
            if key == self.last_published:
                return
            self.last_published = key
            self.pub.publish(String(data=json.dumps(body)))
            self.get_logger().info(json.dumps(body))

        def refresh(self, force=False):
            with self.lock:
                if self.switching:
                    return
            self.publish(self.current(), self.detail if force is False else 'manager started')

        def on_request(self, req, resp):
            moving = abs(self.twist[0]) > MOVING_LINEAR or abs(self.twist[1]) > MOVING_ANGULAR
            fresh = time.monotonic() - self.odom_at < 2.0
            with self.lock:
                current = self.current()
                ok, msg, target = decide(bool(req.data), current, self.switching, moving, fresh)
                if ok and target is not None:
                    self.switching, self.target = True, target
            resp.success, resp.message = ok, msg
            if ok and target is not None:
                self.publish('switching', msg)
                threading.Thread(target=self.switch, args=(target,), daemon=True).start()
            return resp

        def switch(self, target):
            unit = UNITS[target]
            r = subprocess.run(['sudo', '-n', 'systemctl', 'start', unit], capture_output=True, text=True)
            if r.returncode != 0:
                err = (r.stderr or r.stdout).strip().splitlines()
                why = err[-1] if err else f'exit {r.returncode}'
                with self.lock:
                    self.switching = False
                self.detail = f'cannot start {unit}: {why}' + \
                    (f' -- {SUDO_HINT}' if 'password' in why.lower() or 'sudo' in why.lower() else '')
                self.publish(self.current(), self.detail)
                return
            deadline = time.monotonic() + SWITCH_TIMEOUT_S
            while time.monotonic() < deadline and self.current() != target:
                time.sleep(1.0)
            with self.lock:
                self.switching = False
            now = self.current()
            self.detail = (f'{target} mode active' if now == target else
                           f'{unit} started but mode is {now} after {SWITCH_TIMEOUT_S:.0f} s: check journalctl -u {unit}')
            if now == 'fleet':
                self.detail += '; fleet bridge starts blocked (boot helper checks the pose; reconcile if it does not)'
            self.publish(now, self.detail)

    rclpy.init()
    node = ModeManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    selftest() if '--selftest' in sys.argv else main()
