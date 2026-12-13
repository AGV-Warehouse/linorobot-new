#!/usr/bin/env python3
"""Zero-dependency Jetson preflight checker for real-robot test-and-fail sessions.

Usage:
  python3 tools/robot_preflight.py --mode direct
  python3 tools/robot_preflight.py --mode mapping
  python3 tools/robot_preflight.py --mode fleet
"""

from __future__ import annotations

import argparse
from pathlib import Path
import shutil
import socket
import subprocess
import sys
from typing import Any


REQUIRED_PACKAGES = {
    'direct': ('linorobot2_bringup', 'linorobot2_navigation', 'linorobot2_direct_control'),
    'mapping': ('linorobot2_bringup', 'linorobot2_navigation', 'linorobot2_mapping'),
    'fleet': ('linorobot2_bringup', 'linorobot2_navigation', 'vda5050_core', 'linorobot2_fleet_bridge'),
}


def evaluate_preflight(
    mode: str,
    *,
    devices: dict[str, bool],
    systemd_states: dict[str, str],
    port_9090_open: bool,
    packages_built: dict[str, bool],
    ros_nodes: list[str] | None = None,
    ros_topics: list[str] | None = None,
) -> dict[str, Any]:
    """Pure, testable evaluator returning PASS/WARN/FAIL checks and exact launch hints."""
    checks: list[dict[str, str]] = []
    nodes = [str(n) for n in (ros_nodes or ())]
    topics = set(str(t) for t in (ros_topics or ()))
    node_leaves = {n.rsplit('/', 1)[-1] for n in nodes}

    has_mcu = bool(devices.get('/dev/ttyACM0'))
    checks.append({
        'status': 'PASS' if has_mcu else 'WARN',
        'name': 'mcu_serial',
        'detail': '/dev/ttyACM0 present' if has_mcu else '/dev/ttyACM0 missing',
        'hint': 'Plug Nucleo USB cable and check dmesg if running real base hardware.',
    })

    has_lidar = bool(devices.get('/dev/rplidar') or devices.get('/dev/ttyUSB0'))
    checks.append({
        'status': 'PASS' if has_lidar else 'WARN',
        'name': 'lidar_serial',
        'detail': 'Lidar serial device present' if has_lidar else 'Neither /dev/rplidar nor /dev/ttyUSB0 found',
        'hint': 'Connect RPLIDAR A3 USB adapter before launching bringup/mapping.',
    })

    bringup_state = systemd_states.get('agv-bringup.service', 'unknown')
    nav_state = systemd_states.get('agv-navigation.service', 'unknown')
    checks.append({
        'status': 'PASS' if bringup_state in ('active', 'inactive', 'unknown') else 'WARN',
        'name': 'agv_bringup_service',
        'detail': f'agv-bringup.service={bringup_state}',
        'hint': 'In direct/mapping mode keep bringup alive; in fleet mode keep bringup for hardware or stop it if using start_hardware:=true.',
    })

    if mode in ('mapping', 'fleet'):
        if nav_state == 'active':
            checks.append({
                'status': 'FAIL',
                'name': 'agv_navigation_conflict',
                'detail': 'agv-navigation.service is active (conflicts with mapping SLAM & fleet Nav2)',
                'hint': 'Run: sudo systemctl stop agv-navigation',
            })
        else:
            checks.append({
                'status': 'PASS',
                'name': 'agv_navigation_conflict',
                'detail': f'agv-navigation.service={nav_state} (safe)',
                'hint': '',
            })

    if mode == 'fleet':
        if 'fleet_bridge' in node_leaves or 'linorobot2_fleet_bridge' in node_leaves:
            checks.append({
                'status': 'WARN',
                'name': 'fleet_bridge_already_running',
                'detail': 'fleet_bridge node already in ROS graph',
                'hint': 'Stop old fleet.launch.py before starting a fresh one.',
            })
        if port_9090_open:
            checks.append({
                'status': 'WARN',
                'name': 'rosbridge_port_9090',
                'detail': 'TCP :9090 is open while planning SAFE_FLEET mode',
                'hint': 'Close direct.html browsers so two controllers never fight over /cmd_vel.',
            })
    else:
        if 'fleet_bridge' in node_leaves or 'linorobot2_fleet_bridge' in node_leaves:
            checks.append({
                'status': 'FAIL',
                'name': 'fleet_bridge_conflict',
                'detail': 'fleet_bridge is active (mode_guard will abort direct/mapping)',
                'hint': 'Stop fleet.launch.py before entering UNSAFE_DIRECT / mapping mode.',
            })
        if mode == 'mapping' and ('amcl' in node_leaves or 'map_server' in node_leaves):
            checks.append({
                'status': 'FAIL',
                'name': 'amcl_tf_conflict',
                'detail': 'AMCL or map_server is running (would clash on map->odom TF)',
                'hint': 'Run: sudo systemctl stop agv-navigation',
            })
        checks.append({
            'status': 'PASS',
            'name': 'rosbridge_port_9090',
            'detail': 'TCP :9090 already listening (keep start_rosbridge:=false)'
            if port_9090_open
            else 'TCP :9090 free (pass start_rosbridge:=true)',
            'hint': '' if port_9090_open else 'Pass start_rosbridge:=true when launching direct_control or mapping.',
        })

    needed = REQUIRED_PACKAGES.get(mode, ())
    missing_pkgs = [pkg for pkg in needed if not packages_built.get(pkg, False)]
    checks.append({
        'status': 'FAIL' if missing_pkgs else 'PASS',
        'name': 'built_packages',
        'detail': f'Missing built packages: {", ".join(missing_pkgs)}' if missing_pkgs else f'All required packages present: {", ".join(needed)}',
        'hint': f'colcon build --packages-select {" ".join(missing_pkgs)}' if missing_pkgs else '',
    })

    if topics:
        missing_base = [t for t in ('/odom', '/scan') if t not in topics and t.lstrip('/') not in topics]
        if missing_base:
            checks.append({
                'status': 'WARN',
                'name': 'base_topics',
                'detail': f'Missing expected topics: {", ".join(missing_base)}',
                'hint': 'Ensure robot.launch.py (slam:=false) is running and lidar/MCU are healthy.',
            })
        if mode == 'fleet':
            missing_safety = [t for t in ('/battery_state', '/fleet/safety_state') if t not in topics]
            checks.append({
                'status': 'PASS' if not missing_safety else 'WARN',
                'name': 'fleet_safety_inputs',
                'detail': 'All safety gates fresh' if not missing_safety else f'Not yet present: {", ".join(missing_safety)} (robot will stay motionless until provided)',
                'hint': 'Supply real hardware battery/E-stop, or for wheels-up bench test ONLY run linorobot2_bench_inputs with --i-confirm-wheels-up-bench-test.',
            })

    if mode == 'direct':
        cmd = (
            'ros2 launch linorobot2_direct_control direct_control.launch.py'
            if port_9090_open
            else 'ros2 launch linorobot2_direct_control direct_control.launch.py start_rosbridge:=true'
        )
    elif mode == 'mapping':
        cmd = (
            'ros2 launch linorobot2_mapping mapping.launch.py resolution:=0.05'
            if port_9090_open
            else 'ros2 launch linorobot2_mapping mapping.launch.py resolution:=0.05 start_rosbridge:=true'
        )
    else:
        cmd = (
            'ros2 launch linorobot2_fleet_bridge fleet.launch.py '
            'start_hardware:=false map:=<path/to/map.yaml> bridge_config:=<path/to/bridge.yaml>'
        )

    has_fail = any(c['status'] == 'FAIL' for c in checks)
    return {'mode': mode, 'ready': not has_fail, 'checks': checks, 'recommendedCommand': cmd}


def _probe_port_9090() -> bool:
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    sock.settimeout(0.4)
    try:
        return sock.connect_ex(('127.0.0.1', 9090)) == 0
    except OSError:
        return False
    finally:
        sock.close()


def _probe_systemd(unit: str) -> str:
    if not shutil.which('systemctl'):
        return 'unavailable'
    proc = subprocess.run(['systemctl', 'is-active', unit], text=True, capture_output=True)
    return (proc.stdout or proc.stderr or 'unknown').strip().splitlines()[0] if (proc.stdout or proc.stderr) else 'unknown'


def _probe_ros_list(args: list[str]) -> list[str]:
    if not shutil.which('ros2'):
        return []
    try:
        proc = subprocess.run(['ros2', *args], text=True, capture_output=True, timeout=3.0)
        if proc.returncode != 0:
            return []
        return [line.strip() for line in proc.stdout.splitlines() if line.strip()]
    except (subprocess.SubprocessError, OSError):
        return []


def _probe_built_packages(repo_root: Path) -> dict[str, bool]:
    installed = set(_probe_ros_list(['pkg', 'list']))
    all_pkgs = {pkg for group in REQUIRED_PACKAGES.values() for pkg in group} | {'linorobot2_bench_inputs'}
    out: dict[str, bool] = {}
    for pkg in sorted(all_pkgs):
        out[pkg] = pkg in installed or (repo_root / pkg).is_dir()
    return out


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description='Real-robot preflight diagnostic tool (read-only).')
    parser.add_argument(
        '--mode',
        choices=('direct', 'mapping', 'fleet'),
        default='direct',
        help='Target operating mode to verify prerequisites for',
    )
    args = parser.parse_args(argv)

    repo_root = Path(__file__).resolve().parents[1]
    devices = {d: Path(d).exists() for d in ('/dev/ttyACM0', '/dev/rplidar', '/dev/ttyUSB0')}
    systemd_states = {
        'agv-bringup.service': _probe_systemd('agv-bringup.service'),
        'agv-navigation.service': _probe_systemd('agv-navigation.service'),
    }
    report = evaluate_preflight(
        args.mode,
        devices=devices,
        systemd_states=systemd_states,
        port_9090_open=_probe_port_9090(),
        packages_built=_probe_built_packages(repo_root),
        ros_nodes=_probe_ros_list(['node', 'list']),
        ros_topics=_probe_ros_list(['topic', 'list']),
    )

    print(f"=== AGV Robot Preflight ({report['mode']}) ===")
    for item in report['checks']:
        print(f"[{item['status']:4s}] {item['name']}: {item['detail']}")
        if item['hint'] and item['status'] != 'PASS':
            print(f"       -> {item['hint']}")
    print('')
    print('Recommended launch command:')
    print(f"  {report['recommendedCommand']}")
    return 0 if report['ready'] else 1


if __name__ == '__main__':
    sys.exit(main())
