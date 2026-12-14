"""Offline unit tests for linorobot2_mapping frontier detection & safety guards."""

from pathlib import Path

from linorobot2_mapping.frontier_explorer import find_frontiers, footprint_crowding, select_next_frontier
from linorobot2_mapping.map_saver_node import sanitize_map_name
from linorobot2_mapping.mode_guard import find_conflicting_mapping_nodes


def test_mode_guard_detects_fleet_bridge_amcl_and_map_server():
    assert find_conflicting_mapping_nodes(['/slam_toolbox', '/rosbridge_websocket']) == []
    assert find_conflicting_mapping_nodes(['/fleet_bridge', '/controller_server']) == ['/fleet_bridge']
    assert find_conflicting_mapping_nodes(['/amcl', '/map_server']) == ['/amcl', '/map_server']


def test_find_frontiers_and_select_next_frontier():
    # 40x40 grid @ 0.05m (2m x 2m): left half free (0), right half unknown (-1),
    # bordered by walls (100) on outer ring.
    w, h, res = 40, 40, 0.05
    data = [-1] * (w * h)
    for r in range(h):
        for c in range(w):
            if r == 0 or r == h - 1 or c == 0 or c == w - 1:
                data[r * w + c] = 100
            elif c < 20:
                data[r * w + c] = 0

    frontiers = find_frontiers(data, w, h, res, 0.0, 0.0, min_cells=6, clearance_m=0.20)
    assert len(frontiers) == 1
    assert abs(frontiers[0]['x'] - 19 * res) < 0.1

    chosen = select_next_frontier(frontiers, 0.3, 1.0, [])
    assert chosen is not None and chosen['size'] >= 6

    blacklisted = select_next_frontier(frontiers, 0.3, 1.0, [(frontiers[0]['x'], frontiers[0]['y'])])
    assert blacklisted is None

    fully_known = [0 if v == -1 else v for v in data]
    assert find_frontiers(fully_known, w, h, res, 0.0, 0.0) == []


def test_sanitize_map_name_rejects_traversal():
    assert sanitize_map_name('warehouse_v1-a.b') == 'warehouse_v1-a.b'
    for bad in ('', '../escape', 'a/b', 'foo bar', '.hidden'):
        try:
            sanitize_map_name(bad)
            raise AssertionError(f'Expected ValueError for {bad!r}')
        except ValueError:
            pass


def test_slam_launch_rewrites_global_costmap_map_topic():
    slam_launch = Path(__file__).resolve().parents[2] / 'linorobot2_navigation' / 'launch' / 'slam.launch.py'
    text = slam_launch.read_text(encoding='utf-8')
    assert 'RewrittenYaml' in text
    assert "static_layer.map_topic': '/map'" in text


def test_start_rosbridge_defaults_false_to_avoid_9090_conflict():
    root = Path(__file__).resolve().parents[2]
    for rel in (
        'linorobot2_mapping/launch/mapping.launch.py',
        'linorobot2_direct_control/launch/direct_control.launch.py',
    ):
        txt = (root / rel).read_text(encoding='utf-8')
        assert "'start_rosbridge'" in txt and "default_value='false'" in txt
        assert "IfCondition(LaunchConfiguration('start_rosbridge'))" in txt


def test_robot_preflight_evaluator_covers_direct_mapping_and_fleet():
    import importlib.util

    root = Path(__file__).resolve().parents[2]
    spec = importlib.util.spec_from_file_location('robot_preflight', root / 'tools' / 'robot_preflight.py')
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)

    all_pkgs = {
        pkg: True
        for pkg in (
            'linorobot2_bringup',
            'linorobot2_navigation',
            'linorobot2_direct_control',
            'linorobot2_mapping',
            'vda5050_core',
            'linorobot2_fleet_bridge',
        )
    }

    r_direct = mod.evaluate_preflight(
        'direct',
        devices={'/dev/ttyACM0': True, '/dev/rplidar': True},
        systemd_states={'agv-bringup.service': 'active', 'agv-navigation.service': 'active'},
        port_9090_open=True,
        packages_built=all_pkgs,
        ros_nodes=['/rosbridge_websocket'],
    )
    assert r_direct['ready'] is True
    assert 'start_rosbridge:=true' not in r_direct['recommendedCommand']

    r_map_bad = mod.evaluate_preflight(
        'mapping',
        devices={'/dev/ttyACM0': True, '/dev/rplidar': True},
        systemd_states={'agv-bringup.service': 'active', 'agv-navigation.service': 'active'},
        port_9090_open=True,
        packages_built=all_pkgs,
        ros_nodes=['/amcl'],
    )
    assert r_map_bad['ready'] is False
    assert any(c['name'] == 'agv_navigation_conflict' and c['status'] == 'FAIL' for c in r_map_bad['checks'])

    r_fleet = mod.evaluate_preflight(
        'fleet',
        devices={'/dev/ttyACM0': True, '/dev/rplidar': True},
        systemd_states={'agv-bringup.service': 'active', 'agv-navigation.service': 'inactive'},
        port_9090_open=False,
        packages_built=all_pkgs,
        ros_nodes=[],
        ros_topics=['/odom', '/scan'],
    )
    assert r_fleet['ready'] is True
    assert any(c['name'] == 'fleet_safety_inputs' and c['status'] == 'WARN' for c in r_fleet['checks'])


def test_footprint_crowding_flags_a_boxed_in_start():
    # 2026-12-14: obstacle 0.5 cm off the left side -> Nav2 only cycled recoveries.
    gap, side = footprint_crowding([(-0.04, 0.28), (0.9, 0.0)])
    assert side == 'left' and gap < 0.01
    assert footprint_crowding([(0.30, -0.30)])[1] == 'front-right'
    # open space and the robot's own body (deep inside the footprint) are ignored
    assert footprint_crowding([(0.40, 0.0), (0.0, -0.40), (0.1, 0.1)]) is None


def _room_with_doorway(gap_cells):
    # 80x40 @ 0.05 m: left room free, wall at col 40 with a doorway of
    # gap_cells rows, unknown beyond col 50 on the right side.
    w, h, res = 80, 40, 0.05
    data = [0] * (w * h)
    for r in range(h):
        for c in range(w):
            if r in (0, h - 1) or c in (0, w - 1):
                data[r * w + c] = 100
            elif c == 40 and not (20 - gap_cells // 2 <= r < 20 + (gap_cells + 1) // 2):
                data[r * w + c] = 100
            elif c > 50:
                data[r * w + c] = -1
    return data, w, h, res


def test_frontier_goal_point_backs_off_into_known_reachable_space():
    from linorobot2_mapping.frontier_explorer import frontier_goal_point
    data, w, h, res = _room_with_doorway(20)          # 1.0 m doorway
    fr = find_frontiers(data, w, h, res, 0.0, 0.0, min_cells=3, clearance_m=0.20)
    assert fr, 'frontier at the unknown edge'
    goal = frontier_goal_point(data, w, h, res, 0.0, 0.0, fr[0], (1.0, 1.0),
                               clearance_m=0.20, pass_clearance_m=0.20)
    assert goal is not None
    assert goal[0] < fr[0]['x'] - 0.15                # inside known space, robot side
    # the same frontier behind a 0.3 m slot is not reachable for this robot
    data, w, h, res = _room_with_doorway(6)
    fr = find_frontiers(data, w, h, res, 0.0, 0.0, min_cells=3, clearance_m=0.20)
    goals = [frontier_goal_point(data, w, h, res, 0.0, 0.0, f, (1.0, 1.0),
                                 clearance_m=0.20, pass_clearance_m=0.20) for f in fr]
    assert all(g is None or g[0] < 2.0 for g in goals)


def test_timeout_and_failure_bookkeeping():
    from linorobot2_mapping.frontier_explorer import record_failure, timeout_action
    assert timeout_action(3.0, 2.5, 0) == 'extend'       # 0.5 m closer: keep going
    assert timeout_action(3.0, 2.9, 0) == 'give_up'      # stuck
    assert timeout_action(3.0, 1.0, 3) == 'give_up'      # extensions used up
    fails = []
    assert record_failure(fails, 1.0, 1.0) == 1
    assert record_failure(fails, 1.2, 1.1) == 2          # same spot (within 0.45 m)
    assert record_failure(fails, 3.0, 1.0) == 1
