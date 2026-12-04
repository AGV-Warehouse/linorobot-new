"""Offline unit tests for linorobot2_mapping frontier detection & safety guards."""

from pathlib import Path

from linorobot2_mapping.frontier_explorer import find_frontiers, select_next_frontier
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
