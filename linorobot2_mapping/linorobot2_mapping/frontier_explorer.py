"""Autonomous frontier detection and bounded Nav2 exploration node.

Pure frontier detection and scoring functions live at module top level so they
can be unit-tested offline without a ROS 2 runtime.
"""

from collections import deque
import json
import math
import time

import numpy as np
from scipy import ndimage


def _grid(data, width, height):
    return np.asarray(data[:width * height], dtype=np.int16).reshape(height, width)


def clearance_mask(grid, resolution, clearance_m):
    """Known-free cells (0 <= v < 50) farther than `clearance_m` from any
    occupied cell (v >= 65). Distance transform instead of per-cell dilation:
    the old loop took 1.4 s on a 324x262 map, longer than the 1 s tick."""
    free = (grid >= 0) & (grid < 50)
    occupied = grid >= 65
    if not occupied.any():
        return free
    clearance_cells = max(0, int(math.ceil(clearance_m / resolution)))
    dist = ndimage.distance_transform_edt(~occupied)
    return free & (dist > clearance_cells)


def find_frontiers(
    data,
    width,
    height,
    resolution,
    origin_x,
    origin_y,
    *,
    min_cells=6,
    clearance_m=0.35,
):
    """Detect clustered frontier centroids on a nav_msgs/OccupancyGrid array.

    A frontier cell is a known free cell (0 <= v < 50) that is 8-connected to
    at least one unknown cell (v == -1) and stays at least `clearance_m` away
    from any occupied cell (v >= 65).
    """
    if width <= 0 or height <= 0 or resolution <= 0 or len(data) < width * height:
        return []
    grid = _grid(data, width, height)
    ok = clearance_mask(grid, resolution, clearance_m)
    near_unknown = ndimage.binary_dilation(grid == -1, structure=np.ones((3, 3), bool))
    labels, count = ndimage.label(ok & near_unknown, structure=np.ones((3, 3), int))
    clusters = []
    for idx in range(1, count + 1):
        rows, cols = np.nonzero(labels == idx)
        if len(rows) < min_cells:
            continue
        clusters.append({
            'x': origin_x + (float(cols.mean()) + 0.5) * resolution,
            'y': origin_y + (float(rows.mean()) + 0.5) * resolution,
            'size': int(len(rows)),
        })
    return clusters


def frontier_goal_point(
    data,
    width,
    height,
    resolution,
    origin_x,
    origin_y,
    frontier,
    robot_xy,
    *,
    clearance_m=0.35,
    pass_clearance_m=0.30,
    backoff_m=0.40,
    search_m=0.80,
    unknown_margin_m=0.15,
):
    """A reachable place to drive to for exploring `frontier`, or None.

    The frontier centroid itself sits on the edge of unknown space, often next
    to walls: Nav2 then fails with "collision ahead" / no progress (2026-12-14:
    0 of 6 goals reached). Instead pick a known-free cell with `clearance_m`
    from obstacles, at least `unknown_margin_m` inside known space, about
    `backoff_m` from the centroid (within `search_m`), and connected to the
    robot through cells with `pass_clearance_m` (gaps of 2x that pass).
    Returns (x, y) in the map frame.
    """
    if width <= 0 or height <= 0 or resolution <= 0 or len(data) < width * height:
        return None
    grid = _grid(data, width, height)
    ok = clearance_mask(grid, resolution, clearance_m)
    unknown = grid == -1
    if unknown.any():
        unk_dist = ndimage.distance_transform_edt(~unknown) * resolution
        ok &= unk_dist >= unknown_margin_m
    if not ok.any():
        return None

    def cell(x, y):
        return (int((y - origin_y) / resolution), int((x - origin_x) / resolution))

    # Reachability: same connected free region as the robot (or the nearest
    # passable cell within 0.5 m, as the robot may sit closer to a wall).
    passable = clearance_mask(grid, resolution, pass_clearance_m)
    labels, _ = ndimage.label(passable, structure=np.ones((3, 3), int))
    rr, rc = cell(*robot_xy)
    reach_label = 0
    if 0 <= rr < height and 0 <= rc < width:
        reach_label = labels[rr, rc]
        if reach_label == 0:
            win = int(math.ceil(0.5 / resolution))
            r0, r1 = max(0, rr - win), min(height, rr + win + 1)
            c0, c1 = max(0, rc - win), min(width, rc + win + 1)
            sub = labels[r0:r1, c0:c1]
            ys, xs = np.nonzero(sub)
            if len(ys):
                k = int(np.argmin((ys + r0 - rr) ** 2 + (xs + c0 - rc) ** 2))
                reach_label = sub[ys[k], xs[k]]
    if reach_label:
        ok &= labels == reach_label

    fr, fc = cell(frontier['x'], frontier['y'])
    win = int(math.ceil(search_m / resolution))
    r0, r1 = max(0, fr - win), min(height, fr + win + 1)
    c0, c1 = max(0, fc - win), min(width, fc + win + 1)
    ys, xs = np.nonzero(ok[r0:r1, c0:c1])
    if not len(ys):
        return None
    px = origin_x + (xs + c0 + 0.5) * resolution
    py = origin_y + (ys + r0 + 0.5) * resolution
    d = np.hypot(px - frontier['x'], py - frontier['y'])
    keep = d <= search_m
    if not keep.any():
        return None
    px, py, d = px[keep], py[keep], d[keep]
    score = np.abs(d - backoff_m) + 0.05 * np.hypot(px - robot_xy[0], py - robot_xy[1])
    k = int(np.argmin(score))
    return float(px[k]), float(py[k])


def timeout_action(start_dist, best_dist, extensions, *, min_progress_m=0.30, max_extensions=3):
    """At a goal timeout: 'extend' if the robot got min_progress_m closer since
    the timer started (still making headway), else 'give_up'."""
    if extensions < max_extensions and start_dist - best_dist >= min_progress_m:
        return 'extend'
    return 'give_up'


def record_failure(failures, x, y, *, radius_m=0.45):
    """Count a failed frontier at (x, y); failures is a list of [x, y, n].
    Returns the updated count for that spot."""
    for item in failures:
        if math.hypot(item[0] - x, item[1] - y) <= radius_m:
            item[2] += 1
            return item[2]
    failures.append([x, y, 1])
    return 1


def select_next_frontier(
    frontiers,
    robot_x,
    robot_y,
    blacklist,
    *,
    blacklist_radius_m=0.45,
    min_goal_dist_m=0.30,
    size_weight=0.15,
    dist_weight=1.0,
):
    """Choose the best frontier cluster outside the blacklist and min radius."""
    best = None
    best_score = None
    for item in frontiers:
        fx = float(item['x'])
        fy = float(item['y'])
        size = float(item.get('size', 1))
        if any(math.hypot(fx - bx, fy - by) <= blacklist_radius_m for bx, by in blacklist):
            continue
        dist = math.hypot(fx - robot_x, fy - robot_y)
        if dist < min_goal_dist_m:
            continue
        score = size_weight * size - dist_weight * dist
        if best is None or score > best_score:
            best = dict(item, distance=dist, score=score)
            best_score = score
    return best


SIDE_ZH = {'front': '前', 'rear': '后', 'left': '左', 'right': '右'}


def footprint_crowding(points, *, half_len=0.275, half_wid=0.275, margin=0.05, self_inset=0.03):
    """Is the robot boxed in at its start pose?

    points: (x, y) lidar returns in the base frame. Returns None, or
    (gap_m, side) for the closest return within `margin` of the footprint
    rectangle. side is e.g. 'left' or 'front-left'. Nav2 treats such a start as
    already in collision: the turn toward the goal is blocked and the robot only
    cycles spin / 0.15 m backup recoveries. Returns deeper than `self_inset`
    inside the footprint are the robot's own body and are ignored.
    """
    best = None
    for x, y in points:
        dx = abs(x) - half_len
        dy = abs(y) - half_wid
        if dx < -self_inset and dy < -self_inset:
            continue                      # inside the body: a self return
        gap = math.hypot(max(dx, 0.0), max(dy, 0.0))
        if gap > margin or (best is not None and gap >= best[0]):
            continue
        parts = []
        if dx > -self_inset:
            parts.append('front' if x > 0 else 'rear')
        if dy > -self_inset:
            parts.append('left' if y > 0 else 'right')
        best = (gap, '-'.join(parts))
    return best


def main(argv=None):
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSHistoryPolicy, QoSProfile, ReliabilityPolicy
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import OccupancyGrid
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Bool, String
    from std_srvs.srv import SetBool
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener

    class FrontierExplorerNode(Node):
        def __init__(self):
            super().__init__('frontier_explorer')
            self.declare_parameter('auto_start', False)
            self.declare_parameter('min_frontier_cells', 6)
            self.declare_parameter('clearance_m', 0.35)
            self.declare_parameter('goal_timeout_s', 45.0)
            self.declare_parameter('blacklist_radius_m', 0.45)

            self._enabled = bool(self.get_parameter('auto_start').value)
            self._state = 'IDLE'
            self._reason = '等待操作员启动自动扫图'
            self._map_msg = None
            self._robot_pose = None
            self._slam_pose_time = 0.0
            # Pose from TF map -> base_frame first: slam_toolbox publishes /pose
            # only when it adds a scan (after minimum_travel_distance), so a
            # parked robot never gets one and exploration could never start.
            self.declare_parameter('base_frame', 'base_footprint')
            self._base_frame = str(self.get_parameter('base_frame').value)
            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(self._tf_buffer, self)
            self._scan = None
            self.declare_parameter('start_margin_m', 0.05)
            self.declare_parameter('blacklist_expiry_travel_m', 2.0)
            self.declare_parameter('max_failures', 3)
            # Give-up list: temporary entries expire after the robot has driven
            # blacklist_expiry_travel_m (new map data often opens a frontier up);
            # a spot that failed max_failures times stays given up.
            self._blacklist = []          # temporary (x, y) frontier centroids
            self._failures = []           # [x, y, n] per frontier spot
            self._travel = 0.0
            self._last_xy = None
            self._active_goal = None      # goal point actually sent to Nav2
            self._active_frontier = None  # frontier centroid it explores
            self._goal_start_dist = 0.0
            self._goal_best_dist = 0.0
            self._extensions = 0
            self._unreachable = 0
            self._goal_handle = None
            self._goal_sent_at = 0.0
            self._visited_goals = 0
            self._frontiers_count = 0

            map_qos = QoSProfile(
                depth=1,
                history=QoSHistoryPolicy.KEEP_LAST,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self.create_subscription(OccupancyGrid, '/map', self._on_map, map_qos)
            self.create_subscription(
                PoseWithCovarianceStamped, '/pose', lambda m: self._on_pose(m, is_slam=True), 10
            )
            self.create_subscription(
                PoseWithCovarianceStamped,
                '/amcl_pose',
                lambda m: self._on_pose(m, is_slam=False),
                10,
            )
            self.create_subscription(Bool, '/agv/explore/enable', self._on_enable_topic, 10)
            self.create_subscription(LaserScan, '/scan', self._on_scan, 5)
            self.create_service(SetBool, '/agv/explore/set_enabled', self._on_enable_srv)
            self._status_pub = self.create_publisher(String, '/agv/explore/status', 10)
            self._nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')

            self.create_timer(1.0, self._tick)
            self._publish_status()

        def _on_map(self, msg):
            self._map_msg = msg

        def _on_pose(self, msg, *, is_slam):
            now = time.monotonic()
            if not is_slam and (now - self._slam_pose_time) < 2.0:
                return
            if is_slam:
                self._slam_pose_time = now
            p = msg.pose.pose
            yaw = 2.0 * math.atan2(p.orientation.z, p.orientation.w)
            self._robot_pose = (p.position.x, p.position.y, yaw)

        def _set_enabled(self, flag, reason=None):
            self._enabled = bool(flag)
            if not self._enabled:
                self._cancel_active_goal()
                self._state = 'PAUSED'
                self._reason = reason or '自动扫图已暂停'
            else:
                self._blacklist = []      # a fresh start: retry temporary give-ups
                self._travel = 0.0
                self._state = 'EXPLORING'
                self._reason = reason or '正在扫描前沿边界'
            self._publish_status()

        def _on_enable_topic(self, msg):
            self._set_enabled(bool(msg.data))

        def _on_enable_srv(self, req, resp):
            self._set_enabled(bool(req.data))
            resp.success = True
            resp.message = self._reason
            return resp

        def _cancel_active_goal(self):
            if self._goal_handle is not None:
                try:
                    self._goal_handle.cancel_goal_async()
                except Exception:
                    pass
                self._goal_handle = None
            self._active_goal = None
            self._active_frontier = None

        def _given_up(self):
            limit = int(self.get_parameter('max_failures').value)
            return list(self._blacklist) + [(x, y) for x, y, n in self._failures if n >= limit]

        def _give_up_frontier(self, why):
            if self._active_frontier is None:
                return
            fx, fy = self._active_frontier
            n = record_failure(self._failures, fx, fy,
                               radius_m=float(self.get_parameter('blacklist_radius_m').value))
            self._blacklist.append((fx, fy))
            self.get_logger().info(f'frontier ({fx:.2f}, {fy:.2f}) given up ({why}), failures {n}')

        def _publish_status(self):
            msg = String()
            msg.data = json.dumps(
                {
                    'state': self._state,
                    'enabled': self._enabled,
                    'frontiersCount': self._frontiers_count,
                    'activeGoal': self._active_goal,
                    'blacklistedCount': len(self._given_up()),
                    'unreachableFrontiers': self._unreachable,
                    'visitedGoals': self._visited_goals,
                    'reason': self._reason,
                },
                ensure_ascii=True,
            )
            self._status_pub.publish(msg)

        def _on_scan(self, msg):
            self._scan = msg

        def _scan_points_base(self):
            """Latest /scan in the base frame as (x, y), or None if unavailable."""
            m = self._scan
            if m is None:
                return None
            try:
                t = self._tf_buffer.lookup_transform(self._base_frame, m.header.frame_id, Time())
            except Exception:
                return None
            q, o = t.transform.rotation, t.transform.translation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            c, s = math.cos(yaw), math.sin(yaw)
            pts = []
            for i, r in enumerate(m.ranges):
                if not (m.range_min < r < 1.0) or not math.isfinite(r):
                    continue
                a = m.angle_min + i * m.angle_increment
                lx, ly = r * math.cos(a), r * math.sin(a)
                pts.append((o.x + c * lx - s * ly, o.y + s * lx + c * ly))
            return pts

        def _boxed_in_reason(self):
            pts = self._scan_points_base()
            if pts is None:
                return None
            hit = footprint_crowding(pts, margin=float(self.get_parameter('start_margin_m').value))
            if hit is None:
                return None
            gap, side = hit
            side_zh = ''.join(SIDE_ZH[s] for s in side.split('-'))
            return (f'机器人{side_zh}侧距障碍物仅 {gap * 100:.0f} cm，无法安全起步：'
                    f'请先手动把机器人移到开阔处（四周留出约 0.5 m）再开始自动扫图 '
                    f'(robot is {gap * 100:.0f} cm from an obstacle on its {side}: '
                    f'drive it into open space first)')

        def _pose_from_tf(self):
            try:
                t = self._tf_buffer.lookup_transform('map', self._base_frame, Time())
            except Exception:  # not available yet: keep the /pose fallback
                return
            q, p = t.transform.rotation, t.transform.translation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            self._robot_pose = (p.x, p.y, yaw)

        def _tick(self):
            self._pose_from_tf()
            if self._robot_pose is not None:
                xy = self._robot_pose[:2]
                if self._last_xy is not None:
                    self._travel += math.hypot(xy[0] - self._last_xy[0], xy[1] - self._last_xy[1])
                self._last_xy = xy
                if self._blacklist and self._travel >= float(
                        self.get_parameter('blacklist_expiry_travel_m').value):
                    self.get_logger().info(
                        f'drove {self._travel:.1f} m: retrying {len(self._blacklist)} given-up frontiers')
                    self._blacklist = []
                    self._travel = 0.0
            if not self._enabled:
                self._publish_status()
                return
            if self._map_msg is None or self._robot_pose is None:
                self._reason = '等待 /map 或 /pose 数据…'
                self._publish_status()
                return

            info = self._map_msg.info
            grid_args = (self._map_msg.data, info.width, info.height, info.resolution,
                         info.origin.position.x, info.origin.position.y)
            clearance = float(self.get_parameter('clearance_m').value)
            frontiers = find_frontiers(
                *grid_args,
                min_cells=int(self.get_parameter('min_frontier_cells').value),
                clearance_m=clearance,
            )
            self._frontiers_count = len(frontiers)
            rx, ry = self._robot_pose[0], self._robot_pose[1]

            if self._active_goal is not None:
                d = math.hypot(self._active_goal['x'] - rx, self._active_goal['y'] - ry)
                self._goal_best_dist = min(self._goal_best_dist, d)
                timeout_s = float(self.get_parameter('goal_timeout_s').value)
                if time.monotonic() - self._goal_sent_at > timeout_s:
                    if timeout_action(self._goal_start_dist, self._goal_best_dist,
                                      self._extensions) == 'extend':
                        self.get_logger().info(
                            f'goal timeout but {self._goal_start_dist - self._goal_best_dist:.2f} m '
                            f'closer: extending ({self._extensions + 1})')
                        self._extensions += 1
                        self._goal_sent_at = time.monotonic()
                        self._goal_start_dist = self._goal_best_dist
                    else:
                        self._give_up_frontier('timeout without progress')
                        self._cancel_active_goal()
                        self._reason = '目标超时，切换下一个未探索边界'
                self._publish_status()
                return

            # Best frontier that has a reachable goal point; skip the rest.
            skipped = []
            candidate = goal = None
            for _ in range(len(frontiers)):
                candidate = select_next_frontier(
                    frontiers, rx, ry, self._given_up() + skipped,
                    blacklist_radius_m=float(self.get_parameter('blacklist_radius_m').value),
                )
                if candidate is None:
                    break
                for search_m in (0.8, 1.5):
                    goal = frontier_goal_point(*grid_args, candidate, (rx, ry),
                                               clearance_m=clearance, search_m=search_m)
                    if goal is not None:
                        break
                if goal is not None:
                    break
                skipped.append((candidate['x'], candidate['y']))
                candidate = None
            # frontiers with no reachable goal point (or all, when none is left to try)
            self._unreachable = len(skipped) if candidate is not None else len(frontiers)

            if candidate is None:
                self._enabled = False
                if not frontiers:
                    self._state = 'COMPLETED'
                    self._reason = '未发现剩余边界，自动扫图完成 (no frontiers left: map complete)'
                else:
                    # Not "complete": frontiers remain but none is reachable now.
                    self._state = 'PAUSED'
                    self._reason = (f'剩余 {len(frontiers)} 个边界暂时无法到达，已停止：可把机器人开近后'
                                    f'重新开始，或直接保存地图 ({len(frontiers)} frontiers left, '
                                    f'none reachable: drive closer and restart, or save the map)')
                self.get_logger().info(self._reason)
                self._publish_status()
                return

            boxed = self._boxed_in_reason()
            if boxed is not None:
                self.get_logger().warn(boxed)
                self._set_enabled(False, boxed)
                return

            if not self._nav_client.wait_for_server(timeout_sec=0.2):
                self._reason = '等待 Nav2 /navigate_to_pose 服务…'
                self._publish_status()
                return

            gx, gy = goal
            goal_msg = NavigateToPose.Goal()
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.pose.position.x = gx
            pose.pose.position.y = gy
            # Arrive facing the frontier, so the lidar looks into the unknown.
            yaw = math.atan2(candidate['y'] - gy, candidate['x'] - gx)
            pose.pose.orientation.z = math.sin(yaw / 2.0)
            pose.pose.orientation.w = math.cos(yaw / 2.0)
            goal_msg.pose = pose

            self._active_goal = {'x': round(gx, 3), 'y': round(gy, 3)}
            self._active_frontier = (candidate['x'], candidate['y'])
            self._goal_sent_at = time.monotonic()
            self._goal_start_dist = self._goal_best_dist = math.hypot(gx - rx, gy - ry)
            self._extensions = 0
            self._state = 'EXPLORING'
            self._reason = (f'前往前沿点 ({candidate["x"]:.2f}, {candidate["y"]:.2f})，'
                            f'停在 ({gx:.2f}, {gy:.2f})')
            self.get_logger().info(
                f'frontier ({candidate["x"]:.2f}, {candidate["y"]:.2f}) size {candidate["size"]} '
                f'-> goal ({gx:.2f}, {gy:.2f})')
            fut = self._nav_client.send_goal_async(goal_msg)
            fut.add_done_callback(lambda f, tag=self._active_frontier: self._on_goal_response(f, tag))
            self._publish_status()

        def _on_goal_response(self, future, tag):
            handle = future.result()
            if tag != self._active_frontier:
                return                    # a stale reply for a goal already replaced
            if not handle or not handle.accepted:
                self._give_up_frontier('Nav2 rejected the goal')
                self._active_goal = None
                self._active_frontier = None
                return
            self._goal_handle = handle
            handle.get_result_async().add_done_callback(
                lambda f, tag=tag: self._on_goal_result(f, tag))

        def _on_goal_result(self, future, tag):
            if tag != self._active_frontier:
                return                    # cancelled by us and already replaced
            status = getattr(future.result(), 'status', None)
            if status == 4:
                self._visited_goals += 1
                # Reached: if the frontier is still there next tick it was not
                # seen from here; skip it until the robot has moved on.
                self._blacklist.append(self._active_frontier)
            elif status != 5:             # 5 = cancelled by us (already handled)
                self._give_up_frontier(f'Nav2 status {status}')
            self._goal_handle = None
            self._active_goal = None
            self._active_frontier = None
            self._publish_status()

    rclpy.init(args=argv)
    node = FrontierExplorerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
