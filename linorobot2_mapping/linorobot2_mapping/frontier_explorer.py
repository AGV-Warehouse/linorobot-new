"""Autonomous frontier detection and bounded Nav2 exploration node.

Pure frontier detection and scoring functions live at module top level so they
can be unit-tested offline without a ROS 2 runtime.
"""

from collections import deque
import json
import math
import time


def _is_free(val):
    return 0 <= val < 50


def _is_occupied(val):
    return val >= 65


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

    clearance_cells = max(0, int(math.ceil(clearance_m / resolution)))
    blocked = bytearray(width * height)
    if clearance_cells > 0:
        for row in range(height):
            row_off = row * width
            for col in range(width):
                if _is_occupied(data[row_off + col]):
                    r0 = max(0, row - clearance_cells)
                    r1 = min(height - 1, row + clearance_cells)
                    c0 = max(0, col - clearance_cells)
                    c1 = min(width - 1, col + clearance_cells)
                    for rr in range(r0, r1 + 1):
                        rr_off = rr * width
                        for cc in range(c0, c1 + 1):
                            if math.hypot(cc - col, rr - row) <= clearance_cells:
                                blocked[rr_off + cc] = 1
    else:
        for idx in range(width * height):
            if _is_occupied(data[idx]):
                blocked[idx] = 1

    is_frontier = bytearray(width * height)
    for row in range(height):
        row_off = row * width
        for col in range(width):
            idx = row_off + col
            if blocked[idx] or not _is_free(data[idx]):
                continue
            touches_unknown = False
            for dr in (-1, 0, 1):
                nr = row + dr
                if nr < 0 or nr >= height:
                    continue
                nr_off = nr * width
                for dc in (-1, 0, 1):
                    if dr == 0 and dc == 0:
                        continue
                    nc = col + dc
                    if 0 <= nc < width and data[nr_off + nc] == -1:
                        touches_unknown = True
                        break
                if touches_unknown:
                    break
            if touches_unknown:
                is_frontier[idx] = 1

    visited = bytearray(width * height)
    clusters = []
    for start_row in range(height):
        for start_col in range(width):
            start_idx = start_row * width + start_col
            if not is_frontier[start_idx] or visited[start_idx]:
                continue
            queue = deque([(start_row, start_col)])
            visited[start_idx] = 1
            cells = []
            while queue:
                r, c = queue.popleft()
                cells.append((r, c))
                for dr in (-1, 0, 1):
                    nr = r + dr
                    if nr < 0 or nr >= height:
                        continue
                    nr_off = nr * width
                    for dc in (-1, 0, 1):
                        if dr == 0 and dc == 0:
                            continue
                        nc = c + dc
                        if 0 <= nc < width:
                            n_idx = nr_off + nc
                            if is_frontier[n_idx] and not visited[n_idx]:
                                visited[n_idx] = 1
                                queue.append((nr, nc))
            if len(cells) >= min_cells:
                avg_col = sum(c for _, c in cells) / len(cells)
                avg_row = sum(r for r, _ in cells) / len(cells)
                clusters.append({
                    'x': origin_x + (avg_col + 0.5) * resolution,
                    'y': origin_y + (avg_row + 0.5) * resolution,
                    'size': len(cells),
                })
    return clusters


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
            self._blacklist = []
            self._active_goal = None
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

        def _publish_status(self):
            msg = String()
            msg.data = json.dumps(
                {
                    'state': self._state,
                    'enabled': self._enabled,
                    'frontiersCount': self._frontiers_count,
                    'activeGoal': self._active_goal,
                    'blacklistedCount': len(self._blacklist),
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
            if not self._enabled:
                self._publish_status()
                return
            if self._map_msg is None or self._robot_pose is None:
                self._reason = '等待 /map 或 /pose 数据…'
                self._publish_status()
                return

            info = self._map_msg.info
            frontiers = find_frontiers(
                self._map_msg.data,
                info.width,
                info.height,
                info.resolution,
                info.origin.position.x,
                info.origin.position.y,
                min_cells=int(self.get_parameter('min_frontier_cells').value),
                clearance_m=float(self.get_parameter('clearance_m').value),
            )
            self._frontiers_count = len(frontiers)

            if self._active_goal is not None:
                timeout_s = float(self.get_parameter('goal_timeout_s').value)
                if time.monotonic() - self._goal_sent_at > timeout_s:
                    self._blacklist.append((self._active_goal['x'], self._active_goal['y']))
                    self._cancel_active_goal()
                    self._reason = '目标超时，切换下一个未探索边界'
                self._publish_status()
                return

            candidate = select_next_frontier(
                frontiers,
                self._robot_pose[0],
                self._robot_pose[1],
                self._blacklist,
                blacklist_radius_m=float(self.get_parameter('blacklist_radius_m').value),
            )
            boxed = self._boxed_in_reason() if candidate is not None else None
            if boxed is not None:
                self.get_logger().warn(boxed)
                self._set_enabled(False, boxed)
                return
            if candidate is None:
                self._enabled = False
                self._state = 'COMPLETED'
                self._reason = '未发现剩余可达边界，自动扫图完成'
                self._publish_status()
                return

            if not self._nav_client.wait_for_server(timeout_sec=0.2):
                self._reason = '等待 Nav2 /navigate_to_pose 服务…'
                self._publish_status()
                return

            goal_msg = NavigateToPose.Goal()
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.pose.position.x = float(candidate['x'])
            pose.pose.position.y = float(candidate['y'])
            yaw = math.atan2(candidate['y'] - self._robot_pose[1], candidate['x'] - self._robot_pose[0])
            pose.pose.orientation.z = math.sin(yaw / 2.0)
            pose.pose.orientation.w = math.cos(yaw / 2.0)
            goal_msg.pose = pose

            self._active_goal = {'x': round(candidate['x'], 3), 'y': round(candidate['y'], 3)}
            self._goal_sent_at = time.monotonic()
            self._state = 'EXPLORING'
            self._reason = f'前往前沿点 ({self._active_goal["x"]}, {self._active_goal["y"]})'
            fut = self._nav_client.send_goal_async(goal_msg)
            fut.add_done_callback(self._on_goal_response)
            self._publish_status()

        def _on_goal_response(self, future):
            handle = future.result()
            if not handle or not handle.accepted:
                if self._active_goal:
                    self._blacklist.append((self._active_goal['x'], self._active_goal['y']))
                self._active_goal = None
                return
            self._goal_handle = handle
            handle.get_result_async().add_done_callback(self._on_goal_result)

        def _on_goal_result(self, future):
            res = future.result()
            status = getattr(res, 'status', None)
            if status == 4:
                self._visited_goals += 1
            elif self._active_goal is not None:
                self._blacklist.append((self._active_goal['x'], self._active_goal['y']))
            self._goal_handle = None
            self._active_goal = None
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
