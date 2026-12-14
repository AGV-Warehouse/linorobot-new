#!/usr/bin/env python3
# Park next to a wall with the single-robot Nav2 stack (agv-navigation).
# Same geometry as the fleet bridge (linorobot2_fleet_bridge/include/.../park.hpp):
# a goal whose footprint is within DETECT of a mapped wall is reached by
#   1. NavigateToPose to a STAGING pose at the final heading with room to turn
#      (side parking: also shifted away from the wall), then
#   2. a slow CREEP onto the spot (forward for nose/side, reverse for back),
#      pure pursuit on the parking line, published on cmd_vel_nav so the
#      velocity smoother and the lidar collision monitor still apply.
# A square 0.55 m robot cannot turn at a wall (corner sweep 0.389 m > 0.325 m),
# which is why the heading is set before the final approach.
#
#   /park_goal    geometry_msgs/PoseStamped  in   where the robot should end up (map)
#   /park_cancel  std_msgs/Empty             in   stop and abandon
#   /park_leave   std_msgs/Empty             in   leave the wall the robot is parked
#                                                 at, the way it came in (nose ->
#                                                 reverse out, back -> forward out,
#                                                 side -> reverse out of the merge);
#                                                 a new /park_goal does this first too
#   /park_status  std_msgs/String            out  JSON progress / result (latched)
#   /map          nav_msgs/OccupancyGrid     in   (latched)
#   cmd_vel_nav   geometry_msgs/Twist        out  only during the creep
#
# Self-check without ROS:  python3 wall_park.py --selftest

import json
import math
import sys

HALF_LENGTH = HALF_WIDTH = 0.275
DETECT = 0.15          # footprint this close to a wall -> parking spot
MIN_GAP = 0.05         # nose / side
MIN_GAP_BACK = 0.10    # back: rear lidar view masked by the battery box
STAGE_MIN, STAGE_MAX, STAGE_STEP = 0.45, 0.90, 0.05
TURN_RADIUS = 0.40     # free around the staging centre
SIDE_OFFSET_STEP, SIDE_OFFSET_MAX = 0.05, 0.30
UNPARK_MIN = 0.30      # back out at least this far (park.hpp unpark_min): the camera
                       # turn-stop zone (0.42 m) sees furniture the map misses
CREEP_SPEED = 0.03


class Grid:
    def __init__(self, width, height, res, ox, oy, data):
        self.width, self.height, self.res, self.ox, self.oy, self.data = width, height, res, ox, oy, data

    def blocked(self, x, y):
        c = math.floor((x - self.ox) / self.res)
        r = math.floor((y - self.oy) / self.res)
        if c < 0 or r < 0 or c >= self.width or r >= self.height:
            return True
        v = self.data[r * self.width + c]
        return v < 0 or v >= 65


def _body(p, bx, by):
    x, y, yaw = p
    return x + bx * math.cos(yaw) - by * math.sin(yaw), y + bx * math.sin(yaw) + by * math.cos(yaw)


def edge_clearance(g, p, side, max_d):
    # side: 0 front 1 back 2 left 3 right
    ex = HALF_LENGTH if side == 0 else -HALF_LENGTH if side == 1 else 0.0
    ey = HALF_WIDTH if side == 2 else -HALF_WIDTH if side == 3 else 0.0
    nx = 1.0 if side == 0 else -1.0 if side == 1 else 0.0
    ny = 1.0 if side == 2 else -1.0 if side == 3 else 0.0
    tx, ty = (0.0, 1.0) if side < 2 else (1.0, 0.0)
    span = HALF_WIDTH if side < 2 else HALF_LENGTH
    step = g.res * 0.5
    best = max_d
    for i in range(9):
        t = -span + 2 * span * i / 8.0
        d = 0.0
        while d < best:
            if g.blocked(*_body(p, ex + nx * d + tx * t, ey + ny * d + ty * t)):
                best = d
                break
            d += step
    return best


def footprint_free(g, p):
    step = g.res * 0.5
    x = -HALF_LENGTH
    while x <= HALF_LENGTH + 1e-9:
        y = -HALF_WIDTH
        while y <= HALF_WIDTH + 1e-9:
            if g.blocked(*_body(p, x, y)):
                return False
            y += step
        x += step
    return True


def disc_free(g, cx, cy, r):
    step = g.res * 0.5
    x = -r
    while x <= r + 1e-9:
        y = -r
        while y <= r + 1e-9:
            if x * x + y * y <= r * r and g.blocked(cx + x, cy + y):
                return False
            y += step
        x += step
    return True


def plan_park(g, final):
    """Returns dict: mode none|nose|side|back, ok, reason, clearance, final,
    staging, direction, creep, lateral (mirrors park.hpp)."""
    plan = {'mode': 'none', 'ok': False, 'reason': '', 'final': tuple(final)}
    if g is None:
        plan['reason'] = 'no map'
        return plan
    clr = [edge_clearance(g, final, s, DETECT + 0.05) for s in range(4)]
    plan['clearance'] = dict(zip(('front', 'back', 'left', 'right'), clr))
    nearest = min(range(4), key=lambda i: clr[i])
    if clr[nearest] > DETECT:
        return plan
    mode = 'nose' if nearest == 0 else 'back' if nearest == 1 else 'side'
    direction = -1 if mode == 'back' else 1
    plan.update(mode=mode, direction=direction)
    x, y, yaw = final
    c, s = math.cos(yaw), math.sin(yaw)
    if mode == 'nose' and clr[0] < MIN_GAP:
        d = MIN_GAP - clr[0]
        x, y = x - d * c, y - d * s
    elif mode == 'back' and clr[1] < MIN_GAP_BACK:
        d = MIN_GAP_BACK - clr[1]
        x, y = x + d * c, y + d * s
    elif mode == 'side' and clr[nearest] < MIN_GAP:
        plan['reason'] = (f'side parking spot is {clr[nearest]:.3f} m from the wall, below the '
                          f'{MIN_GAP:.3f} m minimum gap: move the point out')
        return plan
    final = (x, y, yaw)
    plan['final'] = final
    if not footprint_free(g, final):
        plan['reason'] = 'robot footprint at the parking spot overlaps the map'
        return plan
    wall_side = 1 if nearest == 2 else -1
    offsets = [0.0]
    if mode == 'side':
        offsets, o = [], SIDE_OFFSET_STEP
        while o <= SIDE_OFFSET_MAX + 1e-9:
            offsets.append(o)
            o += SIDE_OFFSET_STEP
    for off in offsets:
        lat = -wall_side * off if mode == 'side' else 0.0
        d = STAGE_MIN
        while d <= STAGE_MAX + 1e-9:
            sx = x - direction * d * c - lat * s
            sy = y - direction * d * s + lat * c
            if disc_free(g, sx, sy, TURN_RADIUS):
                lane, t = True, 0.0
                while t <= 1.0 and lane:
                    lane = footprint_free(g, (sx + (x - sx) * t, sy + (y - sy) * t, yaw))
                    t += 0.025
                if lane:
                    plan.update(ok=True, staging=(sx, sy, yaw), creep=d, lateral=lat)
                    return plan
            d += STAGE_STEP
    plan['reason'] = (f'no staging spot within {STAGE_MAX:.2f} m with {TURN_RADIUS:.2f} m '
                      'turning room and a clear straight lane')
    return plan


def plan_unpark(g, here, slack=0.06):
    """Way out of a parking spot (mirrors plan_unpark in park.hpp): the robot
    is physically at `here`, so mapped cells inside its footprint are map error
    and ignored, and the exit lane uses a footprint shrunk by `slack`. Returns
    a plan dict like plan_park; 'direction' is the direction to MOVE."""
    plan = {'mode': 'none', 'ok': False, 'reason': '', 'final': tuple(here)}
    if g is None:
        plan['reason'] = 'no map'
        return plan
    clr = [edge_clearance(g, here, s_, DETECT + 0.05) for s_ in range(4)]
    plan['clearance'] = dict(zip(('front', 'back', 'left', 'right'), clr))
    nearest = min(range(4), key=lambda i: clr[i])
    if clr[nearest] > DETECT:
        return plan
    plan['mode'] = 'nose' if nearest == 0 else 'back' if nearest == 1 else 'side'
    x, y, yaw = here
    c, s = math.cos(yaw), math.sin(yaw)
    hl, hw = HALF_LENGTH - slack, HALF_WIDTH - slack

    def in_start(mx, my):
        bx, by = (mx - x) * c + (my - y) * s, -(mx - x) * s + (my - y) * c
        return abs(bx) <= HALF_LENGTH and abs(by) <= HALF_WIDTH

    def lane_free(q):
        step = g.res * 0.5
        bx = -hl
        while bx <= hl + 1e-9:
            by = -hw
            while by <= hw + 1e-9:
                mx, my = _body(q, bx, by)
                if not in_start(mx, my) and g.blocked(mx, my):
                    return False
                by += step
            bx += step
        return True

    first = -1 if clr[0] < clr[1] else 1
    wall_left, wall_right = clr[2] <= DETECT, clr[3] <= DETECT
    lats = [0.0]
    if wall_left != wall_right:
        o = SIDE_OFFSET_STEP
        while o <= SIDE_OFFSET_MAX + 1e-9:
            lats.append(-o if wall_left else o)
            o += SIDE_OFFSET_STEP
    for direction in (first, -first):
        for lat in lats:
            d = UNPARK_MIN
            while d <= STAGE_MAX + 1e-9:
                sx, sy = x + direction * d * c - lat * s, y + direction * d * s + lat * c
                if disc_free(g, sx, sy, TURN_RADIUS):
                    ok, t = True, 0.05
                    while t <= 1.0 + 1e-9 and ok:
                        ok = lane_free((x + (sx - x) * t, y + (sy - y) * t, yaw))
                        t += 0.05
                    if ok:
                        plan.update(ok=True, staging=(sx, sy, yaw), direction=direction, creep=d, lateral=lat)
                        return plan
                d += STAGE_STEP
    plan['reason'] = 'no straight way out to a spot with turning room within 0.90 m'
    return plan


def creep_command(plan, robot, goal=None, direction=None):
    """(v, w, remaining): pure pursuit on the line through `goal` (default the
    parking spot) along its heading, driving in `direction` (default the
    plan's). Leaving a spot = goal staging, direction reversed."""
    fx, fy, fyaw = goal if goal is not None else plan['final']
    c, s = math.cos(fyaw), math.sin(fyaw)
    dx, dy = robot[0] - fx, robot[1] - fy
    along, lateral = dx * c + dy * s, -dx * s + dy * c
    direction = plan['direction'] if direction is None else direction
    remaining = -direction * along
    if remaining <= 0.01:
        return 0.0, 0.0, remaining
    look = min(max(remaining, 0.15), 0.30)
    offset = math.atan2(-lateral, look) if direction > 0 else math.atan2(lateral, look)
    err = math.atan2(math.sin(fyaw + offset - robot[2]), math.cos(fyaw + offset - robot[2]))
    return direction * CREEP_SPEED, max(-0.25, min(0.25, 1.2 * err)), remaining


def selftest():
    # Same 4 m room as test_park.cpp: walls 5 cm thick, inner faces at 0.05 / 3.95.
    n, res = 160, 0.025
    data = [0] * (n * n)
    for i in range(n):
        for t in range(2):
            data[t * n + i] = data[(n - 1 - t) * n + i] = 100
            data[i * n + t] = data[i * n + n - 1 - t] = 100
    g = Grid(n, n, res, 0.0, 0.0, data)
    assert plan_park(g, (2, 2, 0))['mode'] == 'none'
    p = plan_park(g, (3.625, 2, 0))
    assert p['mode'] == 'nose' and p['ok'] and p['staging'][0] < 3.625 and 3.95 - p['staging'][0] >= 0.40, p
    p = plan_park(g, (2, 3.625, 0))
    assert p['mode'] == 'side' and p['ok'] and p['staging'][1] < 3.625 and 3.95 - p['staging'][1] >= 0.40, p
    p = plan_park(g, (0.375, 2, 0))
    assert p['mode'] == 'back' and p['ok'] and p['direction'] == -1, p
    assert abs(p['final'][0] - 0.275 - 0.05 - 0.10) < 0.02, p           # rear gap pushed to 10 cm
    p = plan_park(g, (3.66, 2, 0))
    assert p['ok'] and abs(3.95 - (p['final'][0] + 0.275) - 0.05) < 0.02, p
    p = plan_park(g, (2, 3.66, 0))
    assert p['mode'] == 'side' and not p['ok'] and 'minimum gap' in p['reason'], p
    p = plan_park(g, (2, 0.375, -math.pi / 2))
    assert p['mode'] == 'nose' and p['ok'] and p['staging'][1] > p['final'][1], p
    # creep: on the line -> straight ahead; 10 cm off on the side merge -> steer back, bounded
    p = plan_park(g, (3.625, 2, 0))
    v, w, rem = creep_command(p, (3.2, 2.0, 0.0))
    assert abs(v - CREEP_SPEED) < 1e-9 and abs(w) < 1e-9 and abs(rem - 0.425) < 1e-6
    v, w, _ = creep_command(p, (3.2, 1.9, 0.0))          # 10 cm right of the line -> turn left
    assert w > 0 and abs(w) <= 0.25
    assert creep_command(p, (3.62, 2.0, 0.0))[0] == 0.0  # within 1 cm -> stop
    pb = plan_park(g, (0.375, 2, 0))
    v, w, _ = creep_command(pb, (pb['final'][0] + 0.3, 2.0, 0.0))
    assert v < 0                                         # back: reverse
    # leaving (plan_unpark): nose-parked -> reverse out; back-parked -> forward
    here = plan_unpark(g, (3.625, 2, 0))
    assert here['ok'] and here['direction'] == -1, here
    v, w, rem = creep_command(here, (3.625, 2.0, 0.0), goal=here['staging'], direction=here['direction'])
    assert v < 0 and abs(rem - here['creep']) < 1e-6
    here = plan_unpark(g, (0.425, 2, 0))
    assert here['ok'] and here['direction'] == 1, here
    here = plan_unpark(g, (2, 3.625, 0))                 # side, wall left: shift away
    assert here['ok'] and here['staging'][1] < 3.625 and 3.95 - here['staging'][1] >= 0.40, here
    assert not plan_park(g, (3.665, 3.665, 0))['ok']      # map overlaps the robot (S4 case)...
    here = plan_unpark(g, (3.665, 3.665, 0))             # ...leaving still works
    assert here['ok'] and here['direction'] == -1 and here['staging'][1] < 3.665, here
    assert plan_unpark(g, (2, 2, 0))['mode'] == 'none'
    print('wall_park selftest: PASS')


def main():
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from geometry_msgs.msg import PoseStamped, Twist
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import OccupancyGrid
    from std_msgs.msg import Empty, String
    import tf2_ros

    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)

    class WallPark(Node):
        def __init__(self):
            super().__init__('wall_park')
            self.grid = None
            self.plan = None
            self.state = 'idle'   # idle | leaving | staging | creeping | settling
            self.pending_goal = None     # park goal to run after leaving a spot
            self.leave_goal = None
            self.deadline = None
            self.nav_handle = None
            self.buf = tf2_ros.Buffer()
            tf2_ros.TransformListener(self.buf, self)
            self.cmd = self.create_publisher(Twist, 'cmd_vel_nav', 10)
            self.status = self.create_publisher(String, 'park_status', latched)
            self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
            self.create_subscription(OccupancyGrid, 'map', self.on_map, latched)
            self.create_subscription(PoseStamped, 'park_goal', self.on_goal, 10)
            self.create_subscription(Empty, 'park_cancel', lambda _m: self.abort('cancelled'), 10)
            self.create_subscription(Empty, 'park_leave', lambda _m: self.start_leave(), 10)
            self.create_timer(0.1, self.tick)

        def report(self, **kw):
            kw.setdefault('state', self.state)
            self.status.publish(String(data=json.dumps(kw)))
            self.get_logger().info(json.dumps(kw))

        def on_map(self, m):
            i = m.info
            self.grid = Grid(i.width, i.height, i.resolution, i.origin.position.x, i.origin.position.y, list(m.data))

        def robot(self):
            try:
                t = self.buf.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform
            except Exception:
                return None
            q = t.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            return t.translation.x, t.translation.y, yaw

        def start_leave(self, then=None):
            """Leave the wall the robot is parked at; returns False if not parked."""
            r = self.robot()
            here = plan_unpark(self.grid, r) if r is not None else {'mode': 'none'}
            if here['mode'] == 'none':
                if then is None:
                    self.report(state='idle', result='not_parked', detail='not within 0.15 m of a wall: nothing to leave')
                return False
            if not here['ok']:
                self.report(state='idle', result='failed', detail='leaving the parking spot: ' + here['reason'])
                return True
            self.plan, self.pending_goal = here, then
            self.leave_goal, self.leave_dir = here['staging'], here['direction']
            self.state = 'leaving'
            self.deadline = self.get_clock().now().nanoseconds * 1e-9 + \
                (here['creep'] + abs(here['lateral'])) / CREEP_SPEED * 2 + 15
            self.report(mode=here['mode'], detail='leaving the parking spot', staging=here['staging'],
                        direction=self.leave_dir)
            return True

        def on_goal(self, msg):
            if self.state != 'idle':
                self.abort('replaced by a new goal')
            if self.start_leave(then=msg):   # parked at a wall: get out first
                return
            q = msg.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            plan = plan_park(self.grid, (msg.pose.position.x, msg.pose.position.y, yaw))
            if plan['mode'] == 'none':
                self.report(state='idle', result='not_a_parking_spot',
                            detail='goal is not within 0.15 m of a wall: send it as a normal goal')
                return
            if not plan['ok']:
                self.report(state='idle', result='failed', mode=plan['mode'], detail=plan['reason'])
                return
            self.plan = plan
            self.state = 'staging'
            self.report(mode=plan['mode'], staging=plan['staging'], creep=plan['creep'],
                        lateral=plan['lateral'], clearance=plan['clearance'])
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            sx, sy, syaw = plan['staging']
            goal.pose.pose.position.x, goal.pose.pose.position.y = sx, sy
            goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(syaw / 2), math.cos(syaw / 2)
            if not self.nav.wait_for_server(timeout_sec=2.0):
                self.abort('navigate_to_pose not available (is agv-navigation running?)')
                return
            self.nav.send_goal_async(goal).add_done_callback(self.on_nav_accepted)

        def on_nav_accepted(self, fut):
            h = fut.result()
            if not h.accepted:
                self.abort('staging goal rejected by Nav2')
                return
            self.nav_handle = h
            h.get_result_async().add_done_callback(self.on_nav_done)

        def on_nav_done(self, fut):
            if self.state != 'staging':
                return
            r = self.robot()
            sx, sy, syaw = self.plan['staging']
            if fut.result().status != 4 or r is None or math.hypot(r[0] - sx, r[1] - sy) > 0.12 or \
                    abs(math.atan2(math.sin(syaw - r[2]), math.cos(syaw - r[2]))) > 0.15:
                self.abort('did not reach the staging pose')
                return
            self.state = 'creeping'
            self.deadline = self.get_clock().now().nanoseconds * 1e-9 + \
                (self.plan['creep'] + abs(self.plan['lateral'])) / CREEP_SPEED * 2 + 15
            self.report(detail='staged, creeping in')

        def tick(self):
            if self.state not in ('leaving', 'creeping', 'settling'):
                return
            r = self.robot()
            if r is None:
                self.abort('lost the map pose')
                return
            if self.state == 'leaving':
                v, w, _ = creep_command(self.plan, r, goal=self.leave_goal, direction=self.leave_dir)
                if v == 0.0:
                    self.cmd.publish(Twist())
                    self.state = 'idle'
                    self.report(result='left_spot', detail='at the staging pose; free to turn')
                    if self.pending_goal is not None:
                        goal, self.pending_goal = self.pending_goal, None
                        self.on_goal(goal)
                    return
                if self.get_clock().now().nanoseconds * 1e-9 > self.deadline:
                    self.abort('leaving the parking spot did not finish in time (blocked?)')
                    return
                t = Twist()
                t.linear.x, t.angular.z = v, w
                self.cmd.publish(t)
                return
            v, w, rem = creep_command(self.plan, r)
            if self.state == 'settling' or v == 0.0:
                self.cmd.publish(Twist())
                if self.state == 'creeping':
                    self.state = 'settling'
                    self.settle_until = self.get_clock().now().nanoseconds * 1e-9 + 1.0
                elif self.get_clock().now().nanoseconds * 1e-9 >= self.settle_until:
                    fx, fy, _ = self.plan['final']
                    after = plan_park(self.grid, r)
                    self.state = 'idle'
                    self.report(result='parked', mode=self.plan['mode'], offset=math.hypot(r[0] - fx, r[1] - fy),
                                clearance=after.get('clearance'))
                return
            if self.get_clock().now().nanoseconds * 1e-9 > self.deadline:
                self.abort('creep did not reach the spot in time (blocked by the collision monitor?)')
                return
            t = Twist()
            t.linear.x, t.angular.z = v, w
            self.cmd.publish(t)

        def abort(self, why):
            if self.nav_handle is not None and self.state == 'staging':
                self.nav_handle.cancel_goal_async()
            if self.state in ('leaving', 'creeping', 'settling'):
                self.cmd.publish(Twist())
            self.state = 'idle'
            self.pending_goal = None
            self.report(result='failed', detail=why)

    rclpy.init()
    node = WallPark()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    selftest() if '--selftest' in sys.argv else main()
