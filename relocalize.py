#!/usr/bin/env python3
# Find where the robot is on the map from the lidar alone, and optionally tell
# AMCL. Use when the pose is lost (scan_map_fit.py scores low): after the robot
# was carried, after odometry drifted (e.g. the EKF ran away when the Nucleo
# link died), or when pose_keeper restored a stale/garbage pose.
#   python3 relocalize.py          # search only: prints the best candidates
#   python3 relocalize.py --set    # also publish /initialpose, ONLY if one clear winner
#   python3 relocalize.py --set --near "x,y;x,y"  # tie-break with known boot spots
# Scores every free cell (10 cm grid) x heading (5 deg) by the share of scan
# points within 10 cm of a map wall, refines the best, and calls it clear when
# the top candidates agree (within 0.3 m / 15 deg) and score >= 0.5. Reads
# /map, /scan, TF base_footprint<-laser. Takes 1-4 min on the Jetson.
import math
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from scipy.ndimage import distance_transform_edt
import tf2_ros

latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
rclpy.init()
n = Node('relocalize')
st = {}
buf = tf2_ros.Buffer()
tf2_ros.TransformListener(buf, n)
n.create_subscription(OccupancyGrid, 'map', lambda m: st.setdefault('map', m), latched)
n.create_subscription(LaserScan, 'scan', lambda m: st.__setitem__('scan', m), qos_profile_sensor_data)
t0 = time.time()
while time.time() - t0 < 20 and len(st) < 2:
    rclpy.spin_once(n, timeout_sec=0.2)
for _ in range(10):
    rclpy.spin_once(n, timeout_sec=0.1)
if len(st) < 2:
    raise SystemExit('no /map or /scan')
t0 = time.time()  # static laser TF can arrive after the scan right after a (re)start
while time.time() - t0 < 15 and not buf.can_transform('base_footprint', st['scan'].header.frame_id, rclpy.time.Time()):
    rclpy.spin_once(n, timeout_sec=0.2)
m, s = st['map'], st['scan']
I = m.info
res, ox, oy = I.resolution, I.origin.position.x, I.origin.position.y
grid = np.array(m.data, np.int16).reshape(I.height, I.width)
near = distance_transform_edt(grid != 100) * res <= 0.10
lt = buf.lookup_transform('base_footprint', s.header.frame_id, rclpy.time.Time(),
                          rclpy.duration.Duration(seconds=3)).transform
q = lt.rotation
lyaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
r = np.array(s.ranges)
a = s.angle_min + np.arange(len(r)) * s.angle_increment
ok = np.isfinite(r) & (r > s.range_min) & (r < min(s.range_max, 8.0))
r, a = r[ok][::3], a[ok][::3]
bx = lt.translation.x + r * np.cos(a + lyaw)
by = lt.translation.y + r * np.sin(a + lyaw)


def scores(x, y, yaws):
    c, sn = np.cos(yaws)[:, None], np.sin(yaws)[:, None]
    col = ((x + c * bx - sn * by - ox) / res).astype(int)
    row = ((y + sn * bx + c * by - oy) / res).astype(int)
    inside = (col >= 0) & (col < I.width) & (row >= 0) & (row < I.height)
    hit = np.zeros(col.shape, bool)
    hit[inside] = near[row[inside], col[inside]]
    return hit.mean(1)


yaws = np.radians(np.arange(-180, 180, 5))
cands = []
for y in np.arange(oy + 0.2, oy + I.height * res - 0.2, 0.1):
    for x in np.arange(ox + 0.2, ox + I.width * res - 0.2, 0.1):
        if grid[int((y - oy) / res), int((x - ox) / res)] != 0:
            continue
        sc = scores(x, y, yaws)
        k = int(sc.argmax())
        cands.append((sc[k], x, y, yaws[k]))
cands.sort(reverse=True)
out = []
for sc, x, y, yw in cands[:8]:
    best = (sc, x, y, yw)
    for dx in np.arange(-0.06, 0.061, 0.02):
        for dy in np.arange(-0.06, 0.061, 0.02):
            yy = yw + np.radians(np.arange(-4, 4.1, 1))
            s2 = scores(x + dx, y + dy, yy)
            k = int(s2.argmax())
            if s2[k] > best[0]:
                best = (s2[k], x + dx, y + dy, yy[k])
    out.append(best)
out.sort(reverse=True)
for sc, x, y, yw in out[:5]:
    print(f'{sc:.0%}  x={x:.2f} y={y:.2f} yaw={math.degrees(yw):.0f} deg')
top = out[0]


def same(c):
    dyaw = math.atan2(math.sin(c[3] - top[3]), math.cos(c[3] - top[3]))
    return math.hypot(c[1] - top[1], c[2] - top[2]) <= 0.3 and abs(dyaw) <= math.radians(15)


rivals = [c for c in out[1:5] if not same(c) and c[0] >= top[0] - 0.05]
clear = top[0] >= 0.5 and not rivals
print('clear winner' if clear else 'NOT clear (low score or rival poses) -- set the pose by hand')
# Tie-break with known boot spots (--near "x,y;x,y"): at boot the robot is almost
# always parked at a station or where it last stopped, so a near-identical score
# elsewhere in the map should not block it. Search 0.35 m around each spot; accept
# the best only if it scores >= 0.70 AND beats every other spot by >= 0.10.
# Otherwise the result stays NOT clear and nothing is set.
def _arg(name):
    i = sys.argv.index(name) + 1 if name in sys.argv else 0
    return sys.argv[i] if 0 < i < len(sys.argv) else ''


def _same(a, b):
    dyaw = math.atan2(math.sin(a[3] - b[3]), math.cos(a[3] - b[3]))
    return math.hypot(a[1] - b[1], a[2] - b[2]) <= 0.3 and abs(dyaw) <= math.radians(15)


spots = []
for part in _arg('--near').replace(';', ' ').split():
    try:
        sx, sy = (float(v) for v in part.split(',')[:2])
        spots.append((sx, sy))
    except ValueError:
        print(f'ignoring bad --near spot {part!r}')
if not clear and spots:
    local = []
    for sx, sy in spots:
        best = (0.0, sx, sy, 0.0)
        for y in np.arange(sy - 0.35, sy + 0.351, 0.05):
            for x in np.arange(sx - 0.35, sx + 0.351, 0.05):
                if math.hypot(x - sx, y - sy) > 0.35:
                    continue
                col, row = int((x - ox) / res), int((y - oy) / res)
                if not (0 <= col < I.width and 0 <= row < I.height) or grid[row, col] != 0:
                    continue
                sc = scores(x, y, yaws)
                k = int(sc.argmax())
                if sc[k] > best[0]:
                    best = (sc[k], x, y, yaws[k])
        sc0, x0, y0, yw0 = best
        for dx in np.arange(-0.04, 0.041, 0.02):
            for dy in np.arange(-0.04, 0.041, 0.02):
                yy = yw0 + np.radians(np.arange(-4, 4.1, 1))
                s2 = scores(x0 + dx, y0 + dy, yy)
                k = int(s2.argmax())
                if s2[k] > best[0]:
                    best = (s2[k], x0 + dx, y0 + dy, yy[k])
        print(f'near spot ({sx:.2f},{sy:.2f}): {best[0]:.0%}  x={best[1]:.2f} y={best[2]:.2f} yaw={math.degrees(best[3]):.0f} deg')
        local.append(best)
    local.sort(reverse=True)
    lead = local[0]
    others = [c[0] for c in local[1:] if not _same(c, lead)]
    margin = lead[0] - max(others, default=0.0)
    if lead[0] >= 0.70 and margin >= 0.10:
        top, clear = lead, True
        print(f'clear winner near a known boot spot ({lead[0]:.0%}, {margin:.0%} ahead of the next spot)')
    else:
        print(f'no single known spot clearly fits (best {lead[0]:.0%}, {margin:.0%} ahead; need 70% and 10%)')
if '--set' in sys.argv:
    if not clear:
        raise SystemExit(1)
    pub = n.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
    t0 = time.time()
    while pub.get_subscription_count() == 0 and time.time() - t0 < 20:
        rclpy.spin_once(n, timeout_sec=0.2)
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.header.stamp = n.get_clock().now().to_msg()
    msg.pose.pose.position.x, msg.pose.pose.position.y = float(top[1]), float(top[2])
    msg.pose.pose.orientation.z = math.sin(top[3] / 2)
    msg.pose.pose.orientation.w = math.cos(top[3] / 2)  # unit quaternion: AMCL rejects others
    cov = [0.0] * 36
    cov[0] = cov[7] = 0.02
    cov[35] = 0.02
    msg.pose.covariance = cov
    pub.publish(msg)
    rclpy.spin_once(n, timeout_sec=0.5)
    print(f'/initialpose sent: x={top[1]:.2f} y={top[2]:.2f} yaw={math.degrees(top[3]):.0f} deg')
