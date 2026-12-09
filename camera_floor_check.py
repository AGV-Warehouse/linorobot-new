#!/usr/bin/env python3
# Measure the D435i's mount height and downward tilt from the floor, to check
# or set camera.launch.py's cam_z / cam_pitch after a knock or remount.
# Read-only (subscribes to the aligned depth + camera info). Needs camera.launch.py
# running and a clear patch of floor in the bottom of the image.
#   python3 camera_floor_check.py
# Prints height (m), pitch (deg / rad, positive = down) and the plane-fit
# residual; a residual over ~3 cm means the bottom rows are not just floor.
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

rclpy.init()
n = Node('camera_floor_check')
g = {}
n.create_subscription(Image, '/camera/camera/aligned_depth_to_color/image_raw',
                      lambda m: g.__setitem__('d', m), qos_profile_sensor_data)
n.create_subscription(CameraInfo, '/camera/camera/color/camera_info',
                      lambda m: g.__setitem__('k', m), qos_profile_sensor_data)
t0 = time.time()
while time.time() - t0 < 20 and len(g) < 2:
    rclpy.spin_once(n, timeout_sec=0.2)
if len(g) < 2:
    raise SystemExit('no depth/camera_info: is camera.launch.py running?')
m = g['d']
d = np.frombuffer(bytes(m.data), np.uint16).reshape(m.height, m.width).astype(np.float32) / 1000
k = g['k'].k
fx, fy, cx, cy = k[0], k[4], k[2], k[5]
pts = [((u - cx) * d[r, u] / fx, (r - cy) * d[r, u] / fy, d[r, u])
       for r in range(int(m.height * 0.79), m.height - 4, 6)
       for u in range(int(m.width * 0.19), int(m.width * 0.81), 10) if 0.15 < d[r, u] < 4]
if len(pts) < 50:
    raise SystemExit(f'only {len(pts)} floor points with depth; clear the floor in front')
P = np.array(pts)
c = P.mean(0)
nrm = np.linalg.svd(P - c)[2][2]
if nrm[1] > 0:
    nrm = -nrm  # point up (optical y is down)
pitch = math.atan2(nrm[2], -nrm[1])
resid = np.abs((P - c) @ nrm).mean()
print(f'{len(P)} floor points: cam_z {abs(np.dot(nrm, c)):.3f} m, cam_pitch '
      f'{math.degrees(pitch):+.1f} deg ({pitch:.3f} rad, + = down), residual {resid * 100:.1f} cm')
