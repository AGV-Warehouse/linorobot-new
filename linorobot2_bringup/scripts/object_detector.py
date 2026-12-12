#!/usr/bin/env python3
# Object detector: D435i color + aligned depth -> objects located in the map.
#
# Runs a YOLOX ONNX model (COCO's 80 classes, Apache-2.0) on the RealSense
# color image, reads the aligned depth inside each box, deprojects that to a
# 3D point in the camera optical frame, and transforms it into the SLAM/AMCL
# `map` frame through TF. A small tracker merges repeated sightings, so a chair
# seen in 20 frames becomes ONE object with a stable map position.
#
#   /camera/camera/color/image_raw                 sensor_msgs/Image        in
#   /camera/camera/aligned_depth_to_color/image_raw sensor_msgs/Image       in (16UC1, mm)
#   /camera/camera/color/camera_info               sensor_msgs/CameraInfo   in
#   /detections         vision_msgs/Detection2DArray  out  per-frame, pixels
#   /detected_objects   vision_msgs/Detection3DArray  out  tracked, map frame
#   /detected_objects/markers visualization_msgs/MarkerArray out  RViz
#   /detections/image   sensor_msgs/Image             out  only if publish_debug_image
#
# Inference rate is capped by `rate_hz` (default 8): the newest synced frame is
# processed by a timer, older frames are dropped, so a slow model lowers the
# rate instead of building a backlog. Backend: TensorRT FP16 on the GPU when
# the tensorrt Python bindings are installed (engine built once and cached
# next to the .onnx), otherwise OpenCV DNN on the CPU.
#
# Self-check without ROS or a camera:
#   python3 object_detector.py --selftest
#   python3 object_detector.py --bench <model.onnx> [image.jpg]

import math
import sys
import time

import numpy as np

COCO_CLASSES = (
    'person', 'bicycle', 'car', 'motorcycle', 'airplane', 'bus', 'train',
    'truck', 'boat', 'traffic light', 'fire hydrant', 'stop sign',
    'parking meter', 'bench', 'bird', 'cat', 'dog', 'horse', 'sheep', 'cow',
    'elephant', 'bear', 'zebra', 'giraffe', 'backpack', 'umbrella', 'handbag',
    'tie', 'suitcase', 'frisbee', 'skis', 'snowboard', 'sports ball', 'kite',
    'baseball bat', 'baseball glove', 'skateboard', 'surfboard',
    'tennis racket', 'bottle', 'wine glass', 'cup', 'fork', 'knife', 'spoon',
    'bowl', 'banana', 'apple', 'sandwich', 'orange', 'broccoli', 'carrot',
    'hot dog', 'pizza', 'donut', 'cake', 'chair', 'couch', 'potted plant',
    'bed', 'dining table', 'toilet', 'tv', 'laptop', 'mouse', 'remote',
    'keyboard', 'cell phone', 'microwave', 'oven', 'toaster', 'sink',
    'refrigerator', 'book', 'clock', 'vase', 'scissors', 'teddy bear',
    'hair drier', 'toothbrush',
)


# ----------------------------------------------------------------- model ---

def letterbox(img, size):
    """YOLOX preprocessing: resize keeping aspect, pad bottom/right with 114.
    Returns (1x3xHxW float32 blob, scale)."""
    import cv2
    h, w = img.shape[:2]
    r = min(size / h, size / w)
    padded = np.full((size, size, 3), 114, dtype=np.uint8)
    nh, nw = int(round(h * r)), int(round(w * r))
    padded[:nh, :nw] = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
    blob = padded.transpose(2, 0, 1)[None].astype(np.float32)
    return np.ascontiguousarray(blob), r


def yolox_decode(out, size, strides=(8, 16, 32)):
    """The released YOLOX ONNX models output raw grid offsets; turn them into
    (cx, cy, w, h) in input pixels. out: (N, 85)."""
    grids, expanded = [], []
    for s in strides:
        n = size // s
        xv, yv = np.meshgrid(np.arange(n), np.arange(n))
        grids.append(np.stack((xv, yv), 2).reshape(-1, 2))
        expanded.append(np.full((n * n, 1), s))
    grids = np.concatenate(grids).astype(np.float32)
    expanded = np.concatenate(expanded).astype(np.float32)
    out = out.copy()
    out[:, :2] = (out[:, :2] + grids) * expanded
    out[:, 2:4] = np.exp(out[:, 2:4]) * expanded
    return out


def postprocess(raw, scale, conf_thresh, nms_thresh, img_w, img_h):
    """raw: decoded (N, 85). Returns list of (x0, y0, x1, y1, score, class_id)
    in original image pixels, after per-class NMS."""
    import cv2
    scores_all = raw[:, 4:5] * raw[:, 5:]
    cls = scores_all.argmax(1)
    score = scores_all[np.arange(len(cls)), cls]
    keep = score >= conf_thresh
    if not keep.any():
        return []
    b, score, cls = raw[keep, :4] / scale, score[keep], cls[keep]
    x0 = np.clip(b[:, 0] - b[:, 2] / 2, 0, img_w - 1)
    y0 = np.clip(b[:, 1] - b[:, 3] / 2, 0, img_h - 1)
    x1 = np.clip(b[:, 0] + b[:, 2] / 2, 0, img_w - 1)
    y1 = np.clip(b[:, 1] + b[:, 3] / 2, 0, img_h - 1)
    # Class-aware NMS: offset boxes per class so different classes never merge.
    off = cls.astype(np.float32) * 4096.0
    rects = np.stack([x0 + off, y0, x1 - x0, y1 - y0], 1).tolist()
    idx = cv2.dnn.NMSBoxes(rects, score.tolist(), conf_thresh, nms_thresh)
    idx = np.array(idx).reshape(-1)
    return [(float(x0[i]), float(y0[i]), float(x1[i]), float(y1[i]),
             float(score[i]), int(cls[i])) for i in idx]


class TrtModel:
    """TensorRT engine for a YOLOX ONNX model, FP16, on the Jetson GPU.

    The engine is built from the ONNX file on first use (a few minutes on the
    Orin Nano) and cached next to it as <model>.fp16.trt<version>.engine.
    CUDA buffers are handled with ctypes against libcudart, so no pycuda /
    cuda-python pip packages are needed."""

    def __init__(self, onnx_path, log=print):
        import ctypes
        import glob
        import os
        import tensorrt as trt
        libs = sorted(glob.glob('/usr/local/cuda*/targets/*/lib/libcudart.so*')) + ['libcudart.so']
        self.rt = ctypes.CDLL(libs[0])
        self.c = ctypes
        logger = trt.Logger(trt.Logger.WARNING)
        engine_path = f'{os.path.splitext(onnx_path)[0]}.fp16.trt{trt.__version__}.engine'
        if not os.path.exists(engine_path):
            log(f'building TensorRT engine {engine_path} (one-time, a few minutes)')
            builder = trt.Builder(logger)
            net = builder.create_network(0)
            parser = trt.OnnxParser(net, logger)
            with open(onnx_path, 'rb') as f:
                if not parser.parse(f.read()):
                    raise RuntimeError('ONNX parse failed: ' + '; '.join(
                        str(parser.get_error(i)) for i in range(parser.num_errors)))
            cfg = builder.create_builder_config()
            cfg.set_flag(trt.BuilderFlag.FP16)
            cfg.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE, 1 << 30)
            plan = builder.build_serialized_network(net, cfg)
            if plan is None:
                raise RuntimeError('TensorRT engine build failed')
            tmp = engine_path + '.tmp'
            with open(tmp, 'wb') as f:
                f.write(plan)
            os.replace(tmp, engine_path)
        with open(engine_path, 'rb') as f:
            self.engine = trt.Runtime(logger).deserialize_cuda_engine(f.read())
        self.ctx = self.engine.create_execution_context()
        self.stream = ctypes.c_void_p()
        self.check(self.rt.cudaStreamCreate(ctypes.byref(self.stream)))
        self.bufs = {}
        for i in range(self.engine.num_io_tensors):
            name = self.engine.get_tensor_name(i)
            shape = tuple(self.engine.get_tensor_shape(name))
            host = np.empty(shape, dtype=trt.nptype(self.engine.get_tensor_dtype(name)))
            dev = ctypes.c_void_p()
            self.check(self.rt.cudaMalloc(ctypes.byref(dev), ctypes.c_size_t(host.nbytes)))
            self.ctx.set_tensor_address(name, dev.value)
            is_in = self.engine.get_tensor_mode(name) == trt.TensorIOMode.INPUT
            self.bufs[name] = (host, dev, is_in)
        self.inp = next(n for n, b in self.bufs.items() if b[2])
        self.out = next(n for n, b in self.bufs.items() if not b[2])
        self.input_size = self.bufs[self.inp][0].shape[-1]
        self.engine_path = engine_path

    def check(self, err):
        if err != 0:
            raise RuntimeError(f'CUDA error {err}')

    def __call__(self, blob):
        c, rt = self.c, self.rt
        host_in, dev_in, _ = self.bufs[self.inp]
        host_out, dev_out, _ = self.bufs[self.out]
        np.copyto(host_in, blob, casting='same_kind')
        self.check(rt.cudaMemcpyAsync(dev_in, host_in.ctypes.data_as(c.c_void_p),
                                      c.c_size_t(host_in.nbytes), 1, self.stream))
        if not self.ctx.execute_async_v3(self.stream.value):
            raise RuntimeError('TensorRT execute failed')
        self.check(rt.cudaMemcpyAsync(host_out.ctypes.data_as(c.c_void_p), dev_out,
                                      c.c_size_t(host_out.nbytes), 2, self.stream))
        self.check(rt.cudaStreamSynchronize(self.stream))
        return host_out.astype(np.float32)


class Detector:
    """backend: 'auto' (TensorRT if installed, else OpenCV DNN on the CPU),
    'tensorrt' (fail if missing) or 'opencv'."""

    def __init__(self, model_path, input_size=416, backend='auto', threads=2, log=print):
        self.size = input_size
        self.trt = None
        if backend in ('auto', 'tensorrt'):
            try:
                self.trt = TrtModel(model_path, log)
                self.size = self.trt.input_size  # the model decides (416 nano/tiny, 640 s/m)
                self.name = 'tensorrt fp16 gpu'
            except ImportError:
                if backend == 'tensorrt':
                    raise
        if self.trt is None:
            import cv2
            cv2.setNumThreads(threads)
            self.net = cv2.dnn.readNetFromONNX(model_path)
            self.name = 'opencv-dnn cpu'

    def infer(self, bgr, conf_thresh=0.4, nms_thresh=0.45):
        blob, scale = letterbox(bgr, self.size)
        if self.trt is not None:
            out = self.trt(blob)
        else:
            self.net.setInput(blob)
            out = self.net.forward()
        raw = yolox_decode(out.reshape(-1, out.shape[-1]), self.size)
        h, w = bgr.shape[:2]
        return postprocess(raw, scale, conf_thresh, nms_thresh, w, h)


# ----------------------------------------------------------- 3D geometry ---

def box_depth(depth_m, box, shrink=0.5, min_valid=0.15, max_range=6.0):
    """Robust depth of a detection: median of valid pixels in the central
    `shrink` fraction of the box (edges are mostly background). Returns
    metres, or None if too few valid pixels (glass, out of range, too close).
    depth_m: float32 metres, 0 = invalid."""
    x0, y0, x1, y1 = box
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    hw, hh = (x1 - x0) * shrink / 2, (y1 - y0) * shrink / 2
    h, w = depth_m.shape
    r0, r1 = max(0, int(cy - hh)), min(h, int(cy + hh) + 1)
    c0, c1 = max(0, int(cx - hw)), min(w, int(cx + hw) + 1)
    patch = depth_m[r0:r1, c0:c1]
    valid = patch[(patch > 0.1) & (patch < max_range)]
    if valid.size < max(10, min_valid * patch.size):
        return None
    return float(np.median(valid))


def obstacle_points(depth_m, box, fx, fy, cx, cy, grid=10, band=0.4,
                    max_range=6.0, ref=None):
    """Real surface points of a detected object for the collision monitor:
    a grid x grid sample of the depth inside the box (inner 80 %), keeping
    only pixels within `band` m of the box's median depth (drops background
    seen past the object). Returns [(x, y, z), ...] in the camera OPTICAL
    frame; [] if the box has no usable depth."""
    x0, y0, x1, y1 = box
    mx, my = (x1 - x0) * 0.1, (y1 - y0) * 0.1
    h, w = depth_m.shape
    us = np.clip(np.linspace(x0 + mx, x1 - mx, grid), 0, w - 1).astype(int)
    vs = np.clip(np.linspace(y0 + my, y1 - my, grid), 0, h - 1).astype(int)
    uu, vv = np.meshgrid(us, vs)
    z = depth_m[vv, uu]
    ok = (z > 0.1) & (z < max_range)
    if ok.sum() < 3:
        return []
    # Keep pixels near `ref` (the object's own centre depth) if given, else
    # near the box-wide median -- which a nearer object inside the 2D box can
    # capture (a chair's footprint landed 1.4 m off, on a foreground ottoman).
    med = float(ref) if ref is not None else float(np.median(z[ok]))
    ok &= np.abs(z - med) <= band
    z, uu, vv = z[ok], uu[ok], vv[ok]
    return list(zip(((uu - cx) * z / fx).tolist(), ((vv - cy) * z / fy).tolist(), z.tolist()))


def points_footprint(pts_map, z_min=0.03, z_max=0.6, margin=0.05, min_pts=4):
    """Planning-map footprint of a detection from its MEASURED surface points
    (map frame, z = height above the floor): the x/y bounds of the points that
    are low enough to hit the robot (z_min..z_max), padded by `margin`.
    Replaces the old square-of-the-2D-box-width, which counted background at
    the box edges and guessed the depth (a 0.43 m box around a suitcase the
    lidar saw as much smaller blocked route R2, 2026-12-07). Only the visible
    face is measured, so the box is thin in depth; the costmap inflation
    covers the rest. None if too few points in the height band."""
    if len(pts_map) == 0:
        return None
    p = np.asarray(pts_map, dtype=float)
    p = p[(p[:, 2] >= z_min) & (p[:, 2] <= z_max)]
    if len(p) < min_pts:
        return None
    return (float(p[:, 0].min() - margin), float(p[:, 1].min() - margin),
            float(p[:, 0].max() + margin), float(p[:, 1].max() + margin))


def quat_matrix(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def deproject(u, v, z, fx, fy, cx, cy):
    """Pixel + depth -> point in the camera OPTICAL frame (x right, y down,
    z forward). Aligned depth uses the color intrinsics, no distortion
    (the D435i color stream reports an ~identity Brown-Conrady model)."""
    return ((u - cx) * z / fx, (v - cy) * z / fy, z)


def quat_rotate(q, p):
    """Rotate point p by quaternion q = (x, y, z, w)."""
    x, y, z, w = q
    px, py, pz = p
    # t = 2 * cross(q.xyz, p)
    tx = 2 * (y * pz - z * py)
    ty = 2 * (z * px - x * pz)
    tz = 2 * (x * py - y * px)
    return (px + w * tx + (y * tz - z * ty),
            py + w * ty + (z * tx - x * tz),
            pz + w * tz + (x * ty - y * tx))


# --------------------------------------------------------------- tracker ---

# Things that move by themselves: tracked and shown, but never stamped into the
# planning map, and forgotten after forget_s like before.
DYNAMIC_CLASSES = frozenset((
    'person', 'bicycle', 'car', 'motorcycle', 'bus', 'train', 'truck',
    'bird', 'cat', 'dog', 'horse', 'sheep', 'cow', 'elephant', 'bear',
    'zebra', 'giraffe'))


class Tracker:
    """Merges detections of the same class within `gate` metres into one
    map-frame object. An object is CONFIRMED after `min_hits` sightings.
    Positions are an EMA, so a noisy depth reading moves it a little.

    Forgetting: dynamic classes (people, animals, vehicles) are dropped
    `forget_s` after their last sighting. Static objects stay on the map while
    the robot looks elsewhere; they are dropped only after `miss_limit`
    frames in which their spot was in view, unoccluded, and they were NOT
    detected (see missed())."""

    def __init__(self, gate=0.6, min_hits=3, forget_s=30.0, alpha=0.3, miss_limit=10):
        self.gate, self.min_hits = gate, min_hits
        self.forget_s, self.alpha, self.miss_limit = forget_s, alpha, miss_limit
        self.objects = []  # dicts: id, cls, x, y, z, size, score, hits, seen, misses, dynamic
        self.next_id = 1

    def update(self, dets, now):
        """dets: list of (cls, x, y, z, size, score[, footprint]) in the map
        frame; footprint = (xmin, ymin, xmax, ymax) from points_footprint() or
        None. Returns the ids matched this frame."""
        used = set()
        for det in sorted(dets, key=lambda d: -d[5]):
            cls, x, y, z, size, score = det[:6]
            fp = det[6] if len(det) > 6 else None
            best, best_d = None, self.gate
            for o in self.objects:
                if o['cls'] != cls or o['id'] in used:
                    continue
                d = math.hypot(o['x'] - x, o['y'] - y)
                if d < best_d:
                    best, best_d = o, d
            if best is None:
                best = {'id': self.next_id, 'cls': cls, 'x': x, 'y': y, 'z': z,
                        'size': size, 'score': score, 'hits': 0, 'misses': 0,
                        'dynamic': cls in DYNAMIC_CLASSES, 'fp': fp}
                self.next_id += 1
                self.objects.append(best)
            else:
                a = self.alpha
                for k, val in (('x', x), ('y', y), ('z', z)):
                    best[k] += a * (val - best[k])
                best['size'] = tuple(s + a * (n - s) for s, n in zip(best['size'], size))
                best['score'] = max(score, best['score'] * 0.95)
                if fp is not None:
                    best['fp'] = fp if best.get('fp') is None else \
                        tuple(o_ + a * (n_ - o_) for o_, n_ in zip(best['fp'], fp))
            best['hits'] += 1
            best['misses'] = 0
            best['seen'] = now
            used.add(best['id'])
        self.objects = [o for o in self.objects
                        if not (o['dynamic'] or o['hits'] < self.min_hits)
                        or now - o['seen'] <= self.forget_s]
        return used

    def missed(self, ids):
        """`ids`: objects whose spot was checked in view this frame and found
        empty. Static objects are dropped after miss_limit such frames."""
        for o in self.objects:
            if o['id'] in ids:
                o['misses'] += 1
        self.objects = [o for o in self.objects
                        if o['dynamic'] or o['misses'] < self.miss_limit]

    def confirmed(self):
        return [o for o in self.objects if o['hits'] >= self.min_hits]

    def map_boxes(self, min_size=0.05, exclude=()):
        """Footprints of confirmed STATIC objects for the planning map:
        [xmin, ymin, xmax, ymax, ...] in the map frame, on a 2.5 cm grid (the
        map resolution). Footprints come from measured points
        (points_footprint); an object with no points low enough to hit the
        robot has none and is skipped. Each side is at least `min_size`."""
        out = []
        for o in self.confirmed():
            if o['dynamic'] or o['cls'] in exclude or o.get('fp') is None:
                continue
            x0, y0, x1, y1 = o['fp']
            if x1 - x0 < min_size:
                c = (x0 + x1) / 2; x0, x1 = c - min_size / 2, c + min_size / 2
            if y1 - y0 < min_size:
                c = (y0 + y1) / 2; y0, y1 = c - min_size / 2, c + min_size / 2
            out += [round(v / 0.025) * 0.025 for v in (x0, y0, x1, y1)]
        return out


def boxes_changed(old, new, tol=0.1):
    """Republish the planning-map boxes only if an object appeared or
    vanished, or an edge moved more than `tol` m. Depth noise moves a box a
    few cm every frame; each republish makes the global costmap reload the
    whole /map_nav grid."""
    if old is None or len(old) != len(new):
        return True
    return any(abs(a - b) > tol + 1e-6 for a, b in zip(old, new))


def in_view(p_cam, depth_m, fx, fy, cx, cy, max_range, margin=20, occl=0.3):
    """Is a camera-optical-frame point visible in this frame? True if it
    projects inside the image (with a pixel margin), within range, and the
    depth there is not much closer than the point (else it is occluded or the
    depth is invalid -> unknown -> False, so nothing gets forgotten)."""
    x, y, z = p_cam
    if not 0.3 < z < max_range:
        return False
    u, v = fx * x / z + cx, fy * y / z + cy
    h, w = depth_m.shape
    if not (margin <= u < w - margin and margin <= v < h - margin):
        return False
    patch = depth_m[int(v) - 3:int(v) + 4, int(u) - 3:int(u) + 4]
    valid = patch[patch > 0.1]
    if valid.size < 10:
        return False
    return float(np.median(valid)) >= z - occl


# ------------------------------------------------------------ self-check ---

def selftest():
    # decode: a raw zero offset in the first stride-8 cell is centred at (0,0)
    raw = np.zeros((1, 85), np.float32)
    dec = yolox_decode(np.zeros((3549, 85), np.float32), 416)
    assert dec.shape == (3549, 85) and dec[0, 0] == 0 and dec[0, 2] == 8, dec[0, :4]
    assert dec[52 * 52, 2] == 16 and dec[-1, 0] == 12 * 32  # last cell of stride 32
    # postprocess: one confident box survives, duplicate suppressed,
    # different class at the same spot kept
    raw = np.zeros((3, 85), np.float32)
    raw[:, :4] = [100, 100, 40, 40]
    raw[:, 4] = 1.0
    raw[0, 5 + 56] = 0.9    # chair
    raw[1, 5 + 56] = 0.8    # duplicate chair
    raw[2, 5 + 0] = 0.7     # person
    dets = postprocess(raw, 0.5, 0.4, 0.45, 640, 480)
    assert sorted(d[5] for d in dets) == [0, 56], dets
    chair = [d for d in dets if d[5] == 56][0]
    assert abs(chair[0] - 160) < 1e-3 and abs(chair[2] - 240) < 1e-3, chair  # / scale
    # depth: median of the centre, ignores invalid zeros and background
    depth = np.zeros((100, 100), np.float32)
    depth[40:60, 40:60] = 2.0
    assert box_depth(depth, (30, 30, 70, 70)) == 2.0
    assert box_depth(np.zeros((100, 100), np.float32), (30, 30, 70, 70)) is None
    # deproject: principal point maps straight ahead
    assert deproject(320, 240, 2.0, 600, 600, 320, 240) == (0.0, 0.0, 2.0)
    # quaternion: 90 deg about z maps x -> y
    s = math.sqrt(0.5)
    p = quat_rotate((0, 0, s, s), (1, 0, 0))
    assert abs(p[0]) < 1e-9 and abs(p[1] - 1) < 1e-9, p
    # tracker: repeated sightings merge, confirm after min_hits
    t = Tracker(min_hits=3, forget_s=5.0, miss_limit=3)
    fp = (0.9, 1.9, 1.2, 2.0)   # measured face: 0.3 m wide, thin in depth
    for i in range(3):
        t.update([('chair', 1.0 + 0.05 * i, 2.0, 0.4, (0.5, 0.5, 0.8), 0.8, fp)], i)
        assert len(t.objects) == 1
    assert len(t.confirmed()) == 1 and 1.0 < t.objects[0]['x'] < 1.1
    t.update([('chair', 3.0, 2.0, 0.4, (0.5, 0.5, 0.8), 0.8)], 3)  # far: new one
    assert len(t.objects) == 2 and len(t.confirmed()) == 1
    # a static object survives looking away; the unconfirmed one-off expires
    t.update([], 20)
    assert [o['cls'] for o in t.objects] == ['chair'] and t.objects[0]['hits'] == 3
    # map footprint = the measured points' bounds (not a square of the 2D width), 2.5 cm grid
    b = t.map_boxes()
    assert len(b) == 4 and [round(v, 3) for v in b] == [0.9, 1.9, 1.2, 2.0], b
    assert t.map_boxes(exclude=('chair',)) == []
    # points_footprint: suitcase-like face 0.25 m wide at ~1.2 m, floor and
    # overhead points ignored, 5 cm margin; nothing in the band -> None
    pts = [(x, 1.2, z) for x in np.linspace(-0.25, 0.0, 6) for z in (0.0, 0.1, 0.3, 0.9)]
    f = points_footprint(pts)
    assert f is not None and abs(f[0] + 0.30) < 1e-9 and abs(f[2] - 0.05) < 1e-9, f
    assert abs((f[3] - f[1]) - 0.10) < 1e-9, f       # thin: face + margins only
    assert points_footprint([(0, 0, 0.0), (0, 0, 0.9)] * 5) is None
    t2 = Tracker(min_hits=1)
    t2.update([('vase', 0, 0, 1.0, (0.2, 0.2, 0.3), 0.9, None)], 0)
    assert t2.map_boxes() == []                      # no blocking points: not stamped
    # quat_matrix agrees with quat_rotate
    qq = (0.1, -0.2, 0.3, 0.927); n = math.sqrt(sum(v * v for v in qq)); qq = tuple(v / n for v in qq)
    assert np.allclose(quat_matrix(qq) @ np.array([1.0, 2.0, 3.0]), quat_rotate(qq, (1.0, 2.0, 3.0)))
    # seen-empty in view: dropped after miss_limit frames, a hit resets it
    cid = t.objects[0]['id']
    t.missed({cid}); t.missed({cid})
    t.update([('chair', 1.05, 2.0, 0.4, (0.5, 0.5, 0.8), 0.8)], 21)
    t.missed({cid}); t.missed({cid})
    assert len(t.objects) == 1
    t.missed({cid})
    assert t.objects == []
    # dynamic: never stamped, forgotten after forget_s even unseen
    for i in range(3):
        t.update([('person', 0.0, 0.0, 0.8, (0.5, 0.5, 1.7), 0.9)], 30 + i)
    assert len(t.confirmed()) == 1 and t.map_boxes() == []
    t.missed({t.objects[0]['id']} )
    t.update([], 40)
    assert t.objects == []
    # obstacle points: object at 1 m in front of a 3 m wall -> only the object
    d = np.full((480, 640), 3.0, np.float32)
    d[200:280, 280:360] = 1.0
    pts = obstacle_points(d, (270, 190, 370, 290), 600, 600, 320, 240)
    assert pts and all(abs(p[2] - 1.0) < 1e-6 for p in pts), pts[:3]
    assert len(pts) >= 30 and all(abs(p[0]) < 0.1 for p in pts)
    assert obstacle_points(np.zeros((480, 640), np.float32), (270, 190, 370, 290), 600, 600, 320, 240) == []
    # a foreground object covering most of a far object's 2D box: with ref =
    # the far object's own depth, only the far object's pixels are kept
    d = np.full((480, 640), 3.0, np.float32); d[190:290, 270:350] = 0.8
    assert all(abs(p[2] - 0.8) < 1e-6 for p in obstacle_points(d, (270, 190, 370, 290), 600, 600, 320, 240))
    far = obstacle_points(d, (270, 190, 370, 290), 600, 600, 320, 240, ref=3.0)
    assert far and all(abs(p[2] - 3.0) < 1e-6 for p in far)
    # hysteresis: 5 cm jitter is ignored, 15 cm or a new box is not
    assert not boxes_changed([1.0, 1.0, 1.5, 1.5], [1.05, 1.0, 1.55, 1.5])
    assert boxes_changed([1.0, 1.0, 1.5, 1.5], [1.15, 1.0, 1.65, 1.5])
    assert boxes_changed([1.0, 1.0, 1.5, 1.5], []) and boxes_changed(None, [])
    # in_view: centred point at 2 m with matching depth is visible;
    # behind something (depth 1 m) or out of range/image is not
    d = np.full((480, 640), 2.0, np.float32)
    assert in_view((0.0, 0.0, 2.0), d, 600, 600, 320, 240, 5.0)
    assert not in_view((0.0, 0.0, 2.0), np.full((480, 640), 1.0, np.float32), 600, 600, 320, 240, 5.0)
    assert not in_view((5.0, 0.0, 2.0), d, 600, 600, 320, 240, 5.0)
    assert not in_view((0.0, 0.0, 6.0), d, 600, 600, 320, 240, 5.0)
    print('object_detector selftest: PASS')


def bench(model_path, image_path=None):
    import cv2
    img = cv2.imread(image_path) if image_path else \
        np.random.randint(0, 255, (480, 640, 3), np.uint8)
    det = Detector(model_path)
    det.infer(img)  # warm-up
    n, t0 = 20, time.perf_counter()
    for _ in range(n):
        dets = det.infer(img)
    dt = (time.perf_counter() - t0) / n
    print(f'{det.name}: {dt * 1000:.1f} ms/frame ({1 / dt:.1f} Hz)')
    for x0, y0, x1, y1, s, c in dets:
        print(f'  {COCO_CLASSES[c]:12s} {s:.2f}  [{x0:.0f} {y0:.0f} {x1:.0f} {y1:.0f}]')


# ------------------------------------------------------------------ node ---

def main():
    import cv2
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.duration import Duration
    from rclpy.time import Time
    import message_filters
    from cv_bridge import CvBridge
    from sensor_msgs.msg import CameraInfo, Image, PointCloud2
    from sensor_msgs_py import point_cloud2
    from geometry_msgs.msg import Pose
    from vision_msgs.msg import (BoundingBox3D, Detection2D, Detection2DArray,
                                 Detection3D, Detection3DArray,
                                 ObjectHypothesisWithPose)
    from visualization_msgs.msg import Marker, MarkerArray
    import tf2_ros
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Float32MultiArray

    class ObjectDetector(Node):
        def __init__(self):
            super().__init__('object_detector')
            p = self.declare_parameter
            model = p('model_path', '').value
            self.rate_hz = p('rate_hz', 8.0).value
            self.conf = p('confidence', 0.45).value
            self.nms = p('nms', 0.45).value
            self.map_frame = p('map_frame', 'map').value
            self.max_range = p('max_range', 5.0).value
            self.debug_image = p('publish_debug_image', False).value
            self.max_tf_age = p('max_tf_age', 0.3).value  # s, see lookup()
            classes = p('classes', ['']).value  # [''] = all COCO classes
            self.classes = {c for c in classes if c}
            self.tracker = Tracker(gate=p('track_gate', 0.6).value,
                                   min_hits=p('min_hits', 3).value,
                                   forget_s=p('forget_s', 30.0).value,
                                   miss_limit=p('miss_limit', 10).value)
            # Planning-map footprints (/detected_object_boxes, stamped into
            # /map_nav by object_boxes.py). 'refrigerator' is excluded by
            # default: on this robot it is what white doors get labelled as,
            # and stamping a doorway shut would block every route through it.
            self.map_exclude = {c for c in p('map_exclude', ['refrigerator']).value if c}
            self.max_bottom = p('max_obstacle_bottom', 0.6).value  # top of the height band that blocks
            self.box_margin = p('map_box_margin', 0.05).value
            self.map_period = p('map_publish_period', 2.0).value
            self.map_sent, self.map_sent_at = None, 0.0

            self.det = Detector(model, p('input_size', 416).value,
                                p('backend', 'auto').value,
                                p('threads', 4).value,
                                log=self.get_logger().info)
            self.get_logger().info(f'model {model} on {self.det.name}, '
                                   f'{self.rate_hz:.0f} Hz cap')

            self.bridge = CvBridge()
            self.tf_buf = tf2_ros.Buffer(cache_time=Duration(seconds=10))
            self.tf_listener = tf2_ros.TransformListener(self.tf_buf, self)
            self.latest = None
            self.info = None
            self.last_stamp = None
            self.stats = [0, 0.0, time.monotonic()]  # frames, infer s, t0

            self.pub2d = self.create_publisher(Detection2DArray, 'detections', 10)
            self.pub3d = self.create_publisher(Detection3DArray, 'detected_objects', 10)
            self.pubm = self.create_publisher(MarkerArray, 'detected_objects/markers', 10)
            # Surface points of every detection, every processed frame (empty
            # cloud when nothing is seen), for the collision monitor's camera
            # stop zone. If this stream stops, the monitor stops the robot.
            self.pubpts = self.create_publisher(PointCloud2, 'detections/points', 5)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
            self.pubboxes = self.create_publisher(Float32MultiArray,
                                                  'detected_object_boxes', latched)
            self.pubimg = self.create_publisher(Image, 'detections/image', 2) \
                if self.debug_image else None

            self.create_subscription(CameraInfo, 'camera_info', self.on_info,
                                     qos_profile_sensor_data)
            color = message_filters.Subscriber(self, Image, 'color',
                                               qos_profile=qos_profile_sensor_data)
            depth = message_filters.Subscriber(self, Image, 'depth',
                                               qos_profile=qos_profile_sensor_data)
            sync = message_filters.ApproximateTimeSynchronizer(
                [color, depth], queue_size=4, slop=p('sync_slop', 0.08).value)
            sync.registerCallback(self.on_frames)
            self.create_timer(1.0 / self.rate_hz, self.step)

        def on_info(self, msg):
            self.info = msg

        def on_frames(self, color, depth):
            self.latest = (color, depth)  # the timer takes the newest only

        def step(self):
            if self.latest is None or self.info is None:
                return
            color, depth = self.latest
            self.latest = None
            stamp = Time.from_msg(color.header.stamp)
            bgr = self.bridge.imgmsg_to_cv2(color, 'bgr8')
            d = self.bridge.imgmsg_to_cv2(depth, 'passthrough')
            depth_m = d.astype(np.float32) * (0.001 if d.dtype == np.uint16 else 1.0)

            t0 = time.perf_counter()
            dets = self.det.infer(bgr, self.conf, self.nms)
            self.stats[0] += 1
            self.stats[1] += time.perf_counter() - t0
            if self.classes:
                dets = [x for x in dets if COCO_CLASSES[x[5]] in self.classes]

            k = self.info.k
            fx, fy, cx, cy = k[0], k[4], k[2], k[5]
            tf = self.lookup(color.header.frame_id, stamp)

            arr2d = Detection2DArray(header=color.header)
            in_map = []
            cloud = []
            for x0, y0, x1, y1, score, c in dets:
                name = COCO_CLASSES[c]
                d2 = Detection2D(header=color.header)
                d2.bbox.center.position.x = (x0 + x1) / 2
                d2.bbox.center.position.y = (y0 + y1) / 2
                d2.bbox.size_x, d2.bbox.size_y = x1 - x0, y1 - y0
                hyp = ObjectHypothesisWithPose()
                hyp.hypothesis.class_id, hyp.hypothesis.score = name, score
                pts = obstacle_points(depth_m, (x0, y0, x1, y1), fx, fy, cx, cy,
                                      max_range=self.max_range)
                cloud += pts
                z = box_depth(depth_m, (x0, y0, x1, y1), max_range=self.max_range)
                if z is not None:
                    pc = deproject((x0 + x1) / 2, (y0 + y1) / 2, z, fx, fy, cx, cy)
                    hyp.pose.pose.position.x, hyp.pose.pose.position.y, \
                        hyp.pose.pose.position.z = pc
                    if tf is not None:
                        r, t = tf.rotation, tf.translation
                        pm = quat_rotate((r.x, r.y, r.z, r.w), pc)
                        size = ((x1 - x0) * z / fx, (x1 - x0) * z / fx,
                                (y1 - y0) * z / fy)  # width, ~depth, height
                        fp = None
                        own = obstacle_points(depth_m, (x0, y0, x1, y1), fx, fy, cx, cy,
                                              max_range=self.max_range, ref=z, band=0.3)
                        if own:
                            pmap = np.asarray(own) @ quat_matrix((r.x, r.y, r.z, r.w)).T + \
                                [t.x, t.y, t.z]
                            fp = points_footprint(pmap, z_max=self.max_bottom,
                                                  margin=self.box_margin)
                        in_map.append((name, pm[0] + t.x, pm[1] + t.y,
                                       pm[2] + t.z, size, score, fp))
                d2.results.append(hyp)
                arr2d.detections.append(d2)
            self.pub2d.publish(arr2d)
            self.pubpts.publish(point_cloud2.create_cloud_xyz32(color.header, cloud))

            now = self.get_clock().now().nanoseconds * 1e-9
            if tf is not None:
                seen = self.tracker.update(in_map, now)
                self.tracker.missed(self.empty_in_view(tf, seen, depth_m, fx, fy, cx, cy))
            self.publish_objects()
            self.publish_map_boxes()
            # Only draw/publish the annotated image while someone (the map
            # page's camera view, rqt) is subscribed.
            if self.pubimg is not None and self.pubimg.get_subscription_count() > 0:
                self.publish_debug(bgr, dets, color.header)
            self.log_stats()

        def lookup(self, frame, stamp):
            """map <- camera at the image time. The odom TF (EKF) often lags
            the camera by ~50-100 ms, and waiting is useless here: the TF
            listener shares this single-threaded node, so it cannot receive
            while we block. So fall back to the newest transform if it is
            within max_tf_age of the image."""
            try:
                return self.tf_buf.lookup_transform(
                    self.map_frame, frame, stamp).transform
            except Exception:
                pass
            try:
                t = self.tf_buf.lookup_transform(self.map_frame, frame, Time())
                age = abs((stamp - Time.from_msg(t.header.stamp)).nanoseconds) * 1e-9
                if age <= self.max_tf_age:
                    return t.transform
                err = f'newest TF is {age:.2f} s from the image'
            except Exception as e:  # no map yet / camera TF missing
                err = str(e)
            self.get_logger().warn(f'no TF {self.map_frame} <- {frame}: {err}',
                                   throttle_duration_sec=10.0)
            return None

        def empty_in_view(self, tf, seen, depth_m, fx, fy, cx, cy):
            """Ids of confirmed static objects that were not detected
            although their spot is in view and unoccluded this frame."""
            r, t = tf.rotation, tf.translation
            inv = (-r.x, -r.y, -r.z, r.w)  # map -> camera rotation
            out = set()
            for o in self.tracker.confirmed():
                if o['dynamic'] or o['id'] in seen:
                    continue
                pc = quat_rotate(inv, (o['x'] - t.x, o['y'] - t.y, o['z'] - t.z))
                if in_view(pc, depth_m, fx, fy, cx, cy, self.max_range):
                    out.add(o['id'])
            return out

        def publish_map_boxes(self):
            """Latched footprints for the planning map. Only on change and at
            most every map_period s: each publish makes object_boxes.py resend
            the whole /map_nav grid to the global costmap."""
            boxes = self.tracker.map_boxes(exclude=self.map_exclude)
            now = time.monotonic()
            if not boxes_changed(self.map_sent, boxes) or now - self.map_sent_at < self.map_period:
                return
            self.pubboxes.publish(Float32MultiArray(data=[float(v) for v in boxes]))
            self.map_sent, self.map_sent_at = boxes, now
            self.get_logger().info(f'{len(boxes) // 4} camera objects in the planning map')

        def publish_objects(self):
            stamp = self.get_clock().now().to_msg()
            arr = Detection3DArray()
            arr.header.stamp, arr.header.frame_id = stamp, self.map_frame
            markers = MarkerArray()
            clear = Marker(action=Marker.DELETEALL)
            clear.header = arr.header
            markers.markers.append(clear)
            for o in self.tracker.confirmed():
                pose = Pose()
                pose.position.x, pose.position.y, pose.position.z = o['x'], o['y'], o['z']
                pose.orientation.w = 1.0
                d3 = Detection3D(header=arr.header, id=str(o['id']))
                d3.bbox = BoundingBox3D(center=pose)
                d3.bbox.size.x, d3.bbox.size.y, d3.bbox.size.z = o['size']
                hyp = ObjectHypothesisWithPose()
                hyp.hypothesis.class_id, hyp.hypothesis.score = o['cls'], o['score']
                hyp.pose.pose = pose
                d3.results.append(hyp)
                arr.detections.append(d3)
                for mid, mtype in ((2 * o['id'], Marker.CUBE),
                                   (2 * o['id'] + 1, Marker.TEXT_VIEW_FACING)):
                    m = Marker(header=arr.header, ns='objects', id=mid, type=mtype)
                    m.pose = Pose()
                    m.pose.position.x, m.pose.position.y = o['x'], o['y']
                    m.pose.orientation.w = 1.0
                    if mtype == Marker.CUBE:
                        m.pose.position.z = o['z']
                        m.scale.x, m.scale.y, m.scale.z = (max(0.05, s) for s in o['size'])
                        m.color.r, m.color.g, m.color.a = 1.0, 0.5, 0.4
                    else:
                        m.pose.position.z = o['z'] + o['size'][2] / 2 + 0.15
                        m.scale.z = 0.15
                        m.text = f"{o['cls']} #{o['id']}"
                        m.color.r = m.color.g = m.color.b = m.color.a = 1.0
                    markers.markers.append(m)
            self.pub3d.publish(arr)
            self.pubm.publish(markers)

        def publish_debug(self, bgr, dets, header):
            for x0, y0, x1, y1, s, c in dets:
                cv2.rectangle(bgr, (int(x0), int(y0)), (int(x1), int(y1)), (0, 200, 255), 2)
                cv2.putText(bgr, f'{COCO_CLASSES[c]} {s:.2f}', (int(x0), int(y0) - 4),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)
            msg = self.bridge.cv2_to_imgmsg(bgr, 'bgr8')
            msg.header = header
            self.pubimg.publish(msg)

        def log_stats(self):
            n, busy, t0 = self.stats
            elapsed = time.monotonic() - t0
            if elapsed >= 30.0:
                self.get_logger().info(
                    f'{n / elapsed:.1f} Hz, {1000 * busy / max(n, 1):.0f} ms/inference, '
                    f'{len(self.tracker.confirmed())} objects tracked')
                self.stats = [0, 0.0, time.monotonic()]

    rclpy.init()
    node = ObjectDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    if '--selftest' in sys.argv:
        selftest()
    elif '--bench' in sys.argv:
        args = sys.argv[sys.argv.index('--bench') + 1:]
        bench(*args[:2])
    else:
        main()
