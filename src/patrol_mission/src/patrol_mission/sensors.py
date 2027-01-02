"""Time-aligned observations in the V9 field frame. One instance per round."""
from collections import deque
from math import atan2, cos, sin
from threading import Condition, Thread

import cv2
import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image, CameraInfo, PointCloud2, PointField, Range
from tf.transformations import quaternion_matrix, quaternion_slerp
from .planning import ColumnMap
from .parameters import config, numeric


def image_array(msg):
    """Read padded and big-endian Image messages without a cv_bridge ABI binding."""
    w, h = msg.width, msg.height
    if not (w and h and len(msg.data) == h*msg.step):
        raise ValueError("Invalid Image length")
    if msg.encoding in ("bgr8", "rgb8") and msg.step >= w*3:
        img = np.ndarray((h, w, 3), dtype=np.uint8, buffer=msg.data, strides=(msg.step, 3, 1))
        return img if msg.encoding == "bgr8" else cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    if msg.encoding in ("32FC1", "16UC1"):
        dtype = np.dtype((">" if msg.is_bigendian else "<") +
                         ("f4" if msg.encoding == "32FC1" else "u2"))
        if msg.step >= w*dtype.itemsize:
            arr = np.ndarray((h, w), dtype=dtype, buffer=msg.data,
                             strides=(msg.step, dtype.itemsize)).astype(np.float32, copy=False)
            return arr if msg.encoding == "32FC1" else arr*.001
    raise ValueError("Unsupported Image encoding or step")


def xyz(msg):
    fields = {f.name: f for f in msg.fields}
    if (not msg.width or not msg.height or msg.row_step < msg.point_step*msg.width
            or len(msg.data) != msg.row_step*msg.height):
        raise ValueError("Invalid cloud layout")
    coords = []
    for key in ("x", "y", "z"):
        f = fields.get(key)
        if (not f or f.datatype != PointField.FLOAT32 or f.count != 1
                or not 0 <= f.offset <= msg.point_step-4):
            raise ValueError("Expected x, y, z float32")
        coords.append(np.ndarray((msg.height, msg.width), dtype=">f4" if msg.is_bigendian else "<f4",
                                 buffer=msg.data, offset=f.offset,
                                 strides=(msg.row_step, msg.point_step)).reshape(-1))
    points = np.column_stack(coords)
    return points[np.isfinite(points).all(axis=1)]


def stamp(msg):
    return msg.header.stamp.to_sec()


def nearest(items, t, tolerance):
    if items:
        item = min(items, key=lambda m: abs(stamp(m)-t))
        if abs(stamp(item)-t) <= tolerance:
            return item
    return None


def interpolate(samples, t, tolerance):
    """Position interpolation and quaternion SLERP. Never predict beyond tolerance."""
    before = next((v for v in reversed(samples) if v[0] <= t), None)
    after = next((v for v in samples if v[0] >= t), None)
    if before is not None and after is not None and before[0] < t < after[0]:
        if max(t-before[0], after[0]-t) <= tolerance:
            fraction = (t-before[0]) / (after[0]-before[0])
            return (before[1]+fraction*(after[1]-before[1]),
                    quaternion_slerp(before[2], after[2], fraction))
    if samples:
        sample = min(samples, key=lambda s: abs(s[0]-t))
        if abs(sample[0]-t) <= tolerance:
            return sample[1:]
    return None


def height_above_floor(reading, q, ground_range, t, offset=(0., 0., 0.), sync=None):
    """Single downward beam, a flat unobstructed floor and a measured rest offset."""
    if sync is None:
        sync = config("runtime")["sensors"]["sync"]
    if (reading is None or abs(stamp(reading)-t) > sync["range_s"] or
            not 0 < reading.min_range <= reading.range < reading.max_range):
        return None
    up = quaternion_matrix(q)[2, :3]
    if up[2] < sync["min_vertical"]:
        return None
    return max(0., reading.range*up[2]-ground_range-(up @ offset-offset[2]))


class Frames:
    def __init__(self, cfg, *, pose_only=False):
        if "sync" not in cfg:
            cfg = {**config("runtime")["sensors"], **cfg}
        self.sync = s = numeric(cfg["sync"], """info_s cloud_s pose_s range_s min_vertical
                landing_window_s landing_span_s landing_drift landing_vertical""", "sensors.sync",
                minimum=1e-6)
        if not (s["landing_span_s"] <= s["landing_window_s"] and
                s["min_vertical"] <= 1 and s["landing_vertical"] <= 1):
            raise ValueError("请检查测距倾角和落地判定窗口")
        self.camera_frame = cfg.get("camera_frame")
        self.expected = cfg.get("camera_info")
        start = [*(cfg["field_start"] if "field_start" in cfg else config("field")["start"]), 0.]
        mount = [[0., -1., 0.], [-1., 0., 0.], [0., 0., -1.]]
        self.map_start = np.asarray(cfg.get("map_start", [0., 0., 0.]), dtype=float)
        yaw = float(cfg.get("map_yaw", 0.))
        self.map_yaw = yaw
        self.rotation = np.array([[cos(yaw), -sin(yaw), 0.], [sin(yaw), cos(yaw), 0.], [0., 0., 1.]])
        self.start = np.asarray(start)
        self.origin = self.start - self.rotation @ self.map_start
        self.floor_z = self.map_start[2]
        self.mount = np.asarray(cfg.get("body_from_optical", mount), dtype=float).reshape(3, 3)
        self.offset = np.asarray(cfg.get("camera_xyz", [0., 0., 0.]), dtype=float)
        if (self.map_start.shape != (3,) or self.offset.shape != (3,)
                or not np.isfinite([self.offset, self.origin]).all()
                or not np.allclose(self.mount.T @ self.mount, np.eye(3), atol=1e-4)
                or np.linalg.det(self.mount) < .999):
            raise ValueError("Invalid field/camera calibration")

        self.range_topic = cfg.get("range_topic", "")
        self.ground_range = float(cfg.get("ground_range", 0.))
        self.range_xyz = np.asarray(cfg.get("range_xyz", [0., 0., 0.]), dtype=float)
        if self.range_xyz.shape != (3,) or not np.isfinite(self.range_xyz).all():
            raise ValueError("Invalid range mount")
        if not 0 <= self.ground_range <= .5:
            raise ValueError("Invalid grounded range reading")
        if pose_only:
            self.require_cloud = False
            return
        self.cloud_frame = cfg["cloud_frame"]
        self.require_cloud = bool(cfg["cloud_topic"])
        if not self.require_cloud:
            raise ValueError("Patrol requires registered points")
        for key in ("pose_topic", "image_topic", "info_topic", "cloud_topic",
                    "range_topic", "cloud_frame", "camera_frame"):
            if key in cfg and (not isinstance(cfg[key], str) or
                               any(c.isspace() for c in cfg[key]) or
                               (not cfg[key] and key != "range_topic")):
                raise ValueError("Invalid sensor name "+key)
        if self.require_cloud and not self.cloud_frame:
            raise ValueError("Expected a registered cloud frame")

    def field_pose(self, position, q):
        p = self.rotation @ position + self.origin
        r = self.rotation @ quaternion_matrix(q)[:3, :3]
        return (*p, atan2(r[1, 0], r[0, 0]))

    def camera(self, position, q):
        body = self.rotation @ quaternion_matrix(q)[:3, :3]
        out = np.eye(4)
        out[:3, :3] = body @ self.mount
        out[:3, 3] = self.rotation @ position + self.origin + body @ self.offset
        return out

    def to_map_position(self, goal):
        p = self.rotation.T @ (np.asarray(goal[:3])-self.origin)
        # The controller consumes the original FCU Z, even when our mission
        # heights are measured relative to the floor with a downward ranger.
        p[2] = self.floor_z+goal[2]
        return tuple(p)

    def to_map_velocity(self, vx, vy):
        return tuple(self.rotation[:2, :2].T @ [vx, vy])


def calibrated(rgb, info, depth=None, *, frame=None, expected=None):
    if frame and rgb.header.frame_id != frame:
        raise ValueError("Image does not match the selected camera frame")
    if expected is not None and (
            info.width != expected["width"] or info.height != expected["height"]
            or info.distortion_model != expected["distortion_model"]
            or len(info.D) != len(expected["D"]) or not np.allclose(info.D, expected["D"])
            or not np.allclose(info.K, expected["K"])):
        raise ValueError("CameraInfo does not match the selected vehicle calibration")
    if (rgb.header.frame_id != info.header.frame_id or not rgb.header.frame_id
            or (rgb.width, rgb.height) != (info.width, info.height)):
        raise ValueError("CameraInfo frame or resolution mismatch")
    K = np.asarray(info.K, dtype=float).reshape(3, 3)
    if not np.isfinite(K).all() or min(K[0, 0], K[1, 1]) <= 0 or not np.allclose(K[2], [0, 0, 1]):
        raise ValueError("Need calibrated pinhole CameraInfo")
    image = image_array(rgb)
    if image.ndim != 3:
        raise ValueError("Expected color image")
    distance = None
    if depth is not None:
        distance = image_array(depth)
        if distance.shape != image.shape[:2] or depth.header.frame_id != rgb.header.frame_id:
            raise ValueError("Depth must be registered to the RGB optical frame")
    d = np.asarray(info.D, dtype=float)
    fisheye = info.distortion_model == "equidistant"
    if fisheye or (d.size and np.any(d)):
        if (not np.isfinite(d).all() or (fisheye and d.size != 4) or
                (not fisheye and (info.distortion_model not in ("plumb_bob", "rational_polynomial")
                                  or d.size not in (4, 5, 8, 12, 14)))):
            raise ValueError("Unsupported camera distortion")
        mapper = cv2.fisheye if fisheye else cv2
        maps = mapper.initUndistortRectifyMap(K, d, np.eye(3), K, (rgb.width, rgb.height), cv2.CV_32FC1)
        image = cv2.remap(image, *maps, cv2.INTER_LINEAR)
        if distance is not None:
            distance = cv2.remap(distance, *maps, cv2.INTER_NEAREST)
    return image, K, distance


class Sensors(Frames):
    def __init__(self, config, perception):
        super().__init__(config, pose_only=perception is None)
        self.cv = Condition()
        self.poses, self.clouds = deque(maxlen=90), deque(maxlen=5)
        self.infos = deque(maxlen=5)
        self.reading = None
        self.rgb = self.output = self.latest = None
        self.vision = perception

        def subscribe(topic, cls, cb):
            return rospy.Subscriber(topic, cls, cb, queue_size=2, buff_size=16777216)
        self.subs = [subscribe(config["pose_topic"], PoseStamped, self._pose)]
        if self.range_topic:
            self.subs.append(subscribe(self.range_topic, Range, lambda m: setattr(self, "reading", m)))
        if perception is None:
            return
        self.columns = ColumnMap(config["walls"], config["mapping"])
        self.last_cloud = 0.
        self.subs.extend([subscribe(config["info_topic"], CameraInfo, lambda m: self._append(self.infos, m)),
                          subscribe(config["image_topic"], Image, self._image)])
        if self.require_cloud:
            self.subs.append(subscribe(config["cloud_topic"], PointCloud2,
                                       lambda m: self._append(self.clouds, m)))
        self.worker = Thread(target=self._work, daemon=True)
        self.worker.start()

    def _append(self, queue, msg):
        with self.cv:
            if stamp(msg) > 0 and (not queue or stamp(msg) > stamp(queue[-1])):
                queue.append(msg)
                self.cv.notify()

    def _pose(self, msg):
        if msg.header.frame_id != "map" or stamp(msg) <= 0:
            return
        p, r = msg.pose.position, msg.pose.orientation
        pos, q = np.array([p.x, p.y, p.z]), np.array([r.x, r.y, r.z, r.w])
        if not np.isfinite(pos).all() or not .98 <= np.linalg.norm(q) <= 1.02:
            return
        floor = None
        if self.range_topic:
            h = height_above_floor(self.reading, q, self.ground_range, stamp(msg), self.range_xyz, self.sync)
            if h is None:
                return
            floor = p.z-h
        with self.cv:
            if not self.poses or stamp(msg) > self.poses[-1][0]:
                if floor is not None:
                    self.floor_z = floor
                    pos[2] = self.map_start[2]+h
                self.poses.append((stamp(msg), pos, q))
                self.latest = (stamp(msg), self.field_pose(pos, q))
                self.cv.notify()

    def anchor_takeoff(self, max_xy, max_z):
        """Freeze the measured H origin once, before the first fixed reference."""
        with self.cv:
            if not self.poses:
                raise ValueError("无起点定位")
            t, p, q = self.poses[-1]
            if np.linalg.norm(p[:2]-self.map_start[:2]) > max_xy or abs(p[2]-self.map_start[2]) > max_z:
                raise ValueError("实际起点与 map_start 相差过大")
            self.map_start = p.copy()
            if self.range_topic:
                self.map_start[2] = self.floor_z
                p = p.copy()
                p[2] = self.floor_z
            else:
                self.floor_z = p[2]
            self.origin = self.start - self.rotation @ self.map_start
            self.poses.clear()
            self.poses.append((t, p, q))
            self.latest = (t, self.field_pose(p, q))
            return tuple(self.map_start)

    def _image(self, msg):
        with self.cv:
            if stamp(msg) > 0 and (self.rgb is None or stamp(msg) > stamp(self.rgb)):
                self.rgb = msg
                self.cv.notify()

    def pose(self):
        return self.latest

    def stable_landing(self):
        # Require approximately level, sustained support before accepting stop.
        with self.cv:
            history = tuple(self.poses)
        if len(history) < 3:
            return False
        latest, center, _ = history[-1]
        recent = [(t, p, q) for t, p, q in history if latest-t <= self.sync["landing_window_s"]]
        return (len(recent) >= 3 and latest-recent[0][0] >= self.sync["landing_span_s"] and
                all(np.linalg.norm(p-center) < self.sync["landing_drift"] and
                    quaternion_matrix(q)[2, 2] >= self.sync["landing_vertical"]
                    for _, p, q in recent))

    def sample(self):
        return self.output

    def _packet(self, processed):
        if self.rgb is None or stamp(self.rgb) <= processed:
            return None
        t = stamp(self.rgb)
        info = nearest(self.infos, t, self.sync["info_s"])
        cloud = nearest(self.clouds, t, self.sync["cloud_s"])
        pose = interpolate(self.poses, t, self.sync["pose_s"])
        if (info is None or pose is None or
                (self.require_cloud and (cloud is None or cloud.header.frame_id != self.cloud_frame))):
            return None
        return self.rgb, info, pose, cloud

    def _work(self):
        processed = 0.
        while not rospy.is_shutdown():
            with self.cv:
                packet = self._packet(processed)
                if packet is None:
                    self.cv.wait(.1)
                    continue
            rgb, info, pose, cloud = packet
            processed = stamp(rgb)
            try:
                bgr, K, _ = calibrated(rgb, info, frame=self.camera_frame, expected=self.expected)
                camera = self.camera(*pose)
                points = None
                if cloud is not None:
                    data = xyz(cloud)
                    if not len(data):
                        raise ValueError("Empty cloud")
                    points = data @ self.rotation.T + self.origin
                if stamp(cloud) > self.last_cloud:
                    self.columns.update(points)
                    self.last_cloud = stamp(cloud)
                objects = self.vision.update(processed, bgr, K, camera)
                obstacles = list(self.columns.boxes)
                self.output = (processed, bgr, objects, obstacles, stamp(cloud) if cloud else None)
            except (ValueError, TypeError, cv2.error, np.linalg.LinAlgError) as exc:
                rospy.logwarn_throttle(2., "Invalid sensor sample: %s", exc)
