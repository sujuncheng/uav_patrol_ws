"""Downward calibrated camera perception for the V9 indoor patrol field.

No detections are inferred from nominal map positions. Coordinates originate
from image rays and the measured transform at exposure time.
"""
from pathlib import Path

import cv2
import numpy as np

from .parameters import LABELS, TASK_CODES, config as defaults, keys, merge, number, numeric, whole


RING_RADII = np.array([.18, .24, .30])


class GroundPlane:
    """Project between the rectified optical image and a horizontal plane."""
    def __init__(self, field_from_pixel, camera, height):
        self.rays = field_from_pixel
        self.origin = camera
        self.dz = height - camera[2]

    def project(self, pixels):
        uv = np.asarray(pixels, dtype=float).reshape(-1, 2)
        rays = uv @ self.rays[:, :2].T + self.rays[:, 2]
        if self.dz >= 0 or not np.isfinite(rays).all() or np.any(rays[:, 2] >= -1e-5):
            return None
        return self.origin[:2] + rays[:, :2] * (self.dz / rays[:, 2:])

    def crop(self, gray, center, width, side=64):
        # East right, north up. No padding from outside the original image.
        corners = center + .5 * width * np.array([[-1, 1], [1, 1], [1, -1], [-1, -1]])
        directions = np.column_stack((corners - self.origin[:2], np.full(4, self.dz)))
        uvw = directions @ np.linalg.inv(self.rays).T
        if np.any(uvw[:, 2] <= 0):
            return None
        uv = uvw[:, :2] / uvw[:, 2:]
        if np.any(uv < 0) or np.any(uv >= gray.shape[::-1]):
            return None
        dst = np.float32([[0, 0], [1, 0], [1, 1], [0, 1]]) * (side - 1)
        matrix = cv2.getPerspectiveTransform(uv.astype(np.float32), dst)
        return cv2.warpPerspective(gray, matrix, (side, side))


def ring_centers(contours, plane, tuning):
    """Require two different concentric boundaries of the prescribed sizes."""
    candidates = []
    for contour in contours:
        if len(contour) < tuning["min_points"]:
            continue
        p = plane.project(contour[::max(1, len(contour) // 100)])
        if p is None or np.ptp(p, axis=0).max() > tuning["max_span"]:
            continue
        # Fit in field coordinates. Ellipses in a tilted camera become circles.
        design = np.column_stack((2 * p, np.ones(len(p))))
        fit, _, rank, _ = np.linalg.lstsq(design, (p * p).sum(axis=1), rcond=None)
        if rank < 3:
            continue
        center = fit[:2]
        d = np.linalg.norm(p - center, axis=1)
        index = np.argmin(abs(RING_RADII - d.mean()))
        if abs(d.mean() - RING_RADII[index]) > tuning["radius_tolerance"] or d.std() > tuning["fit_std"]:
            continue
        # Reject short arcs that can yield arbitrary fitted circle centers.
        angles = np.arctan2(p[:, 1] - center[1], p[:, 0] - center[0])
        if len(np.unique(np.floor(angles * 6 / np.pi))) >= tuning["min_sectors"]:
            candidates.append((center, index))
    result = []
    for point, _ in candidates:
        group = [(c, i) for c, i in candidates if np.linalg.norm(c - point) < tuning["center_tolerance"]]
        if len({i for _, i in group}) < 2:
            continue
        center = np.median([c for c, _ in group], axis=0)
        if all(np.linalg.norm(center - c) > tuning["merge_distance"] for c in result):
            result.append(center)
    return result


def polar_patch(gray):
    # A rotation of the printed image becomes a cyclic shift of polar rows.
    img = cv2.resize(gray, (64, 64), interpolation=cv2.INTER_AREA)
    img = cv2.GaussianBlur(img, (5, 5), 1.1)
    return cv2.warpPolar(img, (32, 120), (31.5, 31.5), 31, cv2.INTER_LINEAR)


class Templates:
    def __init__(self, folder, gap, contrast):
        self.gap, self.contrast = gap, contrast
        self.library = {}
        if not folder:
            return
        for label in LABELS:
            files = sorted((Path(folder).expanduser() / label).glob("*"))
            for path in files:
                if path.suffix.lower() not in (".jpg", ".png", ".jpeg", ".bmp"):
                    continue
                image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
                if image is None:
                    raise ValueError("Cannot read template " + str(path))
                patch = polar_patch(image)
                if patch.std() < self.contrast:
                    raise ValueError("Insufficient template contrast in " + str(path))
                self.library.setdefault(label, []).append(patch)
        if not self.library:
            raise ValueError("No labeled images under " + str(folder))

    def match(self, crop, minimum):
        patch = polar_patch(crop)
        if patch.std() < self.contrast:
            return None
        wrapped = np.vstack((patch, patch[:-1]))
        scores = []
        for label, examples in self.library.items():
            corr = max(float(cv2.matchTemplate(wrapped, ref, cv2.TM_CCOEFF_NORMED).max())
                       for ref in examples)
            scores.append((corr, label))
        scores.sort(reverse=True)
        if scores[0][0] < minimum or (len(scores) > 1 and scores[0][0] - scores[1][0] < self.gap):
            return None
        return scores[0]


def decode_yolo(output, labels, threshold, scale, pad, tuning=None):
    """Decode a single raw YOLOv5 or YOLOv8 detection tensor before NMS."""
    if tuning is None:
        tuning = defaults("perception")
    rows = np.asarray(output)
    if rows.ndim != 3 or rows.shape[0] != 1:
        raise ValueError("Expected one batch of raw ONNX detections")
    rows = rows[0]
    n = len(labels)
    if rows.shape[0] == n + 4:  # v8, 1 x (4+C) x N
        rows = rows.T
    if rows.shape[1] not in (n + 4, n + 5):
        raise ValueError("Check ONNX output layout and class count")
    probs = rows[:, -n:]
    if rows.shape[1] == n + 5:  # v5, 1 x N x (5+C)
        probs = probs * rows[:, 4:5]
    classes = np.argmax(probs, axis=1)
    scores = probs.max(axis=1)
    keep = ((scores >= threshold) & (scores <= 1.) & (rows[:, 2:4] > 0).all(axis=1)
            & np.isfinite(rows).all(axis=1))
    if n > 1:
        keep &= scores - np.partition(probs, -2, axis=1)[:, -2] >= tuning["class_gap"]
    selected = np.flatnonzero(keep)
    if selected.size == 0:
        return []
    xy = (rows[keep, :2] - pad) / scale
    wh = rows[keep, 2:4] / scale
    boxes = np.column_stack((xy - wh / 2, wh)).tolist()
    ids = cv2.dnn.NMSBoxes(boxes, scores[keep].tolist(), threshold - 1e-6, tuning["nms_iou"])
    return [(labels[classes[selected[i]]], float(scores[selected[i]]), xy[i])
            for i in np.asarray(ids).reshape(-1)]


class Yolo:
    def __init__(self, config):
        self.config = config
        self.labels = tuple(config["labels"])
        if (not self.labels or len(set(self.labels)) != len(self.labels)
                or set(self.labels) - set(LABELS)):
            raise ValueError("labels must contain unique supported target names")
        self.side = config["input_size"]
        if self.side < 32 or self.side % 32:
            raise ValueError("input_size must be a positive multiple of 32")
        self.net = cv2.dnn.readNetFromONNX(str(Path(config["onnx_path"]).expanduser()))

    def detect(self, frame, threshold):
        h, w = frame.shape[:2]
        scale = self.side / max(h, w)
        nw, nh = round(w * scale), round(h * scale)
        x, y = (self.side - nw) // 2, (self.side - nh) // 2
        square = np.full((self.side, self.side, 3), 114, dtype=np.uint8)
        square[y:y+nh, x:x+nw] = cv2.resize(frame, (nw, nh))
        self.net.setInput(cv2.dnn.blobFromImage(square, 1. / 255, swapRB=True))
        detections = decode_yolo(self.net.forward(), self.labels, threshold, scale, (x, y), self.config)
        return [(k, s, p) for k, s, p in detections if 0 <= p[0] < w and 0 <= p[1] < h]


class Perception:
    """One instance per camera stream. Use rectified intrinsics in pixels."""
    def __init__(self, config):
        if "rings" not in config:
            options = defaults("perception")
            options["plane_z"]["person"] = defaults("field")["person_z"]
            options["aruco_id"] = None
            config = merge(options, config)
        keys(config, """template_dir onnx_path labels confidence input_size class_gap nms_iou
             min_contrast require_rings template_side_m plane_z aruco_dictionary aruco_id rings""".split(),
             "perception")
        self.qr = cv2.QRCodeDetector()
        name = config["aruco_dictionary"]
        if not hasattr(cv2, "aruco"):
            raise RuntimeError("OpenCV with cv2.aruco is required")
        aruco = cv2.aruco
        if not name.startswith("DICT_") or not hasattr(aruco, name):
            raise ValueError("Unknown ArUco dictionary " + name)
        dictionary = aruco.getPredefinedDictionary(getattr(aruco, name))
        self.aruco_id = config.get("aruco_id")
        if self.aruco_id is not None and not 0 <= int(self.aruco_id) < len(dictionary.bytesList):
            raise ValueError("ArUco ID outside dictionary")
        if hasattr(aruco, "ArucoDetector"):
            self.find_markers = aruco.ArucoDetector(dictionary).detectMarkers
        else:
            self.find_markers = lambda gray: aruco.detectMarkers(gray, dictionary)
        self.height = config["plane_z"]
        if set(self.height) != {"static", "person", "aruco", "qr"} or not all(
                np.isfinite(z) and 0 <= z < 4 for z in self.height.values()):
            raise ValueError("Invalid target plane_z in field meters")
        self.minimum = number(config["confidence"], "confidence", 1e-6, 1.)
        self.width = number(config["template_side_m"], "template_side_m", 1e-6, .6)
        self.require_rings = config["require_rings"]
        if type(self.require_rings) is not bool:
            raise ValueError("require_rings 必须是布尔值")
        if not isinstance(config["labels"], list) or set(config["labels"]) - set(LABELS) or (
                len(set(config["labels"])) != len(config["labels"]) or not config["labels"]):
            raise ValueError("请检查 labels 类别和顺序")
        if whole(config["input_size"], "input_size", 32, 8192) % 32:
            raise ValueError("input_size 应为 32 的倍数")
        number(config["nms_iou"], "nms_iou", 0., 1.)
        self.rings = r = numeric(config["rings"], """canny_low canny_high min_points max_span
            min_sectors merge_distance radius_tolerance fit_std center_tolerance match_radius
            conflict_radius""", "rings", minimum=1e-6)
        whole(r["min_points"], "min_points", 3, 10000)
        whole(r["min_sectors"], "min_sectors", 1, 12)
        if r["canny_low"] >= r["canny_high"]:
            raise ValueError("canny_low 必须小于 canny_high")
        self.templates = Templates(config["template_dir"],
                                   number(config["class_gap"], "class_gap", 0., 1.),
                                   number(config["min_contrast"], "min_contrast", 0., 255.))
        self.yolo = Yolo(config) if config.get("onnx_path") else None
        self.target_classes = frozenset(self.templates.library).union(
            self.yolo.labels if self.yolo else ())

    def _targets(self, bgr, gray, planes):
        edges = cv2.Canny(cv2.GaussianBlur(gray, (5, 5), 1), self.rings["canny_low"], self.rings["canny_high"])
        contours = cv2.findContours(edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)[-2]
        layers = {"person" if k == "person" else "static" for k in self.target_classes}
        rings = {key: ring_centers(contours, planes[key], self.rings) for key in sorted(layers)}
        found = []
        if self.yolo:
            for label, score, uv in self.yolo.detect(bgr, self.minimum):
                key = "person" if label == "person" else "static"
                xy = planes[key].project(uv)
                if xy is None:
                    continue
                center = xy[0]
                local = [c for c in rings[key] if np.linalg.norm(center - c) < self.rings["match_radius"]]
                if len(local) == 1:
                    center = local[0]
                elif self.require_rings or local:
                    continue
                found.append((score, label, center))
        if self.templates.library:
            for key, centers in rings.items():
                for center in centers:
                    patch = planes[key].crop(gray, center, self.width)
                    match = self.templates.match(patch, self.minimum) if patch is not None else None
                    if match and (match[1] == "person") == (key == "person"):
                        found.append((*match, center))
        # Reject mutually inconsistent model/template assignments to a target.
        accepted = []
        for score, label, center in sorted(found, reverse=True, key=lambda e: e[0]):
            if any(k != label and np.linalg.norm(c - center) < self.rings["conflict_radius"] for _, k, c in found):
                continue
            if not any(np.linalg.norm(c - center) < self.rings["conflict_radius"] for c in accepted):
                accepted.append(center)
                yield label, score, center

    def update(self, now, bgr, K, field_from_camera):
        """Return fresh observations at image time, with field x,y in meters."""
        K = np.asarray(K, dtype=float)
        tf = np.asarray(field_from_camera, dtype=float)
        if (K.shape != (3, 3) or tf.shape != (4, 4)
                or not np.isfinite(now) or not np.isfinite(K).all() or not np.isfinite(tf).all()
                or min(K[0, 0], K[1, 1]) <= 0 or abs(np.linalg.det(K)) < 1e-9
                or not np.allclose(tf[3], [0., 0., 0., 1.])
                or not np.allclose(tf[:3, :3].T @ tf[:3, :3], np.eye(3), atol=1e-4)
                or np.linalg.det(tf[:3, :3]) <= 0):
            return []
        rays = tf[:3, :3] @ np.linalg.inv(K)
        planes = {k: GroundPlane(rays, tf[:3, 3], z) for k, z in self.height.items()}
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        observations = []

        def emit(kind, point, **data):
            if point is not None and np.all((point >= 0.) & (point <= 5.)):
                observations.append(dict(kind=kind, t=float(now), x=float(point[0]),
                                         y=float(point[1]), **data))

        try:
            text, corners, _ = self.qr.detectAndDecode(gray)
        except (cv2.error, UnicodeError):
            text, corners = "", None
        if text in TASK_CODES and corners is not None:
            xy = planes["qr"].project(corners)
            if xy is not None:
                emit("qr", xy.mean(axis=0), text=text)

        corners, ids, _ = self.find_markers(gray)
        if ids is not None:
            for marker, code in zip(corners, ids.flatten()):
                if self.aruco_id is not None and int(code) != int(self.aruco_id):
                    continue
                xy = planes["aruco"].project(marker)
                if xy is not None:
                    emit("aruco", xy.mean(axis=0), id=int(code))
        if self.target_classes:
            for label, score, center in self._targets(bgr, gray, planes):
                emit(label, center, confidence=score)
        return observations
