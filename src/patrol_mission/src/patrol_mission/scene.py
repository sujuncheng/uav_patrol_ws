"""Local test fixture. Never import this module from the flight stack.

The camera renders printed floor graphics and a moving target on a raised
plane. Point samples of the solid obstacles are a separate simulated sensor.
"""
import math
from pathlib import Path

import cv2
import numpy as np

from .perception import LABELS
from . import arena
from .parameters import config, number, whole


PPM = 400  # texture pixels per meter
FLOOR = (225, 235, 240)


def _pix(x, y):
    return round(PPM * x), round(PPM * (5. - y))


def _texture(index):
    # Local training symbols. The same patches are used in Gazebo and in the sensor.
    patch = np.full((144, 144, 3), 249, np.uint8)
    ink = (69, 46, 15)

    def shape(points, color=ink):
        cv2.fillPoly(patch, [np.array(points, np.int32)], color, cv2.LINE_AA)

    if index == 0:  # aircraft
        shape([(72, 16), (80, 34), (80, 53), (123, 79), (123, 90), (79, 77),
               (78, 102), (95, 115), (95, 122), (72, 116), (49, 122), (49, 115),
               (66, 102), (65, 77), (21, 90), (21, 79), (64, 53), (64, 34)])
    elif index == 1:  # ship
        cv2.rectangle(patch, (46, 42), (98, 65), ink, 7)
        cv2.rectangle(patch, (62, 24), (82, 38), ink, -1)
        shape([(18, 71), (72, 56), (126, 71), (111, 101), (33, 101)])
        cv2.line(patch, (37, 113), (107, 113), ink, 6)
    elif index == 2:
        cv2.rectangle(patch, (29, 29), (115, 115), ink, -1)
        cv2.putText(patch, "P", (48, 100), cv2.FONT_HERSHEY_DUPLEX, 2.6, (255, 255, 255), 6)
    elif index == 3:
        shape([(60, 16), (93, 38), (111, 73), (108, 99), (92, 118), (72, 125),
               (49, 117), (34, 99), (31, 73), (47, 48), (51, 73), (66, 48)], (8, 53, 215))
        shape([(75, 65), (91, 96), (87, 111), (74, 122), (54, 104)], (49, 203, 255))
    else:
        cv2.circle(patch, (72, 46), 20, ink, -1, cv2.LINE_AA)
        cv2.ellipse(patch, (72, 100), (36, 25), 0, 180, 360, ink, -1, cv2.LINE_AA)
        cv2.rectangle(patch, (36, 100), (108, 112), ink, -1)
    return patch


def _target(patch):
    board = np.full((256, 256, 3), FLOOR, dtype=np.uint8)
    for radius, color in ((120, (144, 149, 36)), (96, (185, 180, 164)), (72, (255, 255, 255))):
        cv2.circle(board, (128, 128), radius, color, -1)
    mask = np.zeros((144, 144), np.uint8)
    cv2.circle(mask, (72, 72), 71, 255, -1)
    cv2.copyTo(patch, mask, board[56:200, 56:200])
    return board


def _place(canvas, center, patch):
    x, y = _pix(*center)
    r = len(patch) // 2
    # A target's square texture has a 20 mm margin outside the circular print.
    a, b = max(r-x, 0), max(r-y, 0)
    c, d = min(2*r, canvas.shape[1]-x+r), min(2*r, canvas.shape[0]-y+r)
    canvas[y-r+b:y-r+d, x-r+a:x-r+c] = patch[b:d, a:c]


def _cloud(pillars, walls):
    """Sample 5 cm surface grids on trusses and both sides of each wall."""
    parts = []
    edge = np.linspace(-.1, .1, 5)
    levels = np.linspace(.05, 1.8, 36)
    for x, y in pillars:
        for a in (-.1, .1):
            parts.extend((x + a, y + b, z) for b in edge for z in levels)
            parts.extend((x + b, y + a, z) for b in edge[1:-1] for z in levels)
    for w in walls.values():
        x, y0, yc = w["x"], w["south_y"], w["door_y"]
        for y in np.linspace(y0, y0 + 3.4, 69):
            for z in np.linspace(.05, 1.5, 30):
                if abs(y - yc) < .50 - 1e-6 and .25 < z < 1.25:
                    continue
                for dx in (-.026, .026):
                    parts.append((x + dx, y, z))
    return np.array(parts, dtype=np.float32)


def board_prints(plan):
    """Static world decals need no synthetic sensors, detector or template files."""
    qr = np.pad(cv2.QRCodeEncoder_create().encode(plan["task"]), 2, constant_values=255)
    qr = cv2.resize(qr, (240, 240), interpolation=cv2.INTER_NEAREST)
    prints = {"task_qr": cv2.cvtColor(qr, cv2.COLOR_GRAY2BGR)}
    aruco = cv2.aruco
    draw = (aruco.generateImageMarker if hasattr(aruco, "generateImageMarker")
            else aruco.drawMarker)
    name = plan.get("aruco_dictionary") or config("perception")["aruco_dictionary"]
    if not name.startswith("DICT_") or not hasattr(aruco, name):
        raise ValueError("Unknown ArUco dictionary " + name)
    dictionary = aruco.getPredefinedDictionary(getattr(aruco, name))
    whole(plan["aruco_id"], "aruco_id", 0, len(dictionary.bytesList)-1)
    marker = draw(dictionary, plan["aruco_id"], 120)
    marker = cv2.cvtColor(np.pad(marker, 20, constant_values=255), cv2.COLOR_GRAY2BGR)
    prints["aruco"] = marker
    return prints


class Scene:
    """Reproducible graphics and obstacles for an isolated local test run."""
    def __init__(self, template_dir=None, task=None, seed=None, *, plan=None):
        self.plan = plan if plan is not None else arena.load(task=task, seed=seed)[0]
        plan = self.plan
        public = plan["public"]
        camera = plan.get("camera") or config("simulator")["camera"]
        self.size = w, h = tuple(whole(camera[k], k, 32, 8192) for k in ("width", "height"))
        f = number(camera["focal_px"], "focal_px", 1., 20000.)
        self.K = np.array([[f, 0., (w-1)/2], [0., f, (h-1)/2], [0., 0., 1.]])
        if not hasattr(cv2, "QRCodeEncoder_create"):
            raise RuntimeError("Synthetic scene needs OpenCV QRCodeEncoder_create")
        if template_dir is not None:
            folder = Path(template_dir).expanduser()
            folder.mkdir(parents=True, exist_ok=True)
            if any(folder.iterdir()):
                raise ValueError("Use an empty temporary template directory")
        self.pillars = np.asarray(plan["pillars"])
        self._points = _cloud(self.pillars, public["walls"])
        self._static = {k: tuple(v) for k, v in plan["targets"].items()}
        self._floor = np.full((5 * PPM, 5 * PPM, 3), FLOOR, dtype=np.uint8)
        hx, hy = _pix(*public["start"])
        cv2.circle(self._floor, (hx, hy), 120, (151, 83, 22), -1)
        cv2.putText(self._floor, "H", (hx-54, hy+55), cv2.FONT_HERSHEY_DUPLEX, 5,
                    (255, 255, 255), 12)
        rx, ry = public["rail_center"]
        for x in (rx-.22, rx+.22):
            cv2.line(self._floor, _pix(x, ry-.75), _pix(x, ry+.75), (100, 110, 120), 8)
        self.prints = board_prints(plan)
        _place(self._floor, public["qr"], self.prints["task_qr"])
        marker = self.prints["aruco"]
        for name, center in public["circles"].items():
            for a in range(0, 360, 15):
                cv2.ellipse(self._floor, _pix(*center), (200, 200), 0, a, a+9, (92, 100, 0), 5)
            _place(self._floor, plan["markers"][name], marker)
        for index, label in enumerate(LABELS):
            patch = _texture(index)
            if template_dir is not None:
                (folder / label).mkdir()
                if not cv2.imwrite(str(folder / label / "synthetic.png"), patch):
                    raise OSError("Cannot write synthetic template images")
            self.prints[label] = _target(patch)
            if label == "person":
                self._person = self.prints[label]
            else:
                _place(self._floor, self._static[label], self.prints[label])

    def targets(self, t):
        return dict(self._static, person=arena.person(self.plan, t))

    def cloud(self):
        return self._points.copy()

    def render(self, t, pose):
        """Return BGR and rectified intrinsics at (east,north,up,yaw)."""
        x, y, z, yaw = pose
        K = self.K
        image = np.full((self.size[1], self.size[0], 3), 110, dtype=np.uint8)
        if z < .03:
            return image, K.copy()
        # Pixel right = -body Y, down = -body X and forward = -body Z.
        # Express image-to-texture affine maps in pixels to avoid resampling
        # the entire floor each frame. Overlay the high plane only if visible.
        c, s = math.cos(yaw), math.sin(yaw)
        directions = np.array([[s, -c], [c, s]])
        for texture, center, height in ((self._floor, (0., 5.), 0.),
                                        (self._person, self.targets(t)["person"], self.plan["person_z"])):
            if z <= height:
                continue
            origin = np.array([x - center[0], center[1] - y]) * PPM
            if height:
                origin += 128
            affine = directions * ((z - height) * PPM / K[0, 0])
            shift = origin - affine @ K[:2, 2]
            cv2.warpAffine(texture, np.column_stack((affine, shift)), self.size, dst=image,
                           flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP,
                           borderMode=cv2.BORDER_TRANSPARENT)
        return image, K.copy()
