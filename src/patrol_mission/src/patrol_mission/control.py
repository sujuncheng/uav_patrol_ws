"""Pure, bounded velocity guidance and mission log helpers."""
from math import atan2, cos, hypot, isfinite, sin
from collections import deque
import json
import os
from pathlib import Path

import cv2

from .parameters import config, numeric


class Guidance:
    def __init__(self, cfg):
        if "speed_window_s" not in cfg:
            cfg = {**config("mission")["guidance"], **cfg}
        numeric(cfg, """position_gain horizontal_damping horizontal_limit vertical_limit yaw_rate_limit
                speed_window_s min_span_s""", "guidance")
        self.history = deque()
        self.window, self.span = cfg["speed_window_s"], cfg["min_span_s"]
        self.damping = cfg["horizontal_damping"]
        if not (0 <= self.damping <= 2. and 0 < self.span < self.window <= 2.):
            raise ValueError("Invalid velocity damping or observation window")
        self.k = cfg["position_gain"]
        self.v = cfg["horizontal_limit"]
        self.vz = cfg["vertical_limit"]
        self.yaw_rate = cfg["yaw_rate_limit"]
        if not (0. < self.k <= 4 and 0 < self.v <= 2.5 and 0 < self.vz <= .8
                and 0 < self.yaw_rate <= 2.):
            raise ValueError("Invalid velocity guidance limits")

    def observe(self, stamp, pose):
        if not self.history or stamp > self.history[-1][0]:
            self.history.append((stamp, pose[0], pose[1]))
        while len(self.history) > 1 and stamp-self.history[0][0] > self.window:
            self.history.popleft()

    def velocity(self, pose, goal):
        if goal is None:
            return (0., 0., 0., 0.)
        x, y, z, angle = goal
        ceiling = 4.
        if (not all(isfinite(a) for a in (*pose, *goal)) or not
                (0 < x < 5 and 0 < y < 5 and 0 < z <= ceiling)):
            raise ValueError("Invalid field setpoint")
        dx, dy, dz, da = (b-a for a, b in zip(pose, goal))
        # Derivative on measured XY avoids a derivative kick at each new goal.
        vx, vy = self.k*dx, self.k*dy
        if self.history:
            a, b = self.history[0], self.history[-1]
            dt = b[0]-a[0]
            if dt > self.span:
                vx -= self.damping*(b[1]-a[1])/dt
                vy -= self.damping*(b[2]-a[2])/dt
        scale = min(1., self.v/max(hypot(vx, vy), 1e-9))
        w = atan2(sin(da), cos(da))*self.k
        return (vx*scale, vy*scale, max(-self.vz, min(self.vz, self.k*dz)),
                max(-self.yaw_rate, min(self.yaw_rate, w)))


class Journal:
    """One empty directory per attempt. Persist recognition before any release."""
    def __init__(self, directory):
        self.dir = Path(directory).expanduser()
        self.dir.mkdir(parents=True, exist_ok=True)
        self.events = (self.dir/"events.jsonl").open("x", encoding="utf-8", buffering=1)
        self.samples = (self.dir/"flight.jsonl").open("x", encoding="utf-8", buffering=1)
        self.count = 0

    def sample(self, **fields):
        self.samples.write(json.dumps(fields, allow_nan=False)+"\n")

    def log(self, event, **fields):
        record = dict(event=event, **fields)
        self.events.write(json.dumps(record, allow_nan=False, ensure_ascii=False)+"\n")
        os.fsync(self.events.fileno())
        return record

    def evidence(self, entry, bgr, image_stamp):
        detection = entry["detection"]
        if abs(detection["t"]-image_stamp) > 1e-5 or bgr is None:
            raise ValueError("Evidence frame does not match detection")
        self.count += 1
        name = "{:02d}_{}.png".format(self.count, detection["kind"])
        ok, encoded = cv2.imencode(".png", bgr, [cv2.IMWRITE_PNG_COMPRESSION, 1])
        if not ok:
            raise OSError("Image encoding failed")
        with (self.dir/name).open("xb") as stream:
            stream.write(encoded)
            stream.flush()
            os.fsync(stream.fileno())
        event = dict(entry, image=name)
        if event["event"] == "release":
            event["event"] = "identified"
        self.log(**event)

    def finish(self, **summary):
        self.log("result", **summary)
        with (self.dir/"result.json").open("x", encoding="utf-8") as fp:
            json.dump(summary, fp, allow_nan=False, ensure_ascii=False, indent=2)
        self.samples.close()
        self.events.close()
