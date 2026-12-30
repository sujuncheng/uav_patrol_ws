"""V9 autonomous indoor patrol. Receives measurements, never a test layout."""
from collections import defaultdict, deque
from math import cos, dist, hypot, isfinite, sin, sqrt
from statistics import median

from .planning import Planner
from .perception import TASK_CODES

START = (.45, .70)
QR = (.45, 1.90)
CIRCLES = {"north": (4.30, 4.30), "south": (4.30, .70)}
DOORS = ((1., 1.90), (3.40, 3.10))


class Mission:
    def __init__(self, config):
        field = config.get("field", {})
        self.start = tuple(field.get("start", START))
        self.qr = tuple(field.get("qr", QR))
        self.circles = field.get("circles", CIRCLES)
        self.rail = tuple(field.get("rail_center", (4.30, 2.50)))
        self.walls = field.get("walls")
        self.doors = DOORS
        if self.walls:
            self.doors = [(self.walls[k]["x"], self.walls[k]["door_y"]) for k in ("left", "right")]
        self.liftoff_z = float(config.get("liftoff_z", .08))
        if not .01 <= self.liftoff_z <= .15:
            raise ValueError("Invalid liftoff threshold")
        self.radius = float(config.get("radius", .25))
        self.pad = self.radius + float(config.get("margin", .045))
        self.tracking = float(config.get("tracking_reserve", .075))
        if not 0. <= self.tracking <= .15:
            raise ValueError("Invalid additional tracking reserve")
        self.land_height = float(config.get("land_height", .58))
        self.half = float(config.get("half_height", .12))
        self.z = float(config.get("search_z", 1.15))
        self.delay = float(config.get("servo_latency", .10))
        self.person_z = float(config.get("person_z", .08))
        self.offsets = config.get("release_offsets", {})
        if not (.15 < self.radius <= self.pad < .39 and .03 < self.half < .30 and
                .15 <= self.land_height < self.z and
                .85 <= self.z <= 1.4 and 0 <= self.delay < 1 and 0 <= self.person_z < .5):
            raise ValueError("Invalid patrol geometry or latency")
        for key in ("relay", "fire", "aid"):
            values = self.offsets.get(key, (0., 0.))
            if len(values) != 2 or not all(abs(v) < self.pad for v in values):
                raise ValueError("Invalid release offsets")
        self.task = self.relay = self.circle = self.liftoff = None
        self.state = "TAKEOFF"
        self.fail = ""
        self.entered = 0
        self.last = None
        self.history = defaultdict(lambda: deque(maxlen=20))
        self.path = []
        self.settle = None
        self.sent = set()
        self.extrema = [5., 0.]
        self.scan_index = 0
        self.scan_goal = None
        self.door = 0
        self.poses = deque(maxlen=30)
        self.current = {}
        self.static = {}
        self.focus = None

    def _event(self, event, **fields):
        self.events.append(dict(event=event, time=self.now, **fields))

    def _change(self, state):
        self.state = state
        self.entered = self.now
        self.settle = None
        self.path = []

    def _result(self, goal=None):
        return dict(state=self.state, goal=goal, abort=self.fail, done=self.state == "DONE",
                    land=self.state == "LAND", events=self.events)

    def _abort(self, reason):
        self.fail = reason
        self._change("ABORT")
        self._event("abort", reason=reason)
        return self._result()

    def _at(self, xy, z, tolerance=.045, hold=.12):
        if dist(self.pose[:3], (*xy, z)) > tolerance or self.speed > .085:
            self.settle = None
        elif self.settle is None:
            self.settle = self.now
        else:
            return self.now-self.settle >= hold
        return False

    def _navigate(self, xy, z):
        p = self.pose
        # Avoid switching to a tangent as soon as the shortest leg opens.
        # Retain a safe waypoint if tracking noise consumes the extra reserve.
        if self.wide.clear(p, xy):
            self.path = []
            return self._result((*xy, z, 0.))
        if (not self.path or dist(self.path[-1], xy) > .025 or
                not self.planner.clear(p, self.path[0]) or dist(p[:2], self.path[0]) < .028):
            self.path = self.wide.route(p, xy)
            if not self.path:
                # A narrow but legal approach may be the only way to reach a
                # target. Never relax the configured vehicle radius or margin.
                self.path = self.planner.route(p, xy)
        if not self.path:
            return self._abort("no_safe_path")
        return self._result((*self.path[0], z, 0.))

    def _observe(self, frames):
        # Track in frame time. A slow detector must never create repeated hits.
        self.current = {}
        for det in frames:
            k, x, y, t = (det[key] for key in ("kind", "x", "y", "t"))
            if not (0 <= self.now-t <= .35 and 0 <= x <= 5 and 0 <= y <= 5):
                continue
            if k == "qr":
                if det.get("text") not in TASK_CODES or dist((x, y), self.qr) > .22:
                    continue
            elif k == "aruco":
                if self.circle is None or dist((x, y), self.circle) > .50:
                    continue
            elif k == "person":
                if abs(x-self.rail[0]) > .32 or abs(y-self.rail[1]) > 1.02:
                    continue
            elif k not in ("airport", "port", "parking", "fire") or not self.doors[0][0] < x < self.doors[1][0]:
                continue
            history = self.history[k]
            self.current[k] = det
            if history and t <= history[-1][0]:
                continue
            if history and (t-history[-1][0] > .6 or
                            dist((x, y), history[-1][1:3]) > .24 or
                            det.get("text", det.get("id")) != history[-1][3]):
                history.clear()
            history.append((t, x, y, det.get("text", det.get("id"))))
            if len(history) >= 3 and k in (self.relay, "fire"):
                self.static[k] = tuple(median(h[i] for h in history) for i in (1, 2))

    def _confirmed(self, kind):
        return kind in self.current and len(self.history[kind]) >= 3

    def _door(self):
        x, y = self.doors[self.door]
        before, after = (x-.47, y), (x+.47, y)
        if self.state == "APPROACH":
            if not (self.planner.clear(before, after, crossing=True)
                    and self.planner.route(self.pose, before)):
                self._event("bypass", wall=self.door+1)
                self._change("BYPASS")
            elif self._at(before, .75):
                self._change("CROSS")
            else:
                return self._navigate(before, .75)
        if self.state == "CROSS":
            if (abs(self.pose[1]-y)+self.pad > .5 or abs(self.pose[2]-.75)+self.half > .45
                    or not self.planner.clear(self.pose, after, crossing=True)):
                return self._abort("door_clearance")
            if self.pose[0] < x+.026+self.pad+.035:
                return self._result((*after, .75, 0.))
            self._event("door_pass", wall=self.door+1)
        else:
            # A full wall is solid to the normal route planner, so a bypass
            # goes through the north or south gap at a legal height.
            base = (self.walls[("left", "right")[self.door]]["south_y"]
                    if self.walls else (0., 1.6)[self.door])
            bypass = (x+.47, base+4.14 if base <= .8 else base-.74)
            if not self._at(bypass, self.z):
                return self._navigate(bypass, self.z)
        self._change("SEARCH" if self.door == 0 else "TRACK")
        return self._result((*self.pose[:3], 0.))

    def _release(self, payload, k):
        if payload in self.sent:
            return self._abort("duplicate_release")
        self.sent.add(payload)
        self._event("release", payload=payload, detection=self.current[k], task=self.task)
        self.focus = None
        self._change("MARKER" if payload == "aid" else "SEARCH")
        return self._result((*self.pose[:3], 0.))

    def _aim(self, xy, payload):
        a, b = self.offsets.get(payload, (0., 0.))
        c, s = cos(self.pose[3]), sin(self.pose[3])
        return (xy[0]-a*c+b*s, xy[1]-a*s-b*c)

    def _search(self):
        required = [(k, p) for k, p in ((self.relay, "relay"), ("fire", "fire"))
                    if p not in self.sent]
        if not required:
            self.door = 1
            self._change("APPROACH")
            return self._door()
        if not self.focus:
            choices = [(dist(self.pose[:2], self.static[k]), k, p) for k, p in required
                       if k in self.static and self.planner.route(self.pose, self._aim(self.static[k], p))]
            if choices:
                _, k, payload = min(choices)
                self.focus = (k, payload)
                self.settle = None
        if self.focus:
            k, payload = self.focus
            xy = self._aim(self.static[k], payload)
            if self._at(xy, self.z, .048, .25):
                if self._confirmed(k) and dist(self.pose[:2], self._aim(
                        (self.current[k]["x"], self.current[k]["y"]), payload)) <= .06:
                    return self._release(payload, k)
                if self.now-self.settle > 2.:
                    self.focus = None
                    self.static.pop(k)
                    self.history[k].clear()
                    self.settle = None
            return self._navigate(xy, self.z)
        # Serpentine coverage; skip obstructed search samples and replan
        # from measured position when the observed column map changes.
        if self.scan_goal and (self._at(self.scan_goal, self.z, .08, .28)
                               or not self.planner.clear(self.scan_goal, self.scan_goal)):
            self.scan_goal = self.settle = None
        if not self.scan_goal:
            views = [(x, y) for x, ys in [(1.64, (2., 3.1, 4.3)),
                                          (2.68, (4.3, 3.1, 2., .72)), (1.68, (.72,))]
                     for y in ys]
            for _ in views:
                a, b = views[self.scan_index % len(views)]
                self.scan_index += 1
                # Camera views are movable. Choose a point beyond the
                # additional reserve before considering a tighter view.
                offsets = ((0, 0), (.38, 0), (-.38, 0), (.54, 0), (-.54, 0),
                           (0, .46), (0, -.46), (0, .59), (0, -.59),
                           (.40, .34), (-.40, -.34), (.40, -.34), (-.40, .34))
                left, right = self.doors[0][0], self.doors[1][0]
                a = left+(a-1.)*(right-left)/2.4
                candidates = [(a+dx, b+dy) for dx, dy in offsets if left+.34 < a+dx < right-.34]
                candidates.sort(key=lambda q: not self.wide.clear(q, q))
                for q in candidates:
                    if self.planner.route(self.pose, q):
                        self.scan_goal = q
                        break
                if self.scan_goal:
                    break
        if not self.scan_goal:
            return self._abort("search_blocked")
        return self._navigate(self.scan_goal, self.z)

    def _track(self):
        aim = self.rail
        recent = [d for d in self.history["person"] if self.now-d[0] < .85]
        prediction = None
        if self._confirmed("person") and len(recent) >= 4 and recent[-1][0]-recent[0][0] > .22:
            # Robust constant-velocity fit over a short window. Reject a reversal
            # until the new direction is observable, and include the camera delay.
            slopes = [(b[2]-a[2])/(b[0]-a[0]) for a in recent for b in recent if b[0]-a[0] > .12]
            vy = median(slopes)
            fall = sqrt(2*max(0., self.pose[2]-self.person_z)/9.81)
            future = self.now + self.delay + fall
            center = median(d[2]+vy*(future-d[0]) for d in recent)
            if max(abs(d[2]+vy*(future-d[0])-center) for d in recent) < .04:
                prediction = (median(d[1] for d in recent), center)
                # Intercept across the middle of the rail rather than chasing.
                # For a resting target, center directly above it.
                if abs(vy) < .045:
                    aim = prediction
                else:
                    self.extrema[0] = min(self.extrema[0], recent[-1][2])
                    self.extrema[1] = max(self.extrema[1], recent[-1][2])
                    mid = self.rail[1] if self.now-self.entered < 14. else sum(self.extrema)/2
                    aim = (prediction[0], mid)
        goal = self._aim(aim, "aid")
        if prediction and self._at(goal, self.z, .06, .12):
            if dist(self.pose[:2], self._aim(prediction, "aid")) <= .075:
                return self._release("aid", "person")
        return self._navigate(goal, self.z)

    def tick(self, now, pose, frames, columns):
        self.events = []
        self.now, self.pose = now, tuple(pose)
        if self.state in ("DONE", "ABORT"):
            return self._result()
        if not isfinite(now) or now < 0 or (self.last is not None and now < self.last):
            return self._abort("invalid_clock")
        self.last = now
        x, y, z, yaw = self.pose
        if not (0 <= x <= 5 and 0 <= y <= 5 and -.12 <= z <= 4 and isfinite(yaw)):
            return self._abort("geofence")
        if self.liftoff is None:
            if now > 30 or dist(self.start, (x, y)) > .19:
                return self._abort("takeoff_timeout_or_origin")
            if z >= self.liftoff_z:
                self.liftoff = now
                self._event("takeoff")
        elif now-self.liftoff > 300:
            return self._abort("patrol_timeout")
        self.poses.append((now, pose[:3]))
        while len(self.poses) > 2 and now-self.poses[1][0] > .22:
            self.poses.popleft()
        self.speed = dist(self.poses[0][1], pose[:3])/max(.01, now-self.poses[0][0])
        self.planner = Planner(columns, self.pad, walls=self.walls)
        self.wide = Planner(columns, self.pad, self.tracking, self.walls) if self.tracking else self.planner
        self._observe(frames)
        if self.state == "LAND":
            if dist(self.circle, (x, y)) > .5:
                return self._abort("landing_outside_circle")
            if z <= .05:
                self._change("DONE")
                self._event("touchdown")
            return self._result()
        if self.state != "TAKEOFF" and z < .05:
            return self._abort("unexpected_touchdown")
        if self.state == "TAKEOFF":
            if z < self.z-.055:
                return self._result((*self.start, self.z, 0.))
            self._change("QR")
        if self.state == "QR":
            if self._confirmed("qr") and self._at(self.qr, self.z, .085):
                qr = self.current["qr"]
                self.task = qr["text"]
                self.relay, direction = self.task.split(" ")
                self.circle = self.circles[direction]
                self._event("task_code", detection=qr, task=self.task)
                self._change("APPROACH")
            elif now-self.entered > 22.:
                return self._abort("qr_unconfirmed")
            else:
                return self._navigate(self.qr, self.z)
        if self.state in ("APPROACH", "CROSS", "BYPASS"):
            return self._door()
        if self.state == "SEARCH":
            return self._search()
        if self.state == "TRACK":
            return self._track()
        if self.state == "MARKER":
            if self._confirmed("aruco") and self._at(self.circle, self.z, .07, .25):
                self._event("landing_marker", detection=self.current["aruco"], task=self.task)
                self._change("DESCEND")
            else:
                return self._navigate(self.circle, self.z)
        if self._at(self.circle, self.land_height, .045, .40):
            self._change("LAND")
            self._event("request_land")
            return self._result()
        return self._navigate(self.circle, self.land_height)
