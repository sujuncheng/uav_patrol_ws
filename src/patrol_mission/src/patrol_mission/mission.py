"""V9 autonomous indoor patrol. Receives measurements, never a test layout."""
from collections import defaultdict, deque
from math import cos, dist, isfinite, sin, sqrt
from statistics import median

from .parameters import (TASK_CODES, config as defaults, keys, merge, number, numeric,
                         public_parameters, qr_heading, simulated, whole, xy)
from .planning import Planner
from .payload import ROLES


def _settings(config):
    # Partial dictionaries are useful to offline callers. ROS supplies a complete snapshot.
    if "search" not in config:
        options = simulated(public_parameters(), defaults("simulator"), ".")["mission"]
        config = merge(options, config)
    keys(config, """field person_z radius half_height servo_latency release_offsets liftoff_z
        land_height margin tracking_reserve search_z search route observation settle tracking""".split(),
        "mission")
    return config


class FlightGeometry:
    """Shared airframe envelope, surveyed field, survey pattern and release offsets."""
    def __init__(self, cfg):
        field = cfg["field"]
        self.start, self.qr = tuple(field["start"]), tuple(field["qr"])
        self.heading = qr_heading(field)
        self.circles = field["circles"]
        self.rail = tuple(field["rail_center"])
        self.walls = field["walls"]
        self.doors = [(self.walls[k]["x"], self.walls[k]["door_y"]) for k in ("left", "right")]
        self.liftoff_z = number(cfg["liftoff_z"], "liftoff_z", .01, .15)
        self.radius = number(cfg["radius"], "radius", .151, .389)
        self.pad = self.radius + number(cfg["margin"], "margin", 0., .24)
        self.tracking = number(cfg["tracking_reserve"], "tracking_reserve", 0., .15)
        self.half = number(cfg["half_height"], "half_height", .031, .299)
        self.z = number(cfg["search_z"], "search_z", .85, 1.4)
        self.land_height = number(cfg["land_height"], "land_height", .15, self.z)
        self.delays = keys(cfg["servo_latency"], ROLES, "servo_latency")
        for role, delay in self.delays.items():
            number(delay, "servo_latency."+role, 0., .999)
        self.person_z = number(cfg["person_z"], "person_z", .0, .499)
        if self.pad >= .39 or self.land_height >= self.z:
            raise ValueError("请检查机体净空和降落高度")
        self.offsets = keys(cfg["release_offsets"], ROLES, "release_offsets")
        for name, values in self.offsets.items():
            if (not isinstance(values, (tuple, list)) or len(values) != 3 or
                    not all(isfinite(v) and abs(v) < self.pad for v in values[:2]) or
                    not isfinite(values[2]) or abs(values[2]) >= self.z-self.person_z):
                raise ValueError("请检查投放口 FLU 位置 " + name)
        self.search = keys(cfg["search"],
                           "reference_walls_x points offsets wall_clearance tolerance hold_s".split(), "search")
        for key in ("points", "offsets"):
            if not isinstance(self.search[key], list) or not self.search[key]:
                raise ValueError("search." + key + " 不能为空")
        self.views = [xy(point, "search.points", 0.) for point in self.search["points"]]
        if self.search["reference_walls_x"] is not None:
            west, east = xy(self.search["reference_walls_x"], "reference_walls_x", 0.)
            if west >= east:
                raise ValueError("reference_walls_x 应按照先西后东的顺序填写")
            left, right = self.doors[0][0], self.doors[1][0]
            self.views = [(left+(x-west)*(right-left)/(east-west), y) for x, y in self.views]
        for point in self.search["offsets"]:
            if not isinstance(point, list) or len(point) != 2:
                raise ValueError("search.offsets 应为 [dx, dy] 列表")
            for value in point:
                number(value, "search.offsets", -5., 5.)
        for key in ("wall_clearance", "tolerance", "hold_s"):
            number(self.search[key], "search."+key, 0., 5.)
        self.route_cfg = cfg["route"]
        self.bypass = self.route_cfg["bypass_allowed"]
        if type(self.bypass) is not bool:
            raise ValueError("bypass_allowed 应为布尔值")
        numeric({k: v for k, v in self.route_cfg.items() if k != "bypass_allowed"},
                """corner_clearance replan_distance waypoint_tolerance door_z
                door_standoff door_exit_margin bypass_clearance""", "route")
        self.door_z = self.route_cfg["door_z"]
        if (abs(self.door_z-.75)+self.half > .45 or
                self.route_cfg["door_standoff"] <= self.pad+.026+self.route_cfg["door_exit_margin"]):
            raise ValueError("门洞高度或进出门距离不足")
        number(self.route_cfg["corner_clearance"], "corner_clearance", .001, 2.)
        self.stop = numeric(cfg["settle"], """tolerance hold_s speed speed_window_s start_radius
                            climb_tolerance qr_tolerance static_tolerance static_hold_s static_release_radius
                            reacquire_s marker_tolerance marker_hold_s landing_hold_s touchdown_z""", "settle")
        number(self.stop["touchdown_z"], "touchdown_z", .001, self.land_height)
        number(self.stop["speed_window_s"], "speed_window_s", .01, 5.)
        number(self.stop["start_radius"], "start_radius", .001, .30)

    def release_offset(self, payload, yaw):
        """Rotate one body FLU outlet into field ENU using planned or measured yaw."""
        a, b, z = self.offsets[payload]
        c, s = cos(yaw), sin(yaw)
        return c*a-s*b, s*a+c*b, z


class Mission(FlightGeometry):
    def __init__(self, config):
        cfg = _settings(config)
        super().__init__(cfg)
        self.obs = numeric(cfg["observation"], """history_frames confirm_frames max_age_s gap_s max_jump qr_radius
                           qr_timeout_s rail_half_width rail_half_length""", "observation")
        self.track = numeric(cfg["tracking"], """window_s min_frames min_span_s slope_interval_s fit_tolerance
                             stationary_speed center_wait_s tolerance hold_s release_radius""", "tracking")
        whole(self.obs["history_frames"], "history_frames", 2, 1000)
        whole(self.obs["confirm_frames"], "confirm_frames", 2, 100)
        whole(self.track["min_frames"], "min_frames", 2, 100)
        if not 0 < self.track["slope_interval_s"] < self.track["min_span_s"] < self.track["window_s"]:
            raise ValueError("动态靶采样间隔应小于最小跨度，最小跨度应小于历史窗口")
        for value in (self.track["release_radius"], self.stop["static_release_radius"]):
            number(value, "release_radius", .001, .30)
        self.task = self.relay = self.circle = self.liftoff = None
        self.state = "TAKEOFF"
        self.fail = ""
        self.entered = 0
        self.last = None
        size = max(self.obs["history_frames"], self.obs["confirm_frames"], self.track["min_frames"])
        self.history = defaultdict(lambda: deque(maxlen=size))
        self.path = []
        self.settle = None
        self.sent = set()
        self.extrema = [5., 0.]
        self.scan_index = 0
        self.scan_goal = None
        self.door = 0
        self.poses = deque()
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

    def _result(self, xyz=None):
        goal = (*xyz, self.heading) if xyz is not None else None
        return dict(state=self.state, goal=goal, abort=self.fail, done=self.state == "DONE",
                    land=self.state == "LAND", events=self.events)

    def _abort(self, reason):
        self.fail = reason
        self._change("ABORT")
        self._event("abort", reason=reason)
        return self._result()

    def _at(self, xy, z, tolerance=None, hold=None):
        tolerance = self.stop["tolerance"] if tolerance is None else tolerance
        hold = self.stop["hold_s"] if hold is None else hold
        if dist(self.pose[:3], (*xy, z)) > tolerance or self.speed > self.stop["speed"]:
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
            return self._result((*xy, z))
        if (not self.path or dist(self.path[-1], xy) > self.route_cfg["replan_distance"] or
                not self.planner.clear(p, self.path[0]) or dist(p[:2], self.path[0]) < self.route_cfg["waypoint_tolerance"]):
            self.path = self.wide.route(p, xy)
            if not self.path:
                # A narrow but legal approach may be the only way to reach a
                # target. Never relax the configured vehicle radius or margin.
                self.path = self.planner.route(p, xy)
        if not self.path:
            return self._abort("no_safe_path")
        return self._result((*self.path[0], z))

    def _observe(self, frames):
        # Track in frame time. A slow detector must never create repeated hits.
        self.current = {}
        for det in frames:
            k, x, y, t = (det[key] for key in ("kind", "x", "y", "t"))
            if not (0 <= self.now-t <= self.obs["max_age_s"] and 0 <= x <= 5 and 0 <= y <= 5):
                continue
            if k == "qr":
                if det.get("text") not in TASK_CODES or dist((x, y), self.qr) > self.obs["qr_radius"]:
                    continue
            elif k == "aruco":
                if self.circle is None or dist((x, y), self.circle) > .50:
                    continue
            elif k == "person":
                if (abs(x-self.rail[0]) > self.obs["rail_half_width"] or
                        abs(y-self.rail[1]) > self.obs["rail_half_length"]):
                    continue
            elif k not in ("airport", "port", "parking", "fire") or not self.doors[0][0] < x < self.doors[1][0]:
                continue
            history = self.history[k]
            self.current[k] = det
            if history and t <= history[-1][0]:
                continue
            if history and (t-history[-1][0] > self.obs["gap_s"] or
                            dist((x, y), history[-1][1:3]) > self.obs["max_jump"] or
                            det.get("text", det.get("id")) != history[-1][3]):
                history.clear()
            history.append((t, x, y, det.get("text", det.get("id"))))
            if len(history) >= self.obs["confirm_frames"] and k in (self.relay, "fire"):
                self.static[k] = tuple(median(h[i] for h in history) for i in (1, 2))

    def _confirmed(self, kind):
        return kind in self.current and len(self.history[kind]) >= self.obs["confirm_frames"]

    def _door(self):
        x, y = self.doors[self.door]
        standoff = self.route_cfg["door_standoff"]
        before, after = (x-standoff, y), (x+standoff, y)
        if self.state == "APPROACH":
            if not (self.planner.clear(before, after, crossing=True)
                    and self.planner.route(self.pose, before)):
                if not self.bypass:
                    return self._abort("door_blocked")
                self._event("bypass", wall=self.door+1)
                self._change("BYPASS")
            elif self._at(before, self.door_z):
                self._change("CROSS")
            else:
                return self._navigate(before, self.door_z)
        if self.state == "CROSS":
            if (abs(self.pose[1]-y)+self.pad > .5 or abs(self.pose[2]-.75)+self.half > .45
                    or not self.planner.clear(self.pose, after, crossing=True)):
                return self._abort("door_clearance")
            if self.pose[0] < x+.026+self.pad+self.route_cfg["door_exit_margin"]:
                return self._result((*after, self.door_z))
            self._event("door_pass", wall=self.door+1)
        else:
            # A full wall is solid to the normal route planner, so a bypass
            # goes through the north or south gap at a legal height.
            base = self.walls[("left", "right")[self.door]]["south_y"]
            clearance = self.route_cfg["bypass_clearance"]
            bypass = (x+standoff, base+3.40+clearance if base <= .8 else base-clearance)
            if not self._at(bypass, self.z):
                return self._navigate(bypass, self.z)
        self._change("SEARCH" if self.door == 0 else "TRACK")
        return self._result(self.pose[:3])

    def _release(self, payload, k):
        if payload in self.sent:
            return self._abort("duplicate_release")
        self.sent.add(payload)
        self._event("release", payload=payload, detection=self.current[k], task=self.task)
        self.focus = None
        self._change("MARKER" if payload == "aid" else "SEARCH")
        return self._result(self.pose[:3])

    def _aim(self, xy, payload):
        dx, dy, _ = self.release_offset(payload, self.pose[3])
        return (xy[0]-dx, xy[1]-dy)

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
            if self._at(xy, self.z, self.stop["static_tolerance"], self.stop["static_hold_s"]):
                if self._confirmed(k) and dist(self.pose[:2], self._aim(
                        (self.current[k]["x"], self.current[k]["y"]), payload)) <= self.stop["static_release_radius"]:
                    return self._release(payload, k)
                if self.now-self.settle > self.stop["reacquire_s"]:
                    self.focus = None
                    self.static.pop(k)
                    self.history[k].clear()
                    self.settle = None
            return self._navigate(xy, self.z)
        # Serpentine coverage; skip obstructed search samples and replan
        # from measured position when the observed column map changes.
        if self.scan_goal and (self._at(self.scan_goal, self.z, self.search["tolerance"], self.search["hold_s"])
                               or not self.planner.clear(self.scan_goal, self.scan_goal)):
            self.scan_goal = self.settle = None
        if not self.scan_goal:
            views = self.views
            for _ in views:
                a, b = views[self.scan_index % len(views)]
                self.scan_index += 1
                # Camera views are movable. Choose a point beyond the
                # additional reserve before considering a tighter view.
                left, right = self.doors[0][0], self.doors[1][0]
                gap = self.search["wall_clearance"]
                candidates = [(a+dx, b+dy) for dx, dy in self.search["offsets"]
                              if left+gap < a+dx < right-gap]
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
        recent = [d for d in self.history["person"] if self.now-d[0] < self.track["window_s"]]
        prediction = None
        if (self._confirmed("person") and len(recent) >= self.track["min_frames"] and
                recent[-1][0]-recent[0][0] > self.track["min_span_s"]):
            # Robust constant-velocity fit over a short window. Reject a reversal
            # until the new direction is observable, and include the camera delay.
            slopes = [(b[2]-a[2])/(b[0]-a[0]) for a in recent for b in recent
                      if b[0]-a[0] > self.track["slope_interval_s"]]
            vy = median(slopes)
            fall = sqrt(2*max(0., self.pose[2]+self.offsets["aid"][2]-self.person_z)/9.81)
            future = self.now + self.delays["aid"] + fall
            center = median(d[2]+vy*(future-d[0]) for d in recent)
            if max(abs(d[2]+vy*(future-d[0])-center) for d in recent) < self.track["fit_tolerance"]:
                prediction = (median(d[1] for d in recent), center)
                # Intercept across the middle of the rail rather than chasing.
                # For a resting target, center directly above it.
                if abs(vy) < self.track["stationary_speed"]:
                    aim = prediction
                else:
                    self.extrema[0] = min(self.extrema[0], recent[-1][2])
                    self.extrema[1] = max(self.extrema[1], recent[-1][2])
                    mid = self.rail[1] if self.now-self.entered < self.track["center_wait_s"] else sum(self.extrema)/2
                    aim = (prediction[0], mid)
        goal = self._aim(aim, "aid")
        if prediction and self._at(goal, self.z, self.track["tolerance"], self.track["hold_s"]):
            if dist(self.pose[:2], self._aim(prediction, "aid")) <= self.track["release_radius"]:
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
            if now > 30 or dist(self.start, (x, y)) > self.stop["start_radius"]:
                return self._abort("takeoff_timeout_or_origin")
            if z >= self.liftoff_z:
                self.liftoff = now
                self._event("takeoff")
        elif now-self.liftoff > 300:
            return self._abort("patrol_timeout")
        self.poses.append((now, pose[:3]))
        while len(self.poses) > 2 and now-self.poses[1][0] > self.stop["speed_window_s"]:
            self.poses.popleft()
        self.speed = dist(self.poses[0][1], pose[:3])/max(.01, now-self.poses[0][0])
        corner = self.route_cfg["corner_clearance"]
        self.planner = Planner(columns, self.pad, walls=self.walls, corner=corner)
        self.wide = Planner(columns, self.pad, self.tracking, self.walls, corner) if self.tracking else self.planner
        self._observe(frames)
        if self.state == "LAND":
            if dist(self.circle, (x, y)) > .5:
                return self._abort("landing_outside_circle")
            if z <= self.stop["touchdown_z"]:
                self._change("DONE")
                self._event("touchdown")
            return self._result()
        if self.state != "TAKEOFF" and z < self.stop["touchdown_z"]:
            return self._abort("unexpected_touchdown")
        if self.state == "TAKEOFF":
            if z < self.z-self.stop["climb_tolerance"]:
                return self._result((*self.start, self.z))
            self._change("QR")
        if self.state == "QR":
            if self._confirmed("qr") and self._at(self.qr, self.z, self.stop["qr_tolerance"]):
                qr = self.current["qr"]
                self.task = qr["text"]
                self.relay, direction = self.task.split(" ")
                self.circle = self.circles[direction]
                self._event("task_code", detection=qr, task=self.task)
                self._change("APPROACH")
            elif now-self.entered > self.obs["qr_timeout_s"]:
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
            if self._confirmed("aruco") and self._at(
                    self.circle, self.z, self.stop["marker_tolerance"], self.stop["marker_hold_s"]):
                self._event("landing_marker", detection=self.current["aruco"], task=self.task)
                self._change("DESCEND")
            else:
                return self._navigate(self.circle, self.z)
        if self._at(self.circle, self.land_height, hold=self.stop["landing_hold_s"]):
            self._change("LAND")
            self._event("request_land")
            return self._result()
        return self._navigate(self.circle, self.land_height)
