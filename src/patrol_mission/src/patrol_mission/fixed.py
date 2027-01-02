"""Opt-in surveyed route. Only preflight uses geometry, execution consumes pose and time."""
from collections import deque
from dataclasses import asdict, dataclass
from math import copysign, dist, hypot, isfinite, sqrt

from .parameters import LABELS, TASK_CODES, directory, keys, number, public_parameters, read, xy
from .mission import FlightGeometry
from .planning import Planner, intersects


def selected():
    """Older configuration directories without the option retain visual flight."""
    path = directory() / "fixed.yaml"
    if not path.exists():
        return None
    data = read(path)
    if type(data.get("enabled")) is not bool:
        raise ValueError("fixed.enabled 必须为 true 或 false")
    return data if data["enabled"] else None


class Layout:
    """Convert H-relative measurements to the shared field frame exactly once."""
    def __init__(self, data, start):
        keys(data, "enabled qr doors pillars targets landing_markers flight".split(), "fixed")
        if data["enabled"] is not True:
            raise ValueError("未启用纯定点模式")

        def center(value, name, radius):
            if not isinstance(value, list) or len(value) != 2:
                raise ValueError(name+" 需要相对起点的 [x, y]")
            return xy([round(s+number(v, name, -5., 5.), 9) for s, v in zip(start, value)], name, radius)

        qr = keys(data["qr"], ["center", "text"], "fixed.qr")
        self.task = qr["text"]
        if not isinstance(self.task, str) or self.task not in TASK_CODES:
            raise ValueError("无效的定点二维码内容，可选 " + ", ".join(sorted(TASK_CODES)))
        self.qr = center(qr["center"], "fixed.qr.center", .30)
        self.doors = []
        keys(data["doors"], ["start", "landing"], "fixed.doors")
        for name in ("start", "landing"):
            v = data["doors"][name]
            if not isinstance(v, list) or len(v) != 3:
                raise ValueError("fixed.doors."+name+" 需要 [x, y, z]")
            self.doors.append((*center(v[:2], name, .5), number(v[2], name+".z", .5, 1.)))
        left, right = (d[0] for d in self.doors)
        names = ["T%d" % i for i in range(1, 6)]
        pillars = keys(data["pillars"], names, "fixed.pillars")
        self.columns, self.sides, self.boxes = [], [], []
        for name in names:
            row = keys(pillars[name], ["center", "side"], name)
            side = number(row["side"], name+".side", .001, 5.)
            r = side/2
            x, y = center(row["center"], name, r)
            if x-r < left+.026 or x+r > right-.026:
                raise ValueError(name+" 越出中间障碍区")
            for i, (a, b) in enumerate(self.columns):
                if max(abs(a-x), abs(b-y)) < r+self.sides[i]/2-1e-9:
                    raise ValueError(name+" 与 "+names[i]+" 重叠")
            self.columns.append([x, y])
            self.sides.append(side)
            self.boxes.append((x-r, y-r, x+r, y+r))

        targets = keys(data["targets"], LABELS, "fixed.targets")
        self.targets = {k: center(v, k, .30) for k, v in targets.items()}
        for k in LABELS[:4]:
            x, y = self.targets[k]
            if not left+.326 <= x <= right-.326:
                raise ValueError(k+" 投放板越出中间区")
            for i, (a, b) in enumerate(self.columns):
                r = self.sides[i]/2
                if hypot(max(0., abs(a-x)-r), max(0., abs(b-y)-r)) < .30-1e-9:
                    raise ValueError(k+" 投放板与 "+names[i]+" 重叠")
            if any(dist((x, y), self.targets[n]) < .60-1e-9 for n in LABELS[:4] if k != n):
                raise ValueError(k+" 与其他投放板重叠")
        markers = keys(data["landing_markers"], ("north", "south"), "fixed.landing_markers")
        self.markers = {k: center(v, k, .20) for k, v in markers.items()}
        person = self.targets["person"]
        if (person[0] < right+.326 or self.markers["north"][1] <= self.markers["south"][1]
                or any(point[0] < right+.226 or dist(point, person) < .50
                       for point in self.markers.values())):
            raise ValueError("请检查人员靶、南北降落标记与降落区墙的位置")

def field_parameters(fields, data):
    """Shared by the Gazebo builder and the physical preflight, without the objects file."""
    layout = Layout(data, xy(fields["start"], "start", .30))
    walls = {name: dict(fields["walls"][name], x=x, door_y=y)
             for name, (x, y, _) in zip(("left", "right"), layout.doors)}
    x, y = layout.targets["person"]
    options = dict(fields, qr=layout.qr, walls=walls, rail_center=[x, min(4.25, max(.75, y))])
    public = public_parameters(options)
    del public["perception"]
    public["fixed"] = data
    return public, layout


@dataclass(frozen=True)
class Waypoint:
    state: str
    xyz: tuple
    label: str = ""
    payload: str = ""


def _survey(m):
    """One immutable itinerary. No map updates, online steering, wall bypass or live replan."""
    layout = m.layout
    gap = m.pad + m.tracking
    planner = Planner(layout.boxes, gap, walls=m.walls, corner=m.route_cfg["corner_clearance"])
    left, right = (d[0] for d in layout.doors)
    # Never take a shorter detour around a wall end into a different zone.
    planner.corners = [p for p in planner.corners if left < p[0] < right]
    route = []
    z = m.z

    def add(state, xy, height=z, label="", payload=""):
        route.append(Waypoint(state, (*xy, height), label, payload))

    def travel(state, point, height=z, label=""):
        path = planner.route(route[-1].xyz, point)
        if not path:
            raise ValueError(f"定点路线不可达 {state} {label}，请检查柱体、门和净空")
        for p in path[:-1]:
            add("VIA", p, height)
        add(state, point, height, label)

    def gate(index):
        x, y, h = layout.doors[index]
        key = ("start", "landing")[index]
        dx = m.route_cfg["door_standoff"]
        before, after = (x-dx, y), (x+dx, y)
        if (dx <= gap+.026 or m.half+m.margin+m.tolerance > .5
                or not planner.clear(before, after, crossing=True)
                or not planner.clear(after, after)):
            raise ValueError("指定门洞无法安全穿越 "+key)
        travel("GATE_APPROACH", before, label=key)
        add("GATE_ALIGN", before, h, key)
        add("GATE_CENTER", (x, y), h, key)
        add("GATE_EXIT", after, h, key)
        add("CLIMB", after)

    def drop(label, payload):
        target = layout.targets[label]
        travel("TARGET", target, label=label)
        # Visit the board centre before applying the heading-dependent outlet offset.
        a, b, _ = m.release_offset(payload, m.heading)
        aim = (target[0]-a, target[1]-b)
        if a or b:
            if not planner.clear(target, aim):
                raise ValueError("投放口补偿后无足够净空 "+payload)
            add("ALIGN", aim, z, label)
        add("DROP", aim, m.drop_z, label, payload)
        add("CLIMB", aim)

    if not planner.clear(m.start, m.start):
        raise ValueError("起点净空不足")
    add("TAKEOFF", m.start)
    travel("QR", layout.qr)
    gate(0)
    # Keep the existing serpentine order. Insert a mandatory board visit just
    # after the closest nominal survey station, even when that station is blocked.
    visits = {}
    roles = {"fire": "fire", m.relay: "relay"}
    for label in LABELS[:4]:
        role = roles.get(label)
        station = min(range(len(m.views)), key=lambda i: dist(m.views[i], layout.targets[label]))
        visits.setdefault(station, []).append((label, role))
    remaining = len(roles)
    # A pause adjacent to a post can consume nearly all tracking allowance.
    # Prefer the same extra standoff as at a turn, without moving required boards.
    extra = m.route_cfg["corner_clearance"]
    near = [(x-extra, y-extra, u+extra, v+extra) for x, y, u, v in planner.columns]
    for i, (x, y) in enumerate(m.views[:max(visits)+1]):
        points = [(x+dx, y+dy) for dx, dy in m.search["offsets"]
                  if left+gap+.026 <= x+dx <= right-gap-.026]
        points.sort(key=lambda p: any(intersects(p, p, box) for box in near))
        for point in points:
            if planner.route(route[-1].xyz, point):
                travel("SEARCH", point)
                break
        for label, role in visits.get(i, []):
            if role is None:
                site = layout.targets[label]
                if planner.route(route[-1].xyz, site):
                    travel("INSPECT", site, label=label)
                continue
            drop(label, role)
            remaining -= 1
            if remaining == 0:
                break
        if remaining == 0:
            break
    if not any(w.state == "SEARCH" for w in route):
        raise ValueError("障碍区无可用的折返搜索点")
    gate(1)
    drop("person", "aid")
    travel("MARKER", m.marker, label=m.side)
    add("LAND_APPROACH", m.marker, m.entry_z, m.side)
    add("LAND_ALIGN", m.marker, m.entry_z, m.side)
    add("TOUCHDOWN", m.marker, 0., m.side)
    return tuple(route)


class FixedMission(FlightGeometry):
    def __init__(self, cfg, data):
        super().__init__(cfg)
        self.layout = Layout(data, self.start)
        if tuple(self.layout.qr) != self.qr:
            raise ValueError("定点任务二维码与场地快照不一致")
        self.task = self.layout.task
        self.relay, self.side = self.task.split()
        self.marker = self.layout.markers[self.side]
        if any(list(gate[:2]) != list(center) for gate, center in zip(self.layout.doors, self.doors)):
            raise ValueError("定点门洞与场地快照不一致")
        opts = keys(data["flight"], """drop_z hold_s waypoint_tolerance reference_lead position_gain_xy damping_s
                    reference_period_s landing_speed landing_align_xy touchdown_entry_z landing_tolerance""".split(), "fixed.flight")
        self.margin = cfg["margin"]
        self.drop_z = number(opts["drop_z"], "drop_z", self.person_z+self.half+.10, self.z-.12)
        self.tolerance = number(opts["waypoint_tolerance"], "waypoint_tolerance", .005, .10)
        self.hold = number(opts["hold_s"], "hold_s", .10, 10.)
        self.gain = number(opts["position_gain_xy"], "position_gain_xy", 1., 3.)
        self.damping = number(opts["damping_s"], "damping_s", 0., 1.5)
        self.lead = number(opts["reference_lead"], "reference_lead", .10, .55)
        self.period = number(opts["reference_period_s"], "reference_period_s", .005, .05)
        self.landing_speed = number(opts["landing_speed"], "landing_speed", .005, .10)
        self.align_xy = number(opts["landing_align_xy"], "landing_align_xy", .005, .05)
        self.entry_z = number(opts["touchdown_entry_z"], "touchdown_entry_z", .12, .58)
        self.landing_tolerance = number(opts["landing_tolerance"], "landing_tolerance", .01, .15)
        number(self.stop["tolerance"], "settle.tolerance", .005, .07)
        number(self.stop["speed"], "settle.speed", .005, .15)
        if self.entry_z-self.stop["tolerance"] <= max(.02, self.stop["touchdown_z"]):
            raise ValueError("垂降交接高度与触地阈值过近")
        for role, (_, _, dz) in self.offsets.items():
            if self.drop_z+dz <= (self.person_z if role == "aid" else 0.):
                raise ValueError("投放口低于靶面 "+role)
        number(self.stop["static_release_radius"], "settle.static_release_radius", .001, .30)
        number(self.search["tolerance"], "search.tolerance", .005, .15)
        self.route = _survey(self)
        self.index = 0
        self.liftoff = self.settled = None
        self.hold_until = -1.
        self.last = None
        self.history = deque()
        self.velocity = (0., 0.)

    def check_controller(self, frames, get_param):
        """TOUCHDOWN requires an enabled fence. Check the actual map-frame route before takeoff."""
        fence = get_param("/uav_ctrl_node/geofence", {})
        if not isinstance(fence, dict) or fence.get("enable", True) is not True:
            raise ValueError("OFFBOARD 垂降需要底座启用电子围栏")
        limit = get_param("/uav_ctrl_node/max_carrot_dist", None)
        if limit is not None and self.lead >= float(limit):
            raise ValueError("定点 reference_lead 必须小于底座 max_carrot_dist")
        for point in self.route:
            for axis, value in zip("xyz", frames.to_map_position(point.xyz)):
                if not fence.get(axis+"_min", -float("inf")) <= value <= fence.get(axis+"_max", float("inf")):
                    raise ValueError(f"航点 {point.state} 越出底座 {axis} 轴围栏")

    def snapshot(self):
        points = []
        for w in self.route:
            item = asdict(w)
            item["xyz"] = [round(v-a, 6) for v, a in zip(w.xyz, (*self.start, 0.))]
            points.append(item)
        return dict(mode="fixed", frame="H_ENU_m", task=self.task, yaw_rad=self.heading, waypoints=points)

    def reference(self, pose, goal, *, takeoff=False, hold_xy=False):
        """Keep the takeoff column centred and all references within the 3D lead limit."""
        grounded = takeoff and self.liftoff is None
        if not grounded and (not hold_xy or dist(pose[:2], goal[:2]) > self.align_xy):
            # Position feedback only, never a velocity command or online replanning.
            # Keep the transient correction inside the reserved tracking margin.
            correction = [(self.gain-1)*(g-p)-self.damping*v
                          for g, p, v in zip(goal[:2], pose[:2], self.velocity)]
            scale = min(1., self.tracking/max(1e-9, hypot(*correction)))
            goal = (goal[0]+scale*correction[0], goal[1]+scale*correction[1], goal[2])
        d = dist(pose[:3], goal[:3])
        if d <= self.lead:
            return goal[:3]
        if takeoff:
            # Scaling XYZ together would move the horizontal reference along
            # with the vehicle as it drifts. Spend only the remaining lead on Z.
            xy = dist(pose[:2], goal[:2])
            if xy >= self.lead:
                return (*(p+(g-p)*self.lead/xy for p, g in zip(pose[:2], goal[:2])), pose[2])
            dz = sqrt(self.lead**2-xy**2)
            return (*goal[:2], pose[2]+copysign(dz, goal[2]-pose[2]))
        return tuple(p+(g-p)*self.lead/d for p, g in zip(pose[:3], goal[:3]))

    def _stable(self, t, pose, w):
        window = self.stop["speed_window_s"]
        if not self.history or self.history[-1][0] < t:
            self.history.append((t, pose))
        while len(self.history) > 1 and self.history[1][0] <= t-window:
            self.history.popleft()
        start, prev = self.history[0]
        if t-start >= window:
            self.velocity = tuple((a-b)/(t-start) for a, b in zip(pose[:2], prev[:2]))
        error = dist(pose[:3], w.xyz)
        # For corners and through-gate points, still get inside the configured
        # tolerance before leaving the segment. Never skip a point on timeout.
        if w.state in ("GATE_CENTER", "GATE_EXIT"):
            return (pose[0] >= w.xyz[0]-self.tolerance and abs(pose[1]-w.xyz[1]) <= .5-self.pad
                    and abs(pose[2]-w.xyz[2]) <= self.tolerance)
        if w.state in ("CLIMB", "TAKEOFF"):
            return abs(pose[2]-w.xyz[2]) <= self.tolerance and dist(pose[:2], w.xyz[:2]) <= self.stop["start_radius"]
        if w.state == "VIA":
            return error <= self.tolerance
        landing = w.state in ("LAND_APPROACH", "LAND_ALIGN")
        speed = self.landing_speed if landing else self.stop["speed"]
        tolerance = (self.stop["tolerance"] if landing or w.state in ("DROP", "GATE_ALIGN")
                     else self.search["tolerance"])
        if (error > tolerance or t-start < window
                or (landing and dist(pose[:2], w.xyz[:2]) > self.align_xy)
                or dist(pose[:3], prev[:3]) > speed*(t-start)):
            self.settled = None
            return False
        if w.state == "DROP":
            dx, dy, _ = self.release_offset(w.payload, pose[3])
            port = pose[0]+dx, pose[1]+dy
            if dist(port, self.layout.targets[w.label]) > self.stop["static_release_radius"]:
                self.settled = None
                return False
        hold = {"QR": self.hold, "DROP": self.hold, "INSPECT": self.hold, "SEARCH": self.search["hold_s"],
                "MARKER": self.hold, "LAND_APPROACH": max(self.hold, self.stop["landing_hold_s"])}
        if self.settled is None:
            self.settled = t
        return t-self.settled >= hold.get(w.state, self.stop["hold_s"])

    def tick(self, elapsed, pose, sample_time, pending=False):
        """Process a fresh localization sample. No visual detections or obstacles are inputs."""
        events = []
        error = ""
        x, y, z, yaw = pose
        if not isfinite(elapsed) or elapsed < 0 or (self.last is not None and elapsed < self.last):
            error = "invalid_clock"
        elif not (0 <= x <= 5. and 0 <= y <= 5. and -.12 <= z <= 4. and isfinite(yaw)):
            error = "geofence"
        elif self.liftoff is None:
            if elapsed > 30.:
                error = "takeoff_timeout"
            elif dist(pose[:2], self.start) > self.stop["start_radius"]:
                error = "unexpected_start_position"
            elif pose[2] >= self.liftoff_z:
                self.liftoff = elapsed
                events.append(dict(event="liftoff", time=elapsed))
        elif elapsed-self.liftoff > 300.:
            error = "patrol_timeout"
        self.last = elapsed
        waiting = pending or elapsed < self.hold_until
        index = self.index - 1 if waiting else self.index
        w = self.route[index]
        land = w.state == "TOUCHDOWN"
        if not error and not land and w.state != "TAKEOFF" and z < self.stop["touchdown_z"]:
            error = "unexpected_touchdown"
        if not error and not waiting and not land and self._stable(sample_time, pose, w):
            info = dict(time=elapsed, task=self.task)
            if w.state == "QR":
                events.append(dict(event="qr_detected", time=elapsed, message="检测到二维码"))
                events.append(dict(event="task_code", message="扫描出二维码内容为："+self.task, **info))
            elif w.state == "GATE_EXIT":
                events.append(dict(event="door_pass", time=elapsed, wall=1 if w.label == "start" else 2))
            elif w.state in ("INSPECT", "DROP"):
                names = {"airport": "机场", "port": "港口", "parking": "停车场",
                         "fire": "火焰", "person": "人员"}
                items = {"relay": "中继器", "fire": "消防物资", "aid": "急救包"}
                action = "应投放"+items[w.payload]+"，触发投放" if w.payload else "不投放"
                message = f"识别到{names[w.label]}标签（{w.label}），{action}"
                events.append(dict(event="identified", label=w.label, payload=w.payload or None,
                                   should_drop=bool(w.payload), message=message, **info))
                if w.payload:
                    self.hold_until = elapsed+self.delays[w.payload]
            elif w.state == "MARKER":
                xy = [round(v-a, 9) for v, a in zip(self.marker, self.start)]
                events.append(dict(event="landing_marker", label=w.label, message="识别到降落二维码", **info))
                events.append(dict(event="landing_position", label=w.label, xy=xy, frame="H_ENU_m",
                                   message=f"解算出精准降落位置：({xy[0]}, {xy[1]}) m", **info))
            self.index += 1
            self.settled = None
        return dict(state=w.state, goal=(*w.xyz, self.heading), index=index, events=events, land=land, abort=error)
