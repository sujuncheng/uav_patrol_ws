"""Resolve the local field once per run. This file is never imported by flight nodes."""
import math
from pathlib import Path

from .parameters import config as read_config, directory, keys, number, package, public_parameters, read, xy


def default_config():
    return directory() / "simulation.yaml"


def prepare(config, objects, seed):
    path = Path(config or default_config()).expanduser().resolve()
    cfg = read(path)
    seed = cfg["seed"] if seed is None else seed
    if type(seed) is not int or not 0 <= seed <= 2147483647:
        raise ValueError("seed 应为 0～2147483647 的整数")
    prefix = "package://patrol_mission/"
    filename = cfg["base_world"]
    world = (package()/filename[len(prefix):] if filename.startswith(prefix)
             else path.parent/Path(filename).expanduser()).resolve()
    file = Path(objects).expanduser().resolve() if objects else None
    return cfg, path.parent, world, file, seed


def validate_columns(columns):
    for i, (x, y) in enumerate(columns):
        xy([x, y], f"T{i+1}", .1)
        for j, (u, v) in enumerate(columns[:i]):
            if max(abs(x-u), abs(y-v)) < .2-1e-9:
                raise ValueError(f"T{i+1} 和 T{j+1} 重叠")


def load(config=None, objects=None, task=None, seed=None):
    import numpy as np
    from .parameters import LABELS, TASK_CODES
    from .fixed import field_parameters, selected
    data = selected()
    if data and (objects or seed not in (None, 0)):
        raise ValueError("纯定点只使用 fixed.yaml，不接受 --objects 或非零 --seed")
    cfg, root, world, path, seed = prepare(config, objects, 0 if data else seed)
    if data:
        fields = read(root / cfg["field"]) if "field" in cfg else read_config("field")
        if task is not None:
            data["qr"]["text"] = task
        params, layout = field_parameters(fields, data)
        public = params["mission"]["field"]
        return dict(public=public, fixed=data, task=layout.task, seed=0,
                    pillars=layout.columns, pillar_sides=layout.sides,
                    targets={k: layout.targets[k] for k in LABELS[:4]},
                    person_center=layout.targets["person"], markers=layout.markers,
                    aruco_id=fields["aruco_id"], person_z=fields["person_z"],
                    aruco_dictionary="DICT_4X4_1000",
                    motion=dict(travel=1.5, initial=0., speed=0., direction="north", delay=0.)), world
    # Old standalone scene files may still inline the public map.
    jitter = cfg.pop("jitter", None)
    if jitter is None:
        jitter = read_config("simulation")["jitter"]
    keys(jitter, ("pillar", "target", "marker"), "jitter")
    for k, v in jitter.items():
        number(v, "jitter."+k, 0., 5.)
    if "field" in cfg:
        fields = read(root / cfg.pop("field"))
    else:
        fields = {k: cfg.pop(k) for k in list(cfg) if k not in ("base_world", "objects", "seed", "task")}
    keys(cfg, ("base_world", "objects", "seed", "task"), "simulation")
    params = public_parameters(fields)
    public = params["mission"]["field"]
    left, right = (public["walls"][name]["x"] for name in ("left", "right"))
    circles, rail = public["circles"], public["rail_center"]
    sides = ("south", "north")
    obj = read(path or root/cfg["objects"])
    keys(obj, ("pillars", "targets", "marker_offsets", "motion"), "objects")
    task = cfg["task"] if task is None else task
    if task not in TASK_CODES:
        raise ValueError("无效任务码 " + str(task))
    motion = keys(obj["motion"], ("travel", "initial", "speed", "direction", "delay"), "motion")
    span = number(motion["travel"], "motion.travel", .001, 1.50)
    number(motion["initial"], "motion.initial", -span/2, span/2)
    number(motion["speed"], "motion.speed", 0., float("inf"))
    number(motion["delay"], "motion.delay", 0., float("inf"))
    if motion["direction"] not in sides:
        raise ValueError("motion.direction 应为 north 或 south")
    if min(rail[1], 5-rail[1]) < span/2+.30:
        raise ValueError("移动靶超出场地")

    names = ["T%d" % i for i in range(1, 6)]
    pillars = keys(obj["pillars"], names, "pillars")
    columns = np.array([xy(pillars[k], k, .10) for k in names])
    targets = keys(obj["targets"], LABELS[:4], "targets")
    sites = np.array([xy(targets[k], k, .30) for k in LABELS[:4]])
    rng = np.random.RandomState(seed)
    if seed:
        columns += rng.uniform(-jitter["pillar"], jitter["pillar"], columns.shape)
        sites += rng.uniform(-jitter["target"], jitter["target"], sites.shape)
        rng.shuffle(sites)
    columns = columns.tolist()
    sites = dict(zip(LABELS[:4], sites.tolist()))
    validate_columns(columns)
    if any(not left+.126 <= x <= right-.126 for x, _ in columns):
        raise ValueError("桁架应在两墙之间并留出墙厚")
    for label, (x, y) in sites.items():
        xy([x, y], label, .30)
        if not left+.326 <= x <= right-.326:
            raise ValueError(label+" 靶面越过投放区")
        if any(k != label and math.dist((x, y), loc) < .60-1e-9 for k, loc in sites.items()):
            raise ValueError(label+" 与另一靶面重叠")
        for i, (u, v) in enumerate(columns):
            if math.hypot(max(0., abs(x-u)-.10), max(0., abs(y-v)-.10)) < .30-1e-9:
                raise ValueError(f"{label} 靶面被 T{i+1} 遮挡")
    markers = {}
    offsets = keys(obj["marker_offsets"], sides, "marker_offsets")
    for name in sides:
        offset = offsets[name]
        if not isinstance(offset, list) or len(offset) != 2:
            raise ValueError("marker_offsets 应为 [dx, dy]")
        dx, dy = (number(v, name, -.30, .30) for v in offset)
        if seed:
            dx, dy = rng.uniform(-jitter["marker"], jitter["marker"], 2)
        if math.hypot(abs(dx)+.20, abs(dy)+.20) > .50:
            raise ValueError(name+" 标记板越出计分圆")
        markers[name] = [circles[name][0]+dx, circles[name][1]+dy]
    return dict(public=public, task=task, seed=seed, pillars=columns, targets=sites,
                markers=markers, aruco_id=fields["aruco_id"], person_z=fields["person_z"],
                aruco_dictionary=read_config("perception")["aruco_dictionary"],
                camera=read_config("simulator")["camera"], motion=motion), world


def person(plan, elapsed):
    """Triangular motion measured from the referee signal. Never use wall time."""
    if "fixed" in plan:
        return tuple(plan["person_center"])
    x, y = plan["public"]["rail_center"]
    m = plan["motion"]
    length = m["travel"]
    sign = 1 if m["direction"] == "north" else -1
    phase = length/2 + m["initial"] + sign*m["speed"]*max(0., elapsed-m["delay"])
    return x, y + length/2 - abs(phase % (2*length) - length)


def flight_parameters(plan):
    fields = dict(plan["public"], aruco_id=plan["aruco_id"], person_z=plan["person_z"])
    if "fixed" in plan:
        from .fixed import field_parameters
        return field_parameters(fields, plan["fixed"])[0]
    return public_parameters(fields)
