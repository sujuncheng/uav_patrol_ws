"""Resolve the local field once per run. This file is never imported by flight nodes."""
import math
from pathlib import Path

import yaml


def default_config():
    pkg = Path(__file__).resolve().parents[2]
    if not (pkg / "config/simulation.yaml").is_file():  # Catkin install space
        import rospkg
        pkg = Path(rospkg.RosPack().get_path("patrol_mission"))
    return pkg / "config/simulation.yaml"


class _Loader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        result = super().construct_mapping(node, deep)
        if len(result) != len(node.value):
            raise ValueError("YAML 有重复的字段，行号 %d" % (node.start_mark.line+1))
        return result


def read(path):
    data = yaml.load(path.read_text(encoding="utf-8"), Loader=_Loader)
    if not isinstance(data, dict):
        raise ValueError("需要 YAML 映射 " + str(path))
    return data


def keys(value, expected, key):
    if not isinstance(value, dict) or set(value) != set(expected):
        raise ValueError(key + " 需要且只允许字段 " + ", ".join(expected))
    return value


def number(value, name, low, high):
    if type(value) not in (float, int) or not low <= value <= high or not math.isfinite(value):
        raise ValueError(f"{name} 应在 [{low}, {high}] 范围内")
    return float(value)


def xy(value, name, radius):
    if not isinstance(value, list) or len(value) != 2:
        raise ValueError(name + " 应为 [x, y]")
    return [number(v, name, radius, 5.-radius) for v in value]


def prepare(config, objects, seed):
    path = Path(config or default_config()).expanduser().resolve()
    cfg = read(path)
    seed = cfg["seed"] if seed is None else seed
    if type(seed) is not int or not 0 <= seed <= 2147483647:
        raise ValueError("seed 应为 0～2147483647 的整数")
    world = (path.parent / cfg["base_world"]).resolve()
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
    from .perception import LABELS, TASK_CODES
    cfg, root, world, path, seed = prepare(config, objects, seed)
    keys(cfg, ("base_world", "objects", "seed", "task", "start", "qr", "walls",
               "circles", "rail_center", "person_z", "aruco_id"), "simulation")
    obj = read(path or root/cfg["objects"])
    keys(obj, ("pillars", "targets", "marker_offsets", "motion"), "objects")
    task = cfg["task"] if task is None else task
    if task not in TASK_CODES:
        raise ValueError("无效任务码 " + str(task))
    start, qr = (xy(cfg[k], k, .30) for k in ("start", "qr"))
    walls = keys(cfg["walls"], ["left", "right"], "walls")
    for name, w in walls.items():
        keys(w, ["x", "south_y", "door_y"], name)
        number(w["x"], name+".x", .026, 4.974)
        bottom = number(w["south_y"], name+".south_y", 0., 1.60)
        number(w["door_y"], name+".door_y", bottom+.50, bottom+2.90)
    left, right = walls["left"]["x"], walls["right"]["x"]
    if left >= right or max(start[0], qr[0])+.30 > left-.026:
        raise ValueError("请核对墙体、起飞坪和任务码的东西位置")
    sides = ("south", "north")
    circles = keys(cfg["circles"], sides, "circles")
    for name in sides:
        xy(circles[name], name, .50)
    rail = xy(cfg["rail_center"], "rail_center", .30)
    if not .75 <= rail[1] <= 4.25:
        raise ValueError("轨道本体超出场地")
    height = number(cfg["person_z"], "person_z", .03, .49)
    if type(cfg["aruco_id"]) is not int or not 0 <= cfg["aruco_id"] < 50:
        raise ValueError("aruco_id 需要是 0～49 的整数")
    # Only V9 public geometry and instrument calibration reach the controller.
    public = dict(start=start, qr=qr, walls=walls, circles=circles, rail_center=rail)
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
        columns += rng.uniform(-.06, .06, columns.shape)
        sites += rng.uniform(-.04, .04, sites.shape)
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
            dx, dy = rng.uniform(-.12, .12, 2)
        if math.hypot(abs(dx)+.20, abs(dy)+.20) > .50:
            raise ValueError(name+" 标记板越出计分圆")
        markers[name] = [circles[name][0]+dx, circles[name][1]+dy]
    return dict(public=public, task=task, seed=seed, pillars=columns, targets=sites,
                markers=markers, aruco_id=cfg["aruco_id"], person_z=height, motion=motion), world


def person(plan, elapsed):
    """Triangular motion measured from the referee signal. Never use wall time."""
    x, y = plan["public"]["rail_center"]
    m = plan["motion"]
    length = m["travel"]
    sign = 1 if m["direction"] == "north" else -1
    phase = length/2 + m["initial"] + sign*m["speed"]*max(0., elapsed-m["delay"])
    return x, y + length/2 - abs(phase % (2*length) - length)


def flight_parameters(plan):
    public = plan["public"]
    return dict(mission=dict(field=public, person_z=plan["person_z"]),
                sensors=dict(field_start=public["start"], walls=public["walls"]),
                perception=dict(aruco_id=plan["aruco_id"], plane_z=dict(person=plan["person_z"])))
