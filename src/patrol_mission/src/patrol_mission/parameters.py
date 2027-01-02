"""Patrol YAML and public map. Never load simulator-only placements into a flight node."""
import math
import os
import re
from pathlib import Path

import yaml


LABELS = ("airport", "port", "parking", "fire", "person")
TASK_CODES = frozenset(a + " " + b for a in LABELS[:3] for b in ("north", "south"))


def package():
    pkg = Path(__file__).resolve().parents[2]
    if not (pkg / "config/mission.yaml").is_file():  # Catkin install space
        import rospkg
        pkg = Path(rospkg.RosPack().get_path("patrol_mission"))
    return pkg


def directory():
    custom = os.environ.get("PATROL_CONFIG_DIR")
    if custom:
        return Path(custom).expanduser().resolve()
    return (package() / "config").resolve()


def config(name):
    return read(directory() / (name + ".yaml"))


class _Loader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        result = super().construct_mapping(node, deep)
        if len(result) != len(node.value):
            raise ValueError("YAML 有重复的字段，行号 %d" % (node.start_mark.line+1))
        return result


def read(path):
    path = Path(path)
    try:
        data = yaml.load(path.read_text(encoding="utf-8"), Loader=_Loader)
    except (yaml.YAMLError, ValueError) as exc:
        raise ValueError(f"{path}: {exc}") from exc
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


def qr_heading(field):
    """Fixed ENU yaw from H to the mission QR, in radians. Never aim from the live pose."""
    x, y = field["start"]
    u, v = field["qr"]
    dx, dy = u-x, v-y
    if not math.isfinite(dx) or not math.isfinite(dy) or math.hypot(dx, dy) < 1e-9:
        raise ValueError("起点与任务二维码中心必须为两个不同的有效位置，才能确定机头朝向")
    return math.atan2(dy, dx)


def public_parameters(cfg=None):
    if cfg is None:
        cfg = config("field")
    keys(cfg, ("start", "qr", "walls", "circles", "rail_center", "person_z", "aruco_id"), "field")
    start, qr = (xy(cfg[k], k, .30) for k in ("start", "qr"))
    qr_heading(cfg)  # Reject a directionless launch before generating a world.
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
    if type(cfg["aruco_id"]) is not int or cfg["aruco_id"] < 0:
        raise ValueError("aruco_id 需要是非负整数")
    # Only V9 public geometry and instrument calibration reach the controller.
    public = dict(start=start, qr=qr, walls=walls, circles=circles, rail_center=rail)
    return dict(mission=dict(field=public, person_z=height),
                sensors=dict(field_start=start, walls=walls),
                perception=dict(aruco_id=cfg["aruco_id"], plane_z=dict(person=height)))


def merge(target, fields):
    """Merge selected sections into a fresh settings mapping at startup."""
    for key, value in fields.items():
        if isinstance(value, dict) and isinstance(target.get(key), dict):
            merge(target[key], value)
        else:
            target[key] = value
    return target


def numeric(values, names, group, *, minimum=0.):
    keys(values, names.split(), group)
    for name, value in values.items():
        number(value, group+"."+name, minimum, float("inf"))
    return values


def whole(value, name, low, high):
    if type(value) is not int or not low <= value <= high:
        raise ValueError(f"{name} 需要 {low} 到 {high} 之间的整数")
    return value


def common(public):
    """Build the visual or explicitly configured fixed-route flight snapshot."""
    cfg = config("runtime")
    keys(cfg, ("topics", "sensors", "timing"), "runtime")
    keys(cfg["sensors"], "pose_topic cloud_topic cloud_frame sync".split(), "runtime.sensors")
    task = config("mission")
    keys(task, ("mission", "guidance", "mapping"), "mission.yaml")
    # Hardware fields never enter via a task file, even when their names are valid
    # in a resolved flight snapshot.
    keys(task["mission"], """search_z liftoff_z land_height margin tracking_reserve search route
         observation settle tracking""".split(), "mission.yaml/mission")
    cfg["mission"] = task["mission"]
    if "fixed" in public:
        cfg["sensors"] = {k: cfg["sensors"][k] for k in ("pose_topic", "sync")}
        del cfg["mission"]["tracking"], cfg["mission"]["observation"]
        return merge(cfg, public)
    keys(task["guidance"], """position_gain horizontal_damping horizontal_limit vertical_limit
         yaw_rate_limit speed_window_s min_span_s""".split(), "mission.yaml/guidance")
    cfg["guidance"] = task["guidance"]
    cfg["sensors"]["mapping"] = task["mapping"]
    vision = cfg["perception"] = config("perception")
    keys(vision["plane_z"], ("qr", "aruco", "static"), "perception.plane_z")
    if "aruco_id" in vision or "rings" not in vision:
        raise ValueError("请在 field.yaml 指定 aruco_id，并在 perception.yaml 中配置 rings")
    for key in ("template_dir", "onnx_path"):
        if not isinstance(vision[key], str):
            raise ValueError(key+" 应为字符串路径，不使用时填空字符串")
        if vision[key]:
            # Resolve assets before roslaunch changes the working directory or HOME.
            vision[key] = str((directory()/Path(vision[key]).expanduser()).resolve())
    return merge(cfg, public)


def validate_simulator(sim, *, fixed=False):
    keys(sim, """radius half_height generated_templates preflight_s
         session_timeout_s gui camera fast offline sitl""".split(), "simulator")
    number(sim["preflight_s"], "preflight_s", .01, 86400.)
    whole(sim["session_timeout_s"], "session_timeout_s", 1, 86400)
    for k, v in keys(sim["gui"], ["x", "y", "width", "height"], "gui").items():
        whole(v, "gui."+k, 0 if k in ("x", "y") else 100, 32768)
    if not fixed:
        cam = keys(sim["camera"], "image_topic info_topic frame_id width height focal_px period_s".split(),
                   "camera")
        if not isinstance(cam["frame_id"], str) or not cam["frame_id"].strip():
            raise ValueError("camera.frame_id 不能为空")
        for k in ["width", "height"]:
            whole(cam[k], k, 32, 8192)
        number(cam["focal_px"], "focal_px", 1., 20000.)
        number(cam["period_s"], "period_s", .001, 1.)
    fast_keys = "step_s landing_speed response command_timeout_s contact_s fault_delay_s"
    if fixed or "pose_gain" in sim["fast"]:
        fast_keys += " pose_gain"
    fast = numeric(sim["fast"], fast_keys, "fast", minimum=.0001)
    number(fast["response"], "response", .0001, 1.)
    offline = numeric(sim["offline"], "step_s image_stride min_camera_z landing_speed",
                      "offline", minimum=.0001)
    whole(offline["image_stride"], "image_stride", 1, 1000)
    s = keys(sim["sitl"], """spawn_z mission guidance range px4_lidar_flu hover_thrust
             land_speed land_crawl""".split(), "sitl")
    for k in ("spawn_z", "hover_thrust", "land_speed", "land_crawl"):
        number(s[k], k, .001, 1.)
    r = keys(s["range"], """topic scan_topic xyz ground_range rays fov hz min_m max_m
             noise_m consistency_m""".split(), "sitl.range")
    for v in (s["px4_lidar_flu"], r["xyz"]):
        if not isinstance(v, list) or len(v) != 3:
            raise ValueError("测距位置需要 3 个数")
        for value in v:
            number(value, "测距安装坐标", -2., 2.)
    whole(r["rays"], "rays", 3, 1000)
    number(r["hz"], "hz", 1., 500.)
    number(r["fov"], "fov", .01, 3.)
    number(r["ground_range"], "ground_range", 0., .5)
    number(r["min_m"], "min_m", .00001, r["ground_range"])
    number(r["max_m"], "max_m", r["ground_range"]+.01, 100.)
    number(r["noise_m"], "noise_m", 0., 1.)
    number(r["consistency_m"], "consistency_m", 0., 1.)
    if (not re.fullmatch(r"/[a-zA-Z_][a-zA-Z0-9_/]*", r["scan_topic"])
            or r["scan_topic"] == r["topic"] or "//" in r["scan_topic"] or r["scan_topic"].endswith("/")):
        raise ValueError("请检查 range.scan_topic")


def simulated(public, simulator, templates, *, sitl=False):
    from .payload import configure_servo
    cfg = common(public)
    cfg.update(simulation=True, sitl=sitl, start_channel=0)
    cfg["timing"]["preflight_s"] = simulator["preflight_s"]
    if "fixed" not in cfg and type(simulator["generated_templates"]) is not bool:
        raise ValueError("generated_templates 必须是布尔值")
    if "fixed" not in cfg and simulator["generated_templates"]:
        cfg["perception"].update(template_dir=str(Path(templates).resolve()), onnx_path="")
    configure_servo(cfg, config("servo"), simulation=True)
    cfg["mission"].update({k: simulator[k] for k in ("radius", "half_height")})
    if "fixed" not in cfg:
        cam = simulator["camera"]
        cfg["sensors"].update(image_topic=cam["image_topic"], info_topic=cam["info_topic"],
                              camera_frame=cam["frame_id"])
    if sitl:
        options = simulator["sitl"]
        for name in (("mission",) if "fixed" in cfg else ("guidance", "mission")):
            diff = options[name]
            if not isinstance(diff, dict) or diff.keys() - cfg[name].keys() or (
                    name == "mission" and diff.keys() - {"land_height", "liftoff_z", "search_z"}):
                raise ValueError("无效的 sitl." + name + " 覆盖项")
            cfg[name].update(diff)
        r = options["range"]
        streams = [v for k, v in cfg["sensors"].items() if k.endswith("_topic")]
        if r["scan_topic"] in list(cfg["topics"].values())+streams+[cfg["servo"]["release_feedback_topic"]]:
            raise ValueError("测距扫描与其他话题冲突")
        cfg["sensors"].update(range_topic=r["topic"], ground_range=r["ground_range"],
                              range_xyz=r["xyz"])
    return cfg
