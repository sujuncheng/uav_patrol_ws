"""Shared startup checks. No node, topic, service or flight hardware is opened here."""
import argparse
from math import degrees
import os
import re
from pathlib import Path
import sys

import cv2
import yaml

from .hardware import physical_hardware, vehicle_path
from .parameters import (common, config, directory, keys, merge, number, numeric,
                         public_parameters, read, simulated, validate_simulator)
from .control import Guidance
from .fixed import FixedMission, field_parameters, selected as fixed_config
from .mission import Mission
from .perception import LABELS, Perception
from .sensors import Frames
from .planning import ColumnMap
from .payload import Payloads, configure_servo


class Settings:
    def __init__(self, cfg, *, simulation=False):
        if not isinstance(cfg, dict):
            raise ValueError("车辆配置须为 YAML 映射")
        issues = []
        self.fixed = "fixed" in cfg
        if cfg.get("simulation", False) is not simulation:
            issues.append("运行方式与启动配置不一致")
        if not simulation:
            if cfg.get("calibrated") is not True:
                issues.append("calibrated 未启用。请先完成实际测量和无桨验证")
            if cfg.get("simulation", False) is not False or cfg.get("sitl", False) is not False:
                issues.append("实机配置不能启用 simulation 或 sitl")
            if not cfg.get("airframe"):
                issues.append("请先使用 --vehicle 加载底座机体档案")
        try:
            validate_runtime(cfg)
            if not self.fixed:
                ColumnMap(cfg["sensors"]["walls"], cfg["sensors"]["mapping"])
        except (ValueError, KeyError, TypeError, AttributeError, OverflowError) as exc:
            issues.append(f"runtime 配置错误  {exc}")
        self.channel = cfg.get("start_channel", 0)
        if type(self.channel) is not int or not 0 <= self.channel <= 18:
            issues.append("start_channel 应为 0（机载发令）或 1 到 18 的 RC 通道号")

        def load(key, cls):
            try:
                if not isinstance(cfg.get(key), dict):
                    raise ValueError("缺少配置节或格式错误")
                return cls(cfg[key])
            except (KeyError, TypeError, AttributeError, OverflowError, ValueError,
                    RuntimeError, OSError, cv2.error) as error:
                issues.append(f"{key} 配置错误  {error}")
                return None

        if self.fixed:
            self.mission = load("mission", lambda opts: FixedMission(opts, cfg["fixed"]))
            self.guidance = self.vision = None
        else:
            self.mission = load("mission", Mission)
            self.guidance = load("guidance", Guidance)
            self.vision = load("perception", Perception)
        self.frames = load("sensors", lambda opts: Frames(opts, pose_only=self.fixed))
        self.payload = load("servo", Payloads)
        if self.vision:
            missing = sorted(set(LABELS) - set(self.vision.target_classes))
            if missing:
                issues.append("请配置目标模板或 ONNX 模型，缺少 " + ", ".join(missing))
            if type(self.vision.aruco_id) is not int:
                issues.append("请设置已核实的整数 aruco_id")
            if self.mission and abs(self.mission.person_z-self.vision.height["person"]) > 1e-5:
                issues.append("mission.person_z 与 perception.plane_z.person 不一致")
        for key in ("template_dir", "onnx_path"):
            if not simulation and self.vision and cfg["perception"].get(key):
                if not Path(cfg["perception"][key]).expanduser().is_absolute():
                    issues.append(key+" 请使用机载绝对路径，避免 roslaunch 工作目录不同")
        if issues:
            raise ValueError("\n".join(issues))


def validate_runtime(cfg):
    fixed = "fixed" in cfg
    required = [("sensors", "sync"), ("mission", "search")]
    if not fixed:
        required.extend([("guidance", "speed_window_s"), ("perception", "rings")])
    for section, field in required:
        if field not in cfg[section]:
            raise ValueError(f"缺少 {section}.{field}")
    names = cfg["topics"]
    required = "velocity state ready land servo_command servo_ack rc phase start abort".split()
    if fixed or {"pose_ref", "touchdown"}.intersection(names):
        required.extend(["pose_ref", "touchdown"])
    keys(names, required, "topics")
    topics = list(names.values())
    for key in (("pose_topic",) if fixed else ("pose_topic", "image_topic", "info_topic", "cloud_topic")):
        topics.append(cfg["sensors"][key])
    for section, key in (("servo", "release_feedback_topic"), ("sensors", "range_topic")):
        value = cfg[section].get(key, "")
        if not isinstance(value, str):
            raise ValueError(key+" 必须是话题名或空字符串")
        if value:
            topics.append(value)
    if any(not isinstance(t, str) or not re.fullmatch(r"/[A-Za-z_][A-Za-z_0-9/]*", t)
           or "//" in t or t.endswith("/") for t in topics) or len(set(topics)) != len(topics):
        raise ValueError("ROS 话题和服务必须是互不冲突的绝对名称")
    t = numeric(cfg["timing"], """loop_period_s log_period_s preflight_s controller_s loop_stall_s
                velocity_accept_s pose_s image_s cloud_s future_s cloud_future_s release_check_s
                release_feedback_s land_service_s land_accept_s land_timeout_s start_height
                stopped_height rc_gap_s rc_age_s rc_low rc_high""", "timing", minimum=.0001)
    if not (800 <= t["rc_low"] < t["rc_high"] <= 2200 and .005 <= t["loop_period_s"] <= .1
            and t["land_accept_s"] <= t["land_timeout_s"]):
        raise ValueError("请检查 RC 阈值、控制周期和降落超时")
    number(cfg["servo"]["ack_timeout_s"], "ack_timeout_s", .1, 5.)
    if fixed:
        return
    if not isinstance(cfg["sensors"]["camera_frame"], str) or not cfg["sensors"]["camera_frame"]:
        raise ValueError("请指定相机光学坐标系")
    if not cfg.get("simulation") and not all(cfg["sensors"].get(k) for k in
                                             ("camera_info", "camera_xyz", "body_from_optical")):
        raise ValueError("实机必须绑定机体相机标定")


def physical(profile=None, vehicle=None):
    path = Path(profile or directory() / "physical.yaml").expanduser().resolve()
    opts = read(path)
    if set(opts) & {"servo", "sensors", "perception", "mission", "guidance", "simulation", "sitl"}:
        raise ValueError("旧机体配置已停用，请使用 config/physical.yaml 和底座 --vehicle 档案")
    keys(opts, ("calibrated", "vehicle", "start_channel", "map_start", "map_yaw",
                "servo_file", "radius", "half_height"), "physical")
    data = fixed_config()
    cfg = common(field_parameters(config("field"), data)[0] if data else public_parameters())
    selected = vehicle_path(vehicle or opts["vehicle"])
    if vehicle and opts["vehicle"] and vehicle_path(opts["vehicle"]) != selected and opts["calibrated"]:
        raise ValueError("已标定的 physical.yaml 绑定了另一架机体，请核对 vehicle")
    cfg.update(calibrated=opts["calibrated"], start_channel=opts["start_channel"], simulation=False)
    cfg["sensors"].update(map_start=opts["map_start"], map_yaw=opts["map_yaw"])
    cfg["mission"].update({key: opts[key] for key in ("radius", "half_height")})
    if not isinstance(opts["servo_file"], str) or not opts["servo_file"].strip():
        raise ValueError("physical.yaml 缺少机构参数文件 servo_file")
    servo_path = (path.parent/Path(opts["servo_file"]).expanduser()).resolve()
    errors = []
    try:
        configure_servo(cfg, read(servo_path), simulation=False)
    except (KeyError, TypeError, ValueError, OSError) as exc:
        errors.append(f"{servo_path}  {exc}")
    try:
        merge(cfg, physical_hardware(selected, fixed=data is not None))
    except (KeyError, TypeError, ValueError, OSError) as exc:
        errors.append(str(exc))
    if errors:
        raise ValueError("\n".join(errors))
    return cfg


def write_simulator(directory, sim):
    # These scalar values are consumed by the shell without eval/source.
    (directory/"simulator.yaml").write_text(yaml.safe_dump(sim, sort_keys=False))
    s = sim["sitl"]
    x, y, z = s["px4_lidar_flu"]
    values = (s["spawn_z"], x, -y, -z, s["hover_thrust"], s["land_speed"], s["land_crawl"],
              sim["session_timeout_s"])
    (directory/"sitl.txt").write_text(" ".join(map(str, values))+"\n")


def main():
    parser = argparse.ArgumentParser(description="离线解析巡防参数，不连接飞控、外设或 ROS Master")
    parser.add_argument("legacy_profile", nargs="?", type=Path, help="实机任务配置文件")
    parser.add_argument("--vehicle", help="底座机体名或目录")
    parser.add_argument("--profile", type=Path, help="实机任务配置，默认 config/physical.yaml")
    parser.add_argument("--config-dir", type=Path)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--sim", action="store_true", help="检查快速仿真")
    mode.add_argument("--sitl", action="store_true", help="检查 PX4 仿真")
    parser.add_argument("--run-dir", type=Path, help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.config_dir:
        os.environ["PATROL_CONFIG_DIR"] = str(args.config_dir.expanduser().resolve())
    simulating = args.sim or args.sitl
    if simulating and (args.profile or args.legacy_profile or args.vehicle):
        parser.error("仿真不使用实机档案")
    if args.profile and args.legacy_profile:
        parser.error("请仅指定一个实机配置")
    from tempfile import TemporaryDirectory
    try:
        with TemporaryDirectory(prefix="patrol-check-") as tmp:
            run = args.run_dir
            if simulating:
                sim = config("simulator")
                fixed = fixed_config() is not None
                validate_simulator(sim, fixed=fixed)
                if run:
                    public = read(run/"public.yaml")
                    scene = read(run/"scene.json")
                    if fixed != ("fixed" in scene) or public.get("fixed") != scene.get("fixed"):
                        raise ValueError("定点模式或路线配置与场地不一致")
                    if not fixed and (sim["camera"] != scene["camera"] or
                            config("perception")["aruco_dictionary"] != scene["aruco_dictionary"]):
                        raise ValueError("生成场地后配置已改变，请重新启动")
                    write_simulator(run, sim)
                else:
                    from .arena import flight_parameters, load
                    from .scene import Scene
                    plan, world = load()
                    if not world.is_file():
                        raise ValueError("缺少基础场地 "+str(world))
                    if not fixed:
                        Scene(Path(tmp)/"templates", plan=plan)
                    public = flight_parameters(plan)
                cfg = simulated(public, sim, (run or Path(tmp))/"templates", sitl=args.sitl)
            else:
                cfg = physical(args.profile or args.legacy_profile, args.vehicle)
            settings = Settings(cfg, simulation=simulating)
            if run:
                if simulating:
                    # The stock controller and MAVROS use fixed API names. Remap the
                    # simulator's publishers and subscribers along with the mission.
                    names = [cfg["topics"][k] for k in ("velocity", "state", "ready", "land")]
                    names.append(cfg["sensors"]["pose_topic"])
                    names.extend(cfg["topics"].get(k, "/uav_ctrl/cmd_"+k) for k in ("pose_ref", "touchdown"))
                    (run/"topics.txt").write_text(" ".join(names)+"\n")
                if settings.fixed:
                    (run/"fixed_route.yaml").write_text(yaml.safe_dump(settings.mission.snapshot(), sort_keys=False))
                with (run/"flight.yaml").open("x", encoding="utf-8") as stream:
                    yaml.safe_dump(cfg, stream, sort_keys=False, allow_unicode=True)
    except (KeyError, TypeError, ValueError, AttributeError, OSError, ImportError, OverflowError,
            yaml.YAMLError, cv2.error) as exc:
        print("巡防配置检查未通过", file=sys.stderr)
        print(exc, file=sys.stderr)
        return 2
    print("配置检查通过（仅离线），读取目录", directory())
    print(f"起飞机头朝向任务二维码，场地航向 {degrees(settings.mission.heading):.2f}°（东为 0°，逆时针为正）")
    if not simulating:
        print("底座机体", cfg["airframe"]["directory"])
    if settings.fixed:
        print("纯定点模式，航点数", len(settings.mission.route), "降落方式 OFFBOARD")
    else:
        print("相机话题", cfg["sensors"]["image_topic"], cfg["sensors"]["info_topic"])
        print("取景点", len(settings.mission.search["points"]), "识别类别", sorted(settings.vision.target_classes))
    print("投放通道", settings.payload.channels, "回执超时 (s)", cfg["servo"]["ack_timeout_s"])
    if not cfg["servo"]["release_feedback_topic"]:
        print("未接入机械脱离反馈，舵机回执只能确认驱动写入。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
