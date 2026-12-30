"""Shared startup checks. No node, topic, service or flight hardware is opened here."""
import argparse
from pathlib import Path
import sys

import cv2
import yaml

from .control import Guidance
from .mission import Mission
from .perception import Perception
from .sensors import Frames
from .payload import Payloads
from .perception import LABELS


class Settings:
    def __init__(self, cfg, *, simulation=False):
        if not isinstance(cfg, dict):
            raise ValueError("车辆配置须为 YAML 映射")
        issues = []
        if not simulation:
            if cfg.get("calibrated") is not True:
                issues.append("calibrated 未启用。请先完成实际测量和无桨验证")
            if cfg.get("simulation", False) is not False or cfg.get("sitl", False) is not False:
                issues.append("实机配置不能启用 simulation 或 sitl")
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

        self.mission = load("mission", Mission)
        self.guidance = load("guidance", Guidance)
        self.frames = load("sensors", Frames)
        self.vision = load("perception", Perception)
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


def main():
    parser = argparse.ArgumentParser(description="离线检查实机 YAML，不连接飞控或 ROS Master")
    parser.add_argument("vehicle", type=Path)
    args = parser.parse_args()
    try:
        cfg = yaml.safe_load(args.vehicle.read_text(encoding="utf-8"))
        settings = Settings(cfg)
    except (ValueError, OSError, yaml.YAMLError) as exc:
        print("配置检查未通过", file=sys.stderr)
        print(exc, file=sys.stderr)
        return 2
    print("配置文件可解析，尚未检查实际设备、话题、定位和飞行状态。")
    print("启动方式", "RC 通道 "+str(settings.channel) if settings.channel else "机载 Trigger")
    print("相机光心偏移 (m)", settings.frames.offset.tolist())
    print("机身半径和规划半径 (m)", settings.mission.radius, settings.mission.pad)
    print("投放通道", settings.payload.channels)
    print("识别类别", sorted(settings.vision.target_classes))
    if not cfg["servo"].get("release_feedback_topic"):
        print("未接入机械脱离反馈，舵机回执只能确认指令写入。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
