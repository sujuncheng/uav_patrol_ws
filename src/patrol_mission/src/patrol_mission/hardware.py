"""Read-only adapters for uav_base_ws. No driver, serial device or ROS master is opened."""
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
from tf.transformations import quaternion_matrix

from .parameters import keys, number, read


def base_root():
    return Path(os.environ.get("UAV_BASE_WS", "~/uav_base_ws")).expanduser().resolve()


def vehicle_path(name):
    if not name or not str(name).strip():
        raise ValueError("请使用 --vehicle <底座机体名或目录> 或填写 physical.yaml 的 vehicle")
    path = Path(name).expanduser()
    if not path.is_absolute():
        if len(path.parts) == 1:
            path = Path("config/vehicles") / path
        path = base_root() / path
    return path.resolve()


def platform(vehicle, *, require_cloud=True):
    # Use the base CLI for its own LIO, FCU, target system and controller checks.
    result = subprocess.run([sys.executable, str(base_root()/"scripts/vehicle.py"), "platform",
                             str(vehicle), "--with-system-id"], capture_output=True, text=True)
    if result.returncode:
        raise ValueError(result.stderr.strip() or "底座平台档案校验失败")
    if require_cloud and read(vehicle/"mapping.yaml").get("publish", {}).get("scan_publish_en") is False:
        raise ValueError("mapping.yaml 禁用了巡防所需的配准点云")
    controller = vehicle/"control.yaml"
    if controller.is_file() and read(controller).get("if_physical", True) is not True:
        raise ValueError("机体 control.yaml 未启用实机控制模式")
    lines = result.stdout.splitlines()
    return dict(model=lines[0], target_system_id=int(lines[-1]))


def camera(vehicle):
    from uav_cam.configuration import (camera_file, capture_options, load_camera_config,
                                       mount_pose, read_intrinsics)
    source = vehicle/"camera/camera.yaml"
    read(source)  # Reject duplicate fields before the base reader processes the profile.
    cfg = load_camera_config(source)
    capture = capture_options(cfg)
    path = camera_file(cfg, "calibration_file", "intrinsics.yaml")
    if not path:
        raise ValueError("缺少相机内参，请使用底座标定 camera/intrinsics.yaml")
    read(path)
    info = read_intrinsics(path)
    if any(info[k] != capture[k] for k in ("width", "height")):
        raise ValueError("camera.yaml 分辨率与相机内参不一致")
    if not np.allclose(info["K"][6:], [0., 0., 1.]):
        raise ValueError("相机矩阵 K 最后一行错误")
    lengths = {"plumb_bob": (4, 5, 8, 12, 14), "rational_polynomial": (8, 12, 14),
               "equidistant": (4,)}
    if len(info["D"]) not in lengths.get(info["distortion_model"], ()):
        raise ValueError("不支持的畸变模型或系数数量")
    for key in ("publish_tf", "publish_rectified"):
        if key in cfg and type(cfg[key]) is not bool:
            raise ValueError(key + " 必须是布尔值")
    number(cfg["fps"], "camera.fps", .001, 1000.)
    if cfg.get("publish_rectified"):
        # The base's optional rectified stream uses R and P, even though patrol consumes raw.
        rotation = np.asarray(info["R"]).reshape(3, 3)
        if (min(info["P"][0], info["P"][5]) <= 0 or len(info["D"]) > 8
                or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-4)):
            raise ValueError("底座相机启用矫正图时需要有效的 R、P 和畸变参数")
    names = [cfg[k] for k in ("base_frame", "camera_link", "frame_id")]
    if any(not isinstance(v, str) or not v.strip() for v in names) or len(set(names)) < 3:
        raise ValueError("相机的三个坐标系必须非空且各不相同")
    topics = [cfg["image_topic"], cfg["info_topic"]]
    if cfg.get("publish_rectified"):
        topics.append(cfg["rect_topic"])
    if len(set(topics)) != len(topics):
        raise ValueError("相机话题冲突")
    # Use the surveyed rigid pose even if another node owns the static TF.
    if cfg.get("mount_xyz_q") is None:
        extrinsics = camera_file(cfg, "extrinsics_file", "extrinsics.yaml")
        if extrinsics:
            read(extrinsics)
    pose = mount_pose(dict(cfg, publish_tf=True))
    if pose is None:
        raise ValueError("缺少 camera/extrinsics.yaml 的实测 mount_xyz_q")
    # uav_cam publishes base -> camera_link (FLU) -> optical (right, down, forward).
    optical = quaternion_matrix([-.5, .5, -.5, .5])[:3, :3]
    rotation = quaternion_matrix(pose[3:])[:3, :3] @ optical
    # A horizontal optical axis may have a tiny negative z after composition.
    if rotation[2, 2] >= -1e-5:
        raise ValueError("巡防要求相机光轴向下，请检查 camera_link 安装四元数")
    return dict(image_topic=cfg["image_topic"], info_topic=cfg["info_topic"],
                camera_frame=cfg["frame_id"], camera_xyz=pose[:3],
                body_from_optical=rotation.tolist(), camera_info=info)


def physical_hardware(vehicle, *, fixed=False):
    from uav_servo.configuration import load_servo_config
    errors = []

    def check(name, fn):
        try:
            return fn(vehicle)
        except (KeyError, TypeError, ValueError, OSError, IndexError, AttributeError) as exc:
            errors.append(f"{name}  {exc}")

    link = check("底座", lambda path: platform(path, require_cloud=not fixed))
    sensors = {} if fixed else check("相机", camera)
    serial = check("舵机串口", load_servo_config)
    if errors:
        raise ValueError(str(vehicle) + "\n" + "\n".join(errors))
    keys(serial, ("port", "baud"), "底座 servo/servo.yaml")
    ranging = read(vehicle/"vehicle.yaml").get("downward_range")
    if ranging is not None:
        keys(ranging, ("topic", "ground_range", "xyz"), "downward_range")
        if not ranging["topic"]:
            raise ValueError("未使用下视测距时请省略 downward_range")
        sensors.update(range_topic=ranging["topic"], ground_range=ranging["ground_range"],
                       range_xyz=ranging["xyz"])
    return dict(airframe=dict(directory=str(vehicle), **link), sensors=sensors)


def verify_running_base(airframe, get_param, *, fixed=False):
    """Reject conflicting identities exposed by standard base nodes, before any command."""
    from uav_servo.configuration import load_servo_config
    directory = Path(airframe["directory"])
    system_id = get_param("/mavros/target_system_id", None)
    if system_id is not None and int(system_id) != airframe["target_system_id"]:
        raise ValueError("MAVROS 目标系统 ID 与选定机体不一致")
    camera_path = None if fixed else get_param("/uav_cam_node/config_file", None)
    if camera_path and Path(camera_path).resolve() != (directory/"camera/camera.yaml").resolve():
        raise ValueError("底座相机进程使用了另一份机体配置")
    board = get_param("/uav_servo_serial", None)
    if board is not None:
        expected = load_servo_config(directory)
        if not isinstance(board, dict) or any(board.get(k) != v for k, v in expected.items()):
            raise ValueError("舵机桥与选定机体的 servo.yaml 不一致，请用底座 --vehicle 启动")
