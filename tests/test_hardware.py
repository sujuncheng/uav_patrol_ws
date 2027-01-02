"""Read-only integration with the real base parsers using disposable airframes."""
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
if __package__:
    from .visual_case import VisualCase
else:
    from visual_case import VisualCase
from unittest.mock import patch

import numpy as np
from sensor_msgs.msg import CameraInfo, Image
import yaml

from patrol_mission.configuration import Settings, physical
from patrol_mission.hardware import base_root, camera, vehicle_path, verify_running_base
from patrol_mission.parameters import config, directory, read
from patrol_mission.scene import Scene
from patrol_mission.sensors import calibrated


def write(path, data):
    path.write_text(yaml.safe_dump(data, sort_keys=False))


class BaseProfileTest(VisualCase):
    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.temporary = TemporaryDirectory(prefix="patrol profile ")
        cls.root = Path(cls.temporary.name)
        cls.base = base_root()
        vehicle = cls.root/"source"
        subprocess.run([sys.executable, str(cls.base/"scripts/vehicle.py"), "init", str(vehicle),
                        "--model", "mid360l"], check=True, stdout=subprocess.PIPE)
        mapping = read(vehicle/"mapping.yaml")
        mapping["common"]["time_offset_lidar_to_imu"] = 0.
        mapping["mapping"].update(extrinsic_R=np.eye(3).ravel().tolist(), extrinsic_T=[0., 0., 0.])
        write(vehicle/"mapping.yaml", mapping)
        cam = vehicle/"camera"
        cfg = read(cam/"camera.yaml")
        cfg.update(image_topic="/unit/raw", info_topic="/unit/info", frame_id="unit_optical",
                   width=64, height=48)
        write(cam/"camera.yaml", cfg)
        k = [31., 0., 31., 0., 31., 23., 0., 0., 1.]
        write(cam/"intrinsics.yaml", dict(image_width=64, image_height=48, camera_matrix=dict(data=k),
              distortion_model="plumb_bob", distortion_coefficients=dict(data=[0.]*5),
              rectification_matrix=dict(data=np.eye(3).ravel().tolist()),
              projection_matrix=dict(data=[31, 0, 31, 0, 0, 31, 23, 0, 0, 0, 1, 0])))
        s = math.sqrt(.5)
        write(cam/"extrinsics.yaml", dict(mount_xyz_q=[.04, -.01, -.07, 0., s, 0., s]))
        write(vehicle/"servo/servo.yaml", dict(port="/dev/ttyUSB5", baud=115200))
        frame = read(vehicle/"vehicle.yaml")
        frame["downward_range"] = dict(topic="/unit/range", xyz=[.03, .02, -.04], ground_range=.01)
        write(vehicle/"vehicle.yaml", frame)
        cls.config = cls.root/"config"
        shutil.copytree(directory(), cls.config, ignore=shutil.ignore_patterns("local"))
        Scene(cls.config/"templates")
        settings = read(cls.config/"perception.yaml")
        settings["template_dir"] = "templates"
        write(cls.config/"perception.yaml", settings)

    @classmethod
    def tearDownClass(cls):
        cls.temporary.cleanup()
        super().tearDownClass()

    def setUp(self):
        temp = TemporaryDirectory(dir=self.root)
        self.addCleanup(temp.cleanup)
        self.vehicle = Path(temp.name)/"test_uav"
        shutil.copytree(self.root/"source", self.vehicle)
        self.profile = self.vehicle.parent/"physical.yaml"
        opts = config("physical")
        opts.update(vehicle=str(self.vehicle), calibrated=True, start_channel=4, radius=.24, half_height=.10)
        self.servo_path = self.profile.parent/"servo.yaml"
        board = config("servo")["physical"]
        board.update(idle_deg=[92, 90, 91], ack_timeout_s=1.7, release_feedback_topic="/unit/feedback")
        board["outputs"]["relay"].update(channel=1, position_flu_m=[.04, .05, -.06],
                                         closed_deg=87, open_deg=123, latency_s=.09)
        board["outputs"]["fire"].update(channel=2, position_flu_m=[0, -.07, -.06],
                                        closed_deg=81, open_deg=161, latency_s=.19)
        board["outputs"]["aid"].update(channel=0, position_flu_m=[-.05, 0, -.08],
                                       closed_deg=84, open_deg=100, latency_s=.14)
        write(self.servo_path, dict(physical=board))
        write(self.profile, opts)
        env = patch.dict(os.environ, PATROL_CONFIG_DIR=str(self.config))
        env.start()
        self.addCleanup(env.stop)

    def test_fixed_mode_needs_platform_and_servo_only(self):
        folder = self.profile.parent/"fixed-config"
        folder.mkdir()
        for name in ("runtime", "fixed", "mission", "field"):
            write(folder/(name+".yaml"), config(name))
        write(folder/"fixed.yaml", dict(config("fixed"), enabled=True))
        mapping = read(self.vehicle/"mapping.yaml")
        mapping.setdefault("publish", {})["scan_publish_en"] = False
        write(self.vehicle/"mapping.yaml", mapping)
        (self.vehicle/"camera/camera.yaml").unlink()
        with patch.dict(os.environ, PATROL_CONFIG_DIR=str(folder)):
            cfg = physical(self.profile)
            settings = Settings(cfg)
            self.assertTrue(settings.fixed)
            self.assertIsNone(settings.vision)
            self.assertNotIn("image_topic", cfg["sensors"])
            self.assertNotIn("cloud_topic", cfg["sensors"])
            self.assertEqual(cfg["sensors"]["range_topic"], "/unit/range")
            self.assertEqual(settings.mission.offsets["fire"], [0, -.07, -.06])
            (self.vehicle/"servo/servo.yaml").unlink()
            with self.assertRaisesRegex(ValueError, "舵机"):
                physical(self.profile)

    def test_complete_profile_and_mount(self):
        cfg = physical(self.profile)
        settings = Settings(cfg)
        self.assertEqual(settings.channel, 4)
        self.assertEqual(cfg["airframe"]["model"], "mid360l")
        self.assertNotIn("port", cfg["servo"])
        self.assertEqual(cfg["servo"]["ack_timeout_s"], 1.7)
        self.assertEqual(cfg["servo"]["release_feedback_topic"], "/unit/feedback")
        self.assertEqual(cfg["sensors"]["image_topic"], "/unit/raw")
        self.assertEqual(settings.frames.ground_range, .01)
        self.assertEqual(settings.frames.camera_frame, "unit_optical")
        np.testing.assert_allclose(settings.frames.mount,
                                   [[0, -1, 0], [-1, 0, 0], [0, 0, -1]], atol=1e-8)
        np.testing.assert_allclose(settings.frames.offset, [.04, -.01, -.07])
        self.assertEqual(settings.mission.offsets["aid"], [-.05, 0., -.08])
        self.assertEqual(settings.mission.delays, dict(relay=.09, fire=.19, aid=.14))
        self.assertEqual(settings.payload.angles, [84, 87, 81])
        self.assertEqual(settings.payload.prepare("relay", 3.)[1:], [84, 123, 81])
        self.assertEqual(settings.vision.target_classes, {"airport", "port", "parking", "person", "fire"})
        self.assertEqual(cfg["perception"]["template_dir"], str(self.config/"templates"))
        self.assertEqual(vehicle_path("test_uav"), self.base/"config/vehicles/test_uav")
        self.assertEqual(vehicle_path("config/vehicles/test_uav"), vehicle_path("test_uav"))

    def test_spare_outputs_on_six_channel_board(self):
        board = read(self.servo_path)["physical"]
        board["idle_deg"] = [81, 82, 83, 84, 85, 86]
        board["outputs"]["relay"]["channel"] = 5
        write(self.servo_path, dict(physical=board))
        payload = Settings(physical(self.profile, str(self.vehicle))).payload
        self.assertEqual(payload.angles, [84, 82, 81, 84, 85, 87])
        for role, expected in [("fire", [84, 82, 161, 84, 85, 87]),
                               ("aid", [100, 82, 161, 84, 85, 87]),
                               ("relay", [100, 82, 161, 84, 85, 123])]:
            values = payload.prepare(role, 1.)
            self.assertEqual(values[1:], expected)
            self.assertTrue(payload.confirm(values[0]))

    def test_reject_duplicate_and_missing_outputs(self):
        data = read(self.servo_path)
        data["physical"]["outputs"]["fire"]["channel"] = 1
        write(self.servo_path, data)
        with self.assertRaisesRegex(ValueError, "复用"):
            physical(self.profile)
        self.servo_path.unlink()
        with self.assertRaisesRegex(ValueError, "servo.yaml"):
            physical(self.profile)

    def test_reject_non_downward_or_inconsistent_camera(self):
        mount = self.vehicle/"camera/extrinsics.yaml"
        write(mount, dict(mount_xyz_q=[0., 0., 0., 0., 0., 0., 1.]))
        with self.assertRaisesRegex(ValueError, "向下"):
            camera(self.vehicle)
        path = self.vehicle/"camera/camera.yaml"
        write(path, dict(read(path), width=1920))
        with self.assertRaisesRegex(ValueError, "分辨率"):
            camera(self.vehicle)

    def test_live_camera_info_must_match_camera_profile(self):
        cfg = camera(self.vehicle)
        ref = cfg["camera_info"]
        info = CameraInfo(width=64, height=48, K=ref["K"], D=ref["D"], distortion_model=ref["distortion_model"])
        image = Image(width=64, height=48, encoding="bgr8", step=192, data=bytes(48*192))
        info.header.frame_id = image.header.frame_id = cfg["camera_frame"]
        self.assertEqual(calibrated(image, info, frame=cfg["camera_frame"], expected=ref)[0].shape,
                         (48, 64, 3))
        with self.assertRaisesRegex(ValueError, "frame"):
            calibrated(image, info, frame="different", expected=ref)
        info.K = [36.]+info.K[1:]
        with self.assertRaisesRegex(ValueError, "calibration"):
            calibrated(image, info, expected=ref)

    def test_bound_vehicle_cannot_be_substituted(self):
        with self.assertRaisesRegex(ValueError, "另一架"):
            physical(self.profile, str(self.root/"source"))
        write(self.profile, dict(servo=dict(channel=1)))
        with self.assertRaisesRegex(ValueError, "旧机体"):
            physical(self.profile)

    def test_no_live_profile_or_inherited_simulation_defaults(self):
        with self.assertRaisesRegex(ValueError, "vehicle"):
            physical()
        (self.vehicle/"camera/extrinsics.yaml").unlink()
        with self.assertRaisesRegex(ValueError, "mount_xyz_q"):
            physical(self.profile)

    def test_running_base_must_match_selected_vehicle(self):
        frame = physical(self.profile)["airframe"]
        params = {"/mavros/target_system_id": frame["target_system_id"],
                  "/uav_cam_node/config_file": str(self.vehicle/"camera/camera.yaml"),
                  "/uav_servo_serial": read(self.vehicle/"servo/servo.yaml")}
        verify_running_base(frame, params.get)
        for key, bad in (("/mavros/target_system_id", 91), ("/uav_cam_node/config_file", "/other"),
                         ("/uav_servo_serial", dict(params["/uav_servo_serial"], baud=57600))):
            with self.subTest(key=key), self.assertRaises(ValueError):
                verify_running_base(frame, dict(params, **{key: bad}).get)

    def test_physical_does_not_read_simulator_or_private_placements(self):
        isolated = self.vehicle.parent/"physical config"
        shutil.copytree(self.config, isolated, ignore=shutil.ignore_patterns(
            "objects.yaml", "simulation.yaml", "simulator.yaml", "servo.yaml"))
        with patch.dict(os.environ, PATROL_CONFIG_DIR=str(isolated)):
            cfg = physical(self.profile)
            settings = Settings(cfg)
        self.assertEqual(settings.frames.camera_frame, "unit_optical")
        self.assertEqual(cfg["simulation"], False)
        self.assertEqual(cfg["perception"]["template_dir"], str(isolated/"templates"))
        self.assertNotIn("motion", cfg["mission"])

    def test_physical_cli_materializes_only_resolved_mission_parameters(self):
        run = self.vehicle.parent/"checked"
        run.mkdir()
        result = subprocess.run([sys.executable, "-m", "patrol_mission.configuration",
                                 "--profile", str(self.profile), "--vehicle", str(self.vehicle),
                                 "--config-dir", str(self.config), "--run-dir", str(run)],
                                capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        cfg = read(run/"flight.yaml")
        self.assertEqual(cfg, physical(self.profile))
        self.assertNotIn("port", cfg["servo"])
        self.assertNotIn("fcu_url", cfg["airframe"])
        self.assertFalse((run/"simulator.yaml").exists())
        self.assertFalse((run/"scene.json").exists())
        self.assertFalse(cfg["simulation"])
        self.assertEqual(Settings(cfg).payload.channels, dict(relay=1, fire=2, aid=0))
