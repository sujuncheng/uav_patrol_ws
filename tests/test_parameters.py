"""Exercise configuration loading, ROS startup snapshots and the isolated simulator."""
from collections import deque
import json
from pathlib import Path
import os
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
if __package__:
    from .visual_case import VisualCase
else:
    from visual_case import VisualCase
from unittest.mock import patch

import numpy as np
import yaml

from patrol_mission import arena
from patrol_mission.configuration import Settings
from patrol_mission.mission import Mission
from patrol_mission.parameters import (common, config, directory, public_parameters, read,
                                       simulated, validate_simulator)
from patrol_mission.planning import ColumnMap
from patrol_mission.runner import Round
from patrol_mission.scene import Scene


ROOT = Path(__file__).resolve().parents[1]


class ParameterTest(VisualCase):
    def setUp(self):
        temp = TemporaryDirectory(prefix="patrol config ")
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.cfg = self.root/"custom"
        self.cfg.mkdir()
        for path in directory().glob("*.yaml"):
            shutil.copy(path, self.cfg)
        env = patch.dict(os.environ, PATROL_CONFIG_DIR=str(self.cfg))
        env.start()
        self.addCleanup(env.stop)

    def set_config(self, name, data):
        (self.cfg/(name+".yaml")).write_text(yaml.safe_dump(data, sort_keys=False))

    def test_snapshot_reproduces_alternative_settings(self):
        runtime = config("runtime")
        runtime["topics"]["phase"] = "/custom/status"
        runtime["timing"]["image_s"] = .58
        self.set_config("runtime", runtime)
        task = config("mission")
        task["mission"]["search_z"] = 1.03
        task["mission"]["search"]["points"] = [[1.8, 1.2]]
        task["guidance"]["horizontal_limit"] = .45
        self.set_config("mission", task)
        sim = config("simulator")
        sim["camera"].update(width=800, height=480, focal_px=335., image_topic="/custom/cam")
        sim["sitl"]["guidance"]["horizontal_limit"] = .44
        sim["sitl"]["range"].update(scan_topic="/custom/scan", rays=17)
        self.set_config("simulator", sim)
        self.set_config("perception", dict(config("perception"), aruco_dictionary="DICT_5X5_100"))
        self.set_config("field", dict(config("field"), aruco_id=59))
        run = self.root/"log with spaces"
        run.mkdir()
        subprocess.run([sys.executable, str(ROOT/"scripts/scene.py"), str(run), "--task", "port south"],
                       stdout=subprocess.PIPE, check=True)
        subprocess.run([sys.executable, "-m", "patrol_mission.configuration", "--sitl",
                        "--run-dir", str(run)], stdout=subprocess.PIPE, check=True)
        plan = json.loads((run/"scene.json").read_text())
        scene = Scene(plan=plan)
        frame, k = scene.render(4., (.45, 1.9, 1.03, 0.))
        self.assertEqual(frame.shape, (480, 800, 3))
        self.assertEqual(k[0, 0], 335.)
        cfg = read(run/"flight.yaml")
        self.assertEqual(read(run/"simulator.yaml"), sim)
        for name in ("task", "seed", "targets", "motion", "pillars", "markers"):
            self.assertNotIn(name+":", (run/"flight.yaml").read_text())
        self.assertEqual(cfg["topics"]["phase"], "/custom/status")
        self.assertEqual(cfg["timing"]["image_s"], .58)
        self.assertEqual(cfg["sensors"]["image_topic"], "/custom/cam")
        self.assertEqual(cfg["perception"]["aruco_id"], 59)
        self.assertEqual(cfg["sensors"]["range_topic"], sim["sitl"]["range"]["topic"])
        # Changing the source files cannot change a round already started.
        self.set_config("mission", {})
        self.set_config("perception", {})
        self.set_config("simulator", {})
        loaded = Settings(cfg, simulation=True)
        self.assertEqual(loaded.mission.z, 1.03)
        np.testing.assert_allclose(loaded.mission.views, [[1.8, 1.2]])
        self.assertEqual(loaded.guidance.v, .44)
        self.assertEqual(loaded.mission.land_height, sim["sitl"]["mission"]["land_height"])
        self.assertEqual(loaded.vision.aruco_id, 59)

    def test_move_walls_with_relative_or_fixed_search(self):
        field = config("field")
        field["walls"]["left"]["x"] = 1.1
        field["walls"]["right"]["x"] = 3.5
        self.set_config("field", field)
        cfg = simulated(public_parameters(), config("simulator"), ".")
        mission = Mission(cfg["mission"])
        self.assertAlmostEqual(mission.views[0][0], 1.74)
        cfg["mission"]["search"]["reference_walls_x"] = None
        self.assertAlmostEqual(Mission(cfg["mission"]).views[0][0], 1.64)

    def test_strict_sections_avoid_two_hardware_sources(self):
        params = config("runtime")
        params["sensors"]["camera_xyz"] = [0., 0., 0.]
        self.set_config("runtime", params)
        with self.assertRaisesRegex(ValueError, "runtime.sensors"):
            common(public_parameters())
        path = self.cfg/"mission.yaml"
        path.write_text("guidance: {}\nguidance: {}\n")
        with self.assertRaisesRegex(ValueError, "重复"):
            read(path)

    def test_all_modes_reject_invalid_configuration(self):
        with self.assertRaisesRegex(ValueError, "resolution"):
            ColumnMap(options=dict(config("mission")["mapping"], resolution=0))
        sim = config("simulator")
        sim["camera"]["width"] = True
        with self.assertRaisesRegex(ValueError, "width"):
            validate_simulator(sim)
        cfg = simulated(public_parameters(), config("simulator"), ".")
        cfg["topics"]["velocity"] = cfg["topics"]["start"]
        cfg["mission"]["search"]["points"] = []
        with self.assertRaises(ValueError) as raised:
            Settings(cfg, simulation=True)
        self.assertIn("话题", str(raised.exception))
        self.assertIn("search.points", str(raised.exception))

    def test_board_timeout_is_not_a_mission_constant(self):
        control = SimpleNamespace(releases=deque(), acks=deque(), ack_timeout=1.8,
                                  payload=SimpleNamespace(pending=(31, "fire", 10.)))
        self.assertEqual(Round._verify_servo(control, 11.1), "pending")
        self.assertEqual(Round._verify_servo(control, 11.9), "servo_ack_timeout")

    def test_scene_does_not_depend_on_ros_or_physical_files(self):
        (self.cfg/"physical.yaml").unlink()
        plan, world = arena.load()
        self.assertTrue(world.is_file())
        self.assertEqual(plan["public"]["start"], config("field")["start"])
        self.assertEqual(plan["task"], config("simulation")["task"])

    def test_simulated_servo_has_no_airframe_or_transport_dependency(self):
        board = config("servo")["simulation"]
        board["idle_deg"] = [91, 90, 89, 88, 87, 86]
        board["outputs"]["relay"].update(channel=5, closed_deg=87, open_deg=117,
                                         position_flu_m=[.026, -.018, -.045], latency_s=.08)
        board["outputs"]["fire"].update(channel=3, closed_deg=75, open_deg=123,
                                        position_flu_m=[-.031, .017, -.031], latency_s=.15)
        board["outputs"]["aid"].update(channel=1, closed_deg=88, open_deg=45,
                                       position_flu_m=[.02, -.014, -.06], latency_s=.12)
        self.set_config("servo", {"simulation": board})
        with patch.dict(os.environ, UAV_BASE_WS=str(self.root/"no hardware")):
            cfg = simulated(public_parameters(), config("simulator"), self.root)
        self.assertEqual(cfg["servo"]["closed_deg"], [91, 88, 89, 75, 87, 87])
        self.assertEqual(cfg["servo"]["open_deg"], [91, 45, 89, 123, 87, 117])
        self.assertEqual(cfg["mission"]["servo_latency"], dict(relay=.08, fire=.15, aid=.12))
        self.assertEqual(cfg["mission"]["release_offsets"]["relay"], [.026, -.018, -.045])
        self.assertNotIn("port", cfg["servo"])
        self.assertNotIn("baud", cfg["servo"])
        mission = Mission(cfg["mission"])
        mission.pose = (2., 3., 1., np.pi/2)
        np.testing.assert_allclose(mission._aim((2., 3.), "aid"), (1.986, 2.98))

    def test_invalid_mechanism_never_inherits_a_default(self):
        from patrol_mission.payload import configure_servo
        source = config("servo")
        with self.assertRaisesRegex(ValueError, "channel"):
            configure_servo({}, source, simulation=False)
        for key, value in (("channel", True), ("channel", 9), ("channel", 0),
                           ("position_flu_m", [0, 0]), ("position_flu_m", [float("nan"), 0, 0]),
                           ("open_deg", 90), ("closed_deg", -1), ("open_deg", 181),
                           ("latency_s", -.1), ("latency_s", None)):
            with self.subTest(field=key, value=value):
                source = config("servo")
                source["simulation"]["outputs"]["aid"][key] = value
                with self.assertRaises(ValueError):
                    configure_servo({"mission": {}}, source, simulation=True)
        for key, value in (("port", "/dev/ttyUSB0"), ("baud", 57600), ("idle_deg", [90]*5),
                           ("ack_timeout_s", 0.), ("release_feedback_topic", "")):
            with self.subTest(board_field=key):
                source = config("servo")
                source["simulation"][key] = value
                with self.assertRaises(ValueError):
                    configure_servo({"mission": {}}, source, simulation=True)
