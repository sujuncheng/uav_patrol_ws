"""World generation and fixture integration, no ROS master or hardware."""
import json
import runpy
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
if __package__:
    from .visual_case import VisualCase
else:
    from visual_case import VisualCase
from xml.etree import ElementTree as ET

import numpy as np
import yaml

from patrol_mission import arena
from patrol_mission.scene import Scene
from patrol_mission.mission import Mission
from patrol_mission.sensors import Frames

ROOT = Path(__file__).resolve().parents[1]
CFG = ROOT / "config"


def pose(node):
    return np.fromstring(node.findtext("pose"), sep=" ")


def size(node):
    return np.fromstring(node.findtext("geometry/box/size"), sep=" ")


class WorldTest(VisualCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="v9 world ")
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.cfg = yaml.safe_load((CFG/"simulation.yaml").read_text())
        self.cfg.update(yaml.safe_load((CFG/self.cfg.pop("field")).read_text()))
        self.objects = yaml.safe_load((CFG/"objects.yaml").read_text())

    def generate(self, *args):
        public = self.root/"config.yaml"
        field = self.root/"field.yaml"
        public.write_text(yaml.safe_dump(self.cfg))
        field.write_text(yaml.safe_dump(self.objects))
        subprocess.run([sys.executable, str(ROOT/"scripts/scene.py"), str(self.root),
                        "--config", str(public), "--objects", str(field), *args],
                       check=True, stdout=subprocess.PIPE)
        self.plan = json.loads((self.root/"scene.json").read_text())
        self.params = yaml.safe_load((self.root/"public.yaml").read_text())
        self.world = ET.parse(self.root/"patrol.world").find("world")
        self.scene = Scene(plan=self.plan)
        self.mission = Mission(self.params["mission"])
        self.assertEqual(self.mission.start, tuple(self.plan["public"]["start"]))
        np.testing.assert_allclose(Frames(self.params["sensors"]).origin, [*self.mission.start, 0])
        spawn = np.fromstring((self.root/"spawn.txt").read_text(), sep=" ")
        dx, dy = np.subtract(self.mission.qr, self.mission.start)
        np.testing.assert_allclose(spawn, [*self.mission.start, np.arctan2(dy, dx)])
        self.assertAlmostEqual(self.mission.heading, spawn[2])
        for key in ("gates", "targets", "motion", "markers", "pillars", "task", "layout", "seed"):
            self.assertNotIn(key+":", (self.root/"public.yaml").read_text())
        for i, xy in enumerate(self.plan["pillars"], 1):
            model = self.model(f"T{i}")
            np.testing.assert_allclose(pose(model)[:2], xy)
            self.assertEqual(len(model.findall("link/collision")), 1)
            for el in ("collision", "visual"):
                shape = model.find("link/"+el)
                np.testing.assert_allclose(size(shape), [.2, .2, 1.8])
                self.assertAlmostEqual(pose(shape)[2], .9)
        self.assertTrue((self.root/"assets/textures/carpet.png").is_file())
        self.assertEqual(self.world.findtext("physics/max_step_size"), "0.004")
        self.assertFalse(self.world.findall(".//plugin"))
        for name in ("T1", "T2"):
            px, py = self.objects["pillars"][name]
            pts = self.scene.cloud()
            self.assertTrue(np.any((np.abs(pts[:, 0]-px) < .101) &
                                   (np.abs(pts[:, 1]-py) < .101) & (pts[:, 2] > 1.78)))

    def model(self, name):
        obj = self.world.find("model[@name='%s']" % name)
        self.assertIsNotNone(obj, name)
        return obj

    def invalid(self):
        path = self.root/"broken.yaml"
        path.write_text(yaml.safe_dump(self.objects))
        with self.assertRaises(ValueError):
            arena.load(objects=path)

    def test_review_uses_the_full_footprint_and_finite_wall(self):
        overlaps = runpy.run_path(str(ROOT/"scripts/review.py"))["overlaps_wall"]
        wall = self.cfg["walls"]["right"]
        self.assertFalse(overlaps(3.13, .59, wall, .25))  # Parking board south of the wall.
        self.assertTrue(overlaps(3.13, 1.38, wall, .25))  # Guard reaches the wall end.
        ys = np.array([.59, 1.38, 3.1, 4.90, 5.26])
        np.testing.assert_array_equal(overlaps(np.full_like(ys, 3.13), ys, wall, .25),
                                      [False, True, True, True, False])
        self.assertFalse(overlaps(3.1, 3.1, wall, .25))

    def test_review_detects_uncommanded_changes_of_heading(self):
        verify = runpy.run_path(str(ROOT/"scripts/review.py"))["review_heading"]
        heading = np.pi/2
        spawn = self.root/"spawn.txt"
        trace = [dict(state="TAKEOFF", pose=[.45, .7, 0., heading-.01],
                      goal=[.45, .7, 1.15, heading])]
        spawn.write_text(".45 .7 0")
        with self.assertRaisesRegex(ValueError, "Spawn"):
            verify(self.root, self.cfg, trace)
        spawn.write_text(f".45 .7 {heading}")
        report = verify(self.root, self.cfg, trace)
        self.assertAlmostEqual(report["target_deg"], 90.)
        self.assertAlmostEqual(report["max_error_to_qr_deg"], np.degrees(.01))
        trace[0]["goal"][-1] = 0.
        with self.assertRaisesRegex(ValueError, "heading"):
            verify(self.root, self.cfg, trace)

    def test_invalid_columns(self):
        self.objects["pillars"]["T1"] = self.objects["pillars"]["T2"]
        self.invalid()
        self.objects["pillars"]["T1"] = [float("nan"), 2]
        self.invalid()
        path = self.root/"duplicate.yaml"
        path.write_text("T1: 1\nT1: 2\n")
        with self.assertRaises(ValueError):
            arena.read(path)

    def test_published_map_and_hidden_placements(self):
        import cv2
        self.cfg.update(start=[.5, .65], qr=[.39, 1.75], aruco_id=12, rail_center=[4.18, 2.53])
        self.cfg["walls"]["left"].update(x=1.04, door_y=1.87)
        self.objects["targets"]["airport"] = [2.49, 3.31]
        self.objects["pillars"]["T1"] = [1.77, 3.06]
        self.objects["marker_offsets"]["north"] = [-.07, .08]
        self.generate("--task", "parking south")
        np.testing.assert_allclose(pose(self.model("target_airport"))[:2], (2.49, 3.31))
        np.testing.assert_allclose(pose(self.model("task_qr"))[:2], self.mission.qr)
        np.testing.assert_allclose(pose(self.model("marker_north"))[:2], (4.23, 4.38))
        self.assertEqual(self.params["perception"]["aruco_id"], 12)
        self.assertEqual(self.mission.circles["north"], [4.30, 4.30])
        self.assertEqual(self.scene.targets(0.)["airport"], (2.49, 3.31))
        self.assertEqual(self.mission.doors[0], (1.04, 1.87))
        self.assertEqual(self.mission.rail, (4.18, 2.53))
        for i, name in enumerate(("left", "right")):
            wall = self.model("wall_"+name)
            np.testing.assert_allclose(pose(wall)[:2], self.mission.doors[i])
            parts = wall.findall("link/collision")
            self.assertEqual(len(parts), 4)
            self.assertAlmostEqual(sum(np.prod(size(v)) for v in parts), .052*(1.5*3.4-1.))
            for part in parts:
                _, y, z = pose(part)[:3]
                thickness, width, height = size(part)
                self.assertAlmostEqual(thickness, .052)
                self.assertTrue(abs(y)-width/2 >= .5-1e-8 or abs(z-.75)-height/2 >= .5-1e-8)
        for key in ("person", "airport", "port", "parking", "fire", "task_qr"):
            tex = cv2.imread(str(self.root/"assets/textures"/(key+".png")))
            np.testing.assert_array_equal(self.scene.prints[key], tex)
        self.assertEqual(cv2.QRCodeDetector().detectAndDecode(self.scene.prints["task_qr"])[0],
                         "parking south")

    def test_rail_delay_and_reflection(self):
        self.objects["motion"].update(travel=1., initial=-.20, speed=.30, delay=1., direction="south")
        self.generate()
        for t, y in [(0, 2.3), (1, 2.3), (2, 2.), (4, 2.6), (5, 2.9)]:
            np.testing.assert_allclose(self.scene.targets(t)["person"], (4.30, y))
        np.testing.assert_allclose(pose(self.model("target_person"))[:3], (4.30, 2.30, .08))
        self.assertEqual(self.model("target_person").findtext("link/kinematic"), "true")

    def test_invalid_objects(self):
        self.objects["marker_offsets"]["south"] = [.2, .2]
        self.invalid()
        self.objects["marker_offsets"]["south"] = [0, 0]
        self.objects["motion"]["initial"] = .85
        self.invalid()
        self.objects["motion"]["initial"] = 0.
        self.objects["targets"]["fire"] = self.objects["pillars"]["T1"]
        self.invalid()
