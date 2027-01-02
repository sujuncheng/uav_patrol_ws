"""End-to-end camera rendering and target/QR/ArUco recognition."""
import math
import tempfile
import unittest
if __package__:
    from .visual_case import VisualCase
else:
    from visual_case import VisualCase

import cv2
import numpy as np

from patrol_mission.perception import Perception
from patrol_mission.scene import Scene


def field_from_camera(x, y, z, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[s, -c, 0, x], [-c, -s, 0, y], [0, 0, -1, z], [0, 0, 0, 1]])


@unittest.skipUnless(hasattr(cv2, "QRCodeEncoder_create"), "OpenCV QR encoder required")
class SceneTest(VisualCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.scene = Scene(temp.name)
        self.reader = Perception(dict(template_dir=temp.name, plane_z={"person": .08},
                                      aruco_id=7))

    def observe(self, t, x, y, yaw, z=1.15):
        pose = (x, y, z, yaw)
        bgr, K = self.scene.render(t, pose)
        return self.reader.update(t, bgr, K, field_from_camera(*pose))

    def test_printed_targets_off_axis(self):
        for t, yaw in [(0., 0.), (3.91, 1.04), (11., math.pi / 2)]:
            for kind, (x, y) in self.scene.targets(t).items():
                obs = self.observe(t, x - .17, y + .08, yaw)
                matches = [d for d in obs if d["kind"] == kind]
                self.assertEqual(len(matches), 1, (t, kind, obs))
                self.assertAlmostEqual(matches[0]["x"], x, delta=.01)
                self.assertAlmostEqual(matches[0]["y"], y, delta=.01)

    def test_qr_and_landing_pads(self):
        for yaw in (0., math.pi / 2):
            qr = self.observe(0., .45, 1.90, yaw)
            self.assertIn("airport north", [d.get("text") for d in qr])
            for y in (.7, 4.3):
                obs = self.observe(1.2, 4.3, y, yaw)
                markers = [d for d in obs if d["kind"] == "aruco"]
                self.assertEqual([d["id"] for d in markers], [7])
                self.assertTrue(.05 < math.hypot(markers[0]["x"]-4.3,
                                                 markers[0]["y"]-y) < .20)

    def test_cloud_keeps_both_doors_open(self):
        points = self.scene.cloud()
        self.assertEqual(points.shape[1], 3)
        for x, yc in ((1., 1.9), (3.4, 3.1)):
            face = points[np.abs(points[:, 0] - x) < .03]
            self.assertGreater(len(face), 1000)
            inside = ((np.abs(face[:, 1] - yc) < .499)
                      & (face[:, 2] > .25) & (face[:, 2] < 1.25))
            self.assertFalse(inside.any())
        self.assertEqual(np.count_nonzero(points[:, 2] > 1.79), 16 * 5)

    def test_seeded_variation(self):
        with tempfile.TemporaryDirectory() as tmp:
            variant = Scene(tmp, "parking south", seed=8)
            self.assertFalse(np.array_equal(variant.cloud(), self.scene.cloud()))
            self.assertNotEqual(variant.targets(0.), self.scene.targets(0.))
            pose = (.45, 1.9, 1.15, 0.)
            image, K = variant.render(1., pose)
            obs = self.reader.update(1., image, K, field_from_camera(*pose))
            self.assertIn("parking south", [d.get("text") for d in obs])


if __name__ == "__main__":
    unittest.main()

