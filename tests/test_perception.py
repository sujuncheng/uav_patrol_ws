"""Camera tests using synthetic, generated imagery. No competition assets."""
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

from patrol_mission.perception import LABELS, Perception, decode_yolo


K = np.array([[600., 0, 320], [0, 600., 240], [0, 0, 1.]])


def down(x=2.5, y=2.5, z=1.5):
    result = np.diag([1., -1., -1., 1.])
    result[:3, 3] = (x, y, z)
    return result


def marker_frame(image, u, v):
    frame = np.full((480, 640), 255, np.uint8)
    n = image.shape[0]
    frame[v:v+n, u:u+n] = image
    return cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)


def texture(index):
    rng = np.random.RandomState(index + 16)
    image = cv2.resize(rng.randint(0, 256, (9, 9), dtype=np.uint8), (144, 144),
                       interpolation=cv2.INTER_LINEAR)
    cv2.putText(image, "APKF+"[index], (34, 105), cv2.FONT_HERSHEY_DUPLEX, 2.5, 0, 8)
    return image


def target_frame(patch, center=(364, 282), yaw=0.):
    frame = np.full((480, 640), 238, np.uint8)
    # Effective focal length = 400 px/m. 60 cm, 48 cm and 36 cm scoring circles.
    for radius, value in [(120, 55), (96, 172), (72, 255)]:
        cv2.circle(frame, center, radius, value, -1)
    x, y = center
    angle = cv2.getRotationMatrix2D((71.5, 71.5), yaw, 1.)
    patch = cv2.warpAffine(patch, angle, (144, 144))
    mask = np.zeros_like(patch)
    cv2.circle(mask, (72, 72), 71, 255, -1)
    cv2.copyTo(patch, mask, frame[y-72:y+72, x-72:x+72])
    return cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)


class CameraTest(unittest.TestCase):
    @unittest.skipUnless(hasattr(cv2, "QRCodeEncoder_create"), "OpenCV QR encoder required")
    def test_qr_exact_text(self):
        reader = Perception({})
        encoder = cv2.QRCodeEncoder_create()
        for text in ("airport north", "port south", "parking north", "airport south",
                     "port north", "parking south", "airport  north", "parking east",
                     "Airport north", "port south\n"):
            qr = cv2.resize(encoder.encode(text), None, fx=8, fy=8, interpolation=0)
            codes = reader.update(8.1, marker_frame(qr, 220, 140), K, down(.45, 1.90))
            if text in {"airport  north", "parking east", "Airport north", "port south\n"}:
                self.assertFalse(codes, text)
                continue
            self.assertEqual(len(codes), 1, text)
            self.assertEqual(codes[0]["kind"], "qr")
            self.assertEqual(codes[0]["text"], text)
            self.assertAlmostEqual(codes[0]["x"], .45, delta=.005)
            self.assertAlmostEqual(codes[0]["y"], 1.90, delta=.005)
            self.assertEqual(codes[0]["t"], 8.1)

    def test_aruco_displaced_from_landing_center(self):
        aruco = cv2.aruco
        marker = (aruco.generateImageMarker if hasattr(aruco, "generateImageMarker")
                  else aruco.drawMarker)
        dictionary = aruco.getPredefinedDictionary(aruco.DICT_5X5_100)
        frame = marker_frame(marker(dictionary, 79, 120), 300, 100)
        cfg = {"aruco_id": 79, "aruco_dictionary": "DICT_5X5_100"}
        obs = Perception(cfg).update(1., frame, K, down(4.30, 4.30))
        self.assertEqual(len(obs), 1)
        self.assertEqual((obs[0]["kind"], obs[0]["id"]), ("aruco", 79))
        self.assertAlmostEqual(obs[0]["x"], 4.40, delta=.005)
        self.assertAlmostEqual(obs[0]["y"], 4.50, delta=.005)
        cfg["aruco_id"] = 78
        self.assertEqual(Perception(cfg).update(1., frame, K, down(4.30, 4.30)), [])
        self.assertEqual(Perception({}).update(1., frame, K, down()), [])

    def test_five_targets_rotation_and_track_height(self):
        with tempfile.TemporaryDirectory() as d:
            for idx, label in enumerate(LABELS):
                directory = Path(d) / label
                directory.mkdir()
                cv2.imwrite(str(directory / "mat.png"), texture(idx))
            reader = Perception({"template_dir": d, "plane_z": {"person": .12}})
            self.assertEqual(reader.target_classes, set(LABELS))
            for i, label in enumerate(LABELS):
                frame = target_frame(texture(i), yaw=26.3 + 81 * i)
                pose = down(z=1.62 if label == "person" else 1.5)
                obs = reader.update(14.2, frame, K, pose)
                self.assertEqual([e["kind"] for e in obs], [label])
                self.assertGreater(obs[0]["confidence"], .8)
                self.assertAlmostEqual(obs[0]["x"], 2.61, delta=.007)
                self.assertAlmostEqual(obs[0]["y"], 2.395, delta=.007)
            blank = np.full((480, 640, 3), 50, np.uint8)
            self.assertFalse(reader.update(2., blank, K, down()))
            self.assertFalse(reader.update(2., target_frame(np.full((144, 144), 127, np.uint8)),
                                           K, down()))

    def test_oblique_view_rectifies_to_the_same_center(self):
        with tempfile.TemporaryDirectory() as d:
            directory = Path(d) / "airport"
            directory.mkdir()
            cv2.imwrite(str(directory / "mat.png"), texture(0))
            reader = Perception({"template_dir": d})
            angle = np.deg2rad(21.)
            c, s = np.cos(angle), np.sin(angle)
            tilted = down()
            tilted[:3, :3] = tilted[:3, :3] @ np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
            tilted[0, 3] -= 1.5 * np.tan(angle)

            def homography(pose):
                return K @ np.linalg.inv(pose)[:3, [0, 1, 3]]

            frame = target_frame(texture(0), center=(320, 240), yaw=57.5)
            warp = homography(tilted) @ np.linalg.inv(homography(down()))
            image = cv2.warpPerspective(frame, warp, (640, 480), borderValue=(238, 238, 238))
            obs = reader.update(1., image, K, tilted)
            self.assertEqual([o["kind"] for o in obs], ["airport"])
            self.assertAlmostEqual(obs[0]["x"], 2.5, delta=.01)
            self.assertAlmostEqual(obs[0]["y"], 2.5, delta=.01)
            self.assertFalse(reader.update(2., image, K, np.zeros((4, 4))))

    def test_bad_geometry_or_no_library_yields_no_target(self):
        frame = target_frame(texture(0))
        reader = Perception({})
        self.assertFalse(reader.target_classes)
        self.assertFalse(reader.update(2., frame, K, down()))
        self.assertFalse(reader.update(2., frame, np.zeros((3, 3)), down()))
        self.assertFalse(reader.update(2., frame, K, np.full((4, 4), np.nan)))
        with self.assertRaises(ValueError):
            Perception({"aruco_dictionary": "DICT_NONE"})
        with self.assertRaises(ValueError):
            Perception({"plane_z": {"person": float("nan")}})
        with self.assertRaises(ValueError):
            Perception({"template_dir": "/missing-patrol-data"})

    def test_yolo_layout_scale_ambiguity_and_nms(self):
        raw = np.array([[[240, 210, 40, 40, .95, .99, .01],
                         [241, 211, 39, 39, .90, .98, .01],
                         [350, 200, 40, 40, .75, .05, .95],
                         [501, 310, 38, 38, .95, .98, .96]]], dtype=np.float32)
        for tensor in (raw, np.delete(raw, 4, axis=2).transpose(0, 2, 1)):
            obs = decode_yolo(tensor, ["fire", "person"], .65, .5, (0, 80))
            self.assertEqual([r[0] for r in obs], ["fire", "person"])
            np.testing.assert_allclose(obs[0][2], (480, 260))
            np.testing.assert_allclose(obs[1][2], (700, 240))
        with self.assertRaises(ValueError):
            decode_yolo(raw, LABELS, .65, .5, (0, 80))


if __name__ == "__main__":
    unittest.main()
