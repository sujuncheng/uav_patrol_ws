"""Patrol state-machine and closed-loop camera regression tests."""
import math
import unittest
if __package__:
    from .visual_case import VisualCase
else:
    from visual_case import VisualCase

import cv2

from patrol_mission.mission import Mission
from patrol_mission.parameters import config
from patrol_mission.simulation import run

FIELD = config("field")
START, CIRCLES, QR = FIELD["start"], FIELD["circles"], FIELD["qr"]


class PatrolMissionTest(VisualCase):
    @unittest.skipUnless(hasattr(cv2, "QRCodeEncoder_create"), "OpenCV QR encoder required")
    def test_complete_camera_course(self):
        trial = run("airport north", 0)
        self.assertEqual(trial["state"], "DONE", trial["abort"])
        self.assertEqual(len(trial["columns"]), 5)
        events = trial["events"]
        names = [e["event"] for e in events]
        self.assertEqual(names[0:2], ["takeoff", "task_code"])
        self.assertEqual(names[-3:], ["landing_marker", "request_land", "touchdown"])
        self.assertEqual([e["wall"] for e in events if e["event"] == "door_pass"], [1, 2])
        drops = [e for e in events if e["event"] == "release"]
        self.assertEqual(len(drops), 3)
        self.assertEqual({e["payload"]: e["detection"]["kind"] for e in drops},
                         {"relay": "airport", "fire": "fire", "aid": "person"})
        self.assertTrue(all(e["error_m"] <= .18 for e in drops))
        self.assertLessEqual(events[0]["time"], 30.)
        self.assertLessEqual(trial["elapsed"] - events[0]["time"], 300.)
        self.assertLess(math.dist(trial["pose"][:2], CIRCLES["north"]), .08)
        self.assertAlmostEqual(trial["pose"][3], math.atan2(QR[1]-START[1], QR[0]-START[0]))

    def test_launch_bearing_is_held_even_when_crossing_the_qr(self):
        for dx, dy in [(0., 1.20), (-.10, 1.1), (.15, 1.1), (0., -.30)]:
            with self.subTest(offset=(dx, dy)):
                m = Mission({"field": {"qr": [START[0]+dx, START[1]+dy]}})
                expected = math.atan2(dy, dx)
                for t, pos in enumerate([(*START, 0.), (*START, m.z), (*m.qr, m.z),
                                         (m.qr[0]+.02, m.qr[1]+.03, m.z)]):
                    result = m.tick(float(t), (*pos, 0.), [], [])
                    self.assertAlmostEqual(result["goal"][3], expected)
        with self.assertRaisesRegex(ValueError, "二维码"):
            Mission({"field": {"qr": list(START)}})

    def test_truss_turn_reserves_tracking_space_without_reducing_margin(self):
        # Regress the turn between two camera views, where speed tracking
        # consumed the former 55 mm gap to the protected truss.
        column = (1.556, 3.026, 1.756, 3.226)
        trial = Mission({})
        trial.liftoff = .5
        trial.state = "SEARCH"
        trial.task, trial.relay, trial.circle = "port north", "port", CIRCLES["north"]
        trial.scan_goal = (1.68, 4.30)
        first = trial.tick(12., (1.68, 1.90, 1.15, 0.), [], [column])
        self.assertGreater(first["goal"][0]-column[2]-trial.pad, .12)
        next_step = trial.tick(13., first["goal"], [], [column])
        self.assertGreater(next_step["goal"][1], column[3]+trial.pad)
        drift = trial.tick(14., (2.12, 2.95, 1.15, 0.), [], [column])
        self.assertEqual(drift["goal"], next_step["goal"])
        unsafe = trial.tick(15., (2.03, 2.97, 1.15, 0.), [], [column])
        self.assertEqual(unsafe["abort"], "no_safe_path")
        self.assertIsNone(unsafe["goal"])
        with self.assertRaises(ValueError):
            Mission({"tracking_reserve": -.01})

    def test_search_standoff_when_first_legal_view_is_too_tight(self):
        # The obstacle permits a view at x=2.02 with only 35 mm of tracking
        # space. A slightly farther camera viewpoint covers the same strip.
        trial = Mission({})
        trial.liftoff = .5
        trial.state = "SEARCH"
        trial.task, trial.relay, trial.circle = "airport south", "airport", CIRCLES["south"]
        trial.scan_index = 1
        column = (1.49, 3.046, 1.69, 3.246)
        trial.tick(19., (1.64, 2., 1.15, 0.), [], [column])
        self.assertLess(math.dist(trial.scan_goal, (2.18, 3.1)), 1e-8)
        self.assertTrue(trial.wide.clear(trial.scan_goal, trial.scan_goal))

    def test_timing_geofence_and_invalid_clock(self):
        start = (*START, 0., 0.)
        self.assertTrue(Mission({}).tick(30.01, start, [], [])["abort"])
        self.assertTrue(Mission({}).tick(0., (-.1, .7, .1, 0.), [], [])["abort"])
        mission = Mission({})
        self.assertFalse(mission.tick(30., (*START, .10, 0.), [], [])["abort"])
        result = mission.tick(330.01, (*START, .10, 0.), [], [])
        self.assertEqual(result["abort"], "patrol_timeout")
        self.assertFalse(result["goal"])
        mission = Mission({})
        mission.tick(1., start, [], [])
        self.assertEqual(mission.tick(.9, start, [], [])["abort"], "invalid_clock")

    def test_repeated_or_stale_qr_cannot_confirm(self):
        mission = Mission({})
        mission.tick(.2, (*START, 1.15, 0.), [], [])
        frame = dict(kind="qr", text="parking south", t=1., x=QR[0], y=QR[1])
        pose = (*QR, 1.15, 0.)
        for t in [1., 1.1, 1.2, 1.3, 1.8, 2., 2.2]:
            self.assertEqual(mission.tick(t, pose, [frame], [])["state"], "QR")
        self.assertIsNone(mission.task)
        for t in [2.4, 2.6, 2.8, 3., 3.2]:
            mission.tick(t, pose, [dict(frame, t=t)], [])
        self.assertEqual(mission.task, "parking south")
        self.assertEqual(mission.circle, CIRCLES["south"])

    def test_equal_marker_id_on_other_circle_is_rejected(self):
        mission = Mission({})
        mission.liftoff = .1
        mission.state = "MARKER"
        mission.task = "port north"
        mission.circle = CIRCLES["north"]
        pose = (*mission.circle, 1.15, 0.)
        for i in range(10):
            t = 80. + .2*i
            frame = dict(kind="aruco", id=7, t=t, x=4.30, y=.70)
            result = mission.tick(t, pose, [frame], [])
            self.assertEqual(result["state"], "MARKER")
            self.assertFalse(result["land"])
        for i in range(8):
            t = 82. + .2*i
            result = mission.tick(t, pose, [dict(frame, t=t, y=4.30)], [])
        self.assertEqual(result["state"], "DESCEND")

    def test_obstructed_exit_selects_bypass(self):
        mission = Mission({})
        mission.liftoff = .1
        mission.state = "APPROACH"
        obstacle = (1.31, 1.8, 1.51, 2.)
        result = mission.tick(10., (*QR, .75, 0.), [], [obstacle])
        self.assertEqual(result["state"], "BYPASS")
        self.assertEqual(result["events"][0]["event"], "bypass")
        self.assertGreater(result["goal"][1], 3.4)
        self.assertLess(result["goal"][2], 1.5)


if __name__ == "__main__":
    unittest.main()
