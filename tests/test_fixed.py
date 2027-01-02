"""Fixed-course, actuator and handover checks. No ROS Master or vehicle needed."""
import copy
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch
from xml.etree import ElementTree as ET

from geometry_msgs.msg import PoseStamped
import numpy as np
import rospy
import yaml

from patrol_mission import arena
from patrol_mission.configuration import Settings
from patrol_mission.fixed import selected
from patrol_mission.parameters import TASK_CODES, config, directory, read, simulated
from patrol_mission.planning import intersects
from patrol_mission.runner import Round
from patrol_mission.sensors import Sensors
from patrol_mission.simulation import run


ROOT = Path(__file__).resolve().parents[1]


class FixedCourse(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory(prefix="patrol fixed ")
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        folder = self.root/"config"
        folder.mkdir()
        for f in directory().glob("*.yaml"):
            shutil.copy(f, folder)
        env = patch.dict(os.environ, PATROL_CONFIG_DIR=str(folder))
        env.start()
        self.addCleanup(env.stop)
        self.fixed = dict(config("fixed"), enabled=True)
        self.write()

    def write(self):
        (directory()/"fixed.yaml").write_text(yaml.safe_dump(self.fixed, sort_keys=False))

    def settings(self, task=None, sitl=False):
        plan, _ = arena.load(task=task)
        return simulated(arena.flight_parameters(plan), config("simulator"), self.root, sitl=sitl)

    def test_off_isolation_and_legacy(self):
        self.fixed = dict(enabled=False, qr="invalid", pillars=[])
        self.write()
        self.assertIsNone(selected())
        plan, _ = arena.load(seed=3)
        self.assertNotIn("fixed", plan)
        cfg = self.settings()
        self.assertIn("perception", cfg)
        self.assertIn("mapping", cfg["sensors"])
        self.assertNotIn("fixed", cfg)
        self.fixed["enabled"] = "false"
        self.write()
        with self.assertRaisesRegex(ValueError, "enabled"):
            selected()
        (directory()/"fixed.yaml").unlink()
        self.assertIsNone(selected())

    def test_without_visual_files_or_workers(self):
        for name in ("perception.yaml", "objects.yaml"):
            (directory()/name).unlink()
        with patch("patrol_mission.configuration.Perception") as detect, \
                patch("patrol_mission.configuration.ColumnMap") as mapper, \
                patch("patrol_mission.sensors.ColumnMap") as columns, \
                patch("patrol_mission.sensors.Thread") as worker, \
                patch("rospy.Subscriber") as sub:
            cfg = self.settings()
            settings = Settings(cfg, simulation=True)
            self.assertIsNone(settings.vision)
            self.assertIsNone(settings.guidance)
            self.assertNotIn("perception", cfg)
            self.assertNotIn("mapping", cfg["sensors"])
            Sensors(cfg["sensors"], settings.vision)
            self.assertEqual([c.args[0] for c in sub.call_args_list], [cfg["sensors"]["pose_topic"]])
            for mocked in (detect, mapper, columns, worker):
                mocked.assert_not_called()
        with self.assertRaises(ValueError):
            arena.load(seed=4)
        with self.assertRaises(ValueError):
            arena.load(objects="other.yaml")

    def test_all_six_no_images_or_mapping(self):
        with patch("patrol_mission.simulation.Scene") as scene, \
                patch("patrol_mission.simulation.Perception") as perception, \
                patch("patrol_mission.simulation.ColumnMap") as mapper:
            for task in sorted(TASK_CODES):
                with self.subTest(task=task):
                    trial = run(task)
                    self.assertEqual(trial["state"], "DONE", trial["abort"])
                    self.assertLess(trial["elapsed"], 300)
                    events = trial["events"]
                    get = lambda key: [e for e in events if e["event"] == key]
                    self.assertEqual(get("qr_detected")[0]["message"], "检测到二维码")
                    self.assertEqual(get("task_code")[0]["message"], "扫描出二维码内容为："+task)
                    self.assertEqual([e["wall"] for e in get("door_pass")], [1, 2])
                    codes = get("identified")
                    drops = [e for e in codes if e["should_drop"]]
                    label, side = task.split()
                    self.assertEqual({e["payload"]: e["label"] for e in drops},
                                     {"relay": label, "fire": "fire", "aid": "person"})
                    self.assertEqual(len(drops), 3)
                    self.assertEqual(drops[-1]["label"], "person")
                    self.assertLess(drops[1]["time"], get("door_pass")[1]["time"])
                    self.assertLess(get("door_pass")[1]["time"], drops[2]["time"])
                    self.assertEqual(len(get("release")), 3)
                    self.assertTrue(all(e["error_m"] < .10 for e in get("release")))
                    if label == "parking":
                        self.assertEqual([e["label"] for e in codes if not e["should_drop"]], ["port", "airport"])
                    for e in codes:
                        self.assertIn("触发投放" if e["should_drop"] else "不投放", e["message"])
                    point = self.fixed["landing_markers"][side]
                    self.assertEqual(get("landing_position")[0]["xy"], point)
                    self.assertEqual(get("request_land")[0]["method"], "OFFBOARD")
                    self.assertLess(math.dist(trial["pose"][:2], np.add(config("field")["start"], point)), .05)
                    self.assertTrue(all("image" not in e and "预设" not in e.get("message", "") for e in events))
            for mocked in (scene, perception, mapper):
                mocked.assert_not_called()

    def test_mandatory_waypoints_and_static_survey(self):
        for task in sorted(TASK_CODES):
            cfg = self.settings(task)
            m = Settings(cfg, simulation=True).mission
            path = m.route
            self.assertEqual(path[1].xyz[:2], m.qr)
            self.assertEqual([w.xyz for w in path if w.state == "GATE_CENTER"], m.layout.doors)
            self.assertEqual([w.xyz for w in path if w.state == "TOUCHDOWN"], [(*m.marker, 0.)])
            self.assertGreaterEqual(sum(w.state == "SEARCH" for w in path), 2)
            self.assertTrue(any(w.state == "VIA" for w in path))
            drops = [i for i, w in enumerate(path) if w.state == "DROP"]
            self.assertEqual(len(drops), 3)
            self.assertFalse(any(w.state in ("SEARCH", "INSPECT") for w in path[drops[1]:]))
            for i in drops:
                self.assertEqual(path[i-1].state, "TARGET")
                self.assertLess(path[i].xyz[2], path[i-1].xyz[2])
                self.assertEqual(list(path[i].xyz[:2]), m.layout.targets[path[i].label])
            for a, b in zip(path, path[1:]):
                for x, y, u, v in m.layout.boxes:
                    box = (x-m.pad, y-m.pad, u+m.pad, v+m.pad)
                    self.assertFalse(intersects(a.xyz, b.xyz, box))
            with patch("patrol_mission.fixed.Planner") as planner:
                m.tick(0., (*m.start, 0., 0.), 0.)
                planner.assert_not_called()

    def test_adjusted_door_pillar_board_and_marker_in_world_and_snapshot(self):
        self.fixed["qr"].update(center=[.03, 1.13], text="port south")
        self.fixed["doors"]["start"] = [.55, 1.24, .72]
        self.fixed["pillars"]["T1"] = dict(center=[1.17, 2.45], side=.24)
        self.fixed["targets"]["person"] = [3.83, 2.03]
        self.fixed["targets"]["port"] = [1.15, 3.8]
        self.fixed["landing_markers"]["south"] = [3.7, .05]
        self.write()
        for name in ("perception.yaml", "objects.yaml"):
            (directory()/name).unlink()
        subprocess.run([sys.executable, str(ROOT/"scripts/scene.py"), str(self.root)], check=True,
                       stdout=subprocess.PIPE)
        plan = read(self.root/"scene.json")
        self.assertFalse((self.root/"templates").exists())
        self.assertEqual(plan["task"], "port south")
        self.assertEqual(plan["pillars"][0], [1.62, 3.15])
        self.assertEqual(plan["markers"]["south"], [4.15, .75])
        self.assertEqual(plan["public"]["qr"], [.48, 1.83])
        self.assertEqual(plan["targets"]["port"], [1.60, 4.50])
        self.assertEqual(arena.person(plan, 0.), arena.person(plan, 300.))
        self.assertEqual(arena.person(plan, 50.), (4.28, 2.73))
        model = ET.parse(self.root/"patrol.world").find("world/model[@name='T1']")
        for item in ("collision", "visual"):
            size = model.findtext("link/"+item+"/geometry/box/size")
            self.assertEqual(list(map(float, size.split())), [.24, .24, 1.8])
        wall = ET.parse(self.root/"patrol.world").find("world/model[@name='wall_left']")
        sill = wall.findtext("link/collision[@name='sill_collision']/geometry/box/size")
        self.assertAlmostEqual(float(sill.split()[2]), .22)
        snapshot = read(self.root/"fixed_route.yaml")
        expected_yaw = math.atan2(1.13, .03)
        self.assertAlmostEqual(snapshot["yaw_rad"], expected_yaw)
        spawn = np.fromstring((self.root/"spawn.txt").read_text(), sep=" ")
        np.testing.assert_allclose(spawn, [*plan["public"]["start"], expected_yaw])
        route = snapshot["waypoints"]
        self.assertEqual(route[0]["xyz"], [0., 0., 1.15])
        self.assertEqual(route[-1]["xyz"], [3.7, .05, 0.])
        self.assertEqual([w["xyz"] for w in route if w["state"] == "GATE_CENTER"][0], [.55, 1.24, .72])

    def test_invalid_or_impossible_route_is_rejected(self):
        original = config("fixed")
        for path, name, value in (
            ("qr", "text", "port west"),
            ("qr", "center", [0., 0.]),
            ("doors", "start", [.55, 1.2, 1.2]),
            ("targets", "port", [1.15, 2.42]),
            ("pillars", "T4", dict(center=[1., .09], side=-.02)),
            ("pillars", "T2", dict(center=[2.47, 2.85], side=.20)),
            ("landing_markers", "south", [3.85, 1.80]),
            ("flight", "touchdown_entry_z", .95),
            ("flight", "landing_align_xy", 0.),
            ("flight", "drop_z", 1.2),
        ):
            with self.subTest(name=name, value=value):
                self.fixed = copy.deepcopy(original)
                self.fixed[path][name] = value
                self.write()
                with self.assertRaises(ValueError):
                    Settings(self.settings(), simulation=True)

    def test_drop_needs_fresh_settling_and_stays_put_until_ack(self):
        cfg = self.settings("port south")
        cfg["mission"]["release_offsets"]["fire"] = [.04, -.03, -.06]
        m = Settings(cfg, simulation=True).mission
        m.index = i = next(i for i, w in enumerate(m.route) if w.payload == "fire")
        m.liftoff = 1.
        x, y, z = m.route[i].xyz
        self.assertAlmostEqual(m.heading, math.pi/2)
        # At north, 4 cm forward and 3 cm right means 3 cm east and 4 cm north.
        np.testing.assert_allclose([x+.03, y+.04], m.layout.targets["fire"])
        np.testing.assert_allclose(m.route[i-2].xyz[:2], m.layout.targets["fire"])
        pose = x, y, z, m.heading
        for n in range(30):
            t = 2.+.05*n
            self.assertFalse(m.tick(t, pose, 2.)["events"])
        for n in range(13):
            t = 4.+.05*n
            self.assertFalse(m.tick(t, (x, y, z, m.heading-math.pi), t)["events"])
        sent = []
        for n in range(24):
            t = 5.+.05*n
            result = m.tick(t, pose, t, pending=bool(sent))
            sent.extend(result["events"])
            self.assertEqual(result["state"], "DROP")
            self.assertEqual(result["goal"], pose)
        self.assertEqual(len(sent), 1)
        self.assertEqual(sent[0]["payload"], "fire")
        self.assertGreaterEqual(sent[0]["time"], 5.+m.hold)
        self.assertEqual(m.tick(6.3, pose, 6.3)["state"], "CLIMB")

    def test_diagonal_qr_heading_is_converted_to_map_and_rotates_outlets(self):
        self.fixed["qr"]["center"] = [.15, 1.10]
        self.write()
        cfg = self.settings("port south")
        cfg["mission"]["release_offsets"]["fire"] = [.04, -.03, -.06]
        m = Settings(cfg, simulation=True).mission
        yaw = math.atan2(1.1, .15)
        self.assertAlmostEqual(m.heading, yaw)
        self.assertAlmostEqual(m.tick(0., (*m.start, 0., 0.), 0.)["goal"][3], yaw)
        dx, dy = np.array([[.15, -1.1], [1.1, .15]]) @ [.04, -.03] / math.hypot(.15, 1.1)
        drop = next(w for w in m.route if w.payload == "fire")
        np.testing.assert_allclose(np.add(drop.xyz[:2], [dx, dy]), m.layout.targets["fire"])
        ctrl = Mock()
        with patch("rospy.Time.now", return_value=rospy.Time.from_sec(1)):
            for map_yaw in (0., yaw, math.pi/2, -2.4):
                ctrl.sensors.map_yaw = map_yaw
                msg = Round._position_message(ctrl, drop.xyz, yaw)
                q = msg.pose.orientation
                np.testing.assert_allclose([q.z, q.w], [math.sin((yaw-map_yaw)/2), math.cos((yaw-map_yaw)/2)])
        trial = run("port south")
        self.assertEqual(trial["state"], "DONE")
        self.assertAlmostEqual(trial["pose"][3], yaw)

    def test_h_origin_rotated_and_anchored_and_goal_limited(self):
        cfg = self.settings()
        cfg["sensors"].update(map_start=[13., -2., 1.], map_yaw=math.pi/2)
        m = Settings(cfg, simulation=True).mission
        with patch("rospy.Subscriber"):
            s = Sensors(cfg["sensors"], None)
        msg = PoseStamped()
        msg.header.stamp = rospy.Time.from_sec(1.)
        msg.header.frame_id = "map"
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = 13.04, -2.03, 1.06
        msg.pose.orientation.w = 1.
        s._pose(msg)
        s.anchor_takeoff(.19, .1)
        np.testing.assert_allclose(s.pose()[1][:3], (*m.start, 0.), atol=1e-7)
        np.testing.assert_allclose(s.to_map_position((*m.marker, 0.)), [16.70, -5.97, 1.06])
        origin = (*m.start, 0., 0.)
        ref = m.reference(origin, (*m.marker, m.z))
        self.assertAlmostEqual(math.dist(origin[:3], ref), m.lead)

    def test_takeoff_lead_corrects_drift_without_moving_the_origin(self):
        m = Settings(self.settings("airport south"), simulation=True).mission
        x, y = m.start
        goal = (*m.start, m.z, m.heading)
        pose = (x-.05, y+.01, 0., m.heading)
        # Before liftoff the map reference stays on H despite noisy ground speed.
        m.velocity = (.06, -.03)
        ref = m.reference(pose, goal, takeoff=True)
        self.assertEqual(ref[:2], m.start)
        self.assertAlmostEqual(math.dist(pose[:3], ref), m.lead)
        m.liftoff = 1.
        pose = (x-.15, y, .10, m.heading)
        m.velocity = (-.14, 0.)
        ref = m.reference(pose, goal, takeoff=True)
        self.assertGreater(ref[0], x)
        self.assertAlmostEqual(ref[0], x+m.tracking)
        self.assertAlmostEqual(math.dist(pose[:3], ref), m.lead)
        self.assertGreater(ref[2], pose[2])
        pose = (x, y+m.lead+.01, .3, m.heading)
        ref = m.reference(pose, goal, takeoff=True)
        self.assertAlmostEqual(math.dist(pose[:3], ref), m.lead)
        self.assertAlmostEqual(ref[2], pose[2])

    def test_landing_rechecks_xy_during_final_hold(self):
        m = Settings(self.settings("parking north"), simulation=True).mission
        m.index = i = next(i for i, w in enumerate(m.route) if w.state == "LAND_APPROACH")
        m.liftoff = 1.
        x, y, z = m.route[i].xyz
        pose = (x, y, z, 0.)
        far = (x - (m.stop["tolerance"]+m.align_xy)/2, y, z, 0.)
        # Ordinary position settling would accept this small persistent bias.
        # Both landing stages must refuse it, even at zero speed.
        t = 2.
        for j in (i, i+1):
            for n in range(30):
                t += .05
                result = m.tick(t, far, t)
                self.assertFalse(result["land"])
                self.assertEqual(m.index, j)
            self.assertGreater(m.reference(far, pose, hold_xy=True)[0], x)
            self.assertEqual(m.reference(pose, pose, hold_xy=True), pose[:3])
            for n in range(40):
                t += .05
                m.tick(t, pose, t)
                if m.index != j:
                    break
            self.assertEqual(m.index, j+1)
        self.assertTrue(m.tick(t+.05, pose, t+.05)["land"])

    def test_offboard_latch_waits_for_controller_ground_confirmation(self):
        cfg = self.settings()
        m = Settings(cfg, simulation=True).mission
        control = Mock(land_at=None, ctrl=("POSE_REF", 1.), entered_control=True,
                       timing=cfg["timing"], start=0., mission=m, touchdown_seen=False)
        control.interrupted.is_set.return_value = False
        control.sensors.to_map_position.return_value = (3.94, 3.66, .01)
        control.sensors.map_yaw = 1.
        control._position_message = lambda *a, **kw: Round._position_message(control, *a, **kw)
        goal = (*m.marker, 0., 0.)
        with patch("rospy.Time.now", return_value=rospy.Time.from_sec(1)):
            self.assertIsNone(Round._touchdown_step(control, 1., goal))
            control.ctrl = "TOUCHDOWN", 1.5
            self.assertIsNone(Round._touchdown_step(control, 1.5, goal))
        self.assertEqual(control.touchdown.publish.call_count, 2)
        control.sensors.to_map_position.assert_called_once()
        for call in control.touchdown.publish.call_args_list:
            msg = call.args[0]
            self.assertEqual(msg.header.frame_id, "map")
            self.assertEqual(msg.pose.position.z, .01)
            self.assertEqual(msg.pose.orientation, PoseStamped().pose.orientation)
        control.ctrl = "DISARMED", 3.
        self.assertEqual(Round._touchdown_step(control, 3., goal), "landing_rejected_or_interrupted")
        control.ctrl = "LANDED", 4.
        control.pose = goal
        control.sensors.stable_landing.return_value = True
        with patch("rospy.loginfo"):
            self.assertEqual(Round._touchdown_step(control, 4., goal), "landed")
        control._request_land.assert_not_called()
        control.command.publish.assert_not_called()

    def test_search_pauses_use_corner_reserve(self):
        m = Settings(self.settings("parking north"), simulation=True).mission
        reserve = m.pad+m.tracking+m.route_cfg["corner_clearance"]
        for w in m.route:
            if w.state != "SEARCH":
                continue
            for x, y, u, v in m.layout.boxes:
                self.assertFalse(intersects(w.xyz, w.xyz, (x-reserve, y-reserve, u+reserve, v+reserve)))
        self.assertEqual(m.snapshot()["waypoints"][-1]["xyz"][:2], self.fixed["landing_markers"]["north"])

    def test_controller_fence_and_runtime_position_guards(self):
        cfg = self.settings()
        settings = Settings(cfg, simulation=True)
        m, frames = settings.mission, settings.frames
        prefix = "/uav_ctrl_node/"
        fence = dict(enable=True, x_min=-1., x_max=5., y_min=-1., y_max=5., z_min=-.5, z_max=2.)
        params = {prefix+"geofence": fence, prefix+"max_carrot_dist": .60}
        m.check_controller(frames, params.get)
        fence["enable"] = False
        with self.assertRaisesRegex(ValueError, "垂降"):
            m.check_controller(frames, params.get)
        fence.update(enable=True, x_max=3.)
        with self.assertRaisesRegex(ValueError, "越出"):
            m.check_controller(frames, params.get)
        params[prefix+"max_carrot_dist"] = .25
        with self.assertRaisesRegex(ValueError, "reference_lead"):
            m.check_controller(frames, params.get)
        self.assertEqual(m.tick(1., (*m.start, 5., 0.), 1.)["abort"], "geofence")
        self.assertEqual(m.tick(.1, (*m.start, .01, 0.), .1)["abort"], "invalid_clock")
        m.liftoff, m.index = .5, 2
        self.assertEqual(m.tick(2., (*m.start, 0., 0.), 2.)["abort"], "unexpected_touchdown")
