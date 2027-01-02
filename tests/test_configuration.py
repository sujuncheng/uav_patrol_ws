"""Offline flight configuration and control-authority tests. No ROS Master."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
if __package__:
    from .visual_case import VisualCase
else:
    from visual_case import VisualCase
from unittest.mock import Mock, patch
import yaml

from patrol_mission.configuration import Settings, write_simulator
from patrol_mission.parameters import config, public_parameters, simulated
from patrol_mission.runner import Round
from patrol_mission.scene import Scene


class ConfigurationTest(VisualCase):
    def setUp(self):
        self.sim = config("simulator")
        self.cfg = simulated(public_parameters(), self.sim, ".")
        self.cfg.update(calibrated=False, simulation=False)
        self.cfg["perception"]["template_dir"] = ""

    def test_simulated_height_sensors_are_added_to_a_copy(self):
        import subprocess
        import sys
        import xml.etree.ElementTree as ET
        root = Path(__file__).resolve().parents[1]
        with TemporaryDirectory() as tmp:
            src, out = Path(tmp)/"iris/iris.sdf", Path(tmp)/"sim.sdf"
            src.parent.mkdir()
            lidar = Path(tmp)/"lidar/model.sdf"
            lidar.parent.mkdir()
            sensor = ('<sdf><model name="lidar"><link name="link"><visual/>'
                      '<sensor type="ray"><pose>0 0 0 0 1.57 0</pose></sensor></link></model></sdf>')
            lidar.write_text(sensor)
            iris = """<sdf><model name="iris"><link name="base_link">
                      <collision><geometry><box><size>.47 .47 .11</size></box></geometry></collision>
                      <visual><geometry><mesh><scale>1 1 1</scale></mesh></geometry></visual>
                      </link></model></sdf>"""
            src.write_text(iris)
            cfg = simulated(public_parameters(), self.sim, tmp, sitl=True)
            write_simulator(Path(tmp), self.sim)
            (Path(tmp)/"flight.yaml").write_text(yaml.safe_dump(cfg))
            subprocess.run([sys.executable, str(root/"scripts/add_range.py"), str(src), str(out)],
                           check=True)
            self.assertEqual(src.read_text(), iris)
            model = ET.parse(out).find("model")
            self.assertEqual(model.findtext("link/sensor/plugin/topicName"), "/v9/floor_scan")
            self.assertEqual(model.findtext("link/sensor/ray/scan/horizontal/samples"), "15")
            proxy = model.find("link/collision[@name='guard']")
            self.assertAlmostEqual(float(proxy.findtext("geometry/cylinder/radius")),
                                   self.cfg["mission"]["radius"])
            mount = cfg["sensors"]["range_xyz"]
            self.assertEqual(cfg["sensors"]["range_topic"], self.sim["sitl"]["range"]["topic"])
            self.assertAlmostEqual(cfg["sensors"]["ground_range"],
                                   .055+float(model.findtext("link/sensor/pose").split()[2]))
            self.assertEqual(list(map(float, model.findtext("link/sensor/pose").split()[:3])), mount)
            self.assertEqual(lidar.read_text(), sensor)
            nested = model.find("model[@name='lidar0']")
            self.assertIsNone(nested.find("pose"))  # no added lever on model inertia
            self.assertEqual(nested.findtext("link/sensor/pose").split()[:3], ["0.28", "0", "0.22"])
            self.assertEqual(model.findtext("joint/child"), "lidar0::link")
            self.assertEqual(model.findtext("joint/parent"), "base_link")

    def test_example_cannot_fly(self):
        with self.assertRaisesRegex(ValueError, "calibrated"):
            Settings(self.cfg)
        with patch("rospy.get_param", return_value=False), patch("rospy.Publisher") as publisher:
            with self.assertRaisesRegex(ValueError, "calibrated"):
                Round(self.cfg, Mock())
            publisher.assert_not_called()

    def test_valid_local_configuration(self):
        self.cfg.update(calibrated=True, airframe=dict(directory="/unit-test"))
        self.cfg["sensors"].update(camera_info=dict(width=640, height=640),
                                   camera_xyz=[0, 0, 0],
                                   body_from_optical=[[0, -1, 0], [-1, 0, 0], [0, 0, -1]])
        self.cfg["start_channel"] = 7
        with TemporaryDirectory() as tmp:
            Scene(tmp)
            self.cfg["perception"]["template_dir"] = tmp
            self.assertEqual(Settings(self.cfg).channel, 7)
            with patch("rospy.get_param", return_value=False), patch("rospy.Publisher") as publisher:
                with self.assertRaisesRegex(ValueError, "physical uav_ctrl"):
                    Round(self.cfg, Mock())
                publisher.assert_not_called()

    def test_reports_conflicting_configuration(self):
        self.cfg.update(calibrated=True, start_channel=True, sitl=True)
        self.cfg["sensors"]["range_xyz"] = [0, 0, float("nan")]
        self.cfg["guidance"]["horizontal_limit"] = -1
        self.cfg["mission"]["radius"] = 2
        with self.assertRaises(ValueError) as exc:
            Settings(self.cfg)
        for label in ("sitl", "start_channel", "sensors", "guidance", "mission"):
            self.assertIn(label, str(exc.exception))

    def test_distance_sources(self):
        self.cfg["simulation"] = True
        self.cfg["sensors"]["cloud_topic"] = ""
        with self.assertRaisesRegex(ValueError, "sensors"):
            Settings(self.cfg, simulation=True)

    def test_simulation_requires_isolation(self):
        self.cfg.update(simulation=True, sitl=True)
        with patch("rospy.get_param", return_value=True), patch.dict("os.environ", V9_ISOLATED=""):
            with self.assertRaisesRegex(ValueError, "isolated network"):
                Round(self.cfg, Mock())

    def test_start_switch_edge(self):
        from mavros_msgs.msg import RCIn
        import rospy
        control = Mock(start=None, signal_channel=3, last_rc=0., low=False)
        control.timing = self.cfg["timing"]
        msg = RCIn(channels=[1000, 1000, 1900])

        def send(t, pwm):
            msg.channels[2] = pwm
            msg.header.stamp = rospy.Time.from_sec(t)
            with patch("patrol_mission.runner.stamp", return_value=t):
                Round._rc(control, msg)

        send(2., 1900)   # high at boot
        send(2.1, 1000)
        send(2.8, 1900)  # gap ended the old edge
        send(2.9, 1000)
        send(2.9, 1900)  # duplicate timestamp
        control.begin.assert_not_called()
        send(3., 1900)
        control.begin.assert_called_once_with(None)

    def test_release_feedback_link_drops_after_preflight(self):
        control = Mock(entered_control=True, ctrl=("VEL_CTRL", 0.), start=2., release_topic="/release")
        control.timing = self.cfg["timing"]
        control.active.return_value = True
        control.release_sub.get_num_connections.return_value = 0
        event = dict(payload="fire", detection={"t": 8.})
        with patch("patrol_mission.runner.stamp", return_value=10.05):
            self.assertEqual(Round._release(control, event, 10.), "release_interlock")
        control.release_sub.get_num_connections.return_value = 1
        with patch("patrol_mission.runner.stamp", return_value=10.5):
            self.assertEqual(Round._release(control, event, 10.), "release_interlock")
        control.payload.prepare.assert_not_called()
        control.servo.publish.assert_not_called()

    def test_target_height_and_channels(self):
        self.cfg["mission"]["person_z"] = .19
        self.cfg["servo"]["channels"]["relay"] = 2
        with self.assertRaises(ValueError) as exc:
            Settings(self.cfg)
        self.assertIn("person_z", str(exc.exception))
        self.assertIn("servo", str(exc.exception))
        self.assertIn("ONNX", str(exc.exception))
