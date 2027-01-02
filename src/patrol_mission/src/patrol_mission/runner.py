"""Single-round ROS adapter. Only this node publishes mission commands."""
from collections import deque
from datetime import datetime
import json
import math
import os
from pathlib import Path
import threading
import time

import cv2
import rospy
from geometry_msgs.msg import PoseStamped, TwistStamped
from std_msgs.msg import Bool, String
from mavros_msgs.msg import RCIn
from std_srvs.srv import Trigger, TriggerResponse
from std_msgs.msg import Int32, Int32MultiArray
from .msg import ReleaseStamped
from .control import Journal
from .configuration import Settings
from .parameters import read
from .hardware import verify_running_base
from .sensors import Sensors


def stamp():
    return rospy.Time.now().to_sec()


class Round:
    def __init__(self, config, log):
        self.log = log
        self.start = None
        self.sitl = config.get("sitl", False)
        if self.sitl != rospy.get_param("~sitl", False):
            raise ValueError("SITL setting and launch file do not match")
        self.interrupted = threading.Event()
        self.sim = rospy.get_param("~simulation", False)
        if self.sim != rospy.get_param("/use_sim_time", False):
            raise ValueError("Clock and execution mode do not match")
        if self.sim and os.environ.get("V9_ISOLATED") != "patrol":
            raise ValueError("Use start_sim.sh in the isolated network namespace")
        settings = Settings(config, simulation=self.sim)
        self.fixed = settings.fixed
        self.mode = "POSE_REF" if self.fixed else "VEL_CTRL"
        if not self.sim and rospy.get_param("/uav_ctrl_node/if_physical", False) is not True:
            raise ValueError("Missing physical uav_ctrl node")
        if not self.sim:
            verify_running_base(config["airframe"], rospy.get_param, fixed=self.fixed)
        self.names = config["topics"]
        self.timing = config["timing"].copy()
        self.ack_timeout = config["servo"]["ack_timeout_s"]
        self.mission = settings.mission
        self.guidance = settings.guidance
        self.signal_channel = settings.channel
        self.payload = settings.payload
        self.acks = deque(maxlen=32)
        self.releases = deque(maxlen=32)
        self.released = set()
        self.commands = {}
        self.release_topic = config["servo"].get("release_feedback_topic", "")
        if self.release_topic:
            self.release_sub = rospy.Subscriber(self.release_topic, ReleaseStamped, self.releases.append)
        self.servo = rospy.Publisher(self.names["servo_command"], Int32MultiArray, queue_size=1)
        self.ack = rospy.Subscriber(self.names["servo_ack"], Int32, lambda m: self.acks.append(m.data))
        self.sensors = Sensors(config["sensors"], settings.vision)
        self.ctrl = (None, 0.)
        self.ready = (False, 0.)
        self.status = rospy.Publisher(self.names["phase"], String, queue_size=5, latch=True)
        if self.fixed:
            self.timing["loop_period_s"] = self.mission.period
            self.command = rospy.Publisher(self.names["pose_ref"], PoseStamped, queue_size=1)
            self.touchdown = rospy.Publisher(self.names["touchdown"], PoseStamped, queue_size=1)
            self.touchdown_seen = False
            self.rest_point = None
        else:
            self.command = rospy.Publisher(self.names["velocity"], TwistStamped, queue_size=1)
        self.state_sub = rospy.Subscriber(self.names["state"], String,
                                          lambda m: setattr(self, "ctrl", (m.data, time.monotonic())))
        self.ready_sub = rospy.Subscriber(self.names["ready"], Bool,
                                          lambda m: setattr(self, "ready", (m.data, time.monotonic())))
        self.last_phase = None
        self.last_stamp = None
        self.land_at = None
        self.landing = None
        self.land_reply = None
        self.entered_control = False
        self.pose = None
        self.last_sample = -1.
        self.lock = threading.Lock()
        self.low = False
        self.last_rc = 0.
        self.stop_srv = rospy.Service(self.names["abort"], Trigger, self.abort)
        if self.signal_channel:
            self.trigger = rospy.Subscriber(self.names["rc"], RCIn, self._rc, queue_size=1)
        else:
            self.start_srv = rospy.Service(self.names["start"], Trigger, self.begin)
        self.phase("WAIT_START")

    def phase(self, name):
        if self.last_phase != name:
            self.last_phase = name
            self.status.publish(String(data=name))
            rospy.loginfo("[patrol] %s", name)
            self.log.log("phase", state=name, ros=stamp())

    def _rc(self, msg):
        # Require a fresh low -> high edge. A switch high at initialization
        # is not a referee signal. No RC channel is mapped to motion.
        if self.start is not None or self.signal_channel > len(msg.channels):
            return
        t = msg.header.stamp.to_sec()
        if t <= self.last_rc or not -self.timing["future_s"] <= stamp()-t <= self.timing["rc_age_s"]:
            return
        if t-self.last_rc > self.timing["rc_gap_s"]:
            self.low = False
        self.last_rc = t
        pwm = msg.channels[self.signal_channel-1]
        if 800 <= pwm < self.timing["rc_low"]:
            self.low = True
        elif self.low and self.timing["rc_high"] < pwm <= 2200:
            self.begin(None)

    def begin(self, _):
        # A one-shot signal carries no coordinates or task answers. FCU mode
        # and arming remain under the platform/operator's control.
        with self.lock:
            if self.start is not None or self.interrupted.is_set() or stamp() <= 0:
                return TriggerResponse(False, "Invalid clock or round already started")
            self.start = stamp()
            return TriggerResponse(True, str(self.start))

    def abort(self, _):
        self.interrupted.set()
        return TriggerResponse(True, "Mission stopped, verify controller and pilot authority")

    def active(self):
        return (not self.interrupted.is_set() and self.ready[0]
                and self.ctrl[0] in (self.mode, "HOVER") and self.fresh())

    def fresh(self):
        return time.monotonic() - min(self.ready[1], self.ctrl[1]) < self.timing["controller_s"]

    def send(self, goal):
        if self.fixed:
            # Stop streaming on abort. The base owns braking and pilot handover.
            return
        # During a local abort send one brake command only while still owning
        # VEL_CTRL. After pilot takeover never publish, including zero commands.
        brake = (goal is None and self.entered_control and self.ctrl[0] == "VEL_CTRL"
                 and self.ready[0] and self.fresh())
        if (not self.active() and not brake) or self.land_at is not None:
            return
        vx, vy, vz, rate = self.guidance.velocity(self.pose, goal)
        m = TwistStamped()
        m.header.stamp = rospy.Time.now()
        m.header.frame_id = "map"
        m.twist.linear.x, m.twist.linear.y = self.sensors.to_map_velocity(vx, vy)
        m.twist.linear.z, m.twist.angular.z = vz, rate
        self.command.publish(m)

    def _request_land(self):
        try:
            rospy.wait_for_service(self.names["land"], timeout=self.timing["land_service_s"])
            if self.active():
                self.land_reply = rospy.ServiceProxy(self.names["land"], Trigger)().success
            else:
                self.land_reply = False
        except (rospy.ROSException, rospy.ServiceException, OSError):
            self.land_reply = False

    def inputs_ok(self, now, pose, sample):
        t = self.timing
        if self.fixed:
            return (pose and -t["future_s"] <= now-pose[0] < t["pose_s"]
                    and self.touchdown.get_num_connections())
        return (pose and -t["future_s"] <= now-pose[0] < t["pose_s"] and sample
                and -t["future_s"] <= now-sample[0] < t["image_s"]
                and (sample[4] is None or -t["cloud_future_s"] <= now-sample[4] < t["cloud_s"]))

    def finish(self, reason):
        ok = reason == "landed"
        if not ok and self.entered_control:
            self.send(None)
        self.phase("COMPLETE" if ok else "STOPPED")
        result = dict(success=ok, reason=reason, state=self.ctrl[0], pose=self.pose,
                      signal=self.start, elapsed=None if self.start is None else stamp()-self.start,
                      liftoff=self.mission.liftoff, simulation=self.sim, sitl=self.sitl,
                      landing=self.landing)
        self.log.finish(**result)
        (rospy.loginfo if ok else rospy.logerr)("[patrol] %s", result)
        return 0 if ok else 1

    def _wait(self):
        deadline = time.monotonic() + self.timing["preflight_s"]
        while not rospy.is_shutdown() and not self.interrupted.is_set():
            now = stamp()
            if self.start is not None:
                if now < self.start or now-self.start > 30:
                    return "takeoff_timeout"
            if time.monotonic() > deadline:
                return "preflight_timeout"
            if self.ctrl[0] in ("RELEASED", "LINK_LOST", "DISARMED", "LAND_FAILED", "LANDED", "PAUSED"):
                return "controller_"+self.ctrl[0]
            ready = (self.active() and self.ctrl[0] == "HOVER" and self.command.get_num_connections()
                     and self.inputs_ok(now, self.sensors.pose(), self.sensors.sample()))
            ready = (ready and self.servo.get_num_connections() and self.ack.get_num_connections()
                     and (not self.release_topic or self.release_sub.get_num_connections()))
            if ready:
                self.phase("READY")
                if self.start is not None:
                    if abs(self.sensors.pose()[1][2]) > self.timing["start_height"]:
                        return "unexpected_start_height"
                    if self.fixed:
                        anchor = self.sensors.anchor_takeoff(self.mission.stop["start_radius"],
                                                             self.timing["start_height"])
                        self.mission.check_controller(self.sensors, rospy.get_param)
                        self.log.log("start", ros=self.start, map_origin=anchor)
                    else:
                        self.log.log("start", ros=self.start)
                    return None
            else:
                self.phase("WAIT_PLATFORM")
            time.sleep(self.timing["loop_period_s"])
        return "interrupted"

    def _release(self, event, now, *, pose_stamp=None):
        # Saving an evidence frame can take time. Recheck authority, the
        # feedback link and the exposure age immediately before committing.
        sent = stamp()
        mode = "VEL_CTRL" if pose_stamp is None else "POSE_REF"
        if (not self.active() or not self.entered_control or self.ctrl[0] != mode
                or not self.servo.get_num_connections() or not self.ack.get_num_connections()
                or (self.release_topic and not self.release_sub.get_num_connections())
                or not 0 <= sent-now <= self.timing["release_check_s"]
                or (pose_stamp is None and not -self.timing["future_s"] <=
                    sent-self.start-event["detection"]["t"] <= self.mission.obs["max_age_s"])
                or (pose_stamp is not None and not -self.timing["future_s"] <=
                    sent-pose_stamp < self.timing["pose_s"])):
            return "release_interlock"
        values = self.payload.prepare(event["payload"], sent)
        self.commands[values[0]] = sent, event["payload"]
        self.servo.publish(Int32MultiArray(data=values))
        self.log.log("release_command", ros=sent, time=sent-self.start, id=values[0],
                     expected_release=sent-self.start+self.mission.delays[event["payload"]],
                     payload=event["payload"], pose=self.pose, task=event["task"])
        return None

    def _verify_servo(self, now):
        while self.releases:
            feedback = self.releases.popleft()
            command_id, t = feedback.command_id, feedback.header.stamp.to_sec()
            if command_id not in self.commands or command_id in self.released:
                continue
            sent, payload = self.commands[command_id]
            if sent <= t <= now+self.timing["future_s"] and feedback.payload == payload:
                self.released.add(command_id)
                self.log.log("release", id=command_id, payload=payload, ros=t, time=t-self.start)
        while self.acks:
            ack = self.acks.popleft()
            if self.payload.confirm(ack):
                self.log.log("servo_ack", ros=now, id=ack)
        if self.payload.pending:
            if now-self.payload.pending[2] >= self.ack_timeout:
                return "servo_ack_timeout"
            return "pending"
        if self.release_topic:
            for command_id, (sent, _) in self.commands.items():
                if command_id not in self.released:
                    return "release_feedback_timeout" if now-sent >= self.timing["release_feedback_s"] else "pending"
        return None

    def _position_message(self, xyz, yaw=None):
        msg = PoseStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "map"
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = xyz
        if yaw is not None:
            # Convert field heading to map yaw. Leave the quaternion all-zero
            # for the final hold and OFFBOARD touchdown to release yaw control.
            angle = (yaw-self.sensors.map_yaw)/2
            msg.pose.orientation.z = math.sin(angle)
            msg.pose.orientation.w = math.cos(angle)
        return msg

    def _touchdown_step(self, now, goal):
        mode = self.ctrl[0]
        if self.land_at is None:
            if not self.active() or mode != "POSE_REF" or not self.entered_control:
                return "authority_lost"
            self.land_at = now
            self.rest_point = self.sensors.to_map_position(goal)
            self.log.log("request_land", time=now-self.start, method="OFFBOARD",
                         map_xyz=self.rest_point, message="开始 OFFBOARD 垂降")
        if mode == "TOUCHDOWN":
            self.touchdown_seen = True
        elif mode == "LANDED" and self.touchdown_seen:
            if (math.dist(self.pose[:2], self.mission.marker) > self.mission.landing_tolerance
                    or abs(self.pose[2]) > self.timing["stopped_height"]):
                return "landing_outside_tolerance"
            if not self.sensors.stable_landing():
                return "landing_unstable"
            self.landing = self.mission.side
            self.log.log("touchdown", time=now-self.start, method="OFFBOARD", pose=self.pose)
            rospy.loginfo("[patrol] 已确认落地并锁桨")
            return "landed"
        elif mode != "POSE_REF" or self.touchdown_seen:
            return "landing_rejected_or_interrupted"
        if (not self.touchdown.get_num_connections() or now-self.land_at > self.timing["land_timeout_s"]
                or (not self.touchdown_seen and now-self.land_at > self.timing["land_accept_s"])):
            return "landing_unconfirmed"
        if not self.interrupted.is_set():
            self.touchdown.publish(self._position_message(self.rest_point))
        return None

    def _fixed_step(self, now, pose_stamp):
        status = None
        if self.land_at is None:
            if (not self.active() or not self.command.get_num_connections()
                    or not self.touchdown.get_num_connections()):
                return "authority_lost"
            if self.ctrl[0] == "POSE_REF":
                self.entered_control = True
            elif self.entered_control or now-self.waiting_control > self.timing["velocity_accept_s"]:
                return "position_not_accepted"
            status = self._verify_servo(now)
            if status and status != "pending":
                return status
        elapsed = now-self.start
        result = self.mission.tick(elapsed, self.pose, pose_stamp, pending=status == "pending")
        state, goal = result["state"], result["goal"]
        self.phase(state)
        if now-self.last_sample >= self.timing["log_period_s"] or result["events"]:
            self.log.sample(time=elapsed, pose=self.pose, sample_time=pose_stamp-self.start,
                            goal=goal, state=state, waypoint=result["index"], objects=[],
                            obstacles=[], controller=self.ctrl[0])
            self.last_sample = now
        if result["abort"]:
            return result["abort"]
        if result["land"]:
            return self._touchdown_step(now, goal)
        if not self.active():
            return "authority_lost"
        ref = self.mission.reference(self.pose, goal, takeoff=state == "TAKEOFF", hold_xy=state == "LAND_ALIGN")
        xyz = self.sensors.to_map_position(ref)
        yaw = None if state in ("LAND_APPROACH", "LAND_ALIGN") else goal[3]
        self.command.publish(self._position_message(xyz, yaw))
        for event in result["events"]:
            if "message" in event:
                rospy.loginfo("[patrol] %s", event["message"])
            self.log.log(**event)
            if event.get("should_drop"):
                return self._release(event, now, pose_stamp=pose_stamp)
        return None

    def run(self):
        reason = self._wait()
        if reason:
            return self.finish(reason)
        self.last_stamp = stamp()
        self.last_wall = time.monotonic()
        self.waiting_control = self.last_stamp
        while not rospy.is_shutdown():
            now = stamp()
            if self.interrupted.is_set():
                return self.finish("interrupted")
            if now < self.last_stamp or not self.fresh() or time.monotonic()-self.last_wall > self.timing["loop_stall_s"]:
                return self.finish("controller_or_clock_stale")
            if now-self.last_stamp < self.timing["loop_period_s"]:
                time.sleep(.003)
                continue
            self.last_stamp, self.last_wall = now, time.monotonic()
            pose, sample = self.sensors.pose(), self.sensors.sample()
            if pose is None or not -self.timing["future_s"] <= now-pose[0] < self.timing["pose_s"]:
                return self.finish("stale_pose")
            self.pose = pose[1]
            if self.fixed:
                reason = self._fixed_step(now, pose[0])
                if reason:
                    return self.finish(reason)
                continue
            self.guidance.observe(pose[0], self.pose)
            elapsed = now-self.start
            if self.land_at is None:
                if not self.active() or not self.command.get_num_connections():
                    return self.finish("authority_lost")
                if self.ctrl[0] == "VEL_CTRL":
                    self.entered_control = True
                elif self.entered_control or now-self.waiting_control > self.timing["velocity_accept_s"]:
                    return self.finish("velocity_not_accepted")
                if not self.inputs_ok(now, pose, sample):
                    return self.finish("stale_vision_or_cloud")
                status = self._verify_servo(now)
                if status == "pending":
                    self.send(None)
                    continue
                if status:
                    return self.finish(status)
            else:
                if self.land_reply is False or self.ctrl[0] in (
                        "RELEASED", "LINK_LOST", "DISARMED", "PAUSED", "LAND_FAILED"):
                    return self.finish("landing_rejected_or_interrupted")
                if (now-self.land_at > self.timing["land_timeout_s"] or
                        (now-self.land_at > self.timing["land_accept_s"] and self.ctrl[0] not in ("LANDING", "LANDED"))):
                    return self.finish("landing_unconfirmed")
            observations = [dict(d, t=d["t"]-self.start) for d in sample[2]]
            if self.mission.liftoff is not None and elapsed-self.mission.liftoff > 300:
                return self.finish("patrol_timeout")
            result = self.mission.tick(elapsed, self.pose, observations, sample[3])
            self.phase(result["state"])
            if now-self.last_sample >= self.timing["log_period_s"] or result["events"]:
                self.log.sample(time=elapsed, pose=self.pose, sample_time=sample[0]-self.start,
                                goal=result["goal"], state=result["state"], objects=observations,
                                obstacles=sample[3], controller=self.ctrl[0])
                self.last_sample = now
            for event in result["events"]:
                if "detection" in event:
                    self.log.evidence(event, sample[1], sample[0]-self.start)
                    if event["event"] == "release":
                        reason = self._release(event, now)
                        if reason:
                            return self.finish(reason)
                    continue
                self.log.log(**event)
            if result["abort"]:
                return self.finish(result["abort"])
            if self.land_at is not None:
                if self.ctrl[0] == "LANDED":
                    distance = math.dist(self.pose[:2], self.mission.circle)
                    inside = distance <= .50
                    if inside:
                        self.landing = "full" if distance+self.mission.radius <= .50 else "center_only"
                    if not inside or abs(self.pose[2]) > self.timing["stopped_height"]:
                        return self.finish("landing_outside_tolerance")
                    if not self.sensors.stable_landing():
                        return self.finish("landing_unstable")

                    return self.finish("landed")
            elif result["land"]:
                self.send(None)
                self.land_at = now
                threading.Thread(target=self._request_land, daemon=True).start()
            elif result["done"]:
                return self.finish("land_not_requested")
            else:
                self.send(result["goal"])
        return self.finish("shutdown")


def main():
    cv2.setNumThreads(2)
    default = Path.home()/".ros"/"patrol"/datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    log = Journal(rospy.get_param("~log_dir", str(default)))
    rospy.loginfo("[patrol] logs at %s", log.dir)
    flight = None
    try:
        cfg = read(rospy.get_param("~flight_file"))
        (log.dir/"config.json").write_text(json.dumps(cfg, indent=2, ensure_ascii=False))
        flight = Round(cfg, log)
        return flight.run()
    except Exception as exc:
        rospy.logerr("Mission error: %s", exc)
        if flight is not None and flight.entered_control:
            flight.send(None)
        if not log.events.closed:
            log.finish(success=False, reason=str(exc))
        raise
