#!/usr/bin/env python3
"""Isolated ROS fixture. The mission process never imports the scene."""
import json
import math
import os
from pathlib import Path
import time

import cv2
import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import ExtendedState, PositionTarget, State
from mavros_msgs.srv import CommandBool, CommandBoolResponse, CommandTOL, CommandTOLResponse
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, LaserScan, PointCloud2, PointField, Range
from std_msgs.msg import Header, String
from std_srvs.srv import Trigger
from std_msgs.msg import Int32, Int32MultiArray
from patrol_mission.msg import ReleaseStamped
from patrol_mission.parameters import qr_heading, read
from patrol_mission.scene import Scene
from patrol_mission.arena import person
from patrol_mission.sensors import Frames, height_above_floor
from tf.transformations import quaternion_from_euler, quaternion_matrix


def image(header, matrix, encoding):
    return Image(header=header, height=matrix.shape[0], width=matrix.shape[1], encoding=encoding,
                 is_bigendian=False, step=matrix.strides[0], data=matrix.tobytes())


def cloud(points, start, frame):
    data = np.asarray(points-start, dtype="<f4")
    fields = [PointField(name=axis, offset=i*4, datatype=PointField.FLOAT32, count=1)
              for i, axis in enumerate("xyz")]
    return PointCloud2(header=Header(frame_id=frame), height=1, width=len(data),
                       fields=fields, is_bigendian=False, point_step=12, row_step=12*len(data),
                       data=data.tobytes(), is_dense=True)


class Rail:
    """Move only the simulated board, driven by the same elapsed time as the camera."""
    def __init__(self, plan):
        from gazebo_msgs.msg import ModelState
        self.plan = plan
        self.publish = rospy.Publisher("/gazebo/set_model_state", ModelState, queue_size=1)
        self.msg = ModelState(model_name="target_person", reference_frame="world")
        self.msg.pose.orientation.w = 1.
        self.msg.pose.position.z = plan["person_z"]

    def update(self, elapsed):
        self.msg.pose.position.x, self.msg.pose.position.y = person(self.plan, elapsed)
        self.publish.publish(self.msg)


def preview():
    if os.environ.get("V9_ISOLATED") != "patrol" or not rospy.get_param("/use_sim_time", False):
        raise RuntimeError("Start only through start_sim.sh --world-only")
    rail = Rail(json.loads((Path(rospy.get_param("~log_dir"))/"scene.json").read_text()))
    rate = rospy.Rate(30)
    while not rospy.is_shutdown():
        rail.update(rospy.get_time())
        try:
            rate.sleep()
        except rospy.ROSInterruptException:
            return


class Field:
    def __init__(self):
        if (not rospy.get_param("/use_sim_time", False)
                or os.environ.get("ROS_MASTER_URI") != "http://127.0.0.1:11311"
                or os.environ.get("V9_ISOLATED") != "patrol"):
            raise RuntimeError("Start only through start_sim.sh")
        self.directory = Path(rospy.get_param("~log_dir"))
        plan = json.loads((self.directory/"scene.json").read_text())
        setup = {"task": plan["task"], "seed": plan["seed"]}
        cfg = read(self.directory/"flight.yaml")
        sim = read(self.directory/"simulator.yaml")
        self.sitl = rospy.get_param("~sitl", False)
        if cfg["simulation"] is not True or cfg["sitl"] != self.sitl:
            raise ValueError("Simulation mode mismatch")
        self.fast = sim["fast"]
        self.fixed = "fixed" in cfg
        self.ranging = sim["sitl"]["range"]
        self.servo_config = board = cfg["servo"]
        self.angles = board["closed_deg"].copy()
        self.roles = {index: role for role, index in board["channels"].items()}
        self.delays = cfg["mission"]["servo_latency"]
        names, sensors = cfg["topics"], cfg["sensors"]
        self.frames = Frames(sensors, pose_only=self.fixed)
        self.origin = np.array([*plan["public"]["start"], 0.])
        if not self.fixed:
            self.period = sim["camera"]["period_s"]
            self.scene = Scene(plan=plan)
            self.points = cloud(self.scene.cloud(), self.origin, self.frames.cloud_frame)
        self.pos = np.array([*self.origin, qr_heading(plan["public"])])
        self.vel = np.zeros(4)
        self.command = None
        self.mode = "OFFBOARD"
        self.armed = True
        self.grounded = 0
        self.phase = ""
        self.signal = None
        self.t = 0.
        self.fault = rospy.get_param("~fault", "none")
        self.fcu_pose = None
        self.truth = (self.directory/"fixture.jsonl").open("x", buffering=1)
        self.truth.write(json.dumps(dict(scene=setup, snapshot=True, fault=self.fault, sitl=self.sitl))+"\n")

        def pub(topic, typ):
            return rospy.Publisher(topic, typ, queue_size=1)
        if self.sitl:
            self.armed = False
            if not self.fixed:
                self.rail = Rail(plan)
            self.mode = "WAIT"
            self.reading = None
            self.floor_pub = pub(self.frames.range_topic, Range)
            self.ranger = rospy.Subscriber(self.ranging["scan_topic"], LaserScan, self._scan, queue_size=1)
            self.pose = rospy.Subscriber(sensors["pose_topic"], PoseStamped,
                                         lambda m: setattr(self, "fcu_pose", m), queue_size=1)
            self.speed = rospy.Subscriber("/mavros/local_position/velocity_local", TwistStamped,
                                          self._measured_speed, queue_size=1)
            self.state = rospy.Subscriber("/mavros/state", State, self._state, queue_size=1)
        else:
            self.clock = pub("/clock", Clock)
            self.state = pub("/mavros/state", State)
            self.pose = pub(sensors["pose_topic"], PoseStamped)
            self.speed = pub("/mavros/local_position/velocity_local", TwistStamped)
            self.land = rospy.Service("/mavros/cmd/land", CommandTOL, self._land)
            if self.fixed:
                self.extended = pub("/mavros/extended_state", ExtendedState)
                self.disarm = rospy.Service("/mavros/cmd/arming", CommandBool, self._disarm)
            self.goal = rospy.Subscriber("/mavros/setpoint_raw/local", PositionTarget,
                                         lambda m: setattr(self, "command", m), queue_size=1)
        if not self.fixed:
            self.info = pub(sensors["info_topic"], CameraInfo)
            self.color = pub(sensors["image_topic"], Image)
            self.lidar = pub(sensors["cloud_topic"], PointCloud2)
        self.ack = pub(names["servo_ack"], Int32)
        self.detachment = pub(board["release_feedback_topic"], ReleaseStamped)
        self.release = None
        self.servo = rospy.Subscriber(names["servo_command"], Int32MultiArray, self._ack)
        self.status = rospy.Subscriber(names["phase"], String,
                                       lambda m: setattr(self, "phase", m.data), queue_size=1)
        self.start = rospy.ServiceProxy(names["start"], Trigger)
        self.abort = rospy.ServiceProxy(names["abort"], Trigger)
        self.interrupted = False

    def _scan(self, scan):
        # The lower edge of a gate temporarily masks the centre ray. In a
        # flat arena the furthest coherent returns still measure the floor.
        pose = self.fcu_pose
        if pose is None:
            return
        q = pose.pose.orientation
        up = quaternion_matrix([q.x, q.y, q.z, q.w])[2, :3]
        if up[2] < self.frames.sync["min_vertical"]:
            return
        distances = []
        for i, r in enumerate(scan.ranges):
            if scan.range_min < r < scan.range_max:
                a = scan.angle_min+i*scan.angle_increment
                distances.append(r*(math.cos(a)-math.sin(a)*up[0]/up[2]))
        if len(distances) < 3:
            return
        distances.sort()
        # Robust against a single long outlier. No layout or model state is read.
        distance = float(distances[-2])
        if min(distance-distances[-3], distances[-1]-distance) > self.ranging["consistency_m"]:
            return
        self.reading = Range(header=scan.header, radiation_type=Range.INFRARED,
                             field_of_view=self.ranging["fov"], min_range=scan.range_min,
                             max_range=scan.range_max, range=distance)
        self.floor_pub.publish(self.reading)

    def _measured_speed(self, msg):
        v = msg.twist.linear
        self.vel[:] = v.x, v.y, v.z, msg.twist.angular.z

    def _state(self, msg):
        self.mode, self.armed = msg.mode, msg.armed

    def _tilt(self, bgr, K, depth=None):
        """Reproject ideal level-camera rays by the measured roll and pitch."""
        level = self.frames.camera(self.pos[:3], quaternion_from_euler(0, 0, self.pos[3]))
        tilted = self.frames.camera(self.pos[:3], self.q)
        transform = tilted[:3, :3].T @ level[:3, :3]
        H = K @ transform @ np.linalg.inv(K)
        h, w = bgr.shape[:2]
        bgr = cv2.warpPerspective(bgr, H, (w, h), borderValue=(175, 175, 175))
        if depth is not None:
            # Optical Z must rotate too. Homography denominator equals Z'/Z.
            scale = H[2, 0]*np.arange(w) + H[2, 1]*np.arange(h)[:, None] + H[2, 2]
            depth = cv2.warpPerspective(depth*scale.astype(np.float32), H, (w, h),
                                        flags=cv2.INTER_NEAREST)
        return bgr, depth

    def _land(self, _):
        self.mode = "AUTO.LAND"
        return CommandTOLResponse(success=True, result=0)

    def _disarm(self, msg):
        ok = (not msg.value and self.armed and self.mode == "OFFBOARD"
              and self.pos[2] == 0. and self.grounded*self.fast["step_s"] >= self.fast["contact_s"])
        self.truth.write(json.dumps(dict(t=self.t, disarm=bool(ok), position=list(self.pos)))+"\n")
        if ok:
            self.armed = False
        return CommandBoolResponse(success=bool(ok), result=0 if ok else 1)

    def _ack(self, msg):
        if len(msg.data) != len(self.angles)+1 or any(not 0 <= v <= 180 for v in msg.data[1:]):
            return
        self.truth.write(json.dumps(dict(t=self.t, command=list(msg.data), position=list(self.pos),
                                         velocity=list(self.vel)))+"\n")
        values = list(msg.data[1:])
        changed = [i for i, v in enumerate(values) if self.angles[i] != v]
        if len(changed) != 1 or self.release is not None:
            return
        i = changed[0]
        if (i not in self.roles or self.angles[i] != self.servo_config["closed_deg"][i]
                or values[i] != self.servo_config["open_deg"][i]):
            return
        self.angles = values
        role = self.roles[i]
        self.release = self.t+self.delays[role], msg.data[0], role
        if self.fault != "servo":
            self.ack.publish(Int32(data=msg.data[0]))

    def dynamics(self):
        cmd = self.command
        velocity = np.zeros(4)
        if self.mode == "AUTO.LAND":
            velocity[2] = -self.fast["landing_speed"]
        elif self.mode == "OFFBOARD" and cmd and cmd.type_mask & PositionTarget.IGNORE_PX:
            if self.t-cmd.header.stamp.to_sec() <= self.fast["command_timeout_s"]:
                v = cmd.velocity
                velocity[:] = v.x, v.y, v.z, cmd.yaw_rate
        elif (self.fixed and self.mode == "OFFBOARD" and self.armed and cmd
              and self.t-cmd.header.stamp.to_sec() <= self.fast["command_timeout_s"]):
            p = cmd.position
            velocity[:3] = self.fast["pose_gain"]*([p.x, p.y, p.z]+self.origin-self.pos[:3])
            if cmd.type_mask & PositionTarget.IGNORE_PZ:
                velocity[2] = cmd.velocity.z
            if not cmd.type_mask & PositionTarget.IGNORE_YAW:
                angle = cmd.yaw-self.pos[3]
                velocity[3] = self.fast["pose_gain"]*math.atan2(math.sin(angle), math.cos(angle))
        self.vel += self.fast["response"]*(velocity-self.vel)
        self.pos += self.vel*self.fast["step_s"]
        if self.pos[2] <= 0.:
            self.pos[2] = self.vel[2] = 0.
            if self.mode == "AUTO.LAND":
                self.grounded += 1
                if self.grounded*self.fast["step_s"] >= self.fast["contact_s"]:
                    self.armed = False

        if self.fixed:
            self.grounded = self.grounded+1 if self.pos[2] == 0. else 0

    def navigation(self, now):
        h = Header(stamp=now, frame_id="map")
        msg = PoseStamped(header=h)
        p = msg.pose.position
        p.x, p.y, p.z = self.pos[:3] - self.origin
        msg.pose.orientation.z = math.sin(self.pos[3]/2)
        msg.pose.orientation.w = math.cos(self.pos[3]/2)
        speed = TwistStamped(header=h)
        v = speed.twist.linear
        v.x, v.y, v.z = self.vel[:3]
        if self.fixed:
            landed = (ExtendedState.LANDED_STATE_ON_GROUND if self.grounded*self.fast["step_s"]
                      >= self.fast["contact_s"] else ExtendedState.LANDED_STATE_IN_AIR)
            self.extended.publish(ExtendedState(header=h, landed_state=landed))
        self.pose.publish(msg)
        self.speed.publish(speed)
        self.state.publish(State(header=h, connected=True, armed=self.armed, mode=self.mode))

    def camera(self, now, elapsed):
        h = Header(stamp=now, frame_id=self.frames.camera_frame)
        bgr, K = self.scene.render(elapsed, self.pos)
        if self.sitl:
            bgr, _ = self._tilt(bgr, K)
        self.points.header.stamp = now
        self.lidar.publish(self.points)
        self.info.publish(CameraInfo(header=h, height=bgr.shape[0], width=bgr.shape[1],
                                     distortion_model="plumb_bob", K=K.flatten().tolist()))
        self.color.publish(image(h, bgr, "bgr8"))

    def run(self):
        n = 0
        while not rospy.is_shutdown():
            started = time.monotonic()
            if self.sitl:
                feedback = self.fcu_pose
                if feedback is None or feedback.header.stamp.to_sec() <= self.t:
                    time.sleep(.005)
                    continue
                now = feedback.header.stamp
                self.t = now.to_sec()
                p, q = feedback.pose.position, feedback.pose.orientation
                self.q = [q.x, q.y, q.z, q.w]
                height = height_above_floor(self.reading, self.q, self.frames.ground_range, self.t,
                                            self.frames.range_xyz, self.frames.sync)
                if height is None:
                    rospy.logwarn_throttle(3., "Waiting for simulated floor range: %s", self.reading)
                    continue
                self.pos[:] = self.frames.field_pose([p.x, p.y, height], self.q)
            else:
                self.t = 1. + n*self.fast["step_s"]
                now = rospy.Time.from_sec(self.t)
                self.clock.publish(Clock(clock=now))
            if self.phase == "READY" and self.signal is None:
                reply = self.start()
                if reply.success:
                    self.signal = float(reply.message)
            elapsed = self.t-self.signal if self.signal else 0.
            if self.sitl and not self.fixed:
                self.rail.update(elapsed)
            if elapsed > self.fast["fault_delay_s"] and self.fault == "abort" and not self.interrupted:
                self.abort()
                self.interrupted = True
            if elapsed > self.fast["fault_delay_s"] and self.fault == "takeover":
                self.mode = "POSCTL"
            if not self.sitl:
                self.dynamics()
            if self.release is not None and self.t >= self.release[0]:
                _, command_id, payload = self.release
                self.truth.write(json.dumps(dict(t=self.t, release=payload, id=command_id,
                                                 position=list(self.pos), velocity=list(self.vel)))+"\n")
                if self.fault != "detachment":
                    self.detachment.publish(ReleaseStamped(header=Header(stamp=now), command_id=command_id,
                                                          payload=payload))
                self.release = None
            if not self.sitl:
                self.navigation(now)
            if not self.fixed and (not n or self.t-last_camera >= self.period) and (
                    self.fault != "camera" or elapsed < self.fast["fault_delay_s"]):
                self.camera(now, elapsed)
                last_camera = self.t
            if self.signal:
                self.truth.write(json.dumps(dict(t=self.t, elapsed=elapsed, pose=list(self.pos),
                                                 mode=self.mode, armed=self.armed))+"\n")
            n += 1
            if not self.sitl:
                time.sleep(max(0., self.fast["step_s"] - (time.monotonic()-started)))


if __name__ == "__main__":
    cv2.setNumThreads(2)
    rospy.init_node("patrol_test_field")
    if rospy.get_param("~preview", False):
        preview()
    else:
        Field().run()
