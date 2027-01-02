#!/usr/bin/env python3
"""Review the isolated fixture only, after ROS nodes and controller have exited."""
import argparse
import base64
import json
from math import atan2, cos, degrees, sin, hypot, sqrt, dist, pi
from pathlib import Path
import cv2
import yaml
from patrol_mission.parameters import qr_heading
from patrol_mission.scene import Scene
from patrol_mission.scoring import score


def load(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def check(ok, description):
    if not ok:
        raise ValueError(description)


def transit(track, local, bound, fits):
    """Find a complete forward crossing using the simulated FCU's 40 Hz samples."""
    entered = False
    previous = None
    for t, pose in track:
        d, u, h = local(pose)
        if d < -bound:
            entered = True
        elif entered and d <= bound:
            entered = fits(u, h)
        elif entered and d > bound:
            if previous is not None and -bound <= previous <= bound:
                return t
            entered = False
        previous = d
    return None


def review_heading(directory, field, trace):
    """Check one frozen takeoff bearing across the spawn and both guidance modes."""
    path = directory/"spawn.txt"
    spawn = path.read_text().split() if path.is_file() else []
    if len(spawn) < 3:  # Historical XY-only scene snapshots used east as zero.
        return None
    yaw = qr_heading(field)
    def error(value):
        return abs(atan2(sin(value-yaw), cos(value-yaw)))
    check(len(spawn) == 3 and error(float(spawn[2])) < 1e-8, "Spawn does not face mission QR")
    check(all(error(row["goal"][3]) < 1e-8 for row in trace if row.get("goal")),
          "Commanded heading changed from takeoff bearing")
    launch = [row["pose"][3] for row in trace if row["state"] in ("TAKEOFF", "QR")]
    check(launch, "Missing takeoff heading samples")
    return dict(target_deg=degrees(yaw), initial_deg=degrees(launch[0]),
                max_error_to_qr_deg=degrees(max(map(error, launch))))


def overlaps_wall(x, y, wall, radius):
    """Footprint against the finite wall in both FCU samples and SITL arrays."""
    return ((abs(x-wall["x"]) <= radius+.026)
            & (y+radius >= wall["south_y"]) & (y-radius <= wall["south_y"]+3.40))


def physics_review(directory, plan, cfg, side, touchdown_ros):
    """Optional post-flight check against PX4 SITL ground truth. Never fed to flight nodes."""
    import numpy as np
    files = list(directory.glob("ros/log/*/*.ulg"))
    if len(files) != 1:
        return None
    try:
        from pyulog import ULog
    except ImportError:
        return None
    names = ["vehicle_global_position_groundtruth", "vehicle_attitude_groundtruth"]
    log = ULog(str(files[0]), message_name_filter_list=names)
    data = {item.name: item.data for item in log.data_list}
    if not all(k in data for k in names):
        return None
    pose, q = (data[k] for k in names)
    # The local ground-truth reference can be (0°, 0°) at Gazebo startup.
    # Work in the tangent plane of H, using PX4's spherical Earth convention.
    hx, hy = plan["public"]["start"]
    lat, lon, alt = (pose[k] for k in ("lat", "lon", "alt"))
    x = hx+6371000.*cos(np.radians(lat[0]))*np.radians(lon-lon[0])
    y = hy+6371000.*np.radians(lat-lat[0])
    z = alt-alt[0]
    radius = cfg["radius"]
    clearance = min(float(np.hypot(np.maximum(0., abs(x-a)-s/2), np.maximum(0., abs(y-b)-s/2)).min())
                    for (a, b), s in zip(plan["pillars"], plan["pillar_sides"])) - radius
    check(clearance > 0. and clearance >= cfg["margin"],
          f"SITL physics column clearance {clearance:.3f} m below configured margin")
    for key, gate in zip(("start", "landing"), ("left", "right")):
        wall = plan["public"]["walls"][gate]
        inside = overlaps_wall(x, y, wall, radius)
        height = plan["fixed"]["doors"][key][2]
        check(np.any(inside & (x <= wall["x"])) and np.any(inside & (x > wall["x"]))
              and np.max(abs(y[inside]-wall["door_y"]))+radius <= .50
              and np.max(abs(z[inside]-height))+cfg["half_height"] <= .50,
              "SITL physics gate violation: "+gate)
    w, a, b, c = (q[f"q[{i}]"] for i in range(4))
    vertical = q["timestamp"] >= touchdown_ros*1e6
    check(np.any(vertical), "Missing SITL descent samples")
    yaw = np.unwrap(np.arctan2(2*(w*c+a*b), 1.-2*(b*b+c*c))[vertical])
    error = dist((x[-1], y[-1]), plan["markers"][side])
    check(error <= plan["fixed"]["flight"]["landing_tolerance"],
          f"SITL physics marker offset {error:.3f} m exceeds landing tolerance")
    return dict(marker_offset_m=error, min_column_clearance_m=clearance,
                touchdown_yaw_span_deg=float(np.degrees(np.ptp(yaw))))


def verify(directory, fault="none"):
    result = json.loads((directory/"result.json").read_text())
    raw = load(directory/"fixture.jsonl")
    setup = raw[0]["scene"]
    snapshot = directory/"scene.json"
    plan = None
    if snapshot.is_file() or raw[0].get("snapshot"):
        plan = json.loads(snapshot.read_text())
        check(all(plan[k] == v for k, v in setup.items()), "Scene snapshot mismatch")
    check(result["simulation"] is True and fault == raw[0]["fault"], "Not a matching test run")
    events = load(directory/"events.jsonl")
    trace = load(directory/"flight.jsonl")
    ctrl = [row for row in raw if "pose" in row]
    get = lambda key: [r for r in events if r["event"] == key]
    fixed = plan is not None and "fixed" in plan
    if fault != "none" and not (fixed and fault == "camera"):
        expected = {"camera": "stale_vision_or_cloud", "takeover": "authority_lost",
                    "servo": "servo_ack_timeout", "detachment": "release_feedback_timeout",
                    "abort": "interrupted"}
        check(not result["success"] and result["reason"] == expected[fault], result)
        check(not get("request_land"), "Land requested after fault")
        check(len(get("release_command")) == int(fault in ("servo", "detachment")),
              "Unexpected or repeated release")
        return dict(fault=fault, stopped=result["reason"], simulation=True)
    check(result["success"] and result["state"] == "LANDED", result)
    # PX4 can restore the previous mode in the very same message as disarm.
    # Check the last armed phase and the subsequent latch, matching uav_ctrl.
    cut = next((i for i, row in enumerate(ctrl) if not row["armed"]), None)
    if fixed:
        check(cut and all(row["mode"] == "OFFBOARD" for row in ctrl[:cut])
              and not any(row["armed"] for row in ctrl[cut:]), "Expected OFFBOARD through disarm")
        check(get("request_land") and get("request_land")[0].get("method") == "OFFBOARD"
              and any(row["controller"] == "TOUCHDOWN" for row in trace), "Missing OFFBOARD touchdown")
        if not result["sitl"]:
            check([r["disarm"] for r in raw if "disarm" in r] == [True], "Expected one grounded disarm")
        check(all(not row["objects"] and not row["obstacles"] for row in trace)
              and not any("image" in row for row in events), "Unexpected perception data")
    else:
        check(cut and ctrl[cut-1]["mode"] == "AUTO.LAND" and
              not any(row["armed"] for row in ctrl[cut:]), "No automatic disarm after AUTO.LAND")
    ctrl = ctrl[:cut+1]
    cfg = json.loads((directory/"config.json").read_text())["mission"]
    track = [(e["elapsed"], e["pose"]) for e in ctrl]
    liftoff = next(t for t, p in track if p[2] > .01)
    stopped = next(row["elapsed"] for row in ctrl if not row["armed"])
    check(liftoff <= 30, "Takeoff timeout")
    radius, height = cfg["radius"], cfg["half_height"]
    finish = track[-1][1][:2]
    check(all(dist(p[:2], finish) < .02 and p[2] <= .02
              for t, p in track if t >= stopped-.20), "Unstable touchdown")
    check(len(get("request_land")) == 1, "Missing or repeated land command")
    report = dict(scene=setup, simulation=True, sitl=bool(result.get("sitl")),
                  liftoff=liftoff, stopped=stopped)
    if not fixed:
        scene = Scene(plan=plan, **setup)
        plan = scene.plan
    public = plan["public"]
    heading = review_heading(directory, public, trace)
    if heading is not None:
        report["heading"] = heading
    columns = plan["pillars"]
    check(stopped-liftoff <= 300., "Patrol time exceeded")
    check(len(get("door_pass")) + len(get("bypass")) == 2, "Wall events")
    scored = []
    for i, label in enumerate(("left", "right")):
        wall = public["walls"][label]
        x, y = wall["x"], wall["door_y"]
        key = "start" if i == 0 else "landing"
        gate_z = plan["fixed"]["doors"][key][2] if fixed else .75
        def fits(u, h):
            return abs(u)+radius <= .50 and abs(h)+height <= .50
        t = transit(track, lambda p: (p[0]-x, p[1]-y, p[2]-gate_z), .026+radius, fits)
        passed = any(e["wall"] == i+1 for e in get("door_pass"))
        check(passed == (t is not None), "Inconsistent door passage")
        if passed:
            scored.append(dict(gate=("left", "right")[i], t=t, eastbound=True, clear=True))
        for _, p in track:
            if overlaps_wall(p[0], p[1], wall, radius):
                check(fits(p[1]-y, p[2]-gate_z), "Wall or wall-top violation")
    check(len(get("task_code")) == len(get("landing_marker")) == 1, "QR or marker missing")
    qr, marker = get("task_code")[0], get("landing_marker")[0]
    check((qr["task"] if fixed else qr["detection"]["text"]) == setup["task"], "Task mismatch")
    relay, side = setup["task"].split()
    pad = public["circles"][side]
    if fixed:
        check(len(get("qr_detected")) == len(get("landing_position")) == 1
              and marker["label"] == side and get("landing_position")[0]["xy"]
              == plan["fixed"]["landing_markers"][side], "Wrong fixed landing marker")
        check(len(get("door_pass")) == 2 and not get("bypass"), "Gate bypass")
        ids = [e for e in get("identified") if e["should_drop"]]
        check(all(not e["should_drop"] for e in get("identified") if e["label"] not in (relay, "fire", "person")),
              "Incorrect board selection")
    else:
        mark = marker["detection"]
        check(mark["id"] == plan["aruco_id"] and dist((mark["x"], mark["y"]), pad) <= .5, "Marker mismatch")
        ids = get("identified")
    check(len(ids) == len(get("release_command")) == len(get("release")) ==
          len(get("servo_ack")) == len([r for r in raw if "command" in r]) == 3, "Release/ack count")
    for row in ([] if fixed else [qr, marker, *ids]):
        check(cv2.imread(str(directory/row["image"])) is not None, "Missing recognition PNG")
    drops = []
    errors = {}
    for identified, command, release, ack in zip(ids, get("release_command"),
                                                 get("release"), get("servo_ack")):
        payload = command["payload"]
        det = identified.get("detection")
        check(identified["payload"] == release["payload"] == payload and payload not in errors,
              "Ambiguous or repeated payload")
        check(command["id"] == ack["id"] == release["id"], "Missing matching ID")
        check(events.index(identified) < events.index(command) and (identified["time"] if fixed else det["t"]) < release["time"],
              "Identification out of order")
        fixture = next(r for r in raw if r.get("release") == payload)
        check(abs(fixture["t"]-release["ros"]) < .001, "Release timestamp mismatch")
        x, y, z, yaw = fixture["position"]
        # Older logs saved only horizontal offsets.
        offset = cfg.get("release_offsets", {}).get(payload, [0., 0., 0.])
        x += offset[0]*cos(yaw)-offset[1]*sin(yaw)
        y += offset[0]*sin(yaw)+offset[1]*cos(yaw)
        if len(offset) == 3:
            z += offset[2]
        vx, vy, vz, _ = fixture["velocity"]
        target = {"aid": "person", "fire": "fire", "relay": relay}[payload]
        fall = (vz+sqrt(vz**2+2*9.81*(z-(plan["person_z"] if target == "person" else 0.))))/9.81
        hit_time = fixture["t"]-result["signal"]+fall
        hit = (x+vx*fall, y+vy*fall)
        if fixed:
            center = plan["person_center"] if target == "person" else plan["targets"][target]
            errors[payload] = dist(hit, center)
            check(identified["label"] == target and errors[payload] <= .30, "Fixed drop mismatch")
            check(abs(fixture["position"][2]-plan["fixed"]["flight"]["drop_z"]) < .10,
                  "Release before descent")
            continue
        errors[payload] = dist(hit, scene.targets(hit_time)[target])
        check(target == det["kind"] and errors[payload] <= .30, "Drop mismatch")
        drops.append(dict(payload=payload, release_logged=True, first_contact=True,
                          released_at=release["time"], hit_at=hit_time, target=target,
                          observed=dict(det, image=identified["image"]), distance_m=errors[payload]))
    center = dist(finish, pad)
    if fixed:
        position_error = dist(finish, plan["markers"][side])
        check(position_error <= plan["fixed"]["flight"]["landing_tolerance"], "Landing offset")
        first, second, last = get("release")
        check(qr["time"] < get("door_pass")[0]["time"] < first["time"] < second["time"]
              < get("door_pass")[1]["time"] < last["time"] < marker["time"]
              < get("request_land")[0]["time"], "Fixed flight event order")
        check(not any(r["state"] in ("SEARCH", "INSPECT") and r["time"] > second["time"]
                      for r in trace), "Search continued after second release")
        report.update(mode="fixed", landing_method="OFFBOARD", marker_offset_m=position_error)
        if result["sitl"]:
            physics = physics_review(directory, plan, cfg, side, result["signal"]+get("request_land")[0]["time"])
            if physics is not None:
                report["physics"] = physics
    else:
        touchdown = next(t for t, pose in track if t > get("request_land")[0]["time"] and pose[2] <= .01)
        landing = dict(center_m=center, outer_m=center+radius, t=touchdown, stopped_at=stopped,
                       circle=side, stable=True, aruco=dict(mark, circle=side, image=marker["image"]))
        points = score(liftoff, setup["task"], passes=scored, drops=drops, landing=landing,
                       qr=dict(qr["detection"], image=qr["image"]))
        check(points["landing"] in (10, 20) and points["safety"] == 5, "Landing or release failure")
    # A centre-only landing still has a V9 score. Preserve its review and
    # playback for diagnosis even when the full-envelope regression fails.
    report.update(drop_error_m=errors, wall_passes=len(scored), circle=side,
                  landing_offset_m=center, landing_margin_m=.50-center-radius)
    ceiling = 4.
    targets = dict(plan["targets"], person=plan["person_center"]) if fixed else scene.targets(0.)
    field = dict(columns=columns, targets=targets, radius=radius, public=public,
                 motion=plan["motion"], markers=plan["markers"])
    for t, p in track:
        check(radius <= min(p[0], p[1], 5-p[0], 5-p[1]) and 0 <= p[2] <= ceiling,
              "Field boundary at "+str(t))
        for i, (x, y) in enumerate(columns):
            half = plan["pillar_sides"][i]/2 if fixed else .1
            check(hypot(max(0, abs(p[0]-x)-half), max(0, abs(p[1]-y)-half)) > radius,
                  "Column contact at "+str(t))
    report.update(max_height=max(p[2] for _, p in track))
    if fixed:
        field["sides"] = plan["pillar_sides"]
        route = yaml.safe_load((directory/"fixed_route.yaml").read_text())
        check(route["frame"] == "H_ENU_m" and route["task"] == setup["task"], "Route does not match task")
        field["route"] = [w["xyz"] for w in route["waypoints"]]
        indices = [s["waypoint"] for s in trace]
        check(indices == sorted(indices) and indices[-1] == len(field["route"])-1, "Route incomplete")
        for sample in trace:
            goal = field["route"][sample["waypoint"]]
            check(dist(sample["goal"][:3], [x+y for x, y in zip(goal, [*public["start"], 0.])]) < 1e-5,
                  "Commanded goal differs from fixed route")
    else:
        report["estimate"] = points
    write_replay(directory, report, trace, events, field)
    return report

def write_replay(directory, report, trace, events, field):
    path = Path(__file__).with_name("replay.html.in")
    data = dict(report=report, field=field, events=[r for r in events if "time" in r])
    # Embed only the five saved recognition frames, so a copied replay
    # remains usable without ROS, the run directory, or any network access.
    root = directory.resolve()
    for event in data["events"]:
        if "image" in event:
            frame = (root/event["image"]).resolve()
            check(frame.parent == root and frame.suffix == ".png", "Invalid evidence reference")
            event["png"] = base64.b64encode(frame.read_bytes()).decode("ascii")
    data["track"] = [[round(s["time"], 3), *(round(x, 4) for x in s["pose"]), s["state"]]
                     for s in trace]
    blob = json.dumps(data, allow_nan=False, ensure_ascii=False).replace("<", "\\u003c")
    (directory/"replay.html").write_text(path.read_text(encoding="utf-8").replace(
        "__FLIGHT_DATA__", blob), encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--fault", default="none")
    args = parser.parse_args()
    try:
        summary = verify(args.directory, args.fault)
    except (ValueError, FileNotFoundError, StopIteration, IndexError) as exc:
        raise SystemExit("仿真未通过复核，请查看 " + str(args.directory/"launch.log") + "  " + str(exc))
    (args.directory/"review.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False))
    if summary.get("estimate", {}).get("landing") == 10:
        print("部分降落得分", json.dumps(summary, ensure_ascii=False))
        print("轨迹回放", args.directory/"replay.html")
        raise SystemExit("整机投影越过计分线，按表 2 估计得 10 分。未通过全机落在圆内的回归检查。")
    print("本地仿真复核通过", json.dumps(summary, ensure_ascii=False))
    if args.fault == "none" or summary.get("mode") == "fixed":
        print("轨迹回放", args.directory/"replay.html")
