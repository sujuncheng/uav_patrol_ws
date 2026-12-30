#!/usr/bin/env python3
"""Review the isolated fixture only, after ROS nodes and controller have exited."""
import argparse
import base64
import json
from math import cos, sin, hypot, sqrt, dist, pi
from pathlib import Path
import cv2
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
    if fault != "none":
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
    scene = Scene(plan=plan, **setup)
    plan, public = scene.plan, scene.plan["public"]
    columns = scene.pillars.tolist()
    check(stopped-liftoff <= 300., "Patrol time exceeded")
    check(len(get("door_pass")) + len(get("bypass")) == 2, "Wall events")
    scored = []
    for i, label in enumerate(("left", "right")):
        wall = public["walls"][label]
        x, y = wall["x"], wall["door_y"]
        def fits(u, h):
            return abs(u)+radius <= .50 and abs(h)+height <= .50
        t = transit(track, lambda p: (p[0]-x, p[1]-y, p[2]-.75), .026+radius, fits)
        passed = any(e["wall"] == i+1 for e in get("door_pass"))
        check(passed == (t is not None), "Inconsistent door passage")
        if passed:
            scored.append(dict(gate=("left", "right")[i], t=t, eastbound=True, clear=True))
        for _, p in track:
            if abs(p[0]-x) <= .026+radius:
                around = p[1]-radius > wall["south_y"]+3.4 or p[1]+radius < wall["south_y"]
                check(around or fits(p[1]-y, p[2]-.75), "Wall or wall-top violation")
    check(len(get("task_code")) == len(get("landing_marker")) == 1, "QR or marker missing")
    qr, marker = get("task_code")[0], get("landing_marker")[0]
    check(qr["detection"]["text"] == setup["task"], "Task mismatch")
    relay, side = setup["task"].split()
    pad = public["circles"][side]
    mark = marker["detection"]
    check(mark["id"] == plan["aruco_id"] and dist((mark["x"], mark["y"]), pad) <= .5, "Marker mismatch")
    check(len(get("identified")) == len(get("release_command")) == len(get("release")) ==
          len(get("servo_ack")) == len([r for r in raw if "command" in r]) == 3, "Release/ack count")
    for row in [qr, marker, *get("identified")]:
        check(cv2.imread(str(directory/row["image"])) is not None, "Missing recognition PNG")
    drops = []
    errors = {}
    for identified, command, release, ack in zip(get("identified"), get("release_command"),
                                                 get("release"), get("servo_ack")):
        payload = command["payload"]
        det = identified["detection"]
        check(identified["payload"] == release["payload"] == payload and payload not in errors,
              "Ambiguous or repeated payload")
        check(command["id"] == ack["id"] == release["id"], "Missing matching ID")
        check(events.index(identified) < events.index(command) and det["t"] < release["time"],
              "Identification out of order")
        fixture = next(r for r in raw if r.get("release") == payload)
        check(abs(fixture["t"]-release["ros"]) < .001, "Release timestamp mismatch")
        x, y, z, _ = fixture["position"]
        vx, vy, vz, _ = fixture["velocity"]
        target = {"aid": "person", "fire": "fire", "relay": relay}[payload]
        fall = (vz+sqrt(vz**2+2*9.81*(z-(plan["person_z"] if target == "person" else 0.))))/9.81
        hit_time = fixture["t"]-result["signal"]+fall
        hit = (x+vx*fall, y+vy*fall)
        errors[payload] = dist(hit, scene.targets(hit_time)[target])
        check(target == det["kind"] and errors[payload] <= .30, "Drop mismatch")
        drops.append(dict(payload=payload, release_logged=True, first_contact=True,
                          released_at=release["time"], hit_at=hit_time, target=target,
                          observed=dict(det, image=identified["image"]), distance_m=errors[payload]))
    center = dist(finish, pad)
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
    field = dict(columns=columns, targets=scene.targets(0.), radius=radius, public=public,
                 motion=plan["motion"], markers=plan["markers"])
    for t, p in track:
        check(radius <= min(p[0], p[1], 5-p[0], 5-p[1]) and 0 <= p[2] <= ceiling,
              "Field boundary at "+str(t))
        for x, y in columns:
            check(hypot(max(0, abs(p[0]-x)-.1), max(0, abs(p[1]-y)-.1)) > radius,
                  "Column contact at "+str(t))
    report.update(estimate=points, max_height=max(p[2] for _, p in track))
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
    if args.fault == "none":
        print("轨迹回放", args.directory/"replay.html")
