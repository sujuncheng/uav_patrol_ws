"""Offline camera-to-mission loop. No ROS topics, controller or hardware."""
import argparse
import math
import os
from pathlib import Path
import tempfile

import cv2
import numpy as np

from .arena import flight_parameters, load
from .fixed import FixedMission, selected
from .control import Guidance
from .parameters import config, simulated, validate_simulator
from .mission import Mission
from .perception import Perception, TASK_CODES
from .planning import ColumnMap
from .scene import Scene



def _camera(pose):
    x, y, z, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[s, -c, 0, x], [-c, -s, 0, y], [0, 0, -1, z], [0, 0, 0, 1.]])


def _step(pose, command, guide, options):
    if command["land"]:
        return pose - np.array([0., 0., min(options["landing_speed"]*options["step_s"], pose[2]), 0.])
    return pose + options["step_s"] * np.asarray(guide.velocity(pose, command["goal"]))


def _event_line(event):
    line = "{time:6.1f}s  {event}".format(**event)
    kind = event["event"]
    if kind == "release":
        line += "  {} -> {}  estimated error {:.3f} m".format(
            event["payload"], event["detection"]["kind"], event["error_m"])
    elif kind == "task_code":
        line += "  " + event["task"]
    elif kind == "landing_marker":
        line += "  id={}".format(event["detection"]["id"])
    elif kind in ("door_pass", "bypass"):
        line += "  wall {}".format(event["wall"])
    elif kind == "abort":
        line += "  " + event["reason"]
    return line


def _fixed_run(task, seed, verbose):
    """Kinematic route check only. The ROS trials exercise the real OFFBOARD handshake."""
    plan, _ = load(task=task, seed=seed)
    sim = config("simulator")
    validate_simulator(sim, fixed=True)
    options = sim["offline"]
    params = simulated(flight_parameters(plan), sim, ".")
    m = FixedMission(params["mission"], params["fixed"])
    pose = np.array([*m.start, 0., m.heading])
    velocity = np.zeros(3)
    events, landing, state = [], False, "TAKEOFF"
    step = options["step_s"]
    if verbose:
        print("纯定点  航点数", len(m.route))
    for n in range(math.ceil(331./step)+1):
        t = n*step
        result = m.tick(t, tuple(pose), t)
        state = result["state"]
        if result["abort"]:
            break
        for event in result["events"]:
            events.append(event)
            if verbose:
                print(f'{t:6.1f}s  '+event.get("message", event["event"]))
            if event.get("should_drop"):
                label, role = event["label"], event["payload"]
                a, b, z = m.release_offset(role, pose[3])
                plane = m.person_z if role == "aid" else 0.
                dt = m.delays[role]+math.sqrt(2*(m.drop_z+z-plane)/9.81)
                hit = pose[:2]+[a, b]+dt*velocity[:2]
                events.append(dict(event="release", time=t+m.delays[role], payload=role, label=label,
                                   error_m=math.dist(hit, m.layout.targets[label])))
        if result["land"]:
            if not landing:
                events.append(dict(event="request_land", method="OFFBOARD", time=t))
                landing = True
            pose[2] = max(0., pose[2]-options["landing_speed"]*step)
            if pose[2] == 0.:
                events.append(dict(event="touchdown", time=t))
                state = "DONE"
                break
        else:
            ref = m.reference(pose, result["goal"], takeoff=state == "TAKEOFF", hold_xy=state == "LAND_ALIGN")
            velocity = sim["fast"]["pose_gain"]*(np.asarray(ref)-pose[:3])
            pose[:3] += velocity*step
    if verbose:
        print(f"state={state} elapsed={t:.1f}s")
    return dict(task=m.task, seed=0, state=state, abort=result["abort"], elapsed=t,
                pose=tuple(pose), events=events, columns=m.layout.boxes)


def run(task=None, seed=None, verbose=False):
    """Run one isolated trial. Only camera observations and column estimates
    reach the mission. The fixture is queried separately for error analysis.
    """
    if selected():
        return _fixed_run(task, seed, verbose)
    with tempfile.TemporaryDirectory(prefix="patrol-synthetic-") as folder:
        scene = Scene(folder, task, seed)
        task, seed = scene.plan["task"], scene.plan["seed"]
        sim = config("simulator")
        validate_simulator(sim)
        options = sim["offline"]
        step = options["step_s"]
        params = simulated(flight_parameters(scene.plan), sim, folder)
        guide = Guidance(params["guidance"])
        reader = Perception(params["perception"])
        columns = ColumnMap(params["sensors"]["walls"], params["sensors"]["mapping"]).update(scene.cloud())
        mission = Mission(params["mission"])
        pose = np.array([*mission.start, 0., mission.heading])
        velocity = np.zeros(2)
        events = []
        if verbose:
            print("task={!r} seed={} columns={}".format(task, seed, len(columns)))
        for n in range(math.ceil(331./step)+1):
            t = n * step
            guide.observe(t, pose)
            frames = []
            # Reusing a stale detection would bias multi-frame
            # confirmation and velocity estimation.
            if n % options["image_stride"] == 0 and pose[2] > options["min_camera_z"]:
                bgr, K = scene.render(t, pose)
                frames = reader.update(t, bgr, K, _camera(pose))
            command = mission.tick(t, tuple(pose), frames, columns)
            for event in command["events"]:
                if event["event"] == "release":
                    # Post-hoc estimate only. Include the configured delay,
                    # free fall and retained horizontal speed without drag.
                    kind = event["detection"]["kind"]
                    height = scene.plan["person_z"] if kind == "person" else 0.
                    a, b, z = mission.release_offset(event["payload"], pose[3])
                    dt = mission.delays[event["payload"]] + math.sqrt(2 * max(0., pose[2]+z-height) / 9.81)
                    hit = pose[:2] + [a, b] + velocity * dt
                    event = dict(event, error_m=math.dist(hit, scene.targets(t + dt)[kind]))
                events.append(event)
                if verbose:
                    print(_event_line(event))
            if command["abort"] or command["done"]:
                break
            next_pose = _step(pose, command, guide, options)
            velocity = (next_pose[:2] - pose[:2]) / step
            pose = next_pose

    # End of the kinematic model. This does not simulate physical motor stop.
    if verbose:
        print("state={} elapsed={:.1f}s".format(command["state"], t))
    return dict(task=task, seed=seed, state=command["state"], abort=command["abort"],
                elapsed=t, pose=tuple(pose), events=events, columns=columns)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", choices=sorted(TASK_CODES))
    parser.add_argument("--seed", type=int)
    parser.add_argument("--config-dir", type=Path)
    parser.add_argument("--all", action="store_true", help="six task codes with consecutive seeds")
    args = parser.parse_args()
    cv2.setNumThreads(2)
    if args.config_dir:
        os.environ["PATROL_CONFIG_DIR"] = str(args.config_dir.expanduser().resolve())
    base = config("simulation")
    fixed = selected()
    default = fixed["qr"]["text"] if fixed else base["task"]
    codes = sorted(TASK_CODES) if args.all else [args.task or default]
    seed = base["seed"] if args.seed is None else args.seed
    ok = True
    for offset, task in enumerate(codes):
        trial = run(task, args.seed if fixed else seed + offset, verbose=True)
        releases = [e for e in trial["events"] if e["event"] == "release"]
        expected = {"relay": task.split()[0], "fire": "fire", "aid": "person"}
        if (trial["state"] != "DONE" or len(releases) != 3
                or {e["payload"]: e["label"] if fixed else e["detection"]["kind"] for e in releases} != expected
                or any(e["error_m"] > .30 for e in releases)):
            ok = False
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())

