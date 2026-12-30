"""Offline camera-to-mission loop. No ROS topics, controller or hardware."""
import argparse
import math
import tempfile

import cv2
import numpy as np

from .arena import flight_parameters
from .mission import Mission
from .perception import Perception, TASK_CODES
from .planning import ColumnMap
from .scene import Scene


DT = .1


def _camera(pose):
    x, y, z, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[s, -c, 0, x], [-c, -s, 0, y], [0, 0, -1, z], [0, 0, 0, 1.]])


def _step(pose, command):
    if command["land"]:
        return pose - np.array([0., 0., min(.4 * DT, pose[2]), 0.])
    if command["goal"] is None:
        return pose.copy()
    goal = np.asarray(command["goal"])
    velocity = 2. * (goal - pose)
    velocity[:2] *= min(1., .7 / max(1e-8, np.linalg.norm(velocity[:2])))
    velocity[2] = np.clip(velocity[2], -.4, .4)
    velocity[3] = np.clip(velocity[3], -1., 1.)
    return pose + DT * velocity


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


def run(task="airport north", seed=0, verbose=False):
    """Run one isolated trial. Only camera observations and column estimates
    reach the mission. The fixture is queried separately for error analysis.
    """
    with tempfile.TemporaryDirectory(prefix="patrol-synthetic-") as folder:
        scene = Scene(folder, task, seed)
        params = flight_parameters(scene.plan)
        reader = Perception(dict(template_dir=folder, **params["perception"]))
        columns = ColumnMap(params["sensors"]["walls"]).update(scene.cloud())
        mission = Mission(params["mission"])
        pose = np.array([*mission.start, 0., 0.])
        velocity = np.zeros(2)
        events = []
        if verbose:
            print("task={!r} seed={} columns={}".format(task, seed, len(columns)))
        for n in range(3311):
            t = n * DT
            frames = []
            # 5 Hz imagery. Reusing a stale detection would bias multi-frame
            # confirmation and velocity estimation.
            if n % 2 == 0 and pose[2] > .4:
                bgr, K = scene.render(t, pose)
                frames = reader.update(t, bgr, K, _camera(pose))
            command = mission.tick(t, tuple(pose), frames, columns)
            for event in command["events"]:
                if event["event"] == "release":
                    # Post-hoc estimate only. Model a 100 ms servo delay,
                    # free fall and retained horizontal speed without drag.
                    kind = event["detection"]["kind"]
                    height = scene.plan["person_z"] if kind == "person" else 0.
                    dt = .10 + math.sqrt(2 * max(0., pose[2] - height) / 9.81)
                    hit = pose[:2] + velocity * dt
                    event = dict(event, error_m=math.dist(hit, scene.targets(t + dt)[kind]))
                events.append(event)
                if verbose:
                    print(_event_line(event))
            if command["abort"] or command["done"]:
                break
            next_pose = _step(pose, command)
            velocity = (next_pose[:2] - pose[:2]) / DT
            pose = next_pose

    # End of the kinematic model. This does not simulate physical motor stop.
    if verbose:
        print("state={} elapsed={:.1f}s".format(command["state"], t))
    return dict(task=task, seed=seed, state=command["state"], abort=command["abort"],
                elapsed=t, pose=tuple(pose), events=events, columns=columns)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--task", choices=sorted(TASK_CODES), default="airport north")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--all", action="store_true", help="six task codes with consecutive seeds")
    args = parser.parse_args()
    cv2.setNumThreads(2)
    codes = sorted(TASK_CODES) if args.all else [args.task]
    ok = True
    for offset, task in enumerate(codes):
        trial = run(task, args.seed + offset, verbose=True)
        releases = [e for e in trial["events"] if e["event"] == "release"]
        expected = {"relay": task.split()[0], "fire": "fire", "aid": "person"}
        if (trial["state"] != "DONE" or len(releases) != 3
                or {e["payload"]: e["detection"]["kind"] for e in releases} != expected
                or any(e["error_m"] > .30 for e in releases)):
            ok = False
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())

