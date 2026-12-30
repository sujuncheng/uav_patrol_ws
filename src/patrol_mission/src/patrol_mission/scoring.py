"""V9 tables 2 and 6. Pure post-flight scoring, never used in navigation."""
from math import isfinite


# Inner, middle and outer scores, including the inside boundary in each.
_POINTS = {"aid": (25, 17.5, 12.5), "fire": (15, 10.5, 7.5), "relay": (20, 14, 10)}
_TASKS = {a + " " + b for a in ("airport", "port", "parking") for b in ("north", "south")}


def _number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and isfinite(value)


def _during(value, start, end):
    return _number(value) and start <= value <= end


def ring_score(payload, distance_m):
    if not _number(distance_m) or distance_m < 0:
        return 0
    for radius, points in zip((.18, .24, .30), _POINTS[payload]):
        if distance_m <= radius:
            return points
    return 0


def _collision_count(contacts, start, end):
    # Multiple adjacent samples of the same physical contact count once.
    intervals = {}
    for name, begin, finish in contacts:
        if not (_number(begin) and _number(finish) and begin <= finish):
            raise ValueError("Invalid collision time interval")
        if begin <= end and finish >= start:
            intervals.setdefault(name, []).append((begin, finish))
    count = 0
    for spans in intervals.values():
        last = -float("inf")
        for begin, finish in sorted(spans):
            count += int(begin > last)
            last = max(last, finish)
    return count


def _recorded_before(event, start, until):
    return (bool(event.get("image")) and _during(event.get("t"), start, until)
            and event["t"] < until)


def _landing(landing, qr, side, start, end):
    touchdown, stopped = landing.get("t"), landing.get("stopped_at")
    marker = landing.get("aruco") or {}
    if not (_during(touchdown, start, end) and _during(stopped, touchdown, end)
            and landing.get("stable") and side == landing.get("circle") == marker.get("circle")
            and _recorded_before(marker, start, touchdown)
            and _recorded_before(qr, start, touchdown)
            and _during(landing.get("center_m"), 0, .5)):
        return 0
    return 20 if _during(landing.get("outer_m"), landing["center_m"], .5) else 10


def score(takeoff_at, task, *, qr=None, passes=(), drops=(), landing=None,
          contacts=(), interrupted_at=None, valid=True):
    """Compute a single-round score. All times are seconds from the signal.

    task is the verified code for comparison. See docs/scoring.md for event
    fields. Inputs are confirmed review data, not estimated command times.
    """
    if task not in _TASKS:
        raise ValueError("Expected the official task string for this round")
    result = dict(valid=False, takeoff=0, gates=0, aid=0, fire=0, relay=0,
                  landing=0, collisions=0, safety=0, total=0)
    if not valid or not _during(takeoff_at, 0, 30):
        return result
    landing, qr = landing or {}, qr or {}
    end = takeoff_at + 300.
    for deadline in (interrupted_at, landing.get("stopped_at")):
        if deadline is not None:
            if not _number(deadline):
                raise ValueError("Invalid stop or interruption time")
            end = min(end, deadline)
    if end < takeoff_at:
        return result
    result.update(valid=True, takeoff=5)
    doors = {p.get("gate") for p in passes
             if _during(p.get("t"), takeoff_at, end) and p.get("eastbound") and p.get("clear")}
    result["gates"] = 5 * len(doors & {"left", "right"})
    relay, side = task.split()
    if qr.get("text") == task:
        result["landing"] = _landing(landing, qr, side, takeoff_at, end)

    targets = {"aid": "person", "fire": "fire", "relay": relay}
    # Score only the first physical release of each payload. The fact of a
    # release is separate from evidence completeness for scoring that drop.
    releases = [d for d in drops if _during(d.get("released_at"), takeoff_at, end)]
    sent = set()
    for drop in sorted(releases, key=lambda d: d["released_at"]):
        payload = drop.get("payload")
        if payload not in targets or payload in sent:
            continue
        sent.add(payload)
        observed = drop.get("observed") or {}
        t = drop["released_at"]
        if not (drop.get("release_logged") and drop.get("first_contact")
                and _during(drop.get("hit_at"), t, end)
                and observed.get("kind") == targets[payload] == drop.get("target")
                and _recorded_before(observed, takeoff_at, t)):
            continue
        if payload == "relay" and (qr.get("text") != task or
                ("t" in qr and not _during(qr["t"], takeoff_at, t))):
            continue
        result[payload] = ring_score(payload, drop.get("distance_m"))

    result["collisions"] = _collision_count(contacts, takeoff_at, end)
    if len(sent) == 3 and result["landing"]:
        result["safety"] = max(0, 5 - result["collisions"])
    result["total"] = sum(result[k] for k in ("takeoff", "gates", "aid", "fire",
                                              "relay", "landing", "safety"))
    return result

