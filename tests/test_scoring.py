import unittest

from patrol_mission.scoring import ring_score, score


def example():
    drops = []
    for t, payload, kind, distance in [(50., "relay", "airport", .18),
                                       (80., "fire", "fire", .24),
                                       (105., "aid", "person", .21)]:
        drops.append(dict(payload=payload, released_at=t, release_logged=True,
                          observed=dict(kind=kind, t=t-.1, image=kind+".jpg"), target=kind,
                          first_contact=True, hit_at=t+.42, distance_m=distance))
    return dict(task="airport north", takeoff_at=10.,
                qr=dict(t=18., text="airport north", image="qr.jpg"),
                passes=[dict(t=30., gate="left", eastbound=True, clear=True),
                        dict(t=97., gate="right", eastbound=True, clear=True)],
                drops=drops, contacts=[("T2", 42., 42.3)],
                landing=dict(t=150., stopped_at=152., circle="north", stable=True,
                             center_m=.2, outer_m=.5,
                             aruco=dict(t=131., image="marker.jpg", circle="north")))


class PatrolScoreTest(unittest.TestCase):
    def test_v9_example_and_perfect(self):
        data = example()
        self.assertEqual(score(**data), dict(valid=True, takeoff=5, gates=10, aid=17.5,
                                              fire=10.5, relay=20, landing=20, collisions=1,
                                              safety=4, total=87))
        for drop in data["drops"]:
            drop["distance_m"] = .18
        data["contacts"] = []
        self.assertEqual(score(**data)["total"], 100)

    def test_boundaries_and_first_contact(self):
        for kind, scores in [("aid", [25, 17.5, 12.5]), ("fire", [15, 10.5, 7.5]),
                             ("relay", [20, 14, 10])]:
            for r, points in zip([.18, .24, .30], scores):
                self.assertEqual(ring_score(kind, r), points)
            for d in [float("nan"), None, -.1, .301]:
                self.assertEqual(ring_score(kind, d), 0)
        data = example()
        data["drops"][0]["first_contact"] = False
        data["drops"][1]["target"] = "airport"
        data["drops"][2]["observed"]["kind"] = "parking"
        result = score(**data)
        self.assertEqual((result["aid"], result["fire"], result["relay"]), (0, 0, 0))
        self.assertEqual(result["safety"], 4)

    def test_evidence_rules(self):
        data = example()
        del data["drops"][0]["observed"]["image"]
        data["drops"][1]["release_logged"] = False
        data["drops"][2]["observed"]["t"] = 110.
        result = score(**data)
        self.assertEqual(result["total"], 39)
        data = example()
        data["qr"]["text"] = "airport  north"
        result = score(**data)
        self.assertEqual((result["relay"], result["landing"], result["safety"]), (0, 0, 0))
        data = example()
        del data["qr"]["image"]
        result = score(**data)
        self.assertEqual((result["relay"], result["landing"]), (20, 0))
        data = example()
        data["drops"].pop()
        self.assertEqual(score(**data)["safety"], 0)

    def test_deadlines_and_cancellation(self):
        data = example()
        data["takeoff_at"] = 30.
        self.assertTrue(score(**data)["valid"])
        data["takeoff_at"] += .00001
        self.assertEqual(score(**data)["total"], 0)
        data = example()
        data["landing"]["stopped_at"] = 310.
        self.assertEqual(score(**data)["total"], 87)
        data["landing"]["stopped_at"] += .001
        self.assertEqual(score(**data)["total"], 63)
        self.assertEqual(score(**data, valid=False)["total"], 0)
        self.assertEqual(score(**data, interrupted_at=50.2)["total"], 10)
        self.assertEqual(score(**data, interrupted_at=50.42)["total"], 30)

    def test_landing_stability_and_coverage(self):
        data = example()
        landing = data["landing"]
        landing.update(center_m=.50, outer_m=.80)
        self.assertEqual(score(**data)["landing"], 10)
        for key, value in [("center_m", .501), ("stable", False), ("circle", "south"),
                           ("aruco", {}), ("aruco", dict(circle="south", image="x", t=141.))]:
            data = example()
            data["landing"][key] = value
            result = score(**data)
            self.assertEqual((result["landing"], result["safety"]), (0, 0))

    def test_repeated_attempts_and_collision_intervals(self):
        data = example()
        data["passes"][1]["eastbound"] = False
        data["passes"].extend([data["passes"][0], dict(gate="right", t=99., eastbound=True,
                                                       clear=False)])
        data["drops"].insert(2, dict(payload="fire", released_at=60.))
        data["contacts"] += [("T2", 42.3, 42.4), ("T2", 42.1, 42.25),
                             ("T2", 43., 43.5), ("wall", 43., 44.), ("T1", 155., 158.)]
        result = score(**data)
        self.assertEqual((result["gates"], result["fire"]), (5, 0))
        self.assertEqual((result["collisions"], result["safety"]), (3, 2))
        data["contacts"] += [("T5", 12.+i, 12.+i) for i in range(8)]
        self.assertEqual(score(**data)["safety"], 0)


if __name__ == "__main__":
    unittest.main()

