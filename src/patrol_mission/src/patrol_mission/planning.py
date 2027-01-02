"""Horizontal visibility planner. Walls and columns remain full-height obstacles."""
import heapq
from math import ceil, dist

import cv2
import numpy as np

from .parameters import config, number, numeric, whole


class ColumnMap:
    """Accumulate returns from stationary trusses, excluding the two fixed walls."""
    def __init__(self, walls=None, options=None):
        walls = config("field")["walls"] if walls is None else walls
        self.left = walls["left"]["x"]
        self.right = walls["right"]["x"]
        self.cfg = o = numeric(config("mission")["mapping"] if options is None else options,
            """history_scans resolution dilation_cells min_points min_span_z min_z max_z
            wall_filter edge_filter merge_distance""", "mapping")
        whole(o["history_scans"], "history_scans", 1, 500)
        whole(o["min_points"], "min_points", 1, 1000000)
        size = whole(o["dilation_cells"], "dilation_cells", 1, 31)
        number(o["resolution"], "resolution", .01, .20)
        if (o["max_z"]-o["min_z"] < o["min_span_z"] or o["min_span_z"] <= 0
                or 2*o["wall_filter"] >= self.right-self.left or o["edge_filter"] >= 2.5):
            raise ValueError("无效的柱体过滤范围")
        self.kernel = np.ones((size, size), np.uint8)
        self.cells = ceil(5./o["resolution"])+1
        self.scans = []
        self.boxes = []

    def update(self, points):
        x, y, z = points.T
        c = self.cfg
        mask = ((x > self.left+c["wall_filter"]) & (x < self.right-c["wall_filter"])
                & (y > c["edge_filter"]) & (y < 5.-c["edge_filter"])
                & (z > c["min_z"]) & (z < c["max_z"]))
        self.scans = (self.scans + [points[mask]])[-c["history_scans"]:]
        samples = np.vstack(self.scans)
        ij = np.floor(samples[:, :2] / c["resolution"]).astype(int)
        grid = np.zeros((self.cells, self.cells), dtype=np.uint8)
        grid[tuple(ij.T)] = 1
        n, labels = cv2.connectedComponents(cv2.dilate(grid, self.kernel))
        ids = labels[tuple(ij.T)]
        for i in range(1, n):
            group = samples[ids == i]
            if len(group) < c["min_points"] or np.ptp(group[:, 2]) < c["min_span_z"]:
                continue
            lo, hi = group[:, :2].min(axis=0), group[:, :2].max(axis=0)
            # Keep the full return envelope, including adjacent merged obstacles.
            # A lone face may be displaced from the centre by 10 cm.
            lo -= np.maximum(0., .20 - (hi-lo))
            hi += np.maximum(0., .20 - np.ptp(group[:, :2], axis=0))
            self._add(lo, hi)
        return list(self.boxes)

    def _add(self, lo, hi):
        box = tuple(map(float, (*lo, *hi)))
        for i, old in enumerate(self.boxes):
            if dist(((old[0]+old[2])/2, (old[1]+old[3])/2), (lo+hi)/2) < self.cfg["merge_distance"]:
                # Prefer a recent multi-face scan over an uncertain single face.
                self.boxes[i] = box
                return
        self.boxes.append(box)


def intersects(p, q, box):
    """Closed segment vs closed rectangle using the two slab intervals."""
    low, high = 0., 1.
    for i in (0, 1):
        delta = q[i] - p[i]
        if abs(delta) < 1e-9:
            if not box[i] <= p[i] <= box[i+2]:
                return False
        else:
            a, b = (box[i] - p[i])/delta, (box[i+2] - p[i])/delta
            low, high = max(low, min(a, b)), min(high, max(a, b))
            if low > high:
                return False
    return True


class Planner:
    def __init__(self, columns, padding, column_reserve=0., walls=None, corner=None):
        self.pad = padding
        if corner is None:
            corner = config("mission")["mission"]["route"]["corner_clearance"]
        if walls is None:
            walls = config("field")["walls"]
        walls = [(w["x"]-.026, w["south_y"], w["x"]+.026, w["south_y"]+3.40)
                 for w in walls.values()]
        # The optional lateral tracking allowance applies to trusses only.
        # The wall exit and camera viewpoints use the original vehicle envelope.
        side = padding + column_reserve
        self.columns = [(x-side, y-side, u+side, v+side)
                        for x, y, u, v in columns]
        self.boxes = self.columns + [(x-padding, y-padding, u+padding, v+padding)
                                     for x, y, u, v in walls]
        self.corners = []
        for x, y, u, v in self.boxes:
            for a in (x-corner, u+corner):
                for b in (y-corner, v+corner):
                    if self.clear((a,b), (a,b)):
                        self.corners.append((a,b))

    def clear(self, p, q, crossing=False):
        if not all(self.pad <= a <= 5-self.pad for a in (*p[:2], *q[:2])):
            return False
        return not any(intersects(p, q, b) for b in (self.columns if crossing else self.boxes))

    def route(self, start, end):
        start, end = tuple(start[:2]), tuple(end[:2])
        if self.clear(start, end):
            return [end]
        if not self.clear(start, start) or not self.clear(end, end):
            return []
        # Dijkstra on visible corners. Never trim a corner without rechecking it.
        heap = [(0., start, [])]
        visited = set()
        while heap:
            cost, p, path = heapq.heappop(heap)
            if p == end:
                return path
            if p in visited:
                continue
            visited.add(p)
            for q in self.corners + [end]:
                if q not in visited and self.clear(p, q):
                    heapq.heappush(heap, (cost+dist(p, q), q, path+[q]))
        return []
