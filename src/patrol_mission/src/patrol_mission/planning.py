"""Horizontal visibility planner. Walls and columns remain full-height obstacles."""
import heapq
from math import dist

import cv2
import numpy as np


class ColumnMap:
    """Accumulate returns from stationary trusses, excluding the two fixed walls."""
    def __init__(self, walls=None):
        self.left = walls["left"]["x"] if walls else 1.
        self.right = walls["right"]["x"] if walls else 3.4
        self.scans = []
        self.boxes = []

    def update(self, points):
        x, y, z = points.T
        mask = ((x > self.left+.07) & (x < self.right-.07) & (y > .02) & (y < 4.98)
                & (z > .25) & (z < 1.85))
        self.scans = (self.scans + [points[mask]])[-8:]
        samples = np.vstack(self.scans)
        ij = np.floor(samples[:, :2] / .04).astype(int)
        grid = np.zeros((126, 126), dtype=np.uint8)
        grid[tuple(ij.T)] = 1
        n, labels = cv2.connectedComponents(cv2.dilate(grid, np.ones((3, 3), np.uint8)))
        ids = labels[tuple(ij.T)]
        for i in range(1, n):
            group = samples[ids == i]
            if len(group) < 12 or np.ptp(group[:, 2]) < .45:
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
            if dist(((old[0]+old[2])/2, (old[1]+old[3])/2), (lo+hi)/2) < .18:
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
    def __init__(self, columns, padding, column_reserve=0., walls=None):
        self.pad = padding
        if walls:
            walls = [(w["x"]-.026, w["south_y"], w["x"]+.026, w["south_y"]+3.40)
                     for w in walls.values()]
        else:
            walls = [(.974, 0., 1.026, 3.40), (3.374, 1.60, 3.426, 5.)]
        # The optional lateral tracking allowance applies to trusses only.
        # The wall exit and camera viewpoints use the original vehicle envelope.
        side = padding + column_reserve
        self.columns = [(x-side, y-side, u+side, v+side)
                        for x, y, u, v in columns]
        self.boxes = self.columns + [(x-padding, y-padding, u+padding, v+padding)
                                     for x, y, u, v in walls]
        self.corners = []
        for x, y, u, v in self.boxes:
            for a in (x-.055, u+.055):
                for b in (y-.055, v+.055):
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
