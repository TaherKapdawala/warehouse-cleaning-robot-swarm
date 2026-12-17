"""Occupancy grids with cached shortest-path distance fields.

One grid per footprint radius: obstacles are inflated by the robot radius, so
a 0.22 m scout sees the 0.6 m fare-gate lanes as open while a 0.5 m hauler
must use the staff passage. Routing uses a Dijkstra distance field *to* the
goal (scipy, ~10 ms on 37k cells); every robot heading to the same goal shares
one field, and the auction prices all bids for a task from that same field.
"""
from __future__ import annotations

import math
from collections import OrderedDict

import numpy as np
from scipy import ndimage
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

from . import layout as L

CELL = 0.25

# Exact obstacle geometry as arrays, for continuous clearance checks while driving.
_R = np.array([(o.cx, o.cy, o.sx / 2, o.sy / 2) for o in L.OBSTACLES if isinstance(o, L.Rect)])
_C = np.array([(o.cx, o.cy, o.r) for o in L.OBSTACLES if isinstance(o, L.Circle)])


def exact_clearance(x, y):
    """Distance from a point to the nearest obstacle surface or hall boundary (metres)."""
    dx = np.maximum(np.abs(x - _R[:, 0]) - _R[:, 2], 0.0)
    dy = np.maximum(np.abs(y - _R[:, 1]) - _R[:, 3], 0.0)
    d = float(np.min(np.hypot(dx, dy)))
    if len(_C):
        d = min(d, float(np.min(np.hypot(x - _C[:, 0], y - _C[:, 1]) - _C[:, 2])))
    return min(d, x - L.XMIN, L.XMAX - x, y - L.YMIN + 0.6, L.YMAX - y)


class NavGrid:
    def __init__(self, radius: float, cell: float = CELL, cache_size: int = 384):
        self.radius = radius
        self.cell = cell
        self.nx = int(round((L.XMAX - L.XMIN) / cell))
        self.ny = int(round((L.YMAX - L.YMIN) / cell))
        xs = L.XMIN + (np.arange(self.nx) + 0.5) * cell
        ys = L.YMIN + (np.arange(self.ny) + 0.5) * cell
        gx, gy = np.meshgrid(xs, ys, indexing="ij")
        dist = np.full(gx.shape, np.inf)
        for ob in L.OBSTACLES:
            dist = np.minimum(dist, ob.dist(gx, gy))
        wall = np.minimum.reduce([gx - L.XMIN, L.XMAX - gx, gy - L.YMIN, L.YMAX - gy])
        # Entrances: allow walking right up to the south boundary inside openings.
        self.obstacle_dist = np.minimum(dist, np.where(wall < 0, 0, np.inf))
        self.blocked = (self.obstacle_dist < radius + 0.05) | (wall < radius + 0.02)
        self.solid = dist <= 0.0  # un-inflated, for line-of-sight checks
        self._build_graph()
        # nearest free cell for any blocked cell (to snap goals next to fixtures)
        _, idx = ndimage.distance_transform_edt(self.blocked, return_indices=True)
        self._nearest_free = idx
        self._cache: OrderedDict = OrderedDict()
        self._cache_size = cache_size

    # ------------------------------------------------------------------ cells
    def to_cell(self, x, y):
        i = int((x - L.XMIN) / self.cell)
        j = int((y - L.YMIN) / self.cell)
        return min(max(i, 0), self.nx - 1), min(max(j, 0), self.ny - 1)

    def to_world(self, i, j):
        return L.XMIN + (i + 0.5) * self.cell, L.YMIN + (j + 0.5) * self.cell

    def free_cell(self, x, y):
        """Nearest traversable cell to a world point."""
        i, j = self.to_cell(x, y)
        if self.blocked[i, j]:
            i, j = int(self._nearest_free[0, i, j]), int(self._nearest_free[1, i, j])
        return i, j

    def is_free(self, x, y):
        i, j = self.to_cell(x, y)
        return not self.blocked[i, j]

    def can_move(self, x, y, nx, ny):
        """Motion check on exact geometry: no contact, or at least not getting closer."""
        c_new = exact_clearance(nx, ny)
        return c_new >= self.radius * 0.9 or c_new > exact_clearance(x, y) + 1e-4

    # ------------------------------------------------------------------ graph
    def _build_graph(self):
        nx, ny = self.nx, self.ny
        free = ~self.blocked
        ids = np.arange(nx * ny).reshape(nx, ny)
        rows, cols, w = [], [], []
        c = self.cell
        flat = free.reshape(-1)
        for di, dj, cost in ((1, 0, c), (0, 1, c), (1, 1, c * math.sqrt(2)), (1, -1, c * math.sqrt(2))):
            j0, j1 = (0, ny - dj) if dj >= 0 else (-dj, ny)
            src = ids[0:nx - di, j0:j1].reshape(-1)
            dst = src + di * ny + dj
            ok = flat[src] & flat[dst]
            if di and dj:  # forbid cutting corners diagonally past obstacles
                ok &= flat[src + di * ny] & flat[src + dj]
            rows.append(src[ok]); cols.append(dst[ok]); w.append(np.full(int(ok.sum()), cost))
        r = np.concatenate(rows); cl = np.concatenate(cols); ww = np.concatenate(w)
        self.graph = csr_matrix((np.concatenate([ww, ww]), (np.concatenate([r, cl]), np.concatenate([cl, r]))),
                                shape=(nx * ny, nx * ny))

    # ----------------------------------------------------------------- fields
    def field(self, gx, gy):
        """Distance-to-goal field (metres) as an (nx, ny) array; inf = unreachable."""
        key = self.free_cell(gx, gy)
        f = self._cache.get(key)
        if f is not None:
            self._cache.move_to_end(key)
            return f
        src = key[0] * self.ny + key[1]
        f = dijkstra(self.graph, directed=False, indices=src).reshape(self.nx, self.ny)
        self._cache[key] = f
        if len(self._cache) > self._cache_size:
            self._cache.popitem(last=False)
        return f

    def distance(self, x, y, gx, gy):
        f = self.field(gx, gy)
        i, j = self.free_cell(x, y)
        return float(f[i, j])

    def path(self, x, y, gx, gy, max_pts=4000):
        """Smoothed list of world waypoints from (x, y) to (gx, gy); [] if unreachable."""
        f = self.field(gx, gy)
        i, j = self.free_cell(x, y)
        if not np.isfinite(f[i, j]):
            return []
        cells = [(i, j)]
        for _ in range(max_pts):
            if f[i, j] <= 1e-9:
                break
            best, bi, bj = f[i, j], i, j
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    a, b = i + di, j + dj
                    if 0 <= a < self.nx and 0 <= b < self.ny and f[a, b] < best:
                        best, bi, bj = f[a, b], a, b
            if (bi, bj) == (i, j):
                break
            i, j = bi, bj
            cells.append((i, j))
        pts = [(x, y)] + [self.to_world(*c) for c in cells[1:]]
        pts = self._smooth(pts)[1:]  # drop the robot's own position
        if not pts:
            pts = [self.to_world(*cells[-1])]
        if self.is_free(gx, gy):
            pts[-1] = (gx, gy)
        return pts

    def _smooth(self, pts):
        if len(pts) <= 2:
            return pts
        out = [pts[0]]
        k = 0
        while k < len(pts) - 1:
            far = k + 1
            # extend the straight segment as far as line of sight allows (bounded)
            for m in range(min(len(pts) - 1, k + 60), k + 1, -1):
                if self.line_free(pts[k], pts[m]):
                    far = m
                    break
            out.append(pts[far])
            k = far
        return out

    def line_free(self, a, b, solid=False):
        grid = self.solid if solid else self.blocked
        d = math.dist(a, b)
        n = max(2, int(d / (self.cell * 0.5)))
        for s in range(1 if not solid else 0, n + 1):
            t = s / n
            i, j = self.to_cell(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
            if grid[i, j]:
                return False
        return True

    def step_toward(self, x, y, gx, gy):
        """Next cell centre downhill in the goal field (used by pedestrians)."""
        f = self.field(gx, gy)
        i, j = self.free_cell(x, y)
        best, bi, bj = f[i, j], i, j
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                a, b = i + di, j + dj
                if 0 <= a < self.nx and 0 <= b < self.ny and f[a, b] < best:
                    best, bi, bj = f[a, b], a, b
        # look two cells ahead for smoother headings
        i2, j2 = bi, bj
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                a, b = bi + di, bj + dj
                if 0 <= a < self.nx and 0 <= b < self.ny and f[a, b] < best:
                    best, i2, j2 = f[a, b], a, b
        return self.to_world(i2, j2), float(f[i, j])
