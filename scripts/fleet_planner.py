"""Deterministic grid based fleet routing for the mall cleaning demo.

Routes are planned in space and time. Static fixture footprints are inflated
by the scrubber radius, while predicted shopper and already-planned robot
positions are treated as moving obstacles. A wait action lets a scrubber yield
until an aisle clears.
"""
from __future__ import annotations

import heapq
import math

CELL = 0.5
DT = 0.75
XMIN, XMAX = -22.0, 22.0
YMIN, YMAX = -9.0, 9.0
SAFE = 1.18


def plan_route(start, goal, depart, duration, pedestrian_positions,
               peer_positions, static_clear):
    """Return [(seconds, x, y), ...] or raise RuntimeError if no safe path."""
    max_tick = int(duration / DT)
    start_tick = max(0, int(math.ceil(depart / DT)))

    def to_cell(pos):
        return (int(round((pos[0] - XMIN) / CELL)),
                int(round((pos[1] - YMIN) / CELL)))

    def to_world(cell):
        return (XMIN + cell[0] * CELL, YMIN + cell[1] * CELL)

    def inside(cell):
        x, y = to_world(cell)
        return XMIN <= x <= XMAX and YMIN <= y <= YMAX

    start_cell, goal_cell = to_cell(start), to_cell(goal)
    if not inside(start_cell) or not inside(goal_cell):
        raise RuntimeError('start or goal lies outside the mall navigation area')

    people_cache = {}

    def people_at(tick):
        if tick not in people_cache:
            people_cache[tick] = pedestrian_positions(tick * DT)
        return people_cache[tick]

    def peers_at(tick):
        return peer_positions(tick * DT)

    def safe_xy(x, y, tick):
        if not static_clear(x, y):
            return False
        for px, py in people_at(tick):
            if (x - px) ** 2 + (y - py) ** 2 < SAFE * SAFE:
                return False
        for px, py in peers_at(tick):
            if (x - px) ** 2 + (y - py) ** 2 < SAFE * SAFE:
                return False
        return True

    sx, sy = to_world(start_cell)
    if math.dist(start, (sx, sy)) > CELL * 0.72:
        raise RuntimeError('robot start cannot be represented on the navigation grid')
    if not safe_xy(sx, sy, start_tick):
        raise RuntimeError(f'robot start is occupied at {start_tick * DT:.1f}s')

    offsets = [(dx, dy) for dx in (-1, 0, 1) for dy in (-1, 0, 1)
               if (dx, dy) != (0, 0)] + [(0, 0)]

    def heuristic(cell):
        dx, dy = abs(cell[0] - goal_cell[0]), abs(cell[1] - goal_cell[1])
        return max(dx, dy) * DT

    initial = (start_cell[0], start_cell[1], start_tick)
    queue = [(heuristic(start_cell), 0.0, initial)]
    costs = {initial: 0.0}
    parents = {}
    found = None
    while queue:
        _, cost, current = heapq.heappop(queue)
        if cost != costs.get(current):
            continue
        ix, iy, tick = current
        wx, wy = to_world((ix, iy))
        if math.dist((wx, wy), goal) <= CELL * 0.76:
            found = current
            break
        if tick >= max_tick:
            continue
        for dx, dy in offsets:
            nxt = (ix + dx, iy + dy, tick + 1)
            if not inside((nxt[0], nxt[1])):
                continue
            nx, ny = to_world((nxt[0], nxt[1]))
            mx, my = (wx + nx) * 0.5, (wy + ny) * 0.5
            half_tick = tick + 0.5
            # Check both the midpoint and destination to catch crossing paths.
            if not safe_xy(mx, my, half_tick) or not safe_xy(nx, ny, tick + 1):
                continue
            step_cost = DT
            new_cost = cost + step_cost
            if new_cost >= costs.get(nxt, float('inf')):
                continue
            costs[nxt] = new_cost
            parents[nxt] = current
            heapq.heappush(queue, (new_cost + heuristic((nxt[0], nxt[1])),
                                   new_cost, nxt))
    if found is None:
        raise RuntimeError(f'no collision-free route found from {start} to {goal}')

    chain = [found]
    while chain[-1] != initial:
        chain.append(parents[chain[-1]])
    chain.reverse()
    result = []
    for ix, iy, tick in chain:
        x, y = to_world((ix, iy))
        result.append((tick * DT, x, y))
    # Replace the grid goal with the exact spill center when its short final
    # approach is also clear; this avoids visible half-metre stopping offsets.
    arrival, gx, gy = result[-1]
    if math.dist((gx, gy), goal) > 1e-4:
        dx, dy = goal[0] - gx, goal[1] - gy
        distance = math.hypot(dx, dy)
        pieces = max(1, int(math.ceil(distance / 0.2)))
        safe = all(safe_xy(gx + dx * k / pieces, gy + dy * k / pieces,
                           arrival / DT) for k in range(1, pieces + 1))
        if safe:
            result.append((arrival + max(0.12, distance / 0.9), goal[0], goal[1]))
    return result


def interpolate_path(path, t):
    """Linear position on a time-coded route; clamp before/after its keys."""
    if t <= path[0][0]:
        return path[0][1], path[0][2]
    for a, b in zip(path, path[1:]):
        if t <= b[0]:
            span = b[0] - a[0]
            f = 0.0 if span <= 1e-9 else (t - a[0]) / span
            return (a[1] + (b[1] - a[1]) * f,
                    a[2] + (b[2] - a[2]) * f)
    return path[-1][1], path[-1][2]
