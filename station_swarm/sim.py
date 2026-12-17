"""Swarm simulation core (no Isaac Sim dependency).

Ground truth vs belief
    Messes exist in the world whether or not anyone has seen them. The fleet
    only knows about a mess once a robot camera, a fixed CCTV camera or a smart
    bin reports it. Scouts can also report false positives (glare on polished
    floor); the first robot to arrive verifies and cancels those.

Dirt-driven dispatch ("auction" policy)
    Every second, open tasks are auctioned in priority order (sequential
    single-item auction, contract-net style). Each healthy robot with the
    needed capability bids its estimated completion time: queue backlog +
    travel time (from the shared distance field) + work time / efficiency, plus
    battery and payload penalties. Unstarted tasks are periodically re-auctioned
    with a hysteresis discount for the incumbent, so work migrates when a
    better-placed robot frees up.

Failures and cover
    Robots fail randomly (MTBF) or on a script. Their tasks are released and
    re-auctioned immediately; teammates with partial capability (e.g. an edge
    bot vacuuming open floor) bid at their lower efficiency. Immobile robots
    get a hauler tow task. If scouts are lost, idle cleaners are drafted into
    patrol duty so sensor coverage is maintained.

Baseline ("fixed_routes" policy)
    Each cleaner loops a fixed lawnmower route over its own zone and cleans
    whatever it drives over that it is able to clean. Nothing is reassigned
    when a robot fails. This is how most commercial floor robots run today.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass, field

import numpy as np

from . import layout as L
from .config import FAILURES, MESS_TYPES, ROBOT_MODELS, ROLE_MODELS, ROLES, SimConfig
from .navgrid import NavGrid

PED_RADIUS = 0.25
STALE_CELL = 4.0


# =============================================================================
# Entities
# =============================================================================
@dataclass
class Mess:
    id: int
    kind: str
    x: float
    y: float
    radius: float
    amount0: float
    created: float
    phantom: bool = False
    stage: int = 0
    amount: float = 0.0
    detected_t: float | None = None
    done_t: float | None = None
    est_x: float = 0.0
    est_y: float = 0.0
    assigned: int | None = None
    unbid_since: float | None = None
    escalated: bool = False
    stage_started: bool = False
    excluded: set = field(default_factory=set)
    appear_t: float = 0.0       # when it becomes visible (a spilled drink lands a moment later)
    heading: float = 0.0        # decal orientation (splash direction / walking direction / wall)
    variant: int = 0            # texture variant
    litter: str = ""            # bottle / can / cup / paper / wrapper / receipt

    @property
    def stages(self):
        return MESS_TYPES[self.kind]["stages"]

    @property
    def capability(self):
        return self.stages[self.stage]

    @property
    def hazard(self):
        return MESS_TYPES[self.kind]["hazard"]

    @property
    def open(self):
        return self.done_t is None

    @property
    def remaining_fraction(self):
        """Visual 'how much is left' across all stages (1 = fresh, 0 = clean)."""
        n = len(self.stages)
        cur = self.amount / max(self.amount0, 1e-6)
        return max(0.0, min(1.0, (n - self.stage - 1 + cur) / n))


@dataclass
class Robot:
    id: int
    name: str
    role: str
    x: float
    y: float
    yaw: float = 0.0
    v: float = 0.0
    battery: float = 100.0
    payload: float = 0.0
    status: str = "idle"
    failure: str | None = None
    repair_until: float | None = None
    task: int | None = None          # mess id being worked on / travelled to
    queue: list = field(default_factory=list)  # further mess ids won at auction
    special: dict | None = None      # charge / service / tow / patrol / repair / route
    path: list = field(default_factory=list)
    path_goal: tuple | None = None
    path_age: float = 0.0
    wait: float = 0.0
    towed_by: int | None = None
    towing: int | None = None
    odometer: float = 0.0
    energy: float = 0.0
    work_done: float = 0.0
    dock: int | None = None
    patrol_cell: tuple | None = None
    route: list = field(default_factory=list)  # fixed-route baseline waypoints
    route_i: int = 0
    cleaning: bool = False
    model: str = ""                              # SoftBank model key ("" = concept robot)
    clean_path: list = field(default_factory=list)  # coverage lanes over the mess being cleaned
    clean_pass: int = 0
    clean_stall: float = 0.0

    @property
    def spec(self):
        return ROBOT_MODELS[self.model] if self.model else ROLES[self.role]

    @property
    def healthy(self):
        return self.failure is None

    def eff(self, cap):
        return self.spec.eff.get(cap, 0.0)

    def can_sense(self):
        return self.failure is None or FAILURES[self.failure]["can_sense"]

    def mobile(self):
        return self.failure is None or FAILURES[self.failure]["mobile"]


@dataclass
class Ped:
    id: int
    x: float
    y: float
    goals: list
    speed: float
    yaw: float = 0.0
    wet: float = 0.0
    food: bool = False
    phase: float = 0.0
    dwell: float = 0.0
    since_print: float = 0.0
    gone: bool = False
    carry: str | None = None    # cup / phone / bag / umbrella
    spill_t: float | None = None
    spill_kind: str = ""
    spill_from: tuple = (0.0, 0.0, 0.0)   # x, y, yaw at the moment of the spill
    spill_cup: tuple | None = None        # where the dropped cup lands
    spill_at: tuple = (0.0, 0.0)          # where the liquid lands
    external: bool = False                # position driven by an animated character (Isaac people mode)


# =============================================================================
# Simulation
# =============================================================================
class StationSwarmSim:
    def __init__(self, cfg: SimConfig):
        self.cfg = cfg
        self.rng = random.Random(cfg.seed)
        self.t = 0.0
        self.rain = cfg.rain
        self.events: list = []            # (t, category, text)
        self.auction_log: list = []       # recent auctions for the HUD
        self.messes: dict[int, Mess] = {}
        self.robots: list[Robot] = []
        self.peds: list[Ped] = []
        self._next_mess = 1
        self._next_ped = 1
        self._grids: dict[float, NavGrid] = {}
        self.ped_grid = self.grid(PED_RADIUS)
        self.bin_fill = [self.rng.uniform(0.1, 0.5) for _ in L.BINS]
        self.bin_task: dict[int, int] = {}
        self.dock_owner: dict[int, int] = {}
        self._train_clock = cfg.train_interval * 0.3
        self._auction_clock = 0.0
        self._reauction_clock = 0.0
        self._scripted = sorted(cfg.scripted_failures)
        self.metrics = Metrics()
        self._sticky: list = []
        self._edge_segs = L.edge_segments()
        sx = int(math.ceil((L.XMAX - L.XMIN) / STALE_CELL))
        sy = int(math.ceil((L.YMAX - L.YMIN) / STALE_CELL))
        self.staleness = np.zeros((sx, sy))
        self.dirt_rate = self._expected_dirt_rate(sx, sy)
        self._spawn_fleet()
        if cfg.policy == "fixed_routes":
            self._assign_fixed_routes()
        for _ in range(max(4, cfg.pedestrians // 3)):
            self._spawn_background_ped(initial=True)
        self.log("SYSTEM", f"Fleet online: {len(self.robots)} robots, policy={cfg.policy}, rain={'on' if self.rain else 'off'}")

    # ----------------------------------------------------------------- utils
    def grid(self, radius):
        key = round(radius, 2)
        if key not in self._grids:
            self._grids[key] = NavGrid(key)
        return self._grids[key]

    def log(self, cat, text):
        self.events.append((self.t, cat, text))
        if len(self.events) > 400:
            del self.events[:100]

    def robot_by_name(self, name):
        for r in self.robots:
            if r.name == name:
                return r
        raise KeyError(name)

    # ----------------------------------------------------------------- fleet
    def _spawn_fleet(self):
        prefix = {"scout": "SCT", "vacuum": "VAC", "mopper": "MOP", "edge": "EDG", "hauler": "HAL"}
        rid = 0
        for role in ("scout", "vacuum", "mopper", "edge", "hauler"):
            for k in range(self.cfg.fleet.get(role, 0)):
                models = ROLE_MODELS.get(role, [""]) if self.cfg.softbank else [""]
                model = models[k % len(models)]
                g = self.grid((ROBOT_MODELS[model] if model else ROLES[role]).radius)
                # spread the fleet out along the concourse at start
                for _ in range(200):
                    x = self.rng.uniform(-30, 30)
                    y = self.rng.uniform(-13, 13)
                    if g.is_free(x, y) and all(math.dist((x, y), (o.x, o.y)) > 1.5 for o in self.robots):
                        break
                r = Robot(rid, f"{prefix[role]}-{k + 1:02d}", role, x, y, yaw=self.rng.uniform(-math.pi, math.pi),
                          battery=self.rng.uniform(70, 100), model=model)
                self.robots.append(r)
                rid += 1

    def _assign_fixed_routes(self):
        """Baseline: lawnmower loops over equal-width zones, one zone per robot of a role."""
        for role in ("vacuum", "mopper", "edge", "hauler", "scout"):
            team = [r for r in self.robots if r.role == role]
            if not team:
                continue
            width = (L.XMAX - L.XMIN) / len(team)
            lane = 2.0 if role != "edge" else 4.0
            for k, r in enumerate(team):
                g = self.grid(r.spec.radius)
                x0 = L.XMIN + k * width + 0.8
                x1 = L.XMIN + (k + 1) * width - 0.8
                pts = []
                ys = np.arange(L.YMIN + 1.0, L.YMAX - 0.9, lane)
                for n, y in enumerate(ys):
                    row = [(x0, y), (x1, y)] if n % 2 == 0 else [(x1, y), (x0, y)]
                    for px, py in row:
                        if g.is_free(px, py):
                            pts.append((px, py))
                        else:
                            i, j = g.free_cell(px, py)
                            pts.append(g.to_world(i, j))
                r.route = pts
                r.route_i = 0

    # ---------------------------------------------------------------- public
    def inject_failure(self, name_or_robot, mode=None):
        r = name_or_robot if isinstance(name_or_robot, Robot) else self.robot_by_name(name_or_robot)
        if r.failure or r.status in ("repair",):
            return False
        mode = mode or self.rng.choice(list(FAILURES))
        r.failure = mode
        r.cleaning = False
        r.v = 0.0
        self._leave_dock(r)
        released = self._release_tasks(r)
        self.metrics.failures += 1
        txt = f"{r.name} FAILED ({mode.replace('_', ' ')})"
        if released and self.cfg.policy == "auction":
            txt += f" -> re-auctioning {', '.join(f'S{m}' for m in released)}"
        self.log("FAILURE", txt)
        if r.towing is not None:
            towed = self.robots[r.towing]
            towed.towed_by = None
            towed.status = "awaiting_tow"
            r.towing = None
            self._request_recovery(towed)
        if FAILURES[mode]["needs_tow"]:
            r.status = "awaiting_tow"
            r.special = None
            self._request_recovery(r)
        else:
            r.status = "to_repair"
            r.special = {"kind": "repair", "goal": L.MAINTENANCE_BAY}
            r.path = []
        return True

    def spawn_mess(self, kind, x, y, radius=None, amount=None, phantom=False, heading=None, delay=0.0, litter=None):
        spec = MESS_TYPES[kind]
        g = self.ped_grid
        if not g.is_free(x, y) and not phantom:
            i, j = g.free_cell(x, y)
            x, y = g.to_world(i, j)
        amount = amount or self.rng.uniform(*spec["amount"])
        m = Mess(self._next_mess, kind, x, y, radius or self.rng.uniform(*spec["radius"]), amount, self.t,
                 phantom=phantom, amount=amount, est_x=x, est_y=y)
        m.appear_t = self.t + delay
        m.heading = heading if heading is not None else self.rng.uniform(-math.pi, math.pi)
        m.variant = m.id % 3
        if kind == "litter":
            m.litter = litter or self.rng.choice(("bottle", "can", "paper", "wrapper", "receipt", "bottle"))
        self.messes[m.id] = m
        self._next_mess += 1
        if not phantom:
            self.metrics.spawned[kind] = self.metrics.spawned.get(kind, 0) + 1
        return m

    def set_rain(self, on: bool):
        self.rain = on
        self.log("WEATHER", "Rain started - expect mud and umbrella drips at entrances" if on else "Rain stopped")

    def trigger_train(self, platform=None):
        platform = platform or self.rng.choice(L.PLATFORMS)
        n = self.rng.randint(14, 26)
        for _ in range(n):
            if self._live_peds() >= self.cfg.pedestrians:
                break
            goals = [self.rng.choice(L.ENTRANCES)]
            r = self.rng.random()
            if r < 0.15:
                goals.insert(0, "store")
            elif r < 0.22:
                goals.insert(0, "lockers")
            px, py = L.PORTALS[platform]
            self._add_ped(px + self.rng.uniform(-2.5, 2.5), py - self.rng.uniform(0, 0.8), goals)
        self.log("TRAIN", f"Train arrived at {platform.replace('_', ' ')}: {n} passengers")

    # ------------------------------------------------------------------ step
    def step(self, dt=None):
        dt = dt or self.cfg.dt
        self.t += dt
        while self._scripted and self._scripted[0][0] <= self.t:
            _, name, mode = self._scripted.pop(0)
            self.inject_failure(name, mode)
        self._random_failures(dt)
        self._update_crowd(dt)
        self._generate_messes(dt)
        self._detect(dt)
        if self.cfg.policy == "auction":
            self._auction_clock += dt
            self._reauction_clock += dt
            if self._reauction_clock >= self.cfg.reauction_period:
                self._reauction_clock = 0.0
                self._reauction()
            if self._auction_clock >= 1.0:
                self._auction_clock = 0.0
                self._run_auctions()
        for r in self.robots:
            self._robot_step(r, dt)
        self.metrics.sample(self, dt)
        if int(self.t / dt) % 50 == 0:  # forget messes finished more than 20 s ago
            for mid in [k for k, m in self.messes.items() if m.done_t is not None and self.t - m.done_t > 20]:
                del self.messes[mid]

    # ============================================================== crowds
    def _live_peds(self):
        return sum(1 for p in self.peds if not p.gone)

    def _add_ped(self, x, y, goals):
        p = Ped(self._next_ped, x, y, goals, speed=self.rng.uniform(1.0, 1.45), phase=self.rng.uniform(0, 6.28))
        r = self.rng.random()
        p.carry = "cup" if r < 0.14 else "phone" if r < 0.26 else "bag" if r < 0.5 else None
        if self.rain and p.carry in (None, "bag") and self.rng.random() < 0.45:
            p.carry = "umbrella"
        self._next_ped += 1
        self.peds.append(p)
        return p

    def _spawn_background_ped(self, initial=False):
        src = self.rng.choice(L.ENTRANCES + L.PLATFORMS + ["store"])
        if src in L.ENTRANCES:
            dests = L.PLATFORMS + ["store", "tickets", "vending", "lockers"] + L.ENTRANCES
        else:
            dests = L.ENTRANCES + ["kiosk", "waiting", "vending"]
        goal = self.rng.choice([d for d in dests if d != src])
        goals = [goal]
        if goal in ("tickets", "vending", "kiosk", "lockers") or (goal == "store" and src != "store"):
            goals.append(self.rng.choice(L.PLATFORMS if src in L.ENTRANCES else L.ENTRANCES))
        x, y = L.PORTALS[src]
        if initial:
            # scatter initial crowd mid-route
            for _ in range(20):
                x, y = self.rng.uniform(-32, 32), self.rng.uniform(-14, 9)
                if self.ped_grid.is_free(x, y):
                    break
        p = self._add_ped(x + self.rng.uniform(-1, 1), y + self.rng.uniform(-0.3, 0.3), goals)
        if src in L.ENTRANCES and self.rain and not initial:
            p.wet = 1.0
        return p

    def _update_crowd(self, dt):
        cfg = self.cfg
        self._train_clock += dt
        if cfg.train_interval > 0 and self._train_clock >= cfg.train_interval:
            self._train_clock = 0.0
            self.trigger_train()
        live = self._live_peds()
        target_bg = cfg.pedestrians * 0.45
        if live < target_bg and self.rng.random() < dt * 1.5:
            self._spawn_background_ped()

        active = [p for p in self.peds if not p.gone]
        if not active:
            self.peds = []
            return
        self._sticky = [m for m in self.messes.values()
                        if m.open and not m.phantom and m.kind in ("liquid", "food_spill", "mud", "footprints")]
        pos = np.array([[p.x, p.y] for p in active])
        rpos = np.array([[r.x, r.y] for r in self.robots]) if self.robots else np.zeros((0, 2))
        for k, p in enumerate(active):
            if p.dwell > 0:
                p.dwell -= dt
                continue
            gname = p.goals[0]
            gx, gy = L.PORTALS[gname]
            if math.hypot(p.x - gx, p.y - gy) < (1.4 if p.external else 0.9):
                p.goals.pop(0)
                if gname in ("store", "kiosk", "vending"):
                    p.food = True
                    if p.carry in (None, "bag") and self.rng.random() < 0.55:
                        p.carry = "cup"  # bought a coffee / drink
                if gname in ("store", "kiosk", "tickets", "vending", "lockers", "waiting"):
                    p.dwell = self.rng.uniform(3, 12)
                if not p.goals:
                    p.gone = True
                continue
            if p.external:
                # an animated character walks this passenger; just keep the bookkeeping
                pos[k] = (p.x, p.y)
                p.phase += dt * p.speed * 5.5
                self._ped_messes(p, dt)
                continue
            (tx, ty), _ = self.ped_grid.step_toward(p.x, p.y, gx, gy)
            dx, dy = tx - p.x, ty - p.y
            d = math.hypot(dx, dy) or 1.0
            vx, vy = dx / d * p.speed, dy / d * p.speed
            # social separation from other people and from robots
            diff = pos[k] - pos
            dist = np.hypot(diff[:, 0], diff[:, 1])
            near = (dist > 1e-6) & (dist < 0.9)
            if near.any():
                push = (diff[near] / dist[near, None] ** 2).sum(axis=0) * 0.35
                vx += push[0]; vy += push[1]
            if len(rpos):
                rd = pos[k] - rpos
                rdist = np.hypot(rd[:, 0], rd[:, 1])
                rn = rdist < 1.2
                if rn.any():
                    push = (rd[rn] / rdist[rn, None] ** 2).sum(axis=0) * 0.6
                    vx += push[0]; vy += push[1]
            sp = math.hypot(vx, vy)
            if sp > p.speed * 1.2:
                vx, vy = vx / sp * p.speed * 1.2, vy / sp * p.speed * 1.2
            nx_, ny_ = p.x + vx * dt, p.y + vy * dt
            if self.ped_grid.is_free(nx_, ny_):
                p.x, p.y = nx_, ny_
            else:
                p.x, p.y = p.x + dx / d * p.speed * dt, p.y + dy / d * p.speed * dt
            if sp > 0.05:
                p.yaw = math.atan2(vy, vx)
            p.phase += dt * p.speed * 5.5
            pos[k] = (p.x, p.y)
            self._ped_messes(p, dt)
        self.peds = [p for p in self.peds if not p.gone]

    def _ped_messes(self, p, dt):
        """People are the dirt source: litter, crumbs, tracked mud and sticky prints."""
        if self._open_count() >= self.cfg.max_messes:
            return
        rate = self.cfg.mess_rate
        if p.dwell <= 0 and p.carry == "cup" and self.rng.random() < dt * 0.0012 * rate:
            self.ped_spill(p, "liquid")
        elif p.dwell <= 0 and p.food and self.rng.random() < dt * 0.0008 * rate:
            self.ped_spill(p, "food_spill")
        if self.rng.random() < dt * 0.0016 * rate:
            self.spawn_mess("litter", p.x, p.y, heading=p.yaw)
        if p.food and self.rng.random() < dt * 0.004 * rate:
            self.spawn_mess("crumbs", p.x, p.y, radius=self.rng.uniform(0.2, 0.4), amount=self.rng.uniform(2, 4))
        # stepping through an un-cleaned liquid spill makes shoes sticky
        for m in self._sticky:
            if m.kind != "footprints" and abs(m.x - p.x) < m.radius and abs(m.y - p.y) < m.radius:
                p.wet = max(p.wet, 0.8)
                break
        p.since_print += dt * p.speed
        if p.wet > 0.05 and p.since_print > 2.5:
            p.since_print = 0.0
            if self.rng.random() < p.wet * 0.3 * rate:
                amt = self.rng.uniform(1.5, 3.0) * p.wet
                # prints left near an existing trail make that trail dirtier instead of a new task
                trail = next((m for m in self._sticky if m.kind == "footprints" and abs(m.x - p.x) < 1.2 and abs(m.y - p.y) < 1.2), None)
                if trail is not None:
                    trail.amount = min(trail.amount + amt, 12.0)
                    trail.amount0 = max(trail.amount0, trail.amount)
                    trail.radius = min(trail.radius + 0.05, 0.9)
                else:
                    self.spawn_mess("footprints", p.x, p.y, radius=self.rng.uniform(0.3, 0.45), amount=amt, heading=p.yaw)
            p.wet *= 0.72

    def ped_spill(self, p, kind="liquid"):
        """A passenger trips / fumbles: the drink (or bento) hits the floor in front of them."""
        had_cup = p.carry == "cup"
        c, s = math.cos(p.yaw), math.sin(p.yaw)
        p.spill_t = self.t
        p.spill_kind = kind
        p.spill_from = (p.x, p.y, p.yaw)
        sx, sy = p.x + c * 0.7, p.y + s * 0.7
        p.spill_at = (sx, sy)
        p.dwell = max(p.dwell, 1.8)   # stops, looks down
        p.carry = None if had_cup else p.carry
        p.food = False if kind == "food_spill" else p.food
        m = self.spawn_mess(kind, sx, sy, heading=p.yaw, delay=0.45)
        p.spill_at = (m.x, m.y)
        p.spill_cup = None
        if had_cup:
            cx, cy = p.x + c * 1.0 - s * 0.25, p.y + s * 1.0 + c * 0.25
            cup = self.spawn_mess("litter", cx, cy, heading=p.yaw + 1.2, delay=0.5, litter="cup")
            p.spill_cup = (cup.x, cup.y)
        what = "coffee" if had_cup else ("a bento box" if kind == "food_spill" else "a drink")
        self.log("SPILL", f"Passenger dropped {what} near ({sx:.0f}, {sy:.0f}) - S{m.id}")
        return m

    def _spill_near(self, kind, x, y):
        """Hotspot spills are pinned on a real passenger nearby when there is one."""
        best = None
        for p in self.peds:
            if p.gone or p.dwell > 0 or p.spill_t is not None and self.t - p.spill_t < 10:
                continue
            d = (p.x - x) ** 2 + (p.y - y) ** 2
            if d < 25 and (best is None or d < best[0]):
                best = (d, p)
        if best is None:
            return self.spawn_mess(kind, x, y)
        p = best[1]
        if kind == "liquid" and p.carry in (None, "bag"):
            p.carry = "cup"
        return self.ped_spill(p, kind)

    # ============================================================== messes
    def _open_count(self):
        return sum(1 for m in self.messes.values() if m.open)

    def _generate_messes(self, dt):
        rate = self.cfg.mess_rate
        if self._open_count() < self.cfg.max_messes:
            for kind, x, y, sx, sy, per_min, cond in L.HOTSPOTS:
                if cond == "rain" and not self.rain:
                    continue
                if self.rng.random() < per_min / 60.0 * dt * rate:
                    if kind in ("liquid", "food_spill") and cond is None:
                        self._spill_near(kind, self.rng.gauss(x, sx), self.rng.gauss(y, sy))
                    else:
                        self.spawn_mess(kind, self.rng.gauss(x, sx), self.rng.gauss(y, sy))
            if self.rng.random() < L.DUST_PER_MIN / 60.0 * dt * rate:
                for _ in range(10):
                    x, y = self.rng.uniform(L.XMIN + 1, L.XMAX - 1), self.rng.uniform(L.YMIN + 1, L.YMAX - 1)
                    if self.ped_grid.is_free(x, y):
                        self.spawn_mess("dust", x, y)
                        break
            if self.rng.random() < L.EDGE_DUST_PER_MIN / 60.0 * dt * rate:
                (ax, ay), (bx, by) = self.rng.choice(self._edge_segs)
                u = self.rng.random()
                self.spawn_mess("edge_dust", ax + (bx - ax) * u, ay + (by - ay) * u,
                                heading=math.atan2(by - ay, bx - ax))
        # smart bins fill with passing traffic and report themselves when full
        for i, (bx, by) in enumerate(L.BINS):
            self.bin_fill[i] = min(1.0, self.bin_fill[i] + dt * 0.0016 * rate * (1 + 0.15 * self._peds_near(bx, by, 5)))
            if self.bin_fill[i] >= 0.9 and i not in self.bin_task:
                m = self.spawn_mess("bin_full", bx, by - 0.55)
                m.detected_t = self.t
                self.bin_task[i] = m.id
                self.log("BIN", f"Smart bin #{i + 1} at {self.bin_fill[i] * 100:.0f}% - pickup S{m.id} requested")
        # liquids slowly spread if nobody deals with them
        for m in self.messes.values():
            if m.open and m.kind in ("liquid", "food_spill") and m.radius < 1.4:
                m.radius += dt * 0.004

    def _peds_near(self, x, y, r):
        r2 = r * r
        return sum(1 for p in self.peds if (p.x - x) ** 2 + (p.y - y) ** 2 < r2)

    # =========================================================== detection
    def _detect(self, dt):
        undetected = [m for m in self.messes.values() if m.open and m.detected_t is None and m.appear_t <= self.t]
        sensors = []
        for r in self.robots:
            if r.can_sense() and r.status != "towed":
                sensors.append((r.x, r.y, r.spec.sensor_range, r.spec.detect_prob, r))
        if self.cfg.cctv:
            for name, cx, cy, _z, lx, ly, cov in L.CCTV:
                sensors.append((lx, ly, cov, 0.10, name))
        # staleness map: decays where sensors look, grows elsewhere with expected dirt
        self.staleness += self.dirt_rate * dt
        for sx, sy, rng_, _p, src in sensors:
            if isinstance(src, Robot):
                i = int((sx - L.XMIN) / STALE_CELL)
                j = int((sy - L.YMIN) / STALE_CELL)
                rad = max(1, int(rng_ // STALE_CELL))
                self.staleness[max(0, i - rad + 1):i + rad, max(0, j - rad + 1):j + rad] *= (1 - min(1.0, dt * 2.0))
        for m in undetected:
            small = m.kind in ("litter", "footprints", "edge_dust")
            for sx, sy, rng_, prob, src in sensors:
                d = math.hypot(m.x - sx, m.y - sy)
                if d > rng_:
                    continue
                if not isinstance(src, Robot):
                    if m.kind in ("dust", "crumbs", "edge_dust", "footprints"):
                        continue  # too small for a ceiling camera
                p = prob * (1 - 0.5 * d / rng_) * (0.6 if small else 1.0)
                if self.rng.random() < p * dt:
                    if isinstance(src, Robot) and d > 1.5 and not self.ped_grid.line_free((sx, sy), (m.x, m.y), solid=True):
                        continue
                    noise = 0.12 * d / rng_
                    m.est_x = m.x + self.rng.gauss(0, noise)
                    m.est_y = m.y + self.rng.gauss(0, noise)
                    m.detected_t = self.t
                    who = src.name if isinstance(src, Robot) else src
                    self.metrics.detect_latency.append(self.t - m.created)
                    if m.kind in ("liquid", "food_spill", "mud", "litter", "bin_full"):
                        self.log("DETECT", f"{who} spotted {m.kind.replace('_', ' ')} S{m.id}")
                    break
        # occasional false positive from scouts (specular glare on polished floor)
        for r in self.robots:
            if self.cfg.policy == "auction" and r.role == "scout" and r.can_sense() and self.rng.random() < dt * 0.0025:
                a = self.rng.uniform(0, 2 * math.pi)
                d = self.rng.uniform(2, r.spec.sensor_range)
                x, y = r.x + d * math.cos(a), r.y + d * math.sin(a)
                if self.ped_grid.is_free(x, y):
                    m = self.spawn_mess("liquid", x, y, radius=0.4, amount=1.0, phantom=True)
                    m.detected_t = self.t
                    self.log("DETECT", f"{r.name} reports possible spill S{m.id} (unconfirmed)")

    def _expected_dirt_rate(self, sx, sy):
        rate = np.full((sx, sy), L.DUST_PER_MIN / (sx * sy))
        for kind, x, y, _sx, _sy, per_min, _c in L.HOTSPOTS:
            i = min(sx - 1, max(0, int((x - L.XMIN) / STALE_CELL)))
            j = min(sy - 1, max(0, int((y - L.YMIN) / STALE_CELL)))
            rate[i, j] += per_min * MESS_TYPES[kind]["priority"]
        return rate / rate.max()

    # ============================================================= auctions
    def _eligible(self, r: Robot, cap):
        if not r.healthy or r.status in ("towed", "charging", "to_charge", "service", "to_repair", "awaiting_tow", "repair"):
            return False
        if r.towing is not None or (r.special and r.special["kind"] == "tow"):
            return False
        if r.eff(cap) <= 0:
            return False
        if r.battery < 25:
            return False
        if r.payload >= r.spec.payload * 0.95 and cap not in ("tow",):
            return False
        return len(r.queue) + (1 if r.task is not None else 0) < 3

    def _commit_end(self, r: Robot):
        """Where and when the robot will be free, given what it already won."""
        x, y, t = r.x, r.y, 0.0
        g = self.grid(r.spec.radius)
        for mid in ([r.task] if r.task is not None else []) + r.queue:
            m = self.messes.get(mid)
            if m is None or not m.open:
                continue
            d = g.distance(x, y, m.est_x, m.est_y)
            if not math.isfinite(d):
                d = math.dist((x, y), (m.est_x, m.est_y)) * 1.5
            t += d / r.spec.speed + m.amount / max(r.eff(m.capability), 0.05)
            x, y = m.est_x, m.est_y
        return x, y, t

    def _bid(self, r: Robot, m: Mess):
        if r.id in m.excluded:
            return None
        cap = m.capability
        x, y, backlog = self._commit_end(r)
        d = self.grid(r.spec.radius).distance(x, y, m.est_x, m.est_y)
        if not math.isfinite(d):
            return None
        e = r.eff(cap)
        cost = backlog + d / r.spec.speed + m.amount / e + (1 - e) * 25.0
        if r.battery < 45:
            cost += (45 - r.battery) * 1.5
        cost += 20.0 * max(0.0, r.payload / r.spec.payload - 0.7)
        return cost

    def _priority(self, m: Mess):
        base = MESS_TYPES[m.kind]["priority"]
        crowd = self._peds_near(m.x, m.y, 4.0)
        age = self.t - (m.detected_t or self.t)
        return base * (1 + 0.15 * crowd) * (1 + age / 90.0)

    def _run_auctions(self):
        """Greedy global matching: repeatedly award the (task, robot) pair with the lowest
        cost-per-priority, then re-price only the winner (its backlog just grew)."""
        open_tasks = [m for m in self.messes.values()
                      if m.open and m.detected_t is not None and m.assigned is None]
        if not open_tasks:
            return
        prio = {m.id: self._priority(m) for m in open_tasks}
        bids: dict = {}
        for m in open_tasks:
            for r in self.robots:
                if self._eligible(r, m.capability):
                    c = self._bid(r, m)
                    if c is not None:
                        bids[(m.id, r.id)] = c
        biddable = {mid for mid, _ in bids}
        for m in open_tasks:
            if m.id in biddable:
                m.unbid_since = None
            elif m.unbid_since is None:
                m.unbid_since = self.t
            elif (not m.escalated and m.hazard and self.t - m.unbid_since > 45
                  and not any(r.healthy and r.eff(m.capability) > 0 for r in self.robots)):
                m.escalated = True
                self.metrics.escalations += 1
                self.log("ESCALATE", f"No robot can take {m.kind.replace('_', ' ')} S{m.id} ({m.capability}) - paging station staff")
        while bids:
            (mid, rid), cost = min(bids.items(), key=lambda kv: kv[1] / prio[kv[0][0]])
            m, win = self.messes[mid], self.robots[rid]
            ranked = sorted(((c, self.robots[r2].name) for (t2, r2), c in bids.items() if t2 == mid))
            self._award(win, m)
            self.metrics.auctions += 1
            self.auction_log.append((self.t, m.id, m.kind, m.capability, [(n, round(c, 1)) for c, n in ranked[:4]], win.name))
            if len(self.auction_log) > 60:
                del self.auction_log[:20]
            bids = {k: v for k, v in bids.items() if k[0] != mid}
            for key in [k for k in bids if k[1] == rid]:
                t2 = self.messes[key[0]]
                c = self._bid(win, t2) if self._eligible(win, t2.capability) else None
                if c is None:
                    del bids[key]
                else:
                    bids[key] = c

    def _award(self, r: Robot, m: Mess):
        m.assigned = r.id
        if r.task is None and not (r.special and r.special["kind"] in ("tow",)):
            r.task = m.id
            r.path = []
            if r.special and r.special["kind"] in ("patrol", "route", "park"):
                r.special = None
        else:
            r.queue.append(m.id)

    def _reauction(self):
        """Release tasks nobody has started yet; incumbents re-bid with a 15% discount."""
        for m in self.messes.values():
            if not m.open or m.assigned is None or m.stage_started or m.capability == "tow":
                continue
            owner = self.robots[m.assigned]
            inc = self._bid_without(owner, m)
            if inc is None:
                continue
            best, best_r = inc * 0.85, owner
            for r in self.robots:
                if r is owner or not self._eligible(r, m.capability):
                    continue
                c = self._bid(r, m)
                if c is not None and c < best - 5.0:
                    best, best_r = c, r
            if best_r is not owner:
                self._unassign(owner, m.id)
                self._award(best_r, m)
                self.metrics.reassignments += 1
                self.log("AUCTION", f"S{m.id} moved {owner.name} -> {best_r.name} (better bid {best:.0f}s)")

    def _bid_without(self, r, m):
        saved_task, saved_q = r.task, list(r.queue)
        if r.task == m.id:
            r.task = None
        if m.id in r.queue:
            r.queue.remove(m.id)
        try:
            return self._bid(r, m)
        finally:
            r.task, r.queue = saved_task, saved_q

    def _unassign(self, r: Robot, mid):
        if r.task == mid:
            r.clean_path = []
            r.task = r.queue.pop(0) if r.queue else None
            r.path = []
            r.cleaning = False
        elif mid in r.queue:
            r.queue.remove(mid)

    def _release_tasks(self, r: Robot):
        r.clean_path = []
        released = []
        for mid in ([r.task] if r.task is not None else []) + r.queue:
            m = self.messes.get(mid)
            if m and m.open:
                m.assigned = None
                m.stage_started = False
                released.append(mid)
                if self.cfg.policy == "auction":
                    self.metrics.reassignments += 1
        r.task = None
        r.queue = []
        r.path = []
        return released

    def _request_recovery(self, broken: Robot):
        """Auction policy: the cheapest free hauler tows. Baseline / no hauler: staff push it."""
        haulers = [r for r in self.robots if r.role == "hauler" and r.healthy and r.towing is None
                   and not (r.special and r.special["kind"] == "tow")
                   and r.status not in ("charging", "to_charge", "service")]
        if self.cfg.policy != "auction" or not haulers:
            wait = 120.0 if self.cfg.policy != "auction" else 90.0
            if self.cfg.policy == "auction":
                self.log("ESCALATE", f"No hauler free to tow {broken.name} - station staff will push it to the bay")
                self.metrics.escalations += 1
            broken.special = {"kind": "staff_recovery", "until": self.t + wait}
            return
        best = None
        for h in haulers:
            g = self.grid(h.spec.radius)
            x, y, backlog = self._commit_end(h)
            d = g.distance(x, y, broken.x, broken.y)
            c = backlog + d / h.spec.speed
            if best is None or c < best[0]:
                best = (c, h)
        _, h = best
        # a tow pre-empts the hauler's queue (its unstarted tasks go back to auction)
        for mid in ([h.task] if h.task is not None else []) + h.queue:
            mm = self.messes.get(mid)
            if mm and mm.open:
                mm.assigned = None
                mm.stage_started = False
        h.task, h.queue, h.cleaning = None, [], False
        h.special = {"kind": "tow", "target": broken.id, "goal": (broken.x, broken.y)}
        h.path = []
        self.metrics.tows += 1
        self.log("TOW", f"{h.name} dispatched to tow {broken.name} to the maintenance bay")

    # ========================================================= robot logic
    def _random_failures(self, dt):
        if self.cfg.failure_mtbf <= 0:
            return
        p = dt / self.cfg.failure_mtbf
        for r in self.robots:
            if r.healthy and r.status not in ("charging", "towed") and self.rng.random() < p:
                self.inject_failure(r)

    def _robot_step(self, r: Robot, dt):
        spec = r.spec
        drain = spec.drain_idle * dt
        if r.failure and "drain_mult" in FAILURES[r.failure]:
            drain *= FAILURES[r.failure]["drain_mult"]
        r.cleaning = False

        if r.status == "towed":
            return
        if r.status == "awaiting_tow":
            sp = r.special or {}
            if sp.get("kind") == "staff_recovery" and self.t >= sp["until"]:
                r.x, r.y = L.MAINTENANCE_BAY
                self._start_repair(r)
            return
        if r.status == "repair":
            if self.t >= r.repair_until:
                self.log("REPAIR", f"{r.name} repaired ({r.failure.replace('_', ' ')}) and back in service")
                r.failure = None
                r.status = "idle"
                r.special = None
                r.battery = max(r.battery, 60)
            return
        if r.status == "charging":
            r.battery = min(100.0, r.battery + 1.6 * dt)
            if r.battery >= 96:
                self._leave_dock(r)
                r.status = "idle"
            return

        # ---- decide what to do -------------------------------------------
        if r.healthy and r.battery < 18 and r.status not in ("to_charge",) and r.towing is None:
            released = self._release_tasks(r) if self.cfg.policy == "auction" else []
            self._go_charge(r)
            if released:
                self.log("BATTERY", f"{r.name} low battery {r.battery:.0f}% - handing back {', '.join(f'S{m}' for m in released)}")
        elif r.healthy and r.payload >= spec.payload and r.status != "service":
            self._release_tasks(r) if self.cfg.policy == "auction" else None
            r.status = "service"
            r.special = {"kind": "service", "goal": L.MAINTENANCE_BAY, "t": 0.0}
            r.path = []
            self.log("SERVICE", f"{r.name} {'bin' if r.role != 'mopper' else 'dirty-water tank'} full - heading to depot")

        goal = None
        speed_cap = spec.speed
        sp = r.special
        if sp and sp["kind"] in ("charge", "service", "repair"):
            goal = sp["goal"]
        elif sp and sp["kind"] == "tow":
            target = self.robots[sp["target"]]
            goal = (target.x, target.y) if r.towing is None else L.MAINTENANCE_BAY
            speed_cap = spec.speed * (0.55 if r.towing is not None else 1.0)
        elif r.task is not None:
            m = self.messes.get(r.task)
            if m is None or not m.open or m.assigned != r.id:
                r.task = r.queue.pop(0) if r.queue else None
                r.path = []
                return
            goal = (m.est_x, m.est_y)
        elif self.cfg.policy == "fixed_routes" and r.route:
            goal = r.route[r.route_i]
            sp = r.special = {"kind": "route", "goal": goal}
        elif self.cfg.policy == "auction" and r.healthy:
            goal = self._idle_goal(r)
            speed_cap = spec.speed * (0.8 if r.role != "scout" else 1.0)

        if self._baseline_opportunistic(r, dt):
            r.battery = max(0.0, r.battery - drain - spec.drain_work * dt)
            return

        if goal is not None:
            g = self.grid(spec.radius)
            if not g.is_free(*goal):
                goal = g.to_world(*g.free_cell(*goal))

        if goal is None:
            r.status = "idle" if r.healthy else r.status
            r.v = 0.0
            r.battery = max(0.0, r.battery - drain)
            return

        if r.task is not None and not sp and r.clean_path:
            # ---- cleaning: drive overlapping lanes across the mess (no spinning on the spot)
            m = self.messes[r.task]
            while r.clean_path and not (len(r.clean_path) == 1 and r.clean_path[0] == (r.x, r.y)):
                tx, ty = r.clean_path[0]
                d = math.dist((r.x, r.y), (tx, ty))
                behind = abs((math.atan2(ty - r.y, tx - r.x) - r.yaw + math.pi) % (2 * math.pi) - math.pi) > 1.75
                if d < 0.3 or (d < 0.6 and behind):  # reached, or already past it: don't orbit
                    r.clean_path.pop(0)
                else:
                    break
            if not r.clean_path:
                r.clean_pass += 1
                r.clean_path = [pt for pt in self._coverage(r, m) if math.dist((r.x, r.y), pt) > 0.35]
                if not r.clean_path:
                    r.clean_path = [(r.x, r.y)]   # no room for lanes (tight spot): spot-clean in place
            spot = len(r.clean_path) == 1 and math.dist((r.x, r.y), r.clean_path[0]) < 0.05
            if spot:
                r.v = 0.0
            elif r.clean_path and r.mobile():
                before = math.dist((r.x, r.y), r.clean_path[0])
                moved = self._drive(r, r.clean_path[0], spec.clean_speed, dt)
                drain += spec.drain_move * moved
                # skip lane points we cannot reach (fixtures, people standing there)
                progress = before - math.dist((r.x, r.y), r.clean_path[0]) if r.clean_path else 1.0
                r.clean_stall = 0.0 if progress > 0.004 else r.clean_stall + dt
                if r.clean_stall > 1.5 and r.clean_path:
                    r.clean_path.pop(0)
                    r.clean_stall = 0.0
            if r.task == m.id:
                self._work_on(r, m, dt)
            drain += spec.drain_work * dt
            r.battery = max(0.0, r.battery - drain)
            return

        arrive_tol = 0.25
        if r.task is not None and not sp:
            m = self.messes[r.task]
            arrive_tol = max(0.25, min(m.radius * 0.6, 0.7))
        dist_goal = math.dist((r.x, r.y), goal)

        # ---- arrived? -------------------------------------------------------
        if dist_goal <= arrive_tol or (sp and sp["kind"] == "tow" and r.towing is None and dist_goal < r.spec.radius + 0.9):
            r.v = 0.0
            if sp and sp["kind"] == "charge":
                r.status = "charging"
                r.special = None
            elif sp and sp["kind"] == "service":
                sp["t"] += dt
                r.status = "service"
                if sp["t"] > 6.0:
                    r.payload = 0.0
                    r.special = None
                    r.status = "idle"
            elif sp and sp["kind"] == "repair":
                self._start_repair(r)
            elif sp and sp["kind"] == "tow":
                target = self.robots[sp["target"]]
                if r.towing is None:
                    r.towing = target.id
                    target.towed_by = r.id
                    target.status = "towed"
                    r.path = []
                    self.log("TOW", f"{r.name} hooked up {target.name}")
                else:
                    r.towing = None
                    target.towed_by = None
                    target.x, target.y = L.MAINTENANCE_BAY[0] + 0.8, L.MAINTENANCE_BAY[1]
                    self._start_repair(target)
                    r.special = None
                    r.status = "idle"
            elif sp and sp["kind"] == "route":
                r.route_i = (r.route_i + 1) % len(r.route)
                r.special = None
            elif sp and sp["kind"] in ("patrol", "park"):
                r.special = None
            elif r.task is not None:
                m = self.messes[r.task]
                r.clean_pass = 0
                r.clean_path = self._coverage(r, m)
                self._work_on(r, m, dt)
                drain += spec.drain_work * dt
            r.battery = max(0.0, r.battery - drain)
            return

        # ---- drive ----------------------------------------------------------
        if not r.mobile():
            r.battery = max(0.0, r.battery - drain)
            return
        r.status = self._moving_status(r)
        moved = self._drive(r, goal, speed_cap, dt)
        drain += spec.drain_move * moved
        r.battery = max(0.0, r.battery - drain)
        r.energy += drain
        if r.towing is not None:
            t = self.robots[r.towing]
            back = r.spec.radius + t.spec.radius + 0.25
            t.x = r.x - math.cos(r.yaw) * back
            t.y = r.y - math.sin(r.yaw) * back
            t.yaw = r.yaw

    def _coverage(self, r: Robot, m: Mess):
        """Boustrophedon lanes over the mess at ~85% of the robot's swath, starting at the
        end nearest the robot. Alternate passes cross-hatch at 90 degrees (wall-edge dust and
        litter keep a single direction)."""
        w = max(0.2, r.spec.clean_width)
        half = m.radius + 0.1
        ang = m.heading
        if r.clean_pass % 2 == 1 and m.kind not in ("edge_dust", "litter"):
            ang += math.pi / 2
        ux, uy = math.cos(ang), math.sin(ang)
        vx, vy = -uy, ux
        step = w * 0.85
        if m.kind == "litter" or 2 * half <= w * 1.4:
            offsets = [0.0]
        else:
            n = int(math.ceil((2 * half - w) / step)) + 1
            offsets = [-half + w / 2 + i * (2 * half - w) / max(1, n - 1) for i in range(n)]
        reach = half + 0.25
        lanes = []
        for i, o in enumerate(offsets):
            a = (m.x + vx * o - ux * reach, m.y + vy * o - uy * reach)
            b = (m.x + vx * o + ux * reach, m.y + vy * o + uy * reach)
            lanes.append((a, b) if i % 2 == 0 else (b, a))
        pts = [p for lane in lanes for p in lane]
        if math.dist((r.x, r.y), pts[-1]) < math.dist((r.x, r.y), pts[0]):
            pts.reverse()
        g = self.grid(r.spec.radius)
        out = []
        for x, y in pts:
            if not g.is_free(x, y):
                i, j = g.free_cell(x, y)
                fx, fy = g.to_world(i, j)
                if math.dist((x, y), (fx, fy)) > 0.6:
                    continue
                x, y = fx, fy
            out.append((x, y))
        return out or [(m.x, m.y)]

    def _moving_status(self, r):
        sp = r.special
        if sp:
            return {"charge": "to_charge", "service": "service", "repair": "to_repair", "tow": "towing" if r.towing is not None else "to_tow",
                    "patrol": "patrol", "park": "staging", "route": "route"}.get(sp["kind"], "travel")
        return "travel"

    def _baseline_opportunistic(self, r: Robot, dt):
        """Clean whatever we are driving over that we are good at (both policies)."""
        if not r.healthy or r.special and r.special["kind"] in ("charge", "service", "tow", "repair"):
            return False
        auction = self.cfg.policy == "auction"
        for m in self.messes.values():
            if m.open and not m.phantom and m.appear_t <= self.t and r.eff(m.capability) >= (0.5 if auction else 0.01) and \
                    math.hypot(m.x - r.x, m.y - r.y) < r.spec.radius + m.radius * 0.7:
                if r.task == m.id:
                    return False          # already on it: the lane pattern handles the rest
                if m.assigned is not None and m.assigned != r.id:
                    if m.stage_started or not auction:
                        continue
                    self._unassign(self.robots[m.assigned], m.id)  # we're already standing on it
                # claim it and clean it with the normal lane pattern (no stopping to spin in place)
                m.assigned = r.id
                if r.task is not None:
                    r.queue.insert(0, r.task)
                r.task = m.id
                r.path = []
                if r.special and r.special["kind"] in ("patrol", "park", "route"):
                    r.special = None
                r.clean_pass = 0
                r.clean_path = self._coverage(r, m)
                if m.detected_t is None:
                    m.detected_t = self.t
                    self.metrics.detect_latency.append(self.t - m.created)
                return False
        return False

    def _work_on(self, r: Robot, m: Mess, dt):
        if m.phantom:
            self.log("VERIFY", f"{r.name} checked S{m.id}: false alarm (floor glare) - cancelled")
            self.metrics.false_alarms += 1
            m.done_t = self.t
            m.assigned = None
            self._unassign(r, m.id)
            return
        if math.hypot(m.x - r.x, m.y - r.y) > m.radius + r.spec.radius + 0.6 and r.task == m.id:
            if (m.est_x, m.est_y) != (m.x, m.y):
                # estimate was off; on-board camera refines it and we keep driving
                m.est_x, m.est_y = m.x, m.y
                r.path = []
            else:
                # robot is too big to reach this spot (e.g. behind a bench): let a smaller one bid
                m.excluded.add(r.id)
                m.assigned = None
                self._unassign(r, m.id)
            return
        e = r.eff(m.capability)
        if e <= 0 or (r.failure and not FAILURES[r.failure]["can_clean"]):
            return
        r.status = "cleaning"
        r.cleaning = True
        if not m.stage_started:
            m.stage_started = True
            if r.task == m.id:
                self.log("CLEAN", f"{r.name} started {m.capability} pass on {m.kind.replace('_', ' ')} S{m.id}")
        m.amount -= e * dt
        r.work_done += e * dt
        r.payload += e * dt
        if m.amount <= 0:
            if m.stage + 1 < len(m.stages):
                m.stage += 1
                m.amount = m.amount0 * 0.8
                m.stage_started = False
                m.assigned = None
                if r.task == m.id:
                    self._unassign(r, m.id)
                self.log("CLEAN", f"S{m.id} {m.stages[m.stage - 1]} pass done -> needs {m.capability} pass")
                if self.cfg.policy == "auction":
                    m.detected_t = m.detected_t or self.t
            else:
                m.done_t = self.t
                m.assigned = None
                self.metrics.record_clean(m, self.t)
                if r.task == m.id:
                    self._unassign(r, m.id)
                if m.kind == "bin_full":
                    for bi, mid in list(self.bin_task.items()):
                        if mid == m.id:
                            self.bin_fill[bi] = 0.05
                            del self.bin_task[bi]
                if m.kind in ("liquid", "food_spill", "mud", "bin_full") and self.cfg.policy == "auction":
                    self.log("DONE", f"{r.name} finished {m.kind.replace('_', ' ')} S{m.id} in {self.t - m.created:.0f}s")

    def _drive(self, r: Robot, goal, vmax, dt):
        g = self.grid(r.spec.radius)
        r.path_age += dt
        if not r.path or r.path_goal is None or math.dist(r.path_goal, goal) > 0.3 or r.path_age > 6.0:
            r.path = g.path(r.x, r.y, goal[0], goal[1])
            r.path_goal = goal
            r.path_age = 0.0
            if not r.path:
                # unreachable: drop the task so it can be re-auctioned to a smaller robot
                if r.task is not None:
                    m = self.messes.get(r.task)
                    if m:
                        m.assigned = None
                    self._unassign(r, r.task)
                elif r.special and r.special["kind"] in ("patrol", "park", "route"):
                    r.special = None
                    if r.route:
                        r.route_i = (r.route_i + 1) % len(r.route)
                return 0.0
        while len(r.path) > 1 and math.dist((r.x, r.y), r.path[0]) < 0.35:
            r.path.pop(0)
        tx, ty = r.path[0]
        want = math.atan2(ty - r.y, tx - r.x)
        err = (want - r.yaw + math.pi) % (2 * math.pi) - math.pi
        yaw_rate = 2.2
        r.yaw += max(-yaw_rate * dt, min(yaw_rate * dt, err))
        # slow down for turns and near the goal
        v_target = vmax * max(0.15, math.cos(err)) if abs(err) < 1.4 else 0.0
        v_target = min(v_target, 0.4 + math.dist((r.x, r.y), goal))
        # yield to people in front (stop zone 0.9 m, slow zone 2 m)
        ahead_block = 1.0
        cy, sy = math.cos(r.yaw), math.sin(r.yaw)
        for p in self.peds:
            dx, dy = p.x - r.x, p.y - r.y
            fwd = dx * cy + dy * sy
            if 0 < fwd < 1.6 + r.spec.radius and abs(-dx * sy + dy * cy) < r.spec.radius + 0.35:
                # stop if someone is right in front, otherwise creep (as real robots do in crowds)
                ahead_block = min(ahead_block, 0.0 if fwd < 0.45 + r.spec.radius else 0.3)
        # robot right-of-way: tow > cleaning > travel; ties by id
        for o in self.robots:
            if o is r or o.status == "towed" or o.id == r.towing:
                continue
            dx, dy = o.x - r.x, o.y - r.y
            gap = math.hypot(dx, dy) - r.spec.radius - o.spec.radius
            fwd = dx * cy + dy * sy
            if gap < 0.55 and fwd > 0 and self._rank(o) >= self._rank(r):
                ahead_block = 0.0
        v_target *= ahead_block
        acc = 0.8
        r.v += max(-acc * 2 * dt, min(acc * dt, v_target - r.v))
        if ahead_block == 0.0:
            r.wait += dt
            if r.wait > 4.0:
                # deadlock breaker: sidestep to a free spot beside us
                for side in (1, -1):
                    sx = r.x - sy * side * 0.8
                    syy = r.y + cy * side * 0.8
                    if g.is_free(sx, syy):
                        r.path.insert(0, (sx, syy))
                        break
                r.wait = 0.0
        else:
            r.wait = 0.0
        step = r.v * dt
        nx_, ny_ = r.x + math.cos(r.yaw) * step, r.y + math.sin(r.yaw) * step
        if g.can_move(r.x, r.y, nx_, ny_):
            r.x, r.y = nx_, ny_
            r.odometer += abs(step)
            return abs(step)
        # slide along the obstacle: try directions fanning out from the waypoint bearing
        if step > 0:
            base = math.atan2(ty - r.y, tx - r.x)
            for off in (0.0, 0.45, -0.45, 0.9, -0.9, 1.4, -1.4):
                a = base + off
                nx_, ny_ = r.x + math.cos(a) * step, r.y + math.sin(a) * step
                if g.can_move(r.x, r.y, nx_, ny_):
                    r.x, r.y = nx_, ny_
                    r.odometer += abs(step)
                    return abs(step)
        r.v = 0.0
        r.path = []
        return 0.0

    def _rank(self, r):
        if r.towing is not None:
            return (3, -r.id)
        if r.cleaning or r.status == "cleaning":
            return (2, -r.id)
        if r.task is not None:
            return (1, -r.id)
        return (0, -r.id)

    def _idle_goal(self, r: Robot):
        """Scouts patrol the stalest, dirtiest areas. Idle cleaners park near hotspots,
        unless scouts are down - then they are drafted into patrol duty."""
        if r.special and r.special["kind"] in ("patrol", "park"):
            return r.special["goal"]
        scouts_cfg = self.cfg.fleet.get("scout", 0)
        scouts_up = sum(1 for s in self.robots if s.role == "scout" and s.healthy and s.can_sense())
        drafted = [s for s in self.robots if s.role != "scout" and s.special and s.special.get("drafted")]
        patrol = r.role == "scout" or (r.can_sense() and r.task is None and r.role != "hauler"
                                        and scouts_up + len(drafted) < max(1, scouts_cfg))
        if patrol:
            goal = self._patrol_target(r)
            if goal:
                if r.role != "scout" and not any(s is r for s in drafted):
                    self.log("COVER", f"{r.name} drafted into patrol duty (scouts down: {scouts_cfg - scouts_up})")
                r.special = {"kind": "patrol", "goal": goal, "drafted": r.role != "scout"}
                return goal
        # park at the nearest unoccupied staging point beside a hotspot
        if r.battery < 60:
            self._go_charge(r)
            return r.special["goal"] if r.special else None
        spots = [(x, y) for kind, x, y, *_ in L.HOTSPOTS if r.eff(MESS_TYPES[kind]["stages"][0]) > 0] or [L.MAINTENANCE_BAY]
        g = self.grid(r.spec.radius)
        taken = [o.special["goal"] for o in self.robots if o is not r and o.special and o.special["kind"] == "park"]
        best = None
        for (x, y) in spots:
            i, j = g.free_cell(x + 1.2, y - 1.2)
            px, py = g.to_world(i, j)
            if any(math.dist((px, py), t) < 2.0 for t in taken):
                continue
            d = math.dist((r.x, r.y), (px, py))
            if best is None or d < best[0]:
                best = (d, (px, py))
        if best is None:
            return None
        r.special = {"kind": "park", "goal": best[1]}
        return best[1]

    def _patrol_target(self, r: Robot):
        taken = {o.patrol_cell for o in self.robots if o is not r and o.special and o.special["kind"] == "patrol"}
        sx, sy = self.staleness.shape
        g = self.grid(r.spec.radius)
        best = None
        for i in range(sx):
            for j in range(sy):
                if (i, j) in taken:
                    continue
                cx = L.XMIN + (i + 0.5) * STALE_CELL
                cy = L.YMIN + (j + 0.5) * STALE_CELL
                d = math.dist((r.x, r.y), (cx, cy))
                score = self.staleness[i, j] / (1 + d / 15.0)
                if best is None or score > best[0]:
                    best = (score, (i, j), (cx, cy))
        if best is None:
            return None
        _, cell, (cx, cy) = best
        fi, fj = g.free_cell(cx, cy)
        r.patrol_cell = cell
        return g.to_world(fi, fj)

    def _go_charge(self, r: Robot):
        free = [k for k in range(len(L.DOCKS)) if k not in self.dock_owner or self.dock_owner[k] == r.id]
        if not free:
            r.special = {"kind": "park", "goal": L.MAINTENANCE_BAY}
            return
        k = min(free, key=lambda k: math.dist((r.x, r.y), L.DOCKS[k]))
        self.dock_owner[k] = r.id
        r.dock = k
        r.special = {"kind": "charge", "goal": L.DOCKS[k]}
        r.status = "to_charge"
        r.path = []

    def _leave_dock(self, r: Robot):
        if r.dock is not None and self.dock_owner.get(r.dock) == r.id:
            del self.dock_owner[r.dock]
        r.dock = None

    def _start_repair(self, r: Robot):
        r.status = "repair"
        r.special = None
        r.path = []
        r.v = 0.0
        r.repair_until = self.t + FAILURES[r.failure]["repair"] if r.failure else self.t
        self.log("REPAIR", f"{r.name} in maintenance bay ({FAILURES[r.failure]['repair']:.0f}s repair)" if r.failure else f"{r.name} in bay")


# =============================================================================
# Metrics
# =============================================================================
class Metrics:
    def __init__(self):
        self.spawned: dict = {}
        self.cleaned: dict = {}
        self.response: dict = {}
        self.detect_latency: list = []
        self.hazard_exposure = 0.0     # person-seconds within 2 m of an uncleaned slip hazard
        self.dirt_load_integral = 0.0  # cleaning-seconds of dirt left on the floor, integrated over time
        self.time = 0.0
        self.failures = 0
        self.reassignments = 0
        self.tows = 0
        self.escalations = 0
        self.false_alarms = 0
        self.auctions = 0

    def record_clean(self, m: Mess, t):
        self.cleaned[m.kind] = self.cleaned.get(m.kind, 0) + 1
        self.response.setdefault(m.kind, []).append(t - m.created)

    def sample(self, sim: StationSwarmSim, dt):
        self.time += dt
        load = 0.0
        hz = 0.0
        peds = sim.peds
        for m in sim.messes.values():
            if not m.open or m.phantom:
                continue
            load += m.amount + m.amount0 * (len(m.stages) - m.stage - 1)
            if m.hazard:
                r2 = (m.radius + 2.0) ** 2
                hz += sum(1 for p in peds if (p.x - m.x) ** 2 + (p.y - m.y) ** 2 < r2)
        self.dirt_load_integral += load * dt
        self.hazard_exposure += hz * dt

    def summary(self, sim: StationSwarmSim):
        hazard_kinds = [k for k, v in MESS_TYPES.items() if v["hazard"]]
        # include still-open hazards at their current age, so leaving spills uncleaned is not rewarded
        hz = [x for k in hazard_kinds for x in self.response.get(k, [])]
        hz += [sim.t - m.created for m in sim.messes.values() if m.open and not m.phantom and m.hazard]
        allr = [x for v in self.response.values() for x in v]
        spawned = sum(self.spawned.values())
        cleaned = sum(self.cleaned.values())
        return {
            "sim_minutes": round(self.time / 60, 1),
            "messes_spawned": spawned,
            "messes_cleaned": cleaned,
            "clean_rate_pct": round(100 * cleaned / max(1, spawned), 1),
            "open_at_end": sum(1 for m in sim.messes.values() if m.open and not m.phantom),
            "mean_response_s": round(float(np.mean(allr)), 1) if allr else None,
            "hazard_response_median_s": round(float(np.median(hz)), 1) if hz else None,
            "hazard_response_p90_s": round(float(np.percentile(hz, 90)), 1) if hz else None,
            "slip_exposure_person_min": round(self.hazard_exposure / 60, 1),
            "avg_dirt_on_floor": round(self.dirt_load_integral / max(self.time, 1e-6), 1),
            "mean_detect_latency_s": round(float(np.mean(self.detect_latency)), 1) if self.detect_latency else None,
            "fleet_km": round(sum(r.odometer for r in sim.robots) / 1000, 2),
            "failures": self.failures,
            "reassignments": self.reassignments,
            "tows": self.tows,
            "escalations": self.escalations,
            "false_alarms_cleared": self.false_alarms,
            "auctions": self.auctions,
        }
