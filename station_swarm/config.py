"""Robot roles, mess types and quality presets."""
from __future__ import annotations

from dataclasses import dataclass, field

# --------------------------------------------------------------------------
# Mess types. ``stages`` lists the capability needed for each cleaning pass in
# order: a dropped bento is first vacuumed (solids) and then mopped (sauce).
# ``priority`` weights the auction; liquids are slip hazards so they jump the
# queue. ``amount`` is in "cleaning-seconds at efficiency 1.0".
# --------------------------------------------------------------------------
MESS_TYPES = {
    "dust":      dict(stages=["dry"],             priority=1.0, amount=(6, 14),  radius=(0.5, 1.1), hazard=False),
    "edge_dust": dict(stages=["edge"],            priority=0.8, amount=(8, 16),  radius=(0.3, 0.5), hazard=False),
    "crumbs":    dict(stages=["dry"],             priority=1.6, amount=(4, 9),   radius=(0.3, 0.7), hazard=False),
    "litter":    dict(stages=["pickup"],          priority=1.4, amount=(2, 4),   radius=(0.15, 0.3), hazard=False),
    "liquid":    dict(stages=["wet"],             priority=4.0, amount=(10, 22), radius=(0.4, 0.9), hazard=True),
    "mud":       dict(stages=["wet"],             priority=2.6, amount=(6, 14),  radius=(0.4, 1.0), hazard=True),
    "footprints": dict(stages=["wet"],            priority=1.8, amount=(3, 6),   radius=(0.3, 0.6), hazard=False),
    "food_spill": dict(stages=["dry", "wet"],     priority=3.2, amount=(8, 16),  radius=(0.4, 0.8), hazard=True),
    "bin_full":  dict(stages=["haul"],            priority=2.0, amount=(8, 8),   radius=(0.4, 0.4), hazard=False),
}

# --------------------------------------------------------------------------
# Specialist roles. ``eff`` is cleaning efficiency per capability: specialists
# are 1.0 at their job; teammates can cover for a broken specialist at a lower
# rate (e.g. an edge bot can vacuum open floor at 0.55, a vacuum can do edges
# at 0.45). A capability missing from ``eff`` cannot be performed at all.
# --------------------------------------------------------------------------
@dataclass(frozen=True)
class RoleSpec:
    name: str
    speed: float            # m/s cruise
    radius: float           # m footprint (sets which corridors / gates fit)
    sensor_range: float     # m camera detection radius
    detect_prob: float      # per-second detection probability inside range
    eff: dict = field(default_factory=dict)
    drain_move: float = 0.020   # % battery per metre
    drain_work: float = 0.045   # % battery per second cleaning
    drain_idle: float = 0.004   # % per second
    payload: float = 60.0       # cleaning-seconds before bin/tank must be serviced
    color: tuple = (0.5, 0.5, 0.5)
    label: str = ""


ROLES = {
    "scout":  RoleSpec("scout",  1.25, 0.22, 7.0, 0.85, {}, drain_move=0.012, drain_idle=0.003,
                       payload=1e9, color=(0.95, 0.95, 0.97), label="Scout"),
    "vacuum": RoleSpec("vacuum", 0.70, 0.36, 2.5, 0.55, {"dry": 1.0, "edge": 0.45, "pickup": 0.4},
                       payload=420.0, color=(0.10, 0.45, 0.85), label="Vacuum"),
    "mopper": RoleSpec("mopper", 0.55, 0.42, 2.5, 0.55, {"wet": 1.0, "dry": 0.25},
                       drain_work=0.06, payload=480.0, color=(0.05, 0.62, 0.62), label="Mopper"),
    "edge":   RoleSpec("edge",   0.60, 0.24, 2.0, 0.50, {"edge": 1.0, "dry": 0.55},
                       payload=360.0, color=(0.98, 0.62, 0.08), label="Edge"),
    "hauler": RoleSpec("hauler", 0.80, 0.50, 2.5, 0.45, {"pickup": 1.0, "haul": 1.0, "tow": 1.0},
                       drain_move=0.03, payload=1e9, color=(0.30, 0.32, 0.36), label="Hauler"),
}

# Failure modes and what they disable. ``needs_tow`` failures leave the robot
# stuck where it is until a hauler drags it to the maintenance bay.
FAILURES = {
    "drive_motor":  dict(mobile=False, can_clean=False, can_sense=True,  needs_tow=True,  repair=45.0),
    "brush_jam":    dict(mobile=True,  can_clean=False, can_sense=True,  needs_tow=False, repair=30.0),
    "camera_fault": dict(mobile=True,  can_clean=True,  can_sense=False, needs_tow=False, repair=25.0),
    "battery_cell": dict(mobile=True,  can_clean=True,  can_sense=True,  needs_tow=False, repair=35.0,
                         drain_mult=4.0),
}

# --------------------------------------------------------------------------
# Quality presets. ``light`` targets an 8 GB RTX 4060 laptop GPU; ``ultra``
# assumes 16 GB+ (RTX 4080/4090/5090 class). Fleet and crowd sizes also scale
# because every prim costs VRAM and CPU in the render loop.
# --------------------------------------------------------------------------
PRESETS = {
    "light": dict(
        render_mode="RaytracedLighting", width=1280, height=720, dlss_mode=0,  # DLSS Performance
        reflections=False, translucency=False, indirect_diffuse=False, ambient_occlusion=False,
        texture_res=1024, ceiling_light_stride=2, people_detail="low", cctv_feeds=0,
        fleet={"scout": 2, "vacuum": 3, "mopper": 2, "edge": 2, "hauler": 1},
        pedestrians=40, max_messes=70, decor_level=1, film_iso=400.0,
    ),
    "balanced": dict(
        render_mode="RaytracedLighting", width=1600, height=900, dlss_mode=1,  # DLSS Balanced
        reflections=True, translucency=False, indirect_diffuse=True, ambient_occlusion=True,
        texture_res=2048, ceiling_light_stride=1, people_detail="medium", cctv_feeds=2,
        fleet={"scout": 3, "vacuum": 4, "mopper": 3, "edge": 2, "hauler": 2},
        pedestrians=90, max_messes=110, decor_level=2, film_iso=400.0,
    ),
    "ultra": dict(
        render_mode="RealTimePathTracing", width=1920, height=1080, dlss_mode=2,  # DLSS Quality
        reflections=True, translucency=True, indirect_diffuse=True, ambient_occlusion=True,
        texture_res=4096, ceiling_light_stride=1, people_detail="high", cctv_feeds=4,
        fleet={"scout": 3, "vacuum": 6, "mopper": 4, "edge": 3, "hauler": 2},
        pedestrians=160, max_messes=160, decor_level=3, film_iso=400.0,
    ),
}


@dataclass
class SimConfig:
    fleet: dict
    pedestrians: int = 40
    max_messes: int = 70
    seed: int = 7
    dt: float = 0.1
    policy: str = "auction"          # "auction" (dirt-driven) or "fixed_routes" (baseline)
    rain: bool = False
    train_interval: float = 75.0     # s between train arrivals (compressed rush hour)
    failure_mtbf: float = 1500.0      # s mean time between random failures per robot (0 = off)
    scripted_failures: list = field(default_factory=list)  # [(time_s, robot_name, mode)]
    mess_rate: float = 1.0           # multiplier on all mess generation
    reauction_period: float = 8.0
    cctv: bool = True                # fixed station cameras also report large spills


def sim_config_from_preset(name: str, **overrides) -> SimConfig:
    p = PRESETS[name]
    cfg = SimConfig(fleet=dict(p["fleet"]), pedestrians=p["pedestrians"], max_messes=p["max_messes"])
    for k, v in overrides.items():
        if v is not None:
            setattr(cfg, k, v)
    return cfg
