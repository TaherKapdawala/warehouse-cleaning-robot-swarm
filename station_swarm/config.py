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
    model: str = ""             # visual model key
    size: tuple = (0.0, 0.0, 0.0)   # W, L, H in metres (published specs where available)
    clean_width: float = 0.4    # swath of one cleaning pass (m)
    clean_speed: float = 0.35   # driving speed while cleaning (m/s)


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

# --------------------------------------------------------------------------
# SoftBank Robotics commercial cleaning robots (dimensions, weights, speeds and
# swaths from SoftBank / Gausium spec sheets; fields not published are marked
# "assumed"). Efficiencies are relative to the generic role (1.0).
#   Whiz            455 x 474 x 653 mm, 30 kg, 1.8 km/h, roller brush, 4 L bag
#   Vacuum 40       730 x 790 x 900 mm, 93 kg, 1 m/s, roller + 2 side brushes, 720 mm swath, 12 L bag
#   Scrubber 50 Pro 700 x 810 x 1070 mm, ~150 kg, 460 mm disc brush, 700 mm squeegee, 30/24 L tanks
#   Phantas         445 x 585 x 619 mm, ~65 kg, vacuum/sweep 465 mm, scrub/mop 330 mm, side brush
# Scouts and haulers are this project's own concept robots (no SoftBank equivalent).
# --------------------------------------------------------------------------
ROBOT_MODELS = {
    "whiz": RoleSpec("vacuum", 0.50, 0.33, 2.5, 0.55, {"dry": 1.0, "edge": 0.4, "pickup": 0.3},
                     payload=400.0, color=(0.93, 0.94, 0.95), label="Whiz", model="whiz",
                     size=(0.455, 0.474, 0.653), clean_width=0.40, clean_speed=0.40),   # swath assumed
    "vacuum40": RoleSpec("vacuum", 0.90, 0.54, 3.0, 0.60, {"dry": 1.35, "edge": 0.9, "pickup": 0.6},
                         drain_move=0.025, payload=900.0, color=(0.94, 0.95, 0.96), label="Vacuum 40",
                         model="vacuum40", size=(0.73, 0.79, 0.90), clean_width=0.72, clean_speed=0.55),
    "scrubber50": RoleSpec("mopper", 0.70, 0.53, 2.5, 0.55, {"wet": 1.2, "dry": 0.35},
                           drain_work=0.06, payload=600.0, color=(0.90, 0.91, 0.92), label="Scrubber 50 Pro",
                           model="scrubber50", size=(0.70, 0.81, 1.07), clean_width=0.46, clean_speed=0.40),  # speed assumed
    "phantas": RoleSpec("edge", 0.60, 0.37, 2.5, 0.55, {"edge": 1.0, "dry": 0.8, "wet": 0.6, "pickup": 0.2},
                        payload=360.0, color=(0.95, 0.95, 0.96), label="Phantas", model="phantas",
                        size=(0.445, 0.585, 0.619), clean_width=0.465, clean_speed=0.35),  # speed assumed
}
# Which SoftBank model fills each role, cycling through the list for multiple robots.
ROLE_MODELS = {"vacuum": ["whiz", "vacuum40", "whiz"], "mopper": ["scrubber50"], "edge": ["phantas"]}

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
        texture_res=1024, ceiling_light_stride=2, people_detail="low", cctv_feeds=2,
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
    softbank: bool = True            # SoftBank Robotics models (Whiz, Vacuum 40, Scrubber 50 Pro, Phantas)


def sim_config_from_preset(name: str, **overrides) -> SimConfig:
    p = PRESETS[name]
    cfg = SimConfig(fleet=dict(p["fleet"]), pedestrians=p["pedestrians"], max_messes=p["max_messes"])
    for k, v in overrides.items():
        if v is not None:
            setattr(cfg, k, v)
    return cfg
