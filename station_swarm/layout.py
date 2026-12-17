"""Japanese station concourse (橋上駅 style: concourse above the platforms).

72 m x 32 m hall. The fare-gate line at y = 0 splits it in two:

* y < 0  unpaid side: three street entrances (south), ticket machines, vending
         machines, a convenience store, coin lockers and the robot depot.
* y > 0  paid side: three stairwells down to platforms 1-6 (north), a kiosk,
         a glass waiting room, benches and a second charging bay.

Small robots (scout, edge bot) fit through the 0.6 m fare-gate lanes; larger
robots must use the 1.0 m accessible gate or the 1.6 m staff passage, exactly
like a wheelchair or a cleaning cart would.

Everything here is plain data shared by the simulator and the Isaac renderer.
"""
from __future__ import annotations

from dataclasses import dataclass

XMIN, XMAX, YMIN, YMAX = -36.0, 36.0, -16.0, 16.0
CEILING_Z = 6.5


@dataclass(frozen=True)
class Rect:
    cx: float
    cy: float
    sx: float
    sy: float
    h: float
    kind: str

    def dist(self, x, y):
        """Distance from point(s) to the rectangle (0 inside). Works on numpy arrays."""
        import numpy as np
        dx = np.maximum(np.abs(x - self.cx) - self.sx / 2, 0.0)
        dy = np.maximum(np.abs(y - self.cy) - self.sy / 2, 0.0)
        return np.hypot(dx, dy)


@dataclass(frozen=True)
class Circle:
    cx: float
    cy: float
    r: float
    h: float
    kind: str

    def dist(self, x, y):
        import numpy as np
        return np.maximum(np.hypot(x - self.cx, y - self.cy) - self.r, 0.0)


def _build_obstacles():
    o = []
    t = 0.4  # wall thickness
    # Outer walls; the south wall has three 6 m street entrances.
    o.append(Rect(0, YMAX + t / 2, XMAX - XMIN + 2 * t, t, 6.5, "wall"))
    o.append(Rect(XMIN - t / 2, 0, t, YMAX - YMIN, 6.5, "wall"))
    o.append(Rect(XMAX + t / 2, 0, t, YMAX - YMIN, 6.5, "wall"))
    south = [(XMIN - t, -27.0), (-21.0, -3.0), (3.0, 21.0), (27.0, XMAX + t)]
    for a, b in south:
        o.append(Rect((a + b) / 2, YMIN - t / 2, b - a, t, 6.5, "wall"))

    # Fare-gate line: fence | staff passage (1.6 m) | 15 gate cabinets | fence.
    o.append(Rect((XMIN + -9.0) / 2, 0.0, -9.0 - XMIN, 0.12, 1.1, "fence"))
    o.append(Rect(-7.1, 0.0, 0.5, 0.12, 1.1, "fence"))
    for i in range(8):
        o.append(Rect(-6.6 + 0.9 * i, 0.0, 0.30, 1.8, 1.05, "gate"))
    for i in range(7):
        o.append(Rect(1.0 + 0.9 * i, 0.0, 0.30, 1.8, 1.05, "gate"))
    o.append(Rect((6.55 + XMAX) / 2, 0.0, XMAX - 6.55, 0.12, 1.1, "fence"))

    # Unpaid side fixtures.
    o.append(Rect(-13.0, -0.62, 6.0, 0.7, 1.8, "ticket_machines"))
    o.append(Rect(11.0, -0.55, 3.0, 0.8, 1.85, "vending"))
    o.append(Rect(27.0, -3.2, 10.0, 6.0, 3.2, "store"))
    o.append(Rect(-35.45, -7.0, 0.7, 6.0, 1.9, "lockers"))
    o.append(Rect(-33.5, -11.4, 5.0, 0.15, 1.2, "depot_wall"))
    o.append(Rect(0.0, -8.0, 0.7, 0.7, 2.4, "info_board"))
    for x in (-27, -18, -9, 9, 18):
        o.append(Circle(x, -8.0, 0.45, CEILING_Z, "pillar"))
    for x in (-27, -18, -9, 9, 18):
        o.append(Circle(x, 6.0, 0.45, CEILING_Z, "pillar"))
    o.append(Circle(27, -9.5, 0.45, CEILING_Z, "pillar"))
    for cx, cy in ((-22, -11), (-13, -11), (13, -11), (-18, -4.5), (31, -12)):
        o.append(Rect(cx, cy, 1.8, 0.5, 0.45, "bench"))
    for cx, cy in ((-28, 3.5), (-16, 3.5), (12, 3.5), (14, 11.5), (-6, 11.5)):
        o.append(Rect(cx, cy, 1.8, 0.5, 0.45, "bench"))

    # Paid side: stairwells down to the platforms, kiosk, waiting room.
    for cx in (-22.0, 0.0, 22.0):
        o.append(Rect(cx, 13.6, 7.0, 4.8, 1.1, "stairwell"))
    o.append(Rect(-10.0, 9.6, 4.0, 2.4, 2.6, "kiosk"))
    o.append(Rect(31.0, 7.0, 6.0, 5.0, 2.8, "waiting_room"))
    return o


OBSTACLES = _build_obstacles()

# Recycling stations (burnable / PET bottles / cans) are both obstacles and
# smart bins that report their own fill level.
BINS = [(-14.0, -6.0), (5.0, -9.5), (15.0, -5.0), (-28.0, -5.5), (-14.0, 6.5), (8.0, 10.0), (26.0, 3.0)]
for _bx, _by in BINS:
    OBSTACLES.append(Rect(_bx, _by, 1.3, 0.45, 1.0, "bin"))

# Pedestrian portals: where people appear, disappear or stop by.
PORTALS = {
    "entrance_W": (-24.0, -15.3), "entrance_C": (0.0, -15.3), "entrance_E": (24.0, -15.3),
    "platform_1": (-22.0, 10.5), "platform_2": (0.0, 10.5), "platform_3": (22.0, 10.5),
    "store": (25.0, -6.9), "kiosk": (-10.0, 8.0), "tickets": (-13.0, -1.7),
    "vending": (11.0, -1.65), "lockers": (-34.4, -7.0), "waiting": (27.3, 7.0),
}
ENTRANCES = ["entrance_W", "entrance_C", "entrance_E"]
PLATFORMS = ["platform_1", "platform_2", "platform_3"]

# Charging docks (x, y) and the maintenance bay where failed robots are repaired.
DOCKS = [(-35.0 + 1.25 * i, -14.8) for i in range(6)] + [(34.8, 15.0 - 1.25 * i) for i in range(4)]
MAINTENANCE_BAY = (-33.5, -12.6)

# Fixed station CCTV cameras: (name, x, y, z, look_x, look_y, coverage_radius).
CCTV = [
    ("CAM-01 Gates", -2.0, -9.0, 5.6, 0.0, 0.0, 10.0),
    ("CAM-02 East Concourse", 15.0, -12.0, 5.6, 20.0, -6.0, 9.0),
    ("CAM-03 Platform Stairs", -14.0, 4.0, 5.6, -20.0, 10.0, 9.0),
    ("CAM-04 Kiosk & Waiting", 16.0, 3.0, 5.6, 24.0, 9.0, 9.0),
]

# Mess generators: (mess type, x, y, sigma_x, sigma_y, events per minute, condition)
HOTSPOTS = [
    ("crumbs", -10.0, 7.4, 1.6, 0.8, 0.9, None),       # kiosk onigiri / bento crumbs
    ("crumbs", 25.0, -8.0, 2.0, 1.0, 1.0, None),       # convenience store exit
    ("liquid", 11.0, -2.1, 1.2, 0.5, 0.40, None),      # vending machine drinks
    ("liquid", -10.0, 7.3, 1.4, 0.6, 0.30, None),      # kiosk coffee
    ("liquid", 25.0, -7.8, 1.8, 0.8, 0.30, None),
    ("food_spill", 25.0, -8.5, 2.0, 1.2, 0.15, None),
    ("food_spill", 13.0, 4.4, 1.5, 0.6, 0.10, None),   # benches
    ("food_spill", -16.0, 4.4, 1.5, 0.6, 0.10, None),
    ("litter", 0.0, 9.6, 3.0, 0.8, 0.35, None),        # platform stair mouths
    ("litter", -22.0, 9.6, 3.0, 0.8, 0.30, None),
    ("litter", 22.0, 9.6, 3.0, 0.8, 0.30, None),
    ("litter", 0.0, -3.0, 6.0, 1.5, 0.35, None),       # in front of the gates
    ("mud", -24.0, -14.6, 2.2, 0.8, 1.6, "rain"),      # wet umbrellas & shoes
    ("mud", 0.0, -14.6, 2.2, 0.8, 1.8, "rain"),
    ("mud", 24.0, -14.6, 2.2, 0.8, 1.6, "rain"),
    ("liquid", -22.0, 9.4, 2.5, 0.7, 0.35, "rain"),    # umbrella drips at the stairs
    ("liquid", 0.0, 9.4, 2.5, 0.7, 0.35, "rain"),
]
DUST_PER_MIN = 1.4          # uniformly scattered fine dust
EDGE_DUST_PER_MIN = 0.9     # accumulates along walls, fences and fixtures

# Yellow tactile paving (点字ブロック) guide lines, drawn as polylines.
TACTILE_PATHS = [
    [(-24.0, -15.8), (-24.0, -3.0), (-8.2, -3.0), (-8.2, -1.2)],
    [(0.0, -15.8), (0.0, -3.0), (0.45, -3.0), (0.45, -1.2)],
    [(24.0, -15.8), (24.0, -12.0), (8.0, -12.0), (8.0, -3.0), (0.45, -3.0)],
    [(0.45, 1.2), (0.45, 3.0), (-22.0, 3.0), (-22.0, 10.6)],
    [(0.45, 3.0), (0.0, 3.0), (0.0, 10.6)],
    [(0.45, 3.0), (22.0, 3.0), (22.0, 10.6)],
]


def is_inside_hall(x, y, margin=0.0):
    return XMIN + margin <= x <= XMAX - margin and YMIN + margin <= y <= YMAX - margin


def edge_segments():
    """Line segments along which edge dust collects (0.25 m off walls & fixtures)."""
    segs = []
    off = 0.25
    segs.append(((XMIN + off, YMIN + 1), (XMIN + off, YMAX - 1)))
    segs.append(((XMAX - off, YMIN + 1), (XMAX - off, YMAX - 1)))
    segs.append(((XMIN + 1, YMAX - off), (-26.0, YMAX - off)))
    segs.append(((-18.0, YMAX - off), (-4.0, YMAX - off)))
    segs.append(((4.0, YMAX - off), (18.0, YMAX - off)))
    for a, b in ((-35.0, -27.5), (-20.5, -3.5), (3.5, 20.5), (27.5, 35.0)):
        segs.append(((a, YMIN + off), (b, YMIN + off)))
    for sign in (-1, 1):
        segs.append(((XMIN + 1, sign * 0.35), (-9.5, sign * 0.35)))
        segs.append(((7.0, sign * 0.35), (XMAX - 1, sign * 0.35)))
    for r in OBSTACLES:
        if isinstance(r, Rect) and r.kind in ("bench", "store", "kiosk", "waiting_room", "lockers", "vending"):
            y = r.cy - r.sy / 2 - off
            segs.append(((r.cx - r.sx / 2, y), (r.cx + r.sx / 2, y)))
    return segs
