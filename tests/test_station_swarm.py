"""Swarm logic tests - no Isaac Sim or GPU needed.

    .venv/bin/python -m pytest tests -q
"""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from station_swarm import layout as L  # noqa: E402
from station_swarm.config import SimConfig, sim_config_from_preset  # noqa: E402
from station_swarm.navgrid import NavGrid, exact_clearance  # noqa: E402
from station_swarm.sim import StationSwarmSim  # noqa: E402


def quiet_sim(fleet, **kw):
    """A sim with no crowd, no random messes and no random failures."""
    cfg = SimConfig(fleet=fleet, pedestrians=0, seed=1, failure_mtbf=0, mess_rate=0.0, train_interval=0, cctv=False, **kw)
    sim = StationSwarmSim(cfg)
    sim.peds.clear()
    return sim


def run(sim, seconds):
    for _ in range(int(seconds / sim.cfg.dt)):
        sim.step()


# ------------------------------------------------------------------ geometry
def test_small_robots_fit_fare_gates_large_ones_do_not():
    lane_x = -6.15  # between two gate cabinets (0.6 m clear)
    assert NavGrid(0.22).is_free(lane_x, 0.0)
    assert not NavGrid(0.36).is_free(lane_x, 0.0)
    assert NavGrid(0.5).is_free(-8.2, 0.0)  # staff passage


def test_every_portal_and_dock_is_reachable():
    peds, hauler = NavGrid(0.25), NavGrid(0.5)
    for name, (x, y) in L.PORTALS.items():
        assert math.isfinite(peds.distance(0, -12, x, y)), name
    for d in L.DOCKS + [L.MAINTENANCE_BAY]:
        assert math.isfinite(hauler.distance(0, -12, *d)), d


def test_exact_clearance_matches_obstacles():
    assert exact_clearance(0.0, -8.0) == 0.0          # inside info board
    assert exact_clearance(0.0, -6.0) > 1.0


def test_paths_avoid_obstacles():
    g = NavGrid(0.36)
    path = g.path(-30, -13, 22, 9)
    assert path, "no route across the gate line"
    pts = [(-30, -13)] + path
    for a, b in zip(pts, pts[1:]):
        for k in range(21):
            x = a[0] + (b[0] - a[0]) * k / 20
            y = a[1] + (b[1] - a[1]) * k / 20
            assert exact_clearance(x, y) > 0.36 * 0.8, (x, y)


# ------------------------------------------------------------------ dispatch
def test_liquid_goes_to_mopper_not_vacuum():
    sim = quiet_sim({"vacuum": 1, "mopper": 1})
    m = sim.spawn_mess("liquid", 5.0, -6.0, amount=5.0)
    m.detected_t = 0.0
    run(sim, 1.5)
    assert sim.robots[m.assigned].role == "mopper"


def test_nearest_capable_robot_wins_auction():
    sim = quiet_sim({"vacuum": 2})
    a, b = sim.robots
    a.x, a.y, b.x, b.y = -25.0, -10.0, 20.0, -10.0
    m = sim.spawn_mess("dust", 18.0, -9.0, amount=5.0)
    m.detected_t = 0.0
    run(sim, 1.5)
    assert m.assigned == b.id


def test_two_stage_food_spill_needs_vacuum_then_mop():
    sim = quiet_sim({"vacuum": 1, "mopper": 1})
    m = sim.spawn_mess("food_spill", 3.0, -6.0, amount=3.0)
    m.detected_t = 0.0
    run(sim, 240)
    assert not m.open
    logs = " ".join(e[2] for e in sim.events)
    assert "dry pass done -> needs wet pass" in logs


def test_undetected_mess_is_not_dispatched():
    sim = quiet_sim({"mopper": 1})
    r = sim.robots[0]
    r.x, r.y = -30.0, -13.0
    m = sim.spawn_mess("liquid", 30.0, 12.0, amount=5.0)
    run(sim, 3)
    assert m.detected_t is None and m.assigned is None


def test_scout_detects_mess_in_range():
    sim = quiet_sim({"scout": 1})
    s = sim.robots[0]
    s.x, s.y = 0.0, -6.0
    m = sim.spawn_mess("liquid", 2.0, -6.0)
    run(sim, 10)
    assert m.detected_t is not None


# ------------------------------------------------------------------ failures
def test_failed_robot_tasks_are_reassigned_to_teammate():
    sim = quiet_sim({"mopper": 2})
    a, b = sim.robots
    a.x, a.y, b.x, b.y = 0.0, -6.0, -20.0, -6.0
    m = sim.spawn_mess("liquid", 3.0, -6.0, amount=30.0)
    m.detected_t = 0.0
    run(sim, 1.5)
    assert m.assigned == a.id
    sim.inject_failure(a.name, "brush_jam")
    run(sim, 1.5)
    assert m.assigned == b.id
    run(sim, 200)
    assert not m.open


def test_immobile_robot_is_towed_and_repaired():
    sim = quiet_sim({"vacuum": 1, "hauler": 1})
    v, h = sim.robots
    v.x, v.y, h.x, h.y = 0.0, -6.0, 6.0, -6.0
    sim.inject_failure(v.name, "drive_motor")
    assert h.special and h.special["kind"] == "tow"
    run(sim, 300)
    assert v.healthy, f"vacuum still {v.status}"
    logs = " ".join(e[2] for e in sim.events)
    assert f"{h.name} hooked up {v.name}" in logs
    assert f"{v.name} in maintenance bay" in logs


def test_teammate_covers_with_lower_efficiency():
    sim = quiet_sim({"vacuum": 1, "edge": 1})
    vac, edge = sim.robots
    sim.inject_failure(vac.name, "brush_jam")
    m = sim.spawn_mess("dust", 0.0, -6.0, amount=4.0)
    m.detected_t = 0.0
    run(sim, 1.5)
    assert m.assigned == edge.id


def test_idle_cleaner_drafted_into_patrol_when_scouts_down():
    sim = quiet_sim({"scout": 1, "vacuum": 1})
    scout, vac = sim.robots
    vac.battery = 100
    sim.inject_failure(scout.name, "camera_fault")
    run(sim, 3)
    assert vac.special and vac.special.get("kind") == "patrol"


# ------------------------------------------------------------------ end to end
@pytest.mark.parametrize("policy", ["auction", "fixed_routes"])
def test_full_station_runs_without_deadlock(policy):
    cfg = sim_config_from_preset("light", policy=policy, seed=5, rain=True,
                                 scripted_failures=[(60, "MOP-01", "drive_motor")])
    sim = StationSwarmSim(cfg)
    run(sim, 240)
    s = sim.metrics.summary(sim)
    # fixed routes only clean what lies on their lawnmower path, so they clean far less
    assert s["messes_cleaned"] > (10 if policy == "auction" else 2)
    assert s["fleet_km"] > 0.5


def test_dirt_driven_beats_fixed_routes_on_hazards():
    results = {}
    for policy in ("auction", "fixed_routes"):
        cfg = sim_config_from_preset("light", policy=policy, seed=11, failure_mtbf=0)
        sim = StationSwarmSim(cfg)
        run(sim, 600)
        results[policy] = sim.metrics.summary(sim)
    assert results["auction"]["hazard_response_median_s"] < results["fixed_routes"]["hazard_response_median_s"]


def test_passenger_spill_drops_drink_and_cup():
    sim = quiet_sim({"mopper": 1, "hauler": 1})
    p = sim._add_ped(0.0, -6.0, ["entrance_C"])
    p.carry, p.yaw = "cup", 0.0
    m = sim.ped_spill(p, "liquid")
    cups = [x for x in sim.messes.values() if x.kind == "litter" and x.litter == "cup"]
    assert m.kind == "liquid" and m.x > p.x          # lands in front of the passenger
    assert len(cups) == 1 and p.carry is None and p.dwell > 0
    assert m.appear_t > sim.t                         # still falling: not visible or detectable yet
    sim.robots[0].x, sim.robots[0].y = 1.5, -6.0
    sim._detect(0.1)
    assert m.detected_t is None


def test_softbank_models_have_published_dimensions():
    sim = quiet_sim({"vacuum": 2, "mopper": 1, "edge": 1})
    labels = sorted(r.spec.label for r in sim.robots)
    assert labels == ["Phantas", "Scrubber 50 Pro", "Vacuum 40", "Whiz"]
    whiz = next(r for r in sim.robots if r.spec.label == "Whiz")
    assert whiz.spec.size == (0.455, 0.474, 0.653)


def test_cleaning_drives_lanes_instead_of_spinning():
    sim = quiet_sim({"mopper": 1})
    r = sim.robots[0]
    r.x, r.y, r.yaw = -2.0, -6.0, 0.0
    m = sim.spawn_mess("liquid", 0.0, -6.0, radius=0.9, amount=40.0)
    m.detected_t = 0.0
    driven, turned, last = 0.0, 0.0, None
    for _ in range(int(120 / sim.cfg.dt)):
        sim.step()
        if r.cleaning:
            if last:
                driven += math.dist(last[:2], (r.x, r.y))
                turned += abs((r.yaw - last[2] + math.pi) % (2 * math.pi) - math.pi)
            last = (r.x, r.y, r.yaw)
        if not m.open:
            break
    assert not m.open
    assert driven > 2.0                                  # it actually drove across the spill
    assert math.degrees(turned) / driven < 360           # lane U-turns, not pirouettes
