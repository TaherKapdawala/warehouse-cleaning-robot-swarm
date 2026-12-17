"""Compare dirt-driven auction dispatch against fixed-route cleaning (no GPU needed).

Runs the same station, crowd, weather and failure script under both policies
across several random seeds and prints a comparison table. Results are also
written to results/swarm_benchmark.json.

    .venv/bin/python scripts/swarm_benchmark.py --minutes 20 --seeds 3
    .venv/bin/python scripts/swarm_benchmark.py --preset balanced --rain --failures heavy
"""
import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from station_swarm.config import sim_config_from_preset  # noqa: E402
from station_swarm.sim import StationSwarmSim  # noqa: E402

FAILURE_SCRIPTS = {
    "none": dict(mtbf=0, script=[]),
    # one mopper dies in the middle of the rush, a scout's camera fails later
    "scripted": dict(mtbf=0, script=[(240, "MOP-01", "drive_motor"), (420, "SCT-01", "camera_fault"),
                                     (600, "VAC-02", "brush_jam")]),
    "heavy": dict(mtbf=900, script=[(240, "MOP-01", "drive_motor"), (420, "SCT-01", "camera_fault")]),
}

KEYS = [
    ("clean_rate_pct", "Messes cleaned (%)", "high"),
    ("hazard_response_median_s", "Slip-hazard response, median (s)", "low"),
    ("hazard_response_p90_s", "Slip-hazard response, p90 (s)", "low"),
    ("slip_exposure_person_min", "People near uncleaned hazards (person-min)", "low"),
    ("avg_dirt_on_floor", "Average dirt left on floor (units)", "low"),
    ("mean_detect_latency_s", "Mess noticed after (s)", "low"),
    ("fleet_km", "Fleet distance driven (km)", "low"),
    ("reassignments", "Tasks handed over", None),
    ("tows", "Robots towed by haulers", None),
    ("escalations", "Escalated to staff", "low"),
]


def run(preset, policy, seed, minutes, rain, failures):
    f = FAILURE_SCRIPTS[failures]
    cfg = sim_config_from_preset(preset, policy=policy, seed=seed, rain=rain,
                                 failure_mtbf=f["mtbf"], scripted_failures=list(f["script"]))
    sim = StationSwarmSim(cfg)
    steps = int(minutes * 60 / cfg.dt)
    for _ in range(steps):
        sim.step()
    return sim.metrics.summary(sim)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--preset", default="light", choices=("light", "balanced", "ultra"))
    ap.add_argument("--minutes", type=float, default=20)
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--rain", action="store_true")
    ap.add_argument("--failures", default="scripted", choices=tuple(FAILURE_SCRIPTS))
    args = ap.parse_args()

    results = {}
    for policy in ("auction", "fixed_routes"):
        runs = []
        for seed in range(1, args.seeds + 1):
            t = time.time()
            runs.append(run(args.preset, policy, seed, args.minutes, args.rain, args.failures))
            print(f"  {policy:12s} seed {seed}: {time.time() - t:5.1f}s wall", flush=True)
        results[policy] = runs

    def agg(policy, key):
        vals = [r[key] for r in results[policy] if r[key] is not None]
        return float(np.mean(vals)) if vals else float("nan")

    title = (f"\n{args.preset} preset | {args.minutes:g} sim-min x {args.seeds} seeds | "
             f"rain={'on' if args.rain else 'off'} | failures={args.failures}")
    print(title)
    print(f"{'metric':46s} {'dirt-driven':>12s} {'fixed routes':>13s}")
    for key, label, better in KEYS:
        a, b = agg("auction", key), agg("fixed_routes", key)
        mark = ""
        if better and np.isfinite(a) and np.isfinite(b) and a != b:
            mark = "  <- dirt-driven better" if (a > b) == (better == "high") else "  <- fixed better"
        print(f"{label:46s} {a:12.1f} {b:13.1f}{mark}")

    out = ROOT / "results" / "swarm_benchmark.json"
    out.parent.mkdir(exist_ok=True)
    out.write_text(json.dumps({"args": vars(args), "results": results}, indent=2))
    print(f"\nSaved {out.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
