"""Specialist cleaning swarm in a Japanese station concourse - Isaac Sim 6.2.

    # 8 GB laptop GPU (RTX 4060): RT2 lighting, DLSS Performance, 10 robots, 40 people
    OMNI_KIT_ACCEPT_EULA=YES .venv/bin/python scripts/run_station_swarm.py --preset light

    # 12 GB class GPU
    OMNI_KIT_ACCEPT_EULA=YES .venv/bin/python scripts/run_station_swarm.py --preset balanced --rain

    # 16 GB+ GPU: real-time path tracing, 4K textures, 18 robots, 160 people, 4 CCTV feeds
    OMNI_KIT_ACCEPT_EULA=YES .venv/bin/python scripts/run_station_swarm.py --preset ultra

    # scripted failures and headless metrics run
    ... --fail MOP-01@60:drive_motor --fail SCT-01@120:camera_fault
    ... --headless --duration 600

The operations panel lets you spill coffee, trigger a train, toggle rain,
break any robot, change speed and switch cameras (including a follow-cam).
"""
import argparse
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from station_swarm.config import FAILURES, PRESETS, sim_config_from_preset  # noqa: E402

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--preset", default="light", choices=tuple(PRESETS))
ap.add_argument("--people", default="nvidia", choices=("nvidia", "procedural"),
                help="nvidia: photoreal motion-matched characters (downloads NVIDIA assets); procedural: offline stick-built people")
ap.add_argument("--policy", default="auction", choices=("auction", "fixed_routes"))
ap.add_argument("--rain", action="store_true")
ap.add_argument("--seed", type=int, default=7)
ap.add_argument("--speed", type=float, default=1.0, help="simulation speed multiplier (1 = real time)")
ap.add_argument("--exposure", type=float, default=1.0, help="scale all light intensities if the image is too dark/bright")
ap.add_argument("--fail", action="append", default=[], metavar="ROBOT@SECONDS:MODE",
                help=f"scripted failure, MODE one of {', '.join(FAILURES)}")
ap.add_argument("--mtbf", type=float, default=None, help="mean seconds between random failures per robot (0 = off)")
ap.add_argument("--headless", action="store_true", help="no window: run --duration seconds and print metrics")
ap.add_argument("--duration", type=float, default=300.0)
ap.add_argument("--save-usd", default=None, help="write the final stage to this .usd file")
ap.add_argument("--ui-smoke", action="store_true", help=argparse.SUPPRESS)  # test: build the panel headless, press every button
ap.add_argument("--width", type=int, default=None)
ap.add_argument("--height", type=int, default=None)
args, _ = ap.parse_known_args()
preset = dict(PRESETS[args.preset])

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({
    "headless": args.headless or args.ui_smoke,
    "renderer": preset["render_mode"],
    "width": args.width or preset["width"],
    "height": args.height or preset["height"],
    "anti_aliasing": 3,  # DLSS
})
if args.people == "nvidia":
    from station_swarm.isaac_people import enable_extensions
    enable_extensions()

import carb  # noqa: E402
import omni.kit.app  # noqa: E402
import omni.usd  # noqa: E402
from pxr import UsdGeom  # noqa: E402

import random  # noqa: E402

from station_swarm import isaac_scene, textures  # noqa: E402
from station_swarm import layout as L  # noqa: E402
from station_swarm.isaac_scene import look_at_matrix  # noqa: E402
from station_swarm.isaac_view import SwarmView  # noqa: E402
from station_swarm.sim import StationSwarmSim  # noqa: E402


def apply_render_settings():
    s = carb.settings.get_settings()
    s.set("/rtx/post/dlss/execMode", preset["dlss_mode"])
    s.set("/rtx/reflections/enabled", preset["reflections"])
    s.set("/rtx/translucency/enabled", preset["translucency"])
    s.set("/rtx/indirectDiffuse/enabled", preset["indirect_diffuse"])
    s.set("/rtx/ambientOcclusion/enabled", preset["ambient_occlusion"])
    s.set("/rtx/post/tonemap/op", 4)  # ACES
    s.set("/rtx/post/tonemap/filmIso", preset["film_iso"])
    s.set("/rtx/post/tonemap/whitepoint", 6500.0)
    if args.preset == "light":
        # keep the laptop cool and inside 8 GB: cap frame rate, no motion blur / lens effects
        s.set("/app/runLoops/main/rateLimitEnabled", True)
        s.set("/app/runLoops/main/rateLimitFrequency", 30)
        s.set("/rtx/post/motionblur/enabled", False)
        s.set("/rtx/post/lensFlares/enabled", False)


def parse_failures():
    out = []
    for spec in args.fail:
        name, rest = spec.split("@")
        secs, mode = rest.split(":") if ":" in rest else (rest, "drive_motor")
        if mode not in FAILURES:
            raise SystemExit(f"unknown failure mode {mode!r}; choose from {list(FAILURES)}")
        out.append((float(secs), name, mode))
    return out


apply_render_settings()
res = preset["texture_res"]
print(f"[station-swarm] preset={args.preset} renderer={preset['render_mode']} textures={res}px", flush=True)
tex = textures.generate_all(ROOT / "assets" / "station_textures" / str(res), res)

ctx = omni.usd.get_context()
ctx.new_stage()
for _ in range(3):
    simulation_app.update()
stage = ctx.get_stage()
info = isaac_scene.build_station(stage, preset, tex, exposure=args.exposure)

overrides = {"policy": args.policy, "rain": args.rain, "seed": args.seed, "scripted_failures": parse_failures()}
if args.mtbf is not None:
    overrides["failure_mtbf"] = args.mtbf
sim = StationSwarmSim(sim_config_from_preset(args.preset, **overrides))
view = SwarmView(stage, sim, preset, tex)
view.sync(0.0)
from station_swarm.isaac_people import setup_people  # noqa: E402

crowd = setup_people(simulation_app, stage, sim, args.preset, args.people, log=lambda m: print(m, flush=True))


def sync_all(t):
    if crowd:
        crowd.sync()
    view.sync(t)


print(f"[station-swarm] stage ready: {isaac_scene.count_prims(stage)} prims, {info['lights']} ceiling lights, "
      f"{len(sim.robots)} robots", flush=True)

# --------------------------------------------------------------------- headless
if args.headless and not args.ui_smoke:
    t0 = time.time()
    while sim.t < args.duration and simulation_app.is_running():
        for _ in range(10):
            sim.step()
        sync_all(sim.t)
        simulation_app.update()
    print(f"[station-swarm] {args.duration:.0f}s simulated in {time.time() - t0:.0f}s wall")
    for k, v in sim.metrics.summary(sim).items():
        print(f"  {k:28s} {v}")
    if args.save_usd:
        stage.GetRootLayer().Export(args.save_usd)
        print(f"Saved {args.save_usd}")
    simulation_app.close()
    raise SystemExit(0)

# --------------------------------------------------------------------- GUI
import omni.ui as ui  # noqa: E402
from omni.kit.viewport.utility import get_active_viewport  # noqa: E402

CAMERAS = ["Overview", "Concourse", "Gates", "Follow"] + [f"CCTV_{k + 1:02d}" for k in range(4)]
state = {"speed": args.speed, "paused": False, "camera": "Overview", "follow": 0, "acc": 0.0,
         "last": time.time(), "hud_t": 0.0}
viewport = get_active_viewport()


def set_camera(name):
    state["camera"] = name
    viewport.camera_path = f"/World/Cameras/{name}"
    # the cutaway (ceiling + street-side wall) hides for the overview so the whole hall is visible
    view.set_ceiling(name != "Overview")


set_camera("Overview")
STATUS_HEX = {"cleaning": 0xFF55FF66, "travel": 0xFFFFDD33, "patrol": 0xFFFFAA44, "staging": 0xFFBBBBBB,
              "charging": 0xFF33CCFF, "to_charge": 0xFF33CCFF, "failed": 0xFF4444FF, "repair": 0xFFAA66FF,
              "towing": 0xFF0099FF, "to_tow": 0xFF0099FF, "awaiting_tow": 0xFF4444FF, "towed": 0xFF4444FF}

hud = ui.Window("STATION SWARM OPS", width=520, height=820, position_x=12, position_y=40)
W = {}
BUTTONS = {}


def button(label, fn, **kw):
    BUTTONS[label] = fn
    return ui.Button(label, clicked_fn=fn, **kw)
with hud.frame:
    with ui.ScrollingFrame():
        with ui.VStack(spacing=4, height=0):
            ui.Label("駅コンコース清掃スウォーム  |  Station Concourse Cleaning Swarm", style={"font_size": 18, "color": 0xFF78C7E8})
            W["head"] = ui.Label("")
            W["kpi"] = ui.Label("", word_wrap=True)
            ui.Spacer(height=4)
            ui.Label("FLEET", style={"color": 0xFF9AA4AE})
            W["fleet"] = [ui.Label("", style={"font_size": 14}) for _ in sim.robots]
            ui.Spacer(height=4)
            ui.Label("TASK AUCTIONS  (bid = est. seconds to finish; lowest cost/priority wins)", style={"color": 0xFF9AA4AE})
            W["auctions"] = [ui.Label("", style={"font_size": 13}) for _ in range(5)]
            ui.Spacer(height=4)
            ui.Label("EVENTS", style={"color": 0xFF9AA4AE})
            W["events"] = [ui.Label("", style={"font_size": 13}) for _ in range(9)]
            ui.Spacer(height=6)
            ui.Label("INJECT", style={"color": 0xFF9AA4AE})
            with ui.HStack(height=28, spacing=4):
                def spill():
                    # a walking passenger (preferably one already holding a coffee) drops their drink
                    walkers = [p for p in sim.peds if p.dwell <= 0 and not p.gone]
                    if not walkers:
                        _kind, x, y, sx, sy, *_ = random.choice([h for h in L.HOTSPOTS if h[0] == "liquid"])
                        sim.spawn_mess("liquid", random.gauss(x, sx), random.gauss(y, sy))
                        return
                    cups = [p for p in walkers if p.carry == "cup"]
                    p = random.choice(cups or walkers)
                    p.carry = "cup"
                    sim.ped_spill(p, "liquid")
                button("Spill coffee", spill)
                button("Train arrives", lambda: sim.trigger_train())
                button("Toggle rain", lambda: sim.set_rain(not sim.rain))
                button("Fail random", lambda: sim.inject_failure(
                    random.choice([r for r in sim.robots if r.healthy] or sim.robots)))
            with ui.HStack(height=28, spacing=4):
                robot_names = [r.name for r in sim.robots]
                fail_modes = list(FAILURES)
                W["robot_combo"] = ui.ComboBox(0, *robot_names)
                W["mode_combo"] = ui.ComboBox(0, *fail_modes)

                def fail_selected():
                    r = robot_names[W["robot_combo"].model.get_item_value_model().as_int]
                    mode = fail_modes[W["mode_combo"].model.get_item_value_model().as_int]
                    sim.inject_failure(r, mode)
                button("Break it", fail_selected)
            ui.Label("VIEW", style={"color": 0xFF9AA4AE})
            with ui.HStack(height=28, spacing=4):
                W["cam_combo"] = ui.ComboBox(0, *CAMERAS)
                W["cam_combo"].model.add_item_changed_fn(
                    lambda m, _i: set_camera(CAMERAS[m.get_item_value_model().as_int]))

                def follow_selected():
                    state["follow"] = W["robot_combo"].model.get_item_value_model().as_int
                    W["cam_combo"].model.get_item_value_model().set_value(CAMERAS.index("Follow"))
                button("Follow selected robot", follow_selected)

                def toggle_lines():
                    view.show_lines = not view.show_lines
                button("Task lines", toggle_lines)
            with ui.HStack(height=28, spacing=4):
                for sp in (0.5, 1, 2, 4, 8):
                    button(f"{sp:g}x", lambda sp=sp: state.update(speed=sp, paused=False))
                button("Pause", lambda: state.update(paused=not state["paused"]))
                if preset["cctv_feeds"]:
                    button("CCTV wall", lambda: open_cctv())

cctv_win = {"w": None}


def open_cctv():
    """Station CCTV wall: live renders from the ceiling cameras, processed into the look of
    Japanese station security cameras (wide-angle lens, NVR overlay, noise, compression)."""
    if cctv_win["w"]:
        cctv_win["w"].visible = True
        return
    import numpy as np
    import omni.replicator.core as rep
    from station_swarm.cctv import CCTV_LABELS, CCTVLook
    n = preset["cctv_feeds"]
    fw, fh = 480, 270
    feeds = []
    for k in range(n):
        cam = f"CCTV_{k + 1:02d}"
        rp = rep.create.render_product(f"/World/Cameras/{cam}", (fw, fh))
        ann = rep.annotators.get("rgb")
        ann.attach(rp)
        feeds.append({"cam": cam, "rp": rp, "ann": ann, "look": CCTVLook(fw, fh, seed=k),
                      "provider": ui.ByteImageProvider()})
    w = ui.Window("防犯カメラ  |  STATION CCTV", width=2 * fw + 30, height=(fh + 8) * ((n + 1) // 2) + 40,
                  position_x=560, position_y=60)
    with w.frame:
        with ui.VStack(spacing=4):
            for row in range((n + 1) // 2):
                with ui.HStack(spacing=6, height=fh):
                    for f in feeds[row * 2: row * 2 + 2]:
                        ui.ImageWithProvider(f["provider"], width=fw, height=fh)
    cctv_win.update(w=w, feeds=feeds, k=0, np=np)


def cctv_tick():
    """Refresh one CCTV feed per frame (round robin) so the wall costs ~20 ms per frame."""
    feeds = cctv_win.get("feeds")
    if not feeds or not cctv_win["w"].visible:
        return
    f = feeds[cctv_win["k"] % len(feeds)]
    cctv_win["k"] += 1
    data = f["ann"].get_data()
    if isinstance(data, dict):
        data = data.get("data", data.get("rgb"))
    np = cctv_win["np"]
    arr = np.asarray(data)
    if arr.ndim != 3 or arr.shape[0] == 0:
        return
    from station_swarm.cctv import CCTV_LABELS
    img = f["look"].apply(arr[..., :3], sim.t, *CCTV_LABELS[f["cam"]])
    rgba = np.dstack([img, np.full(img.shape[:2], 255, np.uint8)])
    f["provider"].set_data_array(rgba, [img.shape[1], img.shape[0]])


def refresh_hud():
    sm = sim.metrics.summary(sim)
    open_n = sum(1 for m in sim.messes.values() if m.open and not m.phantom)
    hz_open = sum(1 for m in sim.messes.values() if m.open and not m.phantom and m.hazard)
    speed = "PAUSED" if state["paused"] else f"{state['speed']:g}x"
    W["head"].text = (f"t={sim.t / 60:5.1f} min  |  {args.preset}  |  policy {args.policy}  |  "
                      f"rain {'ON' if sim.rain else 'off'}  |  {speed}  |  people {len(sim.peds)}")
    W["kpi"].text = (f"open messes {open_n} (slip hazards {hz_open})  |  cleaned {sm['messes_cleaned']}  |  "
                     f"hazard median {sm['hazard_response_median_s'] or '-'} s  |  failures {sm['failures']}  "
                     f"handovers {sm['reassignments']}  tows {sm['tows']}")
    for lbl, r in zip(W["fleet"], sim.robots):
        status = "failed" if r.failure and r.status not in ("repair", "towed") else r.status
        task = f"S{r.task}" if r.task is not None else (r.special or {}).get("kind", "-")
        if r.task is not None and r.task in sim.messes:
            m = sim.messes[r.task]
            task += f" {m.kind.replace('_', ' ')}"
        q = f" +{len(r.queue)}" if r.queue else ""
        fail = f"  ⚠ {r.failure.replace('_', ' ')}" if r.failure else ""
        bars = "█" * int(r.battery / 20) + "░" * (5 - int(r.battery / 20))
        lbl.text = f"{r.name:7s} {r.role:6s} {status:12s} {bars} {r.battery:3.0f}%  {task}{q}{fail}"
        lbl.style = {"font_size": 14, "color": STATUS_HEX.get(status, 0xFFFFFFFF)}
    for lbl, a in zip(W["auctions"], reversed(sim.auction_log[-5:])):
        t, mid, kind, cap, bids, win = a
        lbl.text = f"{t:6.0f}s  S{mid} {kind.replace('_', ' ')} [{cap}]  " + "  ".join(f"{n} {c:.0f}" for n, c in bids) + f"  -> {win}"
    for lbl, e in zip(W["events"], reversed(sim.events[-9:])):
        lbl.text = f"{e[0]:6.0f}s  {e[1]:8s} {e[2]}"
        lbl.style = {"font_size": 13, "color": {"FAILURE": 0xFF4444FF, "ESCALATE": 0xFF3399FF, "TOW": 0xFF0099FF,
                                                 "COVER": 0xFF66DDFF, "DONE": 0xFF66FF77}.get(e[1], 0xFFDDDDDD)}


def update_follow_cam():
    r = sim.robots[state["follow"]]
    back, h = 2.6, 1.6
    eye = (r.x - math.cos(r.yaw) * back, r.y - math.sin(r.yaw) * back, h)
    tgt = (r.x + math.cos(r.yaw) * 1.5, r.y + math.sin(r.yaw) * 1.5, 0.3)
    cam = stage.GetPrimAtPath("/World/Cameras/Follow")
    UsdGeom.Xformable(cam).GetOrderedXformOps()[0].Set(look_at_matrix(eye, tgt))


def on_update(_e):
    now = time.time()
    dt_wall = min(0.25, now - state["last"])
    state["last"] = now
    if not state["paused"]:
        state["acc"] += dt_wall * state["speed"]
        steps = 0
        while state["acc"] >= sim.cfg.dt and steps < 80:
            sim.step()
            state["acc"] -= sim.cfg.dt
            steps += 1
        if steps == 80:
            state["acc"] = 0.0  # CPU cannot keep up at this speed; drop the backlog
    sync_all(now)
    cctv_tick()
    if state["camera"] == "Follow":
        update_follow_cam()
    if now - state["hud_t"] > 0.25:
        state["hud_t"] = now
        refresh_hud()


sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(on_update)
if args.ui_smoke:
    BUTTONS["Speed 8x"] = lambda: state.update(speed=8, paused=False)
    t_end = time.time() + 20
    for label, fn in BUTTONS.items():
        fn()
        for _ in range(15):
            simulation_app.update()
        print(f"[ui-smoke] pressed {label}: ok", flush=True)
    for cam in CAMERAS:
        set_camera(cam)
        simulation_app.update()
    print("[ui-smoke] all cameras ok", flush=True)
    while time.time() < t_end:
        simulation_app.update()
    refresh_hud()
    print("[ui-smoke] fleet label:", W["fleet"][0].text, flush=True)
    print("[ui-smoke] last event:", W["events"][0].text, flush=True)
    print(f"[ui-smoke] sim time {sim.t:.0f}s, done", flush=True)
    sub = None
    simulation_app.close()
    raise SystemExit(0)
print("[station-swarm] running - use the STATION SWARM OPS panel. Close the window to exit.", flush=True)
while simulation_app.is_running():
    simulation_app.update()
sub = None
simulation_app.close()
