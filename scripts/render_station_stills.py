"""Headless stills / video of the station swarm (for pitch decks and checks).

Runs the swarm for --warmup simulated seconds so the floor has messes and the
robots are busy, then renders each camera. With --video N it also records N
seconds from one camera and encodes an MP4 with ffmpeg.

    OMNI_KIT_ACCEPT_EULA=YES .venv/bin/python scripts/render_station_stills.py --preset light
    OMNI_KIT_ACCEPT_EULA=YES .venv/bin/python scripts/render_station_stills.py --preset ultra --video 30 --camera Concourse

Output: results/stills/<preset>/*.png (and station_<camera>.mp4)
"""
import argparse
import asyncio
import math
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from station_swarm.config import PRESETS, sim_config_from_preset  # noqa: E402

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--preset", default="light", choices=tuple(PRESETS))
ap.add_argument("--people", default="nvidia", choices=("nvidia", "procedural"),
                help="nvidia: photoreal motion-matched characters (downloads NVIDIA assets); procedural: offline stick-built people")
ap.add_argument("--warmup", type=float, default=150.0, help="simulated seconds before capturing")
ap.add_argument("--cameras", default="Overview,Concourse,Gates,Follow,CCTV_01")
ap.add_argument("--settle", type=int, default=40, help="render frames before each still is saved")
ap.add_argument("--exposure", type=float, default=1.0)
ap.add_argument("--rain", action="store_true")
ap.add_argument("--video", type=float, default=0.0, help="seconds of video to record (0 = stills only)")
ap.add_argument("--camera", default="Overview", help="camera for --video")
ap.add_argument("--fps", type=int, default=15)
ap.add_argument("--seed", type=int, default=7)
ap.add_argument("--spill-demo", type=float, default=0.0,
                help="seconds of video: a passenger drops a coffee, then the swarm detects, bids and mops (fast-forwarded)")
ap.add_argument("--people-shot", action="store_true", help="also save a close-up still of a walking passenger")
ap.add_argument("--fleet-shots", action="store_true", help="close-up still of each SoftBank robot model")
ap.add_argument("--cctv-wall", type=float, default=0.0,
                help="seconds of video: 2x2 station CCTV monitor wall with the Japanese security-camera look")
args = ap.parse_args()
preset = dict(PRESETS[args.preset])
W, H = preset["width"], preset["height"]

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True, "renderer": preset["render_mode"], "width": W, "height": H,
                     "anti_aliasing": 3, "disable_viewport_updates": True})
if args.people == "nvidia":
    from station_swarm.isaac_people import enable_extensions
    enable_extensions()

import carb  # noqa: E402
import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
import omni.usd  # noqa: E402
from PIL import Image, ImageDraw, ImageFont  # noqa: E402
from pxr import UsdGeom  # noqa: E402

from station_swarm import isaac_scene, textures  # noqa: E402
from station_swarm.isaac_scene import look_at_matrix  # noqa: E402
from station_swarm.isaac_view import SwarmView  # noqa: E402
from station_swarm.sim import StationSwarmSim  # noqa: E402

s = carb.settings.get_settings()
s.set("/rtx/post/dlss/execMode", preset["dlss_mode"])
s.set("/rtx/reflections/enabled", preset["reflections"])
s.set("/rtx/translucency/enabled", preset["translucency"])
s.set("/rtx/indirectDiffuse/enabled", preset["indirect_diffuse"])
s.set("/rtx/ambientOcclusion/enabled", preset["ambient_occlusion"])
s.set("/rtx/post/tonemap/op", 4)
s.set("/rtx/post/tonemap/filmIso", preset["film_iso"])
s.set("/rtx/post/tonemap/whitepoint", 6500.0)

tex = textures.generate_all(ROOT / "assets" / "station_textures" / str(preset["texture_res"]), preset["texture_res"])
ctx = omni.usd.get_context()
ctx.new_stage()
for _ in range(3):
    app.update()
stage = ctx.get_stage()
isaac_scene.build_station(stage, preset, tex, exposure=args.exposure)
sim = StationSwarmSim(sim_config_from_preset(args.preset, seed=args.seed, rain=args.rain,
                                             scripted_failures=[(args.warmup * 0.6, "MOP-01", "drive_motor")]))
view = SwarmView(stage, sim, preset, tex)
from station_swarm.isaac_people import setup_people  # noqa: E402

crowd = setup_people(app, stage, sim, args.preset, args.people, log=lambda m: print(m, flush=True))


def sync_all(t):
    if crowd:
        crowd.sync()
    view.sync(t)


print(f"[render] warming up {args.warmup:.0f}s of swarm activity", flush=True)
while sim.t < args.warmup:
    sim.step()
sync_all(0.0)
for _ in range(10):
    app.update()

OUT = ROOT / "results" / "stills" / args.preset
OUT.mkdir(parents=True, exist_ok=True)


def follow_target():
    busy = [r for r in sim.robots if r.cleaning] or [r for r in sim.robots if r.status == "travel"] or sim.robots
    return busy[0]


def place_follow():
    r = follow_target()
    eye = (r.x - math.cos(r.yaw) * 2.6, r.y - math.sin(r.yaw) * 2.6, 1.6)
    tgt = (r.x + math.cos(r.yaw) * 1.5, r.y + math.sin(r.yaw) * 1.5, 0.3)
    UsdGeom.Xformable(stage.GetPrimAtPath("/World/Cameras/Follow")).GetOrderedXformOps()[0].Set(look_at_matrix(eye, tgt))


def to_rgb(data):
    if isinstance(data, dict):
        data = data.get("data", data.get("rgb"))
    arr = np.asarray(data)
    return arr[:, :, :3] if arr.ndim == 3 and arr.shape[-1] == 4 else arr


async def capture():
    rep.orchestrator.set_capture_on_play(False)
    for cam in [c.strip() for c in args.cameras.split(",") if c.strip()]:
        view.set_ceiling(cam != "Overview")
        if cam == "Follow":
            place_follow()
        rp = rep.create.render_product(f"/World/Cameras/{cam}", (W, H))
        ann = rep.annotators.get("rgb")
        ann.attach(rp)
        for _ in range(args.settle):
            await rep.orchestrator.step_async()
        arr = to_rgb(ann.get_data())
        Image.fromarray(arr.astype(np.uint8)).save(OUT / f"{cam}.png")
        print(f"[render] {cam}: mean brightness {arr.mean():.0f} (good range 60-170)", flush=True)
        ann.detach()
        rp.destroy()
    if args.video > 0:
        frames = OUT / f"frames_{args.camera}"
        shutil.rmtree(frames, ignore_errors=True)
        frames.mkdir()
        view.set_ceiling(args.camera != "Overview")
        rp = rep.create.render_product(f"/World/Cameras/{args.camera}", (W, H))
        ann = rep.annotators.get("rgb")
        ann.attach(rp)
        for _ in range(args.settle):
            await rep.orchestrator.step_async()
        n = int(args.video * args.fps)
        for f in range(n):
            target = sim.t + 1.0 / args.fps
            while sim.t < target:
                sim.step()
            sync_all(sim.t)
            if args.camera == "Follow":
                place_follow()
            await rep.orchestrator.step_async()
            Image.fromarray(to_rgb(ann.get_data()).astype(np.uint8)).save(frames / f"{f:05d}.jpg", quality=92)
            if f % (args.fps * 5) == 0:
                print(f"[render] video frame {f}/{n}", flush=True)
        ann.detach()
        rp.destroy()
    if args.people_shot:
        walkers = [p for p in sim.peds if p.dwell <= 0]
        if walkers:
            from station_swarm.navgrid import exact_clearance
            open_ = [q for q in walkers if exact_clearance(q.x, q.y) > 2.5] or walkers
            p = max(open_, key=lambda q: exact_clearance(q.x, q.y))
            c, s_ = math.cos(p.yaw), math.sin(p.yaw)
            eye = (p.x + c * 2.8 - s_ * 1.0, p.y + s_ * 2.8 + c * 1.0, 1.55)  # in front, slightly to the side
            cam = stage.GetPrimAtPath("/World/Cameras/Follow")
            UsdGeom.Xformable(cam).GetOrderedXformOps()[0].Set(look_at_matrix(eye, (p.x, p.y, 1.0)))
            view.set_ceiling(True)
            rp = rep.create.render_product("/World/Cameras/Follow", (W, H))
            ann = rep.annotators.get("rgb"); ann.attach(rp)
            for _ in range(args.settle):
                await rep.orchestrator.step_async()
            Image.fromarray(to_rgb(ann.get_data()).astype(np.uint8)).save(OUT / "People.png")
            print("[render] People close-up saved", flush=True)
            ann.detach(); rp.destroy()
    if args.fleet_shots:
        await fleet_shots()
    if args.cctv_wall > 0:
        await cctv_wall()
    if args.spill_demo > 0:
        await spill_demo()
    await rep.orchestrator.wait_until_complete_async()


async def fleet_shots():
    """Close-up of each robot model, preferring one that is busy cleaning."""
    view.set_ceiling(True)
    seen = set()
    for r in sorted(sim.robots, key=lambda q: (not q.cleaning, q.id)):
        key = r.model or r.role
        if key in seen:
            continue
        seen.add(key)
        h = max(0.6, r.spec.size[2] if r.model else 0.5)
        c, s_ = math.cos(r.yaw), math.sin(r.yaw)
        dist = 1.6 + 1.2 * h
        eye = (r.x + c * dist * 0.75 - s_ * dist * 0.65, r.y + s_ * dist * 0.75 + c * dist * 0.65, 0.5 + 0.9 * h)
        cam = stage.GetPrimAtPath("/World/Cameras/Follow")
        UsdGeom.Xformable(cam).GetOrderedXformOps()[0].Set(look_at_matrix(eye, (r.x, r.y, 0.45 * h)))
        rp = rep.create.render_product("/World/Cameras/Follow", (W, H))
        ann = rep.annotators.get("rgb"); ann.attach(rp)
        for _ in range(args.settle):
            await rep.orchestrator.step_async()
        name = (r.spec.label or key).replace(" ", "_")
        Image.fromarray(to_rgb(ann.get_data()).astype(np.uint8)).save(OUT / f"Robot_{name}.png")
        print(f"[render] robot close-up: {r.name} ({r.spec.label}) {'cleaning' if r.cleaning else r.status}", flush=True)
        ann.detach(); rp.destroy()


async def cctv_wall():
    from station_swarm.cctv import CCTV_LABELS, CCTVLook, monitor_wall
    fps = 12  # typical NVR recording rate
    view.set_ceiling(True)
    cams = [f"CCTV_{k + 1:02d}" for k in range(4)]
    looks = [CCTVLook(640, 360, seed=k) for k in range(4)]
    rps, anns = [], []
    for cname in cams:
        rp = rep.create.render_product(f"/World/Cameras/{cname}", (640, 360))
        ann = rep.annotators.get("rgb"); ann.attach(rp)
        rps.append(rp); anns.append(ann)
    for _ in range(args.settle):
        await rep.orchestrator.step_async()
    frames_dir = OUT / "frames_cctv"
    shutil.rmtree(frames_dir, ignore_errors=True); frames_dir.mkdir()
    n = int(args.cctv_wall * fps)
    for f in range(n):
        target = sim.t + 1.0 / fps
        while sim.t < target:
            sim.step()
        sync_all(sim.t)
        await rep.orchestrator.step_async()
        feeds = [look.apply(to_rgb(a.get_data()), sim.t, *CCTV_LABELS[c]) for look, a, c in zip(looks, anns, cams)]
        Image.fromarray(monitor_wall(feeds)).save(frames_dir / f"{f:05d}.jpg", quality=90)
        if f == n // 2:
            Image.fromarray(feeds[0]).save(OUT / "CCTV_01_look.png")
        if f % (fps * 5) == 0:
            print(f"[render] cctv frame {f}/{n}", flush=True)
    for a in anns:
        a.detach()
    for rp in rps:
        rp.destroy()


def overlay(img, lines, clock):
    d = ImageDraw.Draw(img, "RGBA")
    try:
        f = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", max(14, H // 45))
    except OSError:
        f = ImageFont.load_default()
    d.rectangle((0, H - (len(lines) + 1) * (H // 36) - 10, W, H), fill=(8, 12, 18, 190))
    d.text((14, H - (len(lines) + 1) * (H // 36) - 4), clock, font=f, fill=(255, 210, 90, 255))
    for k, t in enumerate(lines):
        d.text((14, H - (len(lines) - k) * (H // 36) - 6), t, font=f, fill=(235, 240, 245, 255))
    return img


async def spill_demo():
    from station_swarm.navgrid import exact_clearance
    moppers = [r for r in sim.robots if r.role == "mopper" and r.healthy]
    grid = sim.ped_grid

    def score(q):
        c, s_ = math.cos(q.yaw), math.sin(q.yaw)
        # open floor where they are now and along the next 3 m of their walk
        if any(exact_clearance(q.x + c * d, q.y + s_ * d) < 2.2 for d in (0.0, 1.0, 2.0, 3.0)):
            return None
        spot = (q.x + c * 1.6, q.y + s_ * 1.6)
        d = min((math.dist(spot, (m.x, m.y)) for m in moppers), default=15)
        if not 8 <= d <= 25:                       # far enough to watch the mopper drive in
            return None
        return abs(d - 14) + (0 if q.carry == "cup" else 2)

    p = None
    staged = None
    if crowd:
        # film-style staging: choose an open spot with a clear camera angle, then walk a real passenger through it
        best = None
        for gx in range(-30, 31, 2):
            for gy in range(-14, 15, 2):
                if exact_clearance(gx, gy) < 3.0:
                    continue
                d = min((math.dist((gx, gy), (m.x, m.y)) for m in moppers), default=15)
                if not 8 <= d <= 25:
                    continue
                sc = abs(d - 14) + 0.1 * abs(gy + 6)
                if best is None or sc < best[0]:
                    best = (sc, (gx, gy))
        walkers = [q for q in sim.peds if q.external and q.dwell <= 0]
        if best and walkers:
            spot = best[1]
            p = min(walkers, key=lambda q: math.dist((q.x, q.y), spot))

            def line_clear(yaw):
                # the walking line must be open floor and keep away from every robot
                c0, s0 = math.cos(yaw), math.sin(yaw)
                for d in [k * 0.5 for k in range(-7, 11)]:
                    x, y = spot[0] + c0 * d, spot[1] + s0 * d
                    if exact_clearance(x, y) < 0.8 or any(math.dist((x, y), (r.x, r.y)) < 1.4 for r in sim.robots):
                        return False
                return True
            yaw = next((a for a in [0.0, math.pi, math.pi / 2, -math.pi / 2, 0.79, 2.36, -0.79, -2.36] if line_clear(a)),
                       0.0 if spot[0] < 0 else math.pi)
            c0, s0 = math.cos(yaw), math.sin(yaw)
            start = (spot[0] - c0 * 3.5, spot[1] - s0 * 3.5)
            end = (spot[0] + c0 * 5.0, spot[1] + s0 * 5.0)
            crowd.stage_walk(p, start, end, hold_s=12.0)
            staged = spot
    for attempt in range(0 if staged else 40):  # wait (in sim time) for a passenger on a good line
        cands = [(score(q), q) for q in sim.peds if q.dwell <= 0 and q.goals]
        cands = [(sc, q) for sc, q in cands if sc is not None]
        if cands:
            p = min(cands, key=lambda c: c[0])[1]
            break
        for _ in range(5):
            sim.step()
        sync_all(sim.t)
        await rep.orchestrator.step_async()
    if p is None:
        print("[render] no suitable passenger for the spill demo", flush=True)
        return
    c, s_ = math.cos(p.yaw), math.sin(p.yaw)
    spot = staged or (p.x + c * 1.6, p.y + s_ * 1.6)
    eye = None
    for dist in (4.0, 5.0, 3.5, 6.0):
        for side in (1, -1):
            for back in (1.0, 0.0, 2.5):
                e = (spot[0] - side * s_ * dist - c * back, spot[1] + side * c * dist - s_ * back)
                if exact_clearance(*e) > 0.6 and grid.line_free(e, spot, solid=True) and grid.line_free(e, (p.x, p.y), solid=True):
                    eye = (e[0], e[1], 1.6)
                    break
            if eye:
                break
        if eye:
            break
    eye = eye or (spot[0] - s_ * 4.5, spot[1] + c * 4.5, 2.6)
    cam = stage.GetPrimAtPath("/World/Cameras/Follow")
    UsdGeom.Xformable(cam).GetOrderedXformOps()[0].Set(look_at_matrix(eye, (spot[0], spot[1], 0.5)))
    view.set_ceiling(True)
    frames = OUT / "frames_spill"
    shutil.rmtree(frames, ignore_errors=True); frames.mkdir()
    rp = rep.create.render_product("/World/Cameras/Follow", (W, H))
    ann = rep.annotators.get("rgb"); ann.attach(rp)
    for _ in range(args.settle):
        await rep.orchestrator.step_async()
    p.carry = "cup"
    sync_all(sim.t)          # rebuild the passenger holding the cup
    n = int(args.spill_demo * args.fps)  # upper bound on clip length
    spilled_at = None
    m = None
    for f in range(n):
        due = (math.dist((p.x, p.y), spot) < 0.9 or f > 6 * args.fps) if staged else f == int(0.5 * args.fps)
        if spilled_at is None and due:
            m = sim.ped_spill(p, "liquid")
            spilled_at = sim.t
            print(f"[render] spill S{m.id} at t={sim.t:.1f}", flush=True)
        # adaptive playback: real time for the spill, fast while waiting for a robot,
        # near real time while it cleans, then stop shortly after the floor is clean
        if spilled_at is None or sim.t - spilled_at < 3.0:
            speed = 1.0
        elif m.open:
            near = any(r.task == m.id and math.dist((r.x, r.y), (m.x, m.y)) < 5 for r in sim.robots)
            speed = 1.5 if near or m.stage_started else 8.0
        else:
            speed = 1.0
            if sim.t - m.done_t > 2.5:
                print(f"[render] S{m.id} cleaned {m.done_t - spilled_at:.0f}s after the spill", flush=True)
                break
        target = sim.t + speed / args.fps
        while sim.t < target:
            sim.step()
        sync_all(sim.t)
        await rep.orchestrator.step_async()
        img = Image.fromarray(to_rgb(ann.get_data()).astype(np.uint8))
        ev = [f"{e[0]:6.0f}s  {e[1]:8s} {e[2]}" for e in sim.events[-4:]]
        overlay(img, ev, f"sim t = {sim.t:6.1f} s   playback {speed:g}x").save(frames / f"{f:05d}.jpg", quality=92)
        if f % (args.fps * 5) == 0:
            print(f"[render] spill frame {f}/{n}", flush=True)
    ann.detach(); rp.destroy()


future = asyncio.ensure_future(capture())
while not future.done():
    app.update()
future.result()
if args.cctv_wall > 0 and shutil.which("ffmpeg") and (OUT / "frames_cctv").exists():
    subprocess.run(["ffmpeg", "-y", "-hide_banner", "-loglevel", "error", "-framerate", "12",
                    "-i", str(OUT / "frames_cctv" / "%05d.jpg"), "-c:v", "libx264", "-crf", "23",
                    "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(OUT / "station_cctv_wall.mp4")], check=True)
    print(f"[render] video: {OUT / 'station_cctv_wall.mp4'}")
if args.spill_demo > 0 and shutil.which("ffmpeg") and (OUT / "frames_spill").exists():
    subprocess.run(["ffmpeg", "-y", "-hide_banner", "-loglevel", "error", "-framerate", str(args.fps),
                    "-i", str(OUT / "frames_spill" / "%05d.jpg"), "-c:v", "libx264", "-crf", "22",
                    "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(OUT / "station_spill_demo.mp4")], check=True)
    print(f"[render] video: {OUT / 'station_spill_demo.mp4'}")
if args.video > 0 and shutil.which("ffmpeg"):
    mp4 = OUT / f"station_{args.camera}.mp4"
    subprocess.run(["ffmpeg", "-y", "-hide_banner", "-loglevel", "error", "-framerate", str(args.fps),
                    "-i", str(OUT / f"frames_{args.camera}" / "%05d.jpg"), "-c:v", "libx264", "-crf", "20",
                    "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(mp4)], check=True)
    print(f"[render] video: {mp4}")
print(f"[render] stills in {OUT}")
app.close()
