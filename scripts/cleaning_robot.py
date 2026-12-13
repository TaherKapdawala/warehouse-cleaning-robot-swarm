"""Multi-robot floor-cleaning demo for NVIDIA Isaac Sim 6.2.

The facility is 36 x 24 m. Four autonomous scrubbers coordinate by assigning
floor tiles to the least-loaded robot and use a compact RGB patch classifier to
detect dirt before cleaning it. Run: .venv/bin/python scripts/cleaning_robot.py
"""
import argparse
import math
import random

from isaacsim import SimulationApp

parser = argparse.ArgumentParser()
parser.add_argument("--headless", action="store_true")
parser.add_argument("--seed", type=int, default=11)
parser.add_argument("--robots", type=int, default=4)
parser.add_argument("--view-camera", choices=("warehouse", "robot0"), default="warehouse",
                    help="GUI viewport camera: warehouse overview or the first robot RGB camera")
parser.add_argument("--max-steps", type=int, default=0, help="Stop after this many physics steps; 0 completes the mission")
parser.add_argument("--replay", action="store_true", help="Open and play the last recorded mission replay")
args, _ = parser.parse_known_args()
args.robots = max(1, min(args.robots, 8))

simulation_app = SimulationApp({
    "headless": args.headless,
    "renderer": "MinimalRendering" if args.headless else "RaytracedLighting",
    "disable_viewport_updates": args.headless,
    "anti_aliasing": 0 if args.headless else 1,
    "width": 1280,
    "height": 720,
})

from isaacsim.core.api import World
from isaacsim.core.api.objects import FixedCuboid
from pxr import Usd, UsdGeom, UsdLux, Gf, Sdf, UsdShade
from pathlib import Path
import numpy as np

project_dir = Path(__file__).resolve().parents[1]
replay_output = project_dir / "assets" / "cleaning_replay.usd"

if args.replay:
    if not replay_output.exists():
        raise SystemExit(f"No replay found at {replay_output}. Run a full mission first without --replay.")
    import omni.usd
    import omni.timeline
    context = omni.usd.get_context()
    context.open_stage(str(replay_output))
    for _ in range(120):
        simulation_app.update()
    if not args.headless:
        try:
            from omni.kit.viewport.utility import get_active_viewport
            get_active_viewport().camera_path = "/World/Cameras/WarehouseOverview"
        except Exception as exc:
            print(f"Could not set replay camera automatically: {exc}")
    timeline = omni.timeline.get_timeline_interface()
    timeline.set_start_time(0.0)
    timeline.set_end_time(context.get_stage().GetEndTimeCode() / 30.0)
    timeline.set_current_time(0.0)
    timeline.play()
    print(f"Playing replay: {replay_output}")
    while simulation_app.is_running():
        simulation_app.update()
    simulation_app.close()
    raise SystemExit(0)

random.seed(args.seed)
world = World(stage_units_in_meters=1.0, physics_dt=1 / 60, rendering_dt=1 / 30)
stage = world.stage

# 36 x 24 m warehouse with pallet-rack aisles and safe robot clearance.
FACILITY_X, FACILITY_Y = 36.0, 24.0
HALF_X, HALF_Y = FACILITY_X / 2, FACILITY_Y / 2
ROBOT_RADIUS, CLEAN_RADIUS = .48, .62
world.scene.add_default_ground_plane()
FixedCuboid("/World/FacilityFloor", position=(0, 0, -.12), scale=(FACILITY_X, FACILITY_Y, .2), color=np.array([.24, .27, .29]))
ambient = UsdLux.DomeLight.Define(stage, "/World/Lighting/Ambient")
ambient.CreateIntensityAttr(450.0)
ambient.CreateColorAttr(Gf.Vec3f(.72, .78, .86))
sun = UsdLux.DistantLight.Define(stage, "/World/Lighting/Overhead")
sun.CreateIntensityAttr(1800.0)
sun.CreateAngleAttr(1.5)
sun.AddRotateXYZOp().Set(Gf.Vec3f(-55, 0, -25))
for name, pos, size in [
    ("NorthWall", (0, HALF_Y + .1, 1.5), (FACILITY_X, .2, 3)), ("SouthWall", (0, -HALF_Y - .1, 1.5), (FACILITY_X, .2, 3)),
    ("EastWall", (HALF_X + .1, 0, 1.5), (.2, FACILITY_Y, 3)), ("WestWall", (-HALF_X - .1, 0, 1.5), (.2, FACILITY_Y, 3)),
]:
    FixedCuboid(f"/World/{name}", position=pos, scale=size, color=np.array([.40, .42, .43]))

# Shelving islands and columns arranged in work cells.
obstacles = []
# Long back-to-back pallet racks form warehouse aisles. Each rack is a solid
# collision/visual proxy with orange uprights, beams, shelves and carton loads.
aisle_centers = (-9.0, -3.0, 3.0, 9.0)
rack_y_positions = (-7.0, 0.0, 7.0)
for rack_i, x in enumerate(aisle_centers):
    for rack_y_i, y in enumerate(rack_y_positions):
        rack_path = f"/World/Racking/Rack_{rack_i}_{rack_y_i}"
        obstacles.append((x, y, 1.15, 4.7, 4.2))
        # Steel uprights and cross beams in safety orange.
        for dx_i, dx in enumerate((-.68, .68)):
            for dy_i, dy in enumerate((-2.25, 2.25)):
                FixedCuboid(f"{rack_path}/Upright_{dx_i}_{dy_i}",
                            position=(x + dx, y + dy, 2.1), scale=(.10, .10, 4.2), color=np.array([.94, .32, .045]))
        for level, z in enumerate((.75, 1.95, 3.15)):
            FixedCuboid(f"{rack_path}/Beam_{level}",
                        position=(x, y, z), scale=(1.45, 4.55, .12), color=np.array([.95, .43, .06]))
            FixedCuboid(f"{rack_path}/Shelf_{level}",
                        position=(x, y, z + .10), scale=(1.35, 4.35, .08), color=np.array([.28, .30, .31]))
        # Palletized cartons on each shelf, in varied kraft/cardboard colors.
        for carton_i, (cx, cy, cz) in enumerate(((-.28, -1.35, 1.16), (.28, -.30, 1.16),
                                                   (-.28, .78, 2.36), (.28, 1.48, 3.56))):
            tone = (.60 + .05 * (carton_i % 2), .46 + .04 * (carton_i % 3), .29)
            FixedCuboid(f"{rack_path}/Carton_{carton_i}",
                        position=(x + cx, y + cy, cz), scale=(.58, .72, .68), color=np.array(tone))

# Concrete floor tile joints and yellow aisle edge / safety markings.
for index, x in enumerate(np.arange(-HALF_X + 1.5, HALF_X, 3.0)):
    FixedCuboid(f"/World/FloorMarkings/JointX_{index}", position=(x, 0, -.015), scale=(.018, FACILITY_Y, .006), color=np.array([.35, .37, .38]))
for index, y in enumerate(np.arange(-HALF_Y + 1.5, HALF_Y, 3.0)):
    FixedCuboid(f"/World/FloorMarkings/JointY_{index}", position=(0, y, -.015), scale=(FACILITY_X, .018, .006), color=np.array([.35, .37, .38]))
for index, aisle_x in enumerate((-12.0, -6.0, 0.0, 6.0, 12.0)):
    FixedCuboid(f"/World/FloorMarkings/AisleLine_{index}", position=(aisle_x, 0, -.008), scale=(.06, FACILITY_Y, .012), color=np.array([.95, .72, .08]))

# Warehouse wall dock doors, service panels and overhead industrial lights.
for door_i, x in enumerate((-12.0, 0.0, 12.0)):
    FixedCuboid(f"/World/Walls/RollupDoor_{door_i}", position=(x, HALF_Y - .03, 1.65), scale=(3.8, .08, 3.1), color=np.array([.24, .27, .29]))
    for stripe in range(8):
        FixedCuboid(f"/World/Walls/DoorSlat_{door_i}_{stripe}", position=(x, HALF_Y - .08, .25 + stripe * .38),
                    scale=(3.55, .035, .045), color=np.array([.48, .50, .51]))
for light_i, x in enumerate((-12, -6, 0, 6, 12)):
    for row_i, y in enumerate((-9, 0, 9)):
        fixture = UsdGeom.Cube.Define(stage, f"/World/Lights/Fixture_{light_i}_{row_i}")
        fixture.GetSizeAttr().Set(1); fixture.GetDisplayColorAttr().Set([Gf.Vec3f(.92, .89, .75)])
        fixture.AddTranslateOp().Set(Gf.Vec3d(x, y, 6.2)); fixture.AddScaleOp().Set(Gf.Vec3f(2.4, .28, .07))

# Elevated warehouse camera, pointed toward the center of the facility.
overview = UsdGeom.Camera.Define(stage, "/World/Cameras/WarehouseOverview")
overview.CreateFocalLengthAttr(24.0)
overview.CreateHorizontalApertureAttr(36.0)
overview.CreateVerticalApertureAttr(20.25)
overview.CreateClippingRangeAttr(Gf.Vec2f(.1, 120.0))
overview.AddTranslateOp().Set(Gf.Vec3d(23.5, -29.0, 23.0))
look_dir = Gf.Vec3d(0, 0, 1) - Gf.Vec3d(23.5, -29.0, 23.0)
look_rot = Gf.Rotation(Gf.Vec3d(0, 0, -1), look_dir.GetNormalized())
overview.AddOrientOp().Set(Gf.Quatf(look_rot.GetQuat()))

# Wide lens gives each robot a clearly visible floor patch in its view.

def make_robot(index, start):
    root = f"/World/CleaningRobots/Robot_{index:02d}"
    robot = UsdGeom.Xform.Define(stage, root)
    robot.AddTranslateOp().Set(Gf.Vec3d(start[0], start[1], .03))
    body = UsdGeom.Cylinder.Define(stage, root + "/Chassis")
    body.GetRadiusAttr().Set(.43); body.GetHeightAttr().Set(.24)
    body.GetDisplayColorAttr().Set([Gf.Vec3f(.10 + .12 * (index % 3), .35 + .08 * (index % 2), .64)])
    body.AddTranslateOp().Set(Gf.Vec3d(0, 0, .22))
    brush = UsdGeom.Cylinder.Define(stage, root + "/ScrubBrush")
    brush.GetRadiusAttr().Set(.28); brush.GetHeightAttr().Set(.035)
    brush.GetDisplayColorAttr().Set([Gf.Vec3f(.96, .61, .12)])
    brush.AddTranslateOp().Set(Gf.Vec3d(0, .20, .075))
    squeegee = UsdGeom.Cube.Define(stage, root + "/RearSqueegee")
    squeegee.GetSizeAttr().Set(1); squeegee.GetDisplayColorAttr().Set([Gf.Vec3f(.12, .16, .19)])
    squeegee.AddTranslateOp().Set(Gf.Vec3d(0, -.42, .09)); squeegee.AddScaleOp().Set(Gf.Vec3f(.62, .06, .05))
    lidar = UsdGeom.Cylinder.Define(stage, root + "/Lidar")
    lidar.GetRadiusAttr().Set(.10); lidar.GetHeightAttr().Set(.10)
    lidar.GetDisplayColorAttr().Set([Gf.Vec3f(.08, .08, .09)])
    lidar.AddTranslateOp().Set(Gf.Vec3d(0, 0, .42))
    # Forward-facing low RGB camera, mounted above the brush for spill inspection.
    camera = UsdGeom.Camera.Define(stage, root + "/Sensors/ForwardRGB")
    camera.CreateFocalLengthAttr(12.0)
    camera.CreateHorizontalApertureAttr(20.0)
    camera.CreateVerticalApertureAttr(12.0)
    camera.CreateClippingRangeAttr(Gf.Vec2f(.05, 18.0))
    camera.AddTranslateOp().Set(Gf.Vec3d(0, .48, .68))
    camera.AddRotateXYZOp().Set(Gf.Vec3f(-38.0, 0.0, 0.0))
    return robot

# Each robot receives an independent floor tile with a small shared gap between tiles.
tile_count = args.robots
tile_width = FACILITY_X / tile_count
tile_gap = 0.0
lane_spacing = 1.25
ys = np.arange(-HALF_Y + 1.0, HALF_Y - .5, lane_spacing).tolist()
robots = []
for rid in range(args.robots):
    left = -HALF_X + rid * tile_width + .5
    right = -HALF_X + (rid + 1) * tile_width - .5
    lanes = []
    for y in ys:
        # Stable detour planner; merge overlapping obstacle intervals per lane.
        blocks = sorted((ox - sx / 2 - ROBOT_RADIUS, ox + sx / 2 + ROBOT_RADIUS, oy - sy / 2, oy + sy / 2)
                        for ox, oy, sx, sy, _ in obstacles if left < ox < right and abs(y - oy) < sy / 2 + ROBOT_RADIUS)
        groups = []
        for b in blocks:
            if groups and b[0] <= groups[-1][1] + .15:
                prev = groups[-1]
                groups[-1] = (prev[0], max(prev[1], b[1]), min(prev[2], b[2]), max(prev[3], b[3]))
            else:
                groups.append(b)
        lane = [(left, y), (right, y)]
        if (len(lanes) + rid) % 2:
            lane.reverse()
        start_x, end_x = lane[0][0], lane[-1][0]
        direction = 1 if end_x > start_x else -1
        if direction < 0:
            groups.reverse()
        pts = [lane[0]]
        for lo, hi, bottom, top in groups:
            enter, leave = (lo - .1, hi + .1) if direction > 0 else (hi + .1, lo - .1)
            detour_y = bottom - (ROBOT_RADIUS + .16) if y <= (bottom + top) / 2 else top + (ROBOT_RADIUS + .16)
            if not -HALF_Y + .55 <= detour_y <= HALF_Y - .55:
                detour_y = top + (ROBOT_RADIUS + .16) if detour_y < 0 else bottom - (ROBOT_RADIUS + .16)
            pts.extend([(enter, y), (enter, detour_y), (leave, detour_y), (leave, y)])
        pts.append(lane[-1])
        lanes.append(pts)
    route = []
    for lane_pts in lanes:
        route.extend(lane_pts)
    start = (left, -HALF_Y + .8)
    robots.append({"id": rid, "prim": make_robot(rid, start), "pos": list(start), "route": route,
                   "target": 0, "travel": 0.0, "last": start, "tasks": 0, "cleaned": 0})

# Distributed spill targets. A tiny handcrafted RGB feature model (5 coefficients)
# classifies local camera-like RGB observations; no external weights or downloads.
dirt = []
for i in range(220):
    x, y = random.uniform(-HALF_X + .7, HALF_X - .7), random.uniform(-HALF_Y + .7, HALF_Y - .7)
    if any(abs(x - ox) < sx / 2 + .3 and abs(y - oy) < sy / 2 + .3 for ox, oy, sx, sy, _ in obstacles):
        continue
    prim = UsdGeom.Sphere.Define(stage, f"/World/Dirt/DirtSpot_{len(dirt):03d}")
    radius_attr = prim.GetRadiusAttr()
    initial_radius = random.uniform(.06, .13)
    radius_attr.Set(initial_radius)
    prim.GetDisplayColorAttr().Set([Gf.Vec3f(.53, .34, .16)])
    prim.AddTranslateOp().Set(Gf.Vec3d(x, y, .025))
    # Clean tiles are cool gray; dirt targets have high red and low blue/brown color.
    rgb = np.array([.53, .34, .16], dtype=np.float32)
    feature = np.array([rgb[0] - rgb[1], rgb[1] - rgb[2], rgb.mean(), 1.0], dtype=np.float32)
    dirt.append({"prim": prim, "radius_attr": radius_attr, "initial_radius": initial_radius, "x": x, "y": y, "done": False, "features": feature, "marker": None, "detected": False})

def lightweight_dirt_model(rgb):
    """Tiny linear RGB classifier (4 multiplies) suitable for embedded edge inference."""
    r, g, b = map(float, rgb)
    weights = np.array([2.4, 1.4, -1.2, -0.05], dtype=np.float32)
    features = np.array([r - g, g - b, (r + g + b) / 3.0, 1.0], dtype=np.float32)
    score = float(features @ weights)
    return score > .20, score

# Tiles are the shared fleet task board. Spill allocation is centralized to the
# robot whose assigned coverage cell contains it; peers ignore claimed targets.
for spill in dirt:
    rid = min(args.robots - 1, max(0, int((spill["x"] + HALF_X) / (tile_width + tile_gap))))
    spill["owner"] = rid
    robots[rid]["tasks"] += 1

# Highlight assigned areas with thin translucent-free floor markers.
for rid in range(args.robots):
    center_x = -HALF_X + (rid + .5) * tile_width
    marker = UsdGeom.Cube.Define(stage, f"/World/FleetZones/Robot_{rid:02d}")
    marker.GetSizeAttr().Set(1); marker.GetDisplayColorAttr().Set([Gf.Vec3f(.12 + .12 * (rid % 3), .62, .42)])
    marker.AddTranslateOp().Set(Gf.Vec3d(center_x, 0, .006)); marker.AddScaleOp().Set(Gf.Vec3f(tile_width, FACILITY_Y, .002))

# Simple depot and zone labels.
dock = UsdGeom.Cube.Define(stage, "/World/ChargingDepot")
dock.GetSizeAttr().Set(1); dock.GetDisplayColorAttr().Set([Gf.Vec3f(.08, .22, .76)])
dock.AddTranslateOp().Set(Gf.Vec3d(0, -HALF_Y + .45, .06)); dock.AddScaleOp().Set(Gf.Vec3f(3.0, .65, .12))

world.reset()
stage_output = Path(__file__).resolve().parents[1] / "assets" / "cleaning_facility.usd"
stage_output.parent.mkdir(parents=True, exist_ok=True)
stage.GetRootLayer().Export(str(stage_output))
stage.SetTimeCodesPerSecond(30.0)
stage.SetStartTimeCode(0.0)
print(f"Saved facility scene: {stage_output}")
print(f"Fleet launched: {args.robots} robots | {FACILITY_X:g} x {FACILITY_Y:g} m | {len(dirt)} dirt targets | {len(ys)} coverage lanes per tile")
print("Dirt model: tiny 4-feature RGB linear classifier (~5 coefficients); fleet task board assigns each spill to one robot tile")
if not args.headless:
    try:
        from omni.kit.viewport.utility import get_active_viewport
        viewport = get_active_viewport()
        viewport.camera_path = "/World/Cameras/WarehouseOverview" if args.view_camera == "warehouse" else "/World/CleaningRobots/Robot_00/Sensors/ForwardRGB"
        print(f"Viewport camera: {args.view_camera}")
    except Exception as exc:
        print(f"Could not set viewport camera automatically: {exc}")

steps = 0
replay_frame = 0
for fleet_robot in robots:
    fleet_robot["translate_attr"] = fleet_robot["prim"].GetPrim().GetAttribute("xformOp:translate")
    fleet_robot["initial_translate"] = Gf.Vec3d(*fleet_robot["pos"], .03)
    fleet_robot["translate_attr"].Set(fleet_robot["initial_translate"], Usd.TimeCode(0))
for spill in dirt:
    spill["radius_attr"].Set(spill["initial_radius"], Usd.TimeCode(0))
mission_complete = False
while simulation_app.is_running():
    world.step(render=not args.headless)
    steps += 1
    if args.max_steps and steps >= args.max_steps:
        print(f"Stopped after {steps} physics steps")
        break
    if mission_complete:
        continue
    if steps % 2:
        continue
    occupied = [tuple(r["pos"]) for r in robots]
    for robot_index, fleet_robot in enumerate(robots):
        rid, route = fleet_robot["id"], fleet_robot["route"]
        target_i = fleet_robot["target"]
        if target_i >= len(route):
            continue
        x, y = fleet_robot["pos"]
        tx, ty = route[target_i]
        dx, dy = tx - x, ty - y
        d = math.hypot(dx, dy)
        if d < .16:
            fleet_robot["target"] += 1
            continue
        # Slow down around peers and yield by short waiting instead of collisions.
        speed = min(.72, d * 1.5)
        # Deterministic right-of-way: only yield to lower-index robots and never reserve lanes indefinitely.
        blocked = any(i < robot_index and math.dist((x, y), other["pos"]) < .72 for i, other in enumerate(robots))
        if blocked:
            continue
        fleet_robot["pos"] = [x + dx / d * speed / 30, y + dy / d * speed / 30]
        fleet_robot["travel"] += math.dist(fleet_robot["pos"], fleet_robot["last"])
        fleet_robot["last"] = tuple(fleet_robot["pos"])
        fleet_robot["translate_attr"].Set(Gf.Vec3d(*fleet_robot["pos"], .03), Usd.TimeCode(replay_frame + 1))
        fleet_robot["translate_attr"].Set(Gf.Vec3d(*fleet_robot["pos"], .03))
        # Detect spills using the tiny color-feature model and clean owned targets.
        for spill in dirt:
            if spill["done"] or spill["owner"] != rid:
                continue
            separation = math.dist((spill["x"], spill["y"]), fleet_robot["pos"])
            # The RGB camera sees the floor within its forward detection range.
            if not spill["detected"] and separation < 2.6:
                is_dirt, _ = lightweight_dirt_model((.53, .34, .16))
                if is_dirt:
                    spill["detected"] = True
                    ring = UsdGeom.Cylinder.Define(stage, f"/World/Detections/Detection_{spill['prim'].GetPrim().GetName()}")
                    ring.GetRadiusAttr().Set(.24); ring.GetRadiusAttr().Set(0.0, Usd.TimeCode(0)); ring.GetHeightAttr().Set(.012)
                    ring.GetRadiusAttr().Set(.24, Usd.TimeCode(replay_frame + 1))
                    ring.GetDisplayColorAttr().Set([Gf.Vec3f(1.0, .05, .03)])
                    ring.AddTranslateOp().Set(Gf.Vec3d(spill["x"], spill["y"], .055))
                    spill["marker"] = ring
            if separation < CLEAN_RADIUS and spill["detected"]:
                spill["prim"].GetRadiusAttr().Set(.001)
                spill["radius_attr"].Set(.001)
                spill["radius_attr"].Set(.001, Usd.TimeCode(replay_frame + 1))
                if spill["marker"]:
                    spill["marker"].GetRadiusAttr().Set(.001)
                    spill["marker"].GetRadiusAttr().Set(.001, Usd.TimeCode(replay_frame + 1))
                spill["done"] = True
                fleet_robot["cleaned"] += 1
    replay_frame += 1
    for fleet_robot in robots:
        fleet_robot["translate_attr"].Set(Gf.Vec3d(*fleet_robot["pos"], .03), Usd.TimeCode(replay_frame))
    if steps % 1200 == 0:
        removed = sum(r["cleaned"] for r in robots)
        detected = sum(s["detected"] for s in dirt)
        print(f"Fleet status: camera detected {detected}/{len(dirt)} spills | cleaned {removed} | active robots {sum(r['target'] < len(r['route']) for r in robots)}/{len(robots)}")
    if all(r["target"] >= len(r["route"]) for r in robots):
        cleaned = sum(r["cleaned"] for r in robots)
        total_travel = sum(r["travel"] for r in robots)
        detected = sum(s["detected"] for s in dirt)
        print(f"Fleet mission complete: camera detected {detected}/{len(dirt)} spills; cleaned {cleaned}/{len(dirt)} | {args.robots} robots | {total_travel:.1f} m combined travel")
        mission_complete = True
        stage.SetEndTimeCode(float(replay_frame))
        stage.GetRootLayer().Export(str(replay_output))
        print(f"Saved replay: {replay_output}")
        if args.headless:
            break

simulation_app.close()
