# Cleaning Robot Swarm — Isaac Sim

## Station concourse swarm (dirt-driven dispatch)

A coordinated swarm of **specialist** cleaning robots in a Japanese station concourse
(橋上駅: fare-gate line, three stairwells to platforms 1–6, kiosk, convenience store,
vending machines, coin lockers, tactile paving, departure boards). Robots go where real
messes are, bid for jobs in task auctions, and cover for broken teammates.

The cleaners are modelled on **SoftBank Robotics' commercial lineup**, sized and paced from the
published spec sheets (simplified shapes, no logos; fields not published are assumed and marked in
`station_swarm/config.py`): **Whiz** (vacuum, 455×474×653 mm, 1.8 km/h), **Vacuum 40** (heavy vacuum,
730×790×900 mm, 720 mm swath, twin side brushes), **Scrubber 50 Pro** (wet scrubber, 700×810×1,070 mm,
460 mm disc brush, 700 mm squeegee) and **Phantas** (compact vacuum/sweep/scrub/mop with zero-distance
edge cleaning, 445×585×619 mm). Scouts and haulers are this project's own concept robots.
Set `SimConfig.softbank = False` for the generic fleet.
[Fleet close-ups](docs/media/station_swarm_v4_softbank_fleet.jpg)

**Realistic cleaning motion:** a robot that reaches a mess drives overlapping straight lanes across it
(boustrophedon, ~85% of its swath apart, at its cleaning speed) and cross-hatches at 90° if more passes
are needed; edge dust is cleaned with passes parallel to the wall. Brushes turn at real speeds only
while cleaning: side brushes ~120 rpm sweeping inward to the inlet, disc scrub brush ~180 rpm.

**Japanese station CCTV:** the four ceiling cameras are post-processed to look like a station NVR
feed: wide-angle barrel distortion and vignetting, flat cool colour, noise and compression, ~12 fps,
and the usual overlay `2026/12/17(木) 08:15:03  CAM-01 / 改札口 Ticket Gates / ● REC`. The live
**CCTV wall** button shows them; `--cctv-wall 20` renders a [monitor-wall video](docs/media/station_swarm_v4_cctv_wall.mp4).

| Role | Does | Notes |
|---|---|---|
| Scout (SCT) | Patrols the stalest, dirtiest areas with a 7 m camera | Fits through 0.6 m fare-gate lanes |
| Vacuum (VAC) | Dust, crumbs; light litter at 40% | Covers edges at 45% |
| Mopper (MOP) | Liquids, mud, sticky footprints | Only robot that can do wet work |
| Edge bot (EDG) | Dust along walls, fences, under benches | Covers open-floor vacuuming at 55% |
| Hauler (HAL) | Litter, full smart bins, **tows broken robots** | Needs the 1.6 m staff passage |

Videos: [SoftBank fleet lane-cleaning a spill](docs/media/station_swarm_v4_softbank_spill.mp4) · [station CCTV wall](docs/media/station_swarm_v4_cctv_wall.mp4) · [photoreal passengers + spill → mop-up](docs/media/station_swarm_v3_realistic_people.mp4) · [overview](docs/media/station_swarm_v1_overview.mp4) · [robot follow-cam](docs/media/station_swarm_v1_follow.mp4) · [spill → detection → auction → mop-up](docs/media/station_swarm_v2_spill_demo.mp4)

Messes come from people: train arrivals send crowds through the gates, shoppers drop
crumbs, drinks spill at vending machines, rain brings mud and umbrella drips, and people who
step in an uncleaned spill track sticky footprints across the hall. Spills are visible events:
a passenger carrying a coffee fumbles, the arm jerks forward, the cup tumbles to the floor
(it becomes litter for a hauler), droplets splash out and the puddle spreads over 1.5 s.
**Passengers are NVIDIA's photoreal Isaac Sim 6.2 characters by default** (`--people nvidia`): each is a
behavior agent animated by motion matching over NVIDIA's Human Motion Library on a baked navmesh.
The swarm sim decides where people go; the agent decides how they walk, and its real position is fed
back so robots yield to the people you see. Pool size: light 14, balanced 28, ultra 56 characters.
The assets download from NVIDIA's asset server on first run; if that fails the run falls back to
the offline procedural people (`--people procedural`): articulated figures (hips, knees, ankles, shoulders, elbows, hands, head) with a
procedural walking gait, varied outfits (suits, coats, skirts, school uniforms, hoodies), hair
styles, bags and backpacks, coffee cups, phones they look down at, and umbrellas in the rain.
Dirt has three texture variants per kind (coffee rings with satellite droplets, juice, mud with
shoe treads, sole-shaped footprints aligned with the walking direction, fibrous dust, wall-edge
dust strips, rice and crumbs with 3D bits) plus 3D litter (PET bottles, crushed cans, coffee
cups, onigiri wrappers, receipts). A dropped bento is a
two-stage job (vacuum, then mop). Detection is not free: scouts, every robot's camera,
four ceiling CCTV cameras and smart bins report messes, with noise and occasional
false alarms that the first robot to arrive cancels.

**Task auctions.** Each second, every healthy robot with the right capability bids its
estimated finish time: backlog + travel time (shared Dijkstra field) + work time ÷ efficiency,
plus battery and tank penalties. Awards go greedily by lowest cost ÷ priority (spills near
crowds rank highest). Unstarted tasks are re-auctioned every 8 s with a 15% incumbent
discount.

**Failures.** Drive motor (needs a tow), brush jam, camera fault, battery cell. Tasks are
re-auctioned instantly; teammates with partial capability cover; a hauler tows immobile
robots to the maintenance bay; idle cleaners are drafted into patrol if scouts go down;
hazards with no capable robot left are escalated to station staff.

### Quality presets (tested with Isaac Sim 6.2.0 on an RTX 4060 Laptop, 8 GB)

| Preset | Renderer | Resolution / DLSS | Fleet | People | Textures | CCTV wall |
|---|---|---|---|---|---|---|
| `light` | RT2 (`RaytracedLighting`), no reflections/GI/AO, 30 fps cap | 1280×720, Performance | 10 | 40 | 1K | — |
| `balanced` | RT2 + reflections, GI, AO | 1600×900, Balanced | 14 | 90 | 2K | 2 feeds |
| `ultra` | `RealTimePathTracing` | 1920×1080, Quality | 18 | 160 | 4K | 4 feeds |

`ultra` also renders on 8 GB for stills, but expect a low frame rate there; it is meant for 16 GB+ GPUs.

```bash
OMNI_KIT_ACCEPT_EULA=YES .venv/bin/python scripts/run_station_swarm.py --preset light
OMNI_KIT_ACCEPT_EULA=YES .venv/bin/python scripts/run_station_swarm.py --preset balanced --rain --fail MOP-01@60:drive_motor
```

The **STATION SWARM OPS** panel shows the fleet, live auction bids and events, and has
buttons to spill coffee, trigger a train, toggle rain, break any robot, change speed (0.5–8×)
and switch cameras (overview cutaway, concourse, gates, robot follow-cam, CCTV). Yellow lines
link each robot to the task it won; floating markers show detected messes (red = waiting for a
bid, cyan = assigned, green = being cleaned). If the image is too dark or bright, pass
`--exposure 0.7` or `--exposure 1.4`.

Other tools:

```bash
# Dirt-driven vs fixed routes, same crowds/weather/failures, no GPU needed
.venv/bin/python scripts/swarm_benchmark.py --minutes 20 --seeds 3 --rain
# Stills (and optional MP4) for pitch decks -> results/stills/<preset>/
OMNI_KIT_ACCEPT_EULA=YES .venv/bin/python scripts/render_station_stills.py --preset ultra --video 30 --camera Follow
# Station CCTV monitor wall (Japanese security-camera look) and close-ups of each robot model
OMNI_KIT_ACCEPT_EULA=YES .venv/bin/python scripts/render_station_stills.py --preset balanced --cctv-wall 20 --fleet-shots
# A passenger spills a coffee; watch detection, auction and mop-up (with event overlay)
OMNI_KIT_ACCEPT_EULA=YES .venv/bin/python scripts/render_station_stills.py --preset balanced --spill-demo 25 --people-shot
# Logic tests (no GPU)
.venv/bin/python -m pytest tests -q
```

Code: `station_swarm/` (`sim.py` swarm logic, `navgrid.py` routing, `layout.py` station,
`config.py` roles and presets, `isaac_scene.py` / `isaac_view.py` USD scene and live sync,
`textures.py` procedural textures and Japanese signage).

**Limits.** Robot motion is kinematic (unicycle model with acceleration and turn limits,
exact-geometry collision checks), not PhysX wheel dynamics. Detection is a probabilistic
sensor model on ground truth, not a trained vision network. People are procedural articulated
figures with a scripted gait, not motion-captured characters. The benchmark numbers come from this model's
assumed mess rates and robot speeds; treat them as directional until calibrated with real
station data.

---

## Earlier demos

A lightweight Isaac Sim 6.2 project with two scripted demonstrations: a four-robot warehouse coverage run and a multi-robot mall spill response scene. The mall run below is the newer visual demo.

## Mall spill detection and cleaning demo

Creates a 48 m × 22 m open-ceiling mall concourse with polished stone tile, layered storefronts, glass fascias, lighting, columns, benches, planters, cafe seating, three scrubber robots, 12 procedural shoppers, three spill events, a cinematic master camera, and exactly two CCTV cameras.

Run it interactively:

```bash
OMNI_KIT_ACCEPT_EULA=YES .venv/bin/python scripts/mall_cleaning_demo.py --duration 60
```

The stage is generated at `assets/mall_cleaning.usd` and opens in Isaac Sim. Use the timeline to review the 60-second run. To build the stage without opening the interactive viewer:

```bash
OMNI_KIT_ACCEPT_EULA=YES .venv/bin/python scripts/mall_cleaning_demo.py --headless --duration 60
```

Render the 60-second master replay with the two-camera CCTV popup sequence, plus a two-feed monitor cut (960×540, 12 fps):

```bash
OMNI_KIT_ACCEPT_EULA=YES .venv/bin/python scripts/render_mall_videos.py --duration 60
```

The videos are written to `../../outputs/mall_swarm_overview.mp4` and `../../outputs/mall_cctv_dashboard.mp4` relative to the project workspace. `--duration` accepts 3–120 seconds and `--fps` adjusts the capture rate. Capturing the default duration takes about two minutes on the tested RTX 4060 Laptop GPU, followed by video encoding.

### Mall demo behavior and limits

- The high-level allocator uses route feasibility, path length, battery estimate, and robot availability. Three authored spill corridors each have a fixed, reviewed robot route.
- Robots follow smooth, densely sampled, preplanned waypoints. There is no low-level path planner or reactive obstacle avoidance; a startup clearance check checks every route sample against the columns, planters, cafe furniture, benches, bins, escalator, and mall bounds. Robot movement is kinematic, not physics-based.
- Red rings show **simulated ground-truth spill detections**. No image-based or learned dirt detector runs in this demo. The two popup CCTV feeds are live renders from the USD cameras; the recorded CCTV popup uses the same rendered camera outputs.
- Shoppers follow deterministic perimeter paths outside the robot-route bands, with varied walking speeds and short periodic pauses. They are lightweight procedural stand-ins, not motion-capture characters.
- In the interactive run, the master mall camera remains the main viewport. The **MALL OPERATIONS** window includes an **OPEN TWO-CAMERA CCTV** button; its movable popup shows CAM 01 Main Corridor and CAM 02 Food Court as live Isaac Sim viewports. Close the popup title bar to dismiss it.

The mall uses an open-ceiling layout, a low camera-side balustrade, warm lighting, and an eye-level perspective so the concourse reads as a space viewed from within the mall.

## Warehouse coverage demo

The warehouse workflow below remains available as a separate demonstration: a 36 m × 24 m warehouse with orange pallet racking, cartons, floor joints, yellow aisle markings, a depot, and a scrubber RGB camera.

## Run

```bash
OMNI_KIT_ACCEPT_EULA=YES .venv/bin/python scripts/cleaning_robot.py --robots 4
```

The GUI opens to the warehouse overview and stays open after the mission completes. Close the Isaac Sim window to exit. A completed mission is recorded to `assets/cleaning_replay.usd`. To watch that run in Isaac Sim, close the first window and start the replay viewer:

```bash
OMNI_KIT_ACCEPT_EULA=YES .venv/bin/python scripts/cleaning_robot.py --replay
```

To view from the first robot camera during a live run:

```bash
OMNI_KIT_ACCEPT_EULA=YES .venv/bin/python scripts/cleaning_robot.py --robots 4 --view-camera robot0
```

Headless run:

```bash
OMNI_KIT_ACCEPT_EULA=YES .venv/bin/python scripts/cleaning_robot.py --headless --robots 4
```

`--robots` accepts 1–8 robots, `--seed` controls repeatable spill placement, and `--max-steps 300` performs a bounded startup run. The generated USD scene is saved at `assets/cleaning_facility.usd`; completed runs are saved at `assets/cleaning_replay.usd` for timeline playback.

## What the swarm controller does

- **Work split:** partitions the warehouse into vertical tiles, one per robot. Each spill gets a tile owner, reducing duplicate work.
- **Coverage:** each robot sweeps boustrophedon lanes (alternating directions) inside its tile.
- **Obstacle handling:** route generation finds rack footprints intersecting each lane, merges overlapping intervals, and inserts side detours around each rack group.
- **Peer yielding:** a simple deterministic priority rule pauses a higher-index robot when it comes within 0.72 m of a lower-index robot.
- **Dirt decisions:** a tiny four-feature linear RGB rule classifies each synthetic spill patch. Red rings mark detections and disappear when the scrubber reaches them.

This is a centralized, deterministic swarm-behavior prototype, not a distributed consensus algorithm. The RGB camera prim is present and selectable in the viewport, but the current classifier receives synthetic spill RGB values; it does not yet read rendered camera pixels. Robot motion is kinematic, so this is not yet a physics-calibrated or production navigation stack.

## Hardware

Isaac Sim is installed in `.venv`. The host has an RTX 4060 Laptop GPU with 8 GB VRAM and 23 GB RAM, below NVIDIA's usual recommendation. The headless workflow is the most reliable on this host. Keep the environment on the external SSD if you move this project.
