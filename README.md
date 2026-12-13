# Warehouse Cleaning Robot Swarm — Isaac Sim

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
