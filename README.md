# Warehouse Cleaning Robot Swarm — Isaac Sim

A lightweight Isaac Sim 6.2 project with two scripted demonstrations: a four-robot warehouse coverage run and a multi-robot mall spill response scene. The mall run below is the newer visual demo.

## Mall spill detection and cleaning demo

Creates a 48 m × 22 m open-ceiling mall concourse with tiled flooring, storefronts, lights, columns, seating, planters, a cafe area, four scrubber robots, 12 low-poly shopper stand-ins, four spills, one overview camera, and four CCTV cameras.

Run it interactively:

```bash
OMNI_KIT_ACCEPT_EULA=YES .venv/bin/python scripts/mall_cleaning_demo.py --duration 60
```

The stage is generated at `assets/mall_cleaning.usd` and opens in Isaac Sim. Use the timeline to review the 60-second run. To build the stage without opening the interactive viewer:

```bash
OMNI_KIT_ACCEPT_EULA=YES .venv/bin/python scripts/mall_cleaning_demo.py --headless --duration 60
```

Render the 60-second overview and 2×2 CCTV dashboard videos (960×540, 12 fps):

```bash
OMNI_KIT_ACCEPT_EULA=YES .venv/bin/python scripts/render_mall_videos.py --duration 60
```

The videos are written to `../../outputs/mall_swarm_overview.mp4` and `../../outputs/mall_cctv_dashboard.mp4` relative to the project workspace. `--duration` accepts 3–120 seconds and `--fps` adjusts the capture rate. Capturing the default duration takes about two minutes on the tested RTX 4060 Laptop GPU, followed by video encoding.

### Mall demo behavior and limits

- A centralized allocator finds the shortest one-to-one robot/spill assignment across the fleet.
- Robots use a time-expanded A* planner on a 0.5 m grid. Fixture footprints are inflated by the robot radius, the planner checks predicted shopper and peer-robot positions, and a wait action lets a robot yield when a route is occupied. Robot motion is kinematic and time-coded, not physics-based.
- Red rings show **simulated ground-truth spill detections**. No image-based or learned dirt detector runs in this demo; the camera feeds visualize the scripted events.
- Shoppers follow deterministic, smooth perimeter loops around the concourse. They are lightweight procedural stand-ins, not motion-capture characters.

The mall cameras render from an open-ceiling layout so the scene remains visible from the overview and CCTV views.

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
