# Warehouse Cleaning Robot Swarm — Isaac Sim

A lightweight Isaac Sim 6.2 prototype for a four-robot scrubber fleet in a 36 m × 24 m warehouse. The scene has orange pallet racking, cartons, concrete floor joints, yellow aisle markings, overhead lighting, a depot, and an elevated warehouse view. Each robot also has a forward RGB camera prim; choose `--view-camera robot0` to look through the first robot's camera.

## Run

```bash
OMNI_KIT_ACCEPT_EULA=YES .venv/bin/python scripts/cleaning_robot.py --robots 4
```

The GUI opens to the warehouse overview and stays open after the mission completes. Close the Isaac Sim window to exit. To view from the first robot camera:

```bash
OMNI_KIT_ACCEPT_EULA=YES .venv/bin/python scripts/cleaning_robot.py --robots 4 --view-camera robot0
```

Headless run:

```bash
OMNI_KIT_ACCEPT_EULA=YES .venv/bin/python scripts/cleaning_robot.py --headless --robots 4
```

`--robots` accepts 1–8 robots, `--seed` controls repeatable spill placement, and `--max-steps 300` performs a bounded startup run. The generated USD is saved at `assets/cleaning_facility.usd`.

## What the swarm controller does

- **Work split:** partitions the warehouse into vertical tiles, one per robot. Each spill gets a tile owner, reducing duplicate work.
- **Coverage:** each robot sweeps boustrophedon lanes (alternating directions) inside its tile.
- **Obstacle handling:** route generation finds rack footprints intersecting each lane, merges overlapping intervals, and inserts side detours around each rack group.
- **Peer yielding:** a simple deterministic priority rule pauses a higher-index robot when it comes within 0.72 m of a lower-index robot.
- **Dirt decisions:** a tiny four-feature linear RGB rule classifies each synthetic spill patch. Red rings mark detections and disappear when the scrubber reaches them.

This is a centralized, deterministic swarm-behavior prototype, not a distributed consensus algorithm. The RGB camera prim is present and selectable in the viewport, but the current classifier receives synthetic spill RGB values; it does not yet read rendered camera pixels. Robot motion is kinematic, so this is not yet a physics-calibrated or production navigation stack.

## Hardware

Isaac Sim is installed in `.venv`. The host has an RTX 4060 Laptop GPU with 8 GB VRAM and 23 GB RAM, below NVIDIA's usual recommendation. The headless workflow is the most reliable on this host. Keep the environment on the external SSD if you move this project.
