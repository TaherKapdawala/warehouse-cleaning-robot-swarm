"""Photoreal passengers: NVIDIA Isaac Sim 6.2 characters driven by the swarm sim.

Uses the 6.2 behavior system (omni.anim.behavior): every character is a
behavior agent animated by motion matching over NVIDIA's Human Motion Library
(real walk starts/stops, turns and idles). The swarm sim stays in charge of
*where* people go; the agent decides *how* they walk there, and its real
position is written back into the sim so robots yield to the people you see
and spills land where they actually are.

Needs Kit with ``omni.anim.behavior.core`` enabled, a playing timeline, and the
character / motion-library assets from NVIDIA's asset server. A fixed pool of
characters is created at start-up and recycled as passengers come and go.
"""
from __future__ import annotations

import math

import carb
import omni.kit.commands
import omni.usd
from pxr import Gf, Sdf, Usd, UsdGeom

from . import layout as L

CHARACTERS = [
    "F_Business_02/F_Business_02.usd",
    "male_adult_construction_05_new/male_adult_construction_05_new.usd",
    "F_Medical_01/F_Medical_01.usd",
    "male_adult_police_04/male_adult_police_04.usd",
    "female_adult_police_02/female_adult_police_02.usd",
    "M_Medical_01/M_Medical_01.usd",
    "male_adult_construction_01_new/male_adult_construction_01_new.usd",
    "female_adult_police_03_new/female_adult_police_03_new.usd",
    "male_adult_construction_03/male_adult_construction_03.usd",
    "female_adult_police_01_new/female_adult_police_01_new.usd",
]
POOL_SIZE = {"light": 14, "balanced": 28, "ultra": 56}
PARK = (-34.0, -15.2)   # behind the depot wall, out of sight


def enable_extensions():
    from isaacsim.core.utils.extensions import enable_extension
    enable_extension("omni.anim.behavior.core")


class RealisticCrowd:
    def __init__(self, app, stage, sim, preset_name, log=print):
        self.app = app
        self.stage = stage
        self.sim = sim
        self.log = log
        self.size = POOL_SIZE.get(preset_name, 14)
        self.ok = False
        self.slots = []          # dicts: path, skel, agent, ped, target, state
        self.by_ped = {}

    # ------------------------------------------------------------ setup
    def _update(self, n=1):
        for _ in range(n):
            self.app.update()

    def build(self):
        """Bake the navmesh, load the motion library and the character pool (before timeline play)."""
        from isaacsim.storage.native import get_assets_root_path
        import omni.anim.navigation.core as nav
        root = get_assets_root_path()
        if not root:
            self.log("[people] no Isaac asset root configured - using procedural people")
            return False
        people = root + "/Isaac/People"
        st = self.stage
        omni.kit.commands.execute("CreateNavMeshVolumeCommand", parent_prim_path=Sdf.Path("/World"), volume_type=0)
        self._update(3)
        vol = next((p for p in st.GetPrimAtPath("/World").GetChildren() if p.GetName().startswith("NavMeshVolume")), None)
        if vol is None:
            self.log("[people] could not create a navmesh volume")
            return False
        api = UsdGeom.XformCommonAPI(vol)
        api.SetTranslate(Gf.Vec3d(0, 0, 1.2))
        api.SetScale(Gf.Vec3f(L.XMAX - L.XMIN + 1, L.YMAX - L.YMIN + 1, 2.6))
        self._update(3)
        inav = nav.acquire_interface()
        if not inav.start_navmesh_baking_and_wait() or inav.get_navmesh() is None:
            self.log("[people] navmesh bake failed - using procedural people")
            return False
        ctx = omni.usd.get_context()
        UsdGeom.Xform.Define(st, "/World/Crowd")
        omni.kit.commands.execute("CreatePayloadCommand", usd_context=ctx, path_to="/World/Crowd/HumanMotionLibrary",
                                  asset_path=people + "/MotionLibrary/HumanMotionLibrary.usd", prim_path=None,
                                  instanceable=False, select_prim=False)
        self._update(5)
        if not st.GetPrimAtPath("/World/Crowd/HumanMotionLibrary").IsValid():
            self.log("[people] motion library unavailable (offline?) - using procedural people")
            return False
        for k in range(self.size):
            path = f"/World/Crowd/P_{k:02d}"
            omni.kit.commands.execute("CreatePayloadCommand", usd_context=ctx, path_to=path,
                                      asset_path=people + "/Characters/" + CHARACTERS[k % len(CHARACTERS)],
                                      prim_path=None, instanceable=False, select_prim=False)
            self._update(2)
            prim = st.GetPrimAtPath(path)
            skel = next((q for q in Usd.PrimRange(prim) if q.GetTypeName() == "SkelRoot"), None) if prim else None
            if skel is None:
                self.log(f"[people] character {CHARACTERS[k % len(CHARACTERS)]} failed to load")
                continue
            ops = {o.GetOpName(): o for o in UsdGeom.Xformable(prim).GetOrderedXformOps()}
            park = (PARK[0] + 0.9 * (k % 8), PARK[1] + 0.0)
            if "xformOp:translate" in ops:
                ops["xformOp:translate"].Set(Gf.Vec3d(park[0], park[1], 0))
            omni.kit.commands.execute("ApplyBehaviorAgentAPICommand", skelroot_prim_paths=[skel.GetPath()],
                                      motion_library_prim_path=Sdf.Path("/World/Crowd/HumanMotionLibrary"),
                                      motion_library_skeleton_rig="Human")
            # stays visible until its agent exists: the behavior system skips invisible characters
            self.slots.append({"path": path, "skel": str(skel.GetPath()), "agent": None, "ped": None,
                               "target": None, "state": "parked", "park": park})
        self.log(f"[people] {len(self.slots)} NVIDIA characters loaded, navmesh baked")
        return bool(self.slots)

    def attach_agents(self):
        """Call after the timeline is playing: fetch the behavior agents."""
        import omni.anim.behavior.core as bh_core
        bh = bh_core.acquire_interface()
        for _ in range(60):
            missing = [s for s in self.slots if s["agent"] is None]
            if not missing:
                break
            for s in missing:
                s["agent"] = bh.get_agent(s["skel"])
            self._update()
        self.slots = [s for s in self.slots if s["agent"] is not None]
        for s in self.slots:
            self._show(s, False)   # parked spares are hidden until a passenger needs them
        self.ok = bool(self.slots)
        if self.ok:
            self.sim.cfg.pedestrians = min(self.sim.cfg.pedestrians, len(self.slots))
            # people already walking in the sim are trimmed to what the pool can show
            while sum(1 for p in self.sim.peds if not p.gone) > len(self.slots):
                self.sim.peds.pop()
        self.log(f"[people] {len(self.slots)} behavior agents active" if self.ok else "[people] no agents - procedural people")
        return self.ok

    # ------------------------------------------------------------ helpers
    @staticmethod
    def _teleport(agent, x, y, yaw=0.0):
        pos = carb.Float3(x, y, 0.0)
        for args in ((pos,), (pos, carb.Float4(0, 0, math.sin(yaw / 2), math.cos(yaw / 2)))):
            try:
                agent.teleport(*args)
                return True
            except TypeError:
                continue
        return False

    def _show(self, slot, visible):
        prim = self.stage.GetPrimAtPath(slot["path"])
        if prim:
            img = UsdGeom.Imageable(prim)
            img.MakeVisible() if visible else img.MakeInvisible()

    def stage_walk(self, p, start, end, hold_s=8.0):
        """Demo helper: put passenger p at start and walk them to end, ignoring their goals for hold_s."""
        s = self.by_ped.get(p.id)
        if s is None:
            return False
        yaw = math.atan2(end[1] - start[1], end[0] - start[0])
        self._teleport(s["agent"], start[0], start[1], yaw)
        p.x, p.y, p.yaw = start[0], start[1], yaw
        s["agent"].move_to(carb.Float3(end[0], end[1], 0.0))
        s["target"], s["state"] = tuple(end), "walk"
        s["hold_until"] = self.sim.t + hold_s
        return True

    # ------------------------------------------------------------ per frame
    def sync(self):
        if not self.ok:
            return
        sim = self.sim
        live = {p.id: p for p in sim.peds if not p.gone}
        # release characters whose passenger left the station
        for pid in [pid for pid in self.by_ped if pid not in live]:
            s = self.by_ped.pop(pid)
            s["agent"].idle()
            self._teleport(s["agent"], *s["park"])
            self._show(s, False)
            s.update(ped=None, target=None, state="parked")
        free = [s for s in self.slots if s["ped"] is None]
        for p in live.values():
            s = self.by_ped.get(p.id)
            if s is None:
                if not free:
                    continue
                s = free.pop()
                s["ped"] = p.id
                self.by_ped[p.id] = s
                self._teleport(s["agent"], p.x, p.y, p.yaw)
                self._show(s, True)
                s["agent"].set_speed(p.speed)
                s["target"], s["state"] = None, "idle"
                p.external = True
            a = s["agent"]
            # the agent's real position is the passenger's position
            pos = a.get_world_translation()
            if pos is not None:
                nx, ny = float(pos[0]), float(pos[1])
                if math.hypot(nx - p.x, ny - p.y) > 1e-3:
                    p.yaw = math.atan2(ny - p.y, nx - p.x)
                p.x, p.y = nx, ny
            if s.get("hold_until", -1) > sim.t and p.dwell <= 0:
                continue   # staged walk in progress
            if p.dwell > 0:
                if s["state"] != "idle":
                    a.idle()
                    if p.spill_t is not None and sim.t - p.spill_t < 0.5:
                        try:
                            a.look_at(carb.Float3(p.spill_at[0], p.spill_at[1], 0.0))
                        except Exception:
                            pass
                    s["state"], s["target"] = "idle", None
                continue
            if p.goals:
                tx, ty = L.PORTALS[p.goals[0]]
                if s["target"] != (tx, ty) or s["state"] != "walk":
                    a.move_to(carb.Float3(tx, ty, 0.0))
                    s["target"], s["state"] = (tx, ty), "walk"


def setup_people(app, stage, sim, preset_name, mode="nvidia", log=print):
    """Return a running RealisticCrowd, or None to keep the procedural people."""
    import omni.timeline
    if mode != "nvidia":
        return None
    try:
        crowd = RealisticCrowd(app, stage, sim, preset_name, log)
        if not crowd.build():
            return None
        omni.timeline.get_timeline_interface().play()
        for _ in range(10):
            app.update()
        return crowd if crowd.attach_agents() else None
    except Exception as exc:  # assets unreachable, extension missing, ...
        log(f"[people] realistic people unavailable ({exc}) - using procedural people")
        return None
