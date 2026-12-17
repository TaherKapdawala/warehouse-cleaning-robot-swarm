"""Mirror the swarm simulation onto USD prims every frame (pure pxr).

Robots get role-specific bodies (scout mast camera, vacuum side brushes,
mopper squeegee and tank, D-shaped edge bot with an extended brush arm,
hauler with cargo bin and amber beacon). People are articulated low-poly
figures with swinging legs. Messes are decals with wet clear-coat for
liquids, or small 3D litter. Assignment lines show who won which auction.
"""
from __future__ import annotations

import math

from pxr import Gf, Sdf, Usd, UsdGeom, Vt

from pathlib import Path

from . import dirt
from .humans import HumanFactory
from .isaac_scene import _clean, bind, box, cyl, material, quad, sphere
from .layout import BINS

WET = ("liquid", "food_spill", "mud", "footprints")
GROW_S = 1.5   # seconds a fresh spill takes to spread to full size

def _xf(stage, path):
    return UsdGeom.Xform.Define(stage, _clean(path))


STATUS_COLORS = {
    "idle": (0.4, 0.4, 0.45), "staging": (0.4, 0.6, 1.0), "patrol": (0.2, 0.6, 1.0), "travel": (0.1, 0.8, 1.0),
    "cleaning": (0.1, 1.0, 0.3), "to_charge": (1.0, 0.8, 0.1), "charging": (1.0, 0.8, 0.1), "service": (0.8, 0.5, 1.0),
    "to_tow": (1.0, 0.55, 0.0), "towing": (1.0, 0.55, 0.0), "route": (0.1, 0.8, 1.0),
    "failed": (1.0, 0.05, 0.05), "repair": (1.0, 0.3, 0.6),
}


class SwarmView:
    def __init__(self, stage, sim, preset, tex):
        self.stage = stage
        self.sim = sim
        self.preset = preset
        self.detail = preset["people_detail"]
        self.show_lines = True
        UsdGeom.Xform.Define(stage, "/World/Swarm")
        UsdGeom.Xform.Define(stage, "/World/Swarm/Robots")
        UsdGeom.Xform.Define(stage, "/World/Swarm/People")
        UsdGeom.Xform.Define(stage, "/World/Swarm/Messes")
        self._status_mats = {k: material(stage, f"Status_{k}", c, emissive=tuple(v * 6 for v in c)) for k, c in STATUS_COLORS.items()}
        dirt_tex = dirt.generate(Path(tex["terrazzo_albedo"]).parent / "dirt", preset["texture_res"])
        self._mess_mats = {}
        for (kind, v), path in dirt_tex.items():
            wet = kind in WET
            self._mess_mats[(kind, v)] = material(stage, f"Mess_{kind}_{v}", tex=path, rough=0.03 if wet else 0.9,
                                                  opacity_from_tex=True, clearcoat=1.0 if wet else 0.0)
        self.humans = HumanFactory(stage, self.detail)
        from .robots3d import SoftBankModels
        self.softbank = SoftBankModels(stage)
        self.litter = dirt.LitterFactory(stage)
        self.fx = {}
        self._fx_seen = {}
        self._m = {
            "white": material(stage, "RobotWhite", (0.92, 0.93, 0.94), rough=0.25),
            "black": material(stage, "RobotBlack", (0.04, 0.04, 0.05), rough=0.4),
            "rubber": material(stage, "Rubber", (0.03, 0.03, 0.03), rough=0.8),
            "lens": material(stage, "Lens", (0.02, 0.02, 0.05), rough=0.02, metal=0.5),
            "brush": material(stage, "BrushBristle", (0.15, 0.15, 0.17), rough=0.9),
            "tank": material(stage, "CleanWaterTank", (0.4, 0.7, 0.95), rough=0.05, opacity=0.5),
            "beacon_amber": material(stage, "BeaconAmber", (1.0, 0.6, 0.0), emissive=(8.0, 4.0, 0.0)),
            "beacon_red": material(stage, "BeaconRed", (1.0, 0.0, 0.0), emissive=(12.0, 0.2, 0.2)),
            "pet": material(stage, "PetBottle", (0.75, 0.9, 0.95), rough=0.05, opacity=0.55),
            "can": material(stage, "AluminiumCan", (0.75, 0.1, 0.1), rough=0.25, metal=0.9),
            "paper": material(stage, "Paper", (0.92, 0.9, 0.85), rough=0.9),
            "bag": material(stage, "TrashBag", (0.08, 0.08, 0.09), rough=0.35),
        }
        self._role_mats = {}
        for role, spec_color in (("scout", (0.95, 0.95, 0.97)), ("vacuum", (0.10, 0.45, 0.85)), ("mopper", (0.05, 0.62, 0.62)),
                                 ("edge", (0.98, 0.62, 0.08)), ("hauler", (0.30, 0.32, 0.36))):
            self._role_mats[role] = material(stage, f"Body_{role}", spec_color, rough=0.3, metal=0.1)
        self.robots = {}
        for r in sim.robots:
            self.robots[r.id] = self._make_robot(r)
        self.people = {}
        self.messes = {}
        self._mess_gone = {}
        self._lines = UsdGeom.BasisCurves.Define(stage, "/World/Swarm/Assignments")
        self._lines.GetTypeAttr().Set("linear")
        self._lines.GetWrapAttr().Set("nonperiodic")
        # author valid thin geometry up front; otherwise Hydra defaults curve width to 1 m
        self._lines.GetPointsAttr().Set(Vt.Vec3fArray([Gf.Vec3f(0, 0, -1), Gf.Vec3f(0, 0.01, -1)]))
        self._lines.GetCurveVertexCountsAttr().Set([2])
        self._lines.GetWidthsAttr().Set(Vt.FloatArray([0.035, 0.035]))
        self._lines.SetWidthsInterpolation(UsdGeom.Tokens.vertex)
        self._lines.GetPrim().GetAttribute("visibility").Set("invisible")
        self._line_mat = material(stage, "AssignmentLine", (1.0, 0.85, 0.1), emissive=(3.0, 2.4, 0.2))
        bind(self._lines, self._line_mat)
        self._bin_bags = {}
        for i, (bx, by) in enumerate(BINS):
            bag = sphere(stage, f"/World/Swarm/BinBags/Bag_{i}", (bx, by, 1.08), 0.28, self._m["bag"], scale=(1.6, 0.55, 0.6))
            bag.GetPrim().GetAttribute("visibility").Set("invisible")
            self._bin_bags[i] = bag

    # ------------------------------------------------------------- robots
    def _make_robot(self, r):
        st = self.stage
        root = f"/World/Swarm/Robots/{_clean(r.name)}"
        x = _xf(st, root)
        t_op = x.AddTranslateOp()
        rz_op = x.AddRotateZOp()
        body = self._role_mats[r.role]
        m = self._m
        spin = []
        if r.model:
            parts = self.softbank.build(root, r.model)
            spin, lamp_z = parts["spin"], parts["lamp_z"]
        elif r.role == "scout":
            cyl(st, root + "/Base", (0, 0, 0.1), 0.22, 0.16, body)
            cyl(st, root + "/Bumper", (0, 0, 0.05), 0.225, 0.05, m["rubber"])
            cyl(st, root + "/Mast", (0, 0, 0.55), 0.025, 0.8, m["black"])
            box(st, root + "/CamHead", (0.03, 0, 0.98), (0.12, 0.2, 0.09), body)
            sphere(st, root + "/LensL", (0.095, 0.05, 0.98), 0.022, m["lens"])
            sphere(st, root + "/LensR", (0.095, -0.05, 0.98), 0.022, m["lens"])
            cyl(st, root + "/Lidar", (0, 0, 0.22), 0.07, 0.07, m["black"])
            lamp_z = 0.19
        elif r.role == "vacuum":
            cyl(st, root + "/Body", (0, 0, 0.17), 0.36, 0.26, body)
            cyl(st, root + "/Lid", (0, 0, 0.31), 0.33, 0.03, m["white"])
            cyl(st, root + "/Bumper", (0, 0, 0.09), 0.365, 0.1, m["rubber"])
            for side in (-1, 1):
                b = _xf(st, f"{root}/SideBrush_{side}")
                b.AddTranslateOp().Set(Gf.Vec3d(0.26, side * 0.22, 0.02))
                op = b.AddRotateZOp()
                for k in range(3):
                    box(st, f"{root}/SideBrush_{side}/Arm_{k}", (0, 0, 0), (0.18, 0.012, 0.01), m["brush"], rot_z=k * 60)
                spin.append((op, -120.0 * side))
            cyl(st, root + "/Lidar", (0.0, 0, 0.36), 0.06, 0.06, m["black"])
            lamp_z = 0.34
        elif r.role == "mopper":
            box(st, root + "/Body", (0, 0, 0.25), (0.78, 0.66, 0.38), body)
            box(st, root + "/Top", (0, 0, 0.45), (0.7, 0.58, 0.03), m["white"])
            box(st, root + "/Tank", (-0.12, 0, 0.55), (0.34, 0.48, 0.18), m["tank"])
            box(st, root + "/Squeegee", (-0.42, 0, 0.04), (0.08, 0.8, 0.05), m["rubber"])
            pad = _xf(st, root + "/Pad")
            pad.AddTranslateOp().Set(Gf.Vec3d(0.18, 0, 0.03))
            op = pad.AddRotateZOp()
            cyl(st, root + "/Pad/Disc", (0, 0, 0), 0.26, 0.04, m["brush"])
            box(st, root + "/Pad/Mark", (0.12, 0, 0.022), (0.2, 0.03, 0.005), m["white"])
            spin.append((op, 180.0))
            lamp_z = 0.5
        elif r.role == "edge":
            cyl(st, root + "/Body", (0, 0, 0.12), 0.24, 0.18, body)
            box(st, root + "/Front", (0.14, 0, 0.12), (0.2, 0.47, 0.18), body)
            arm = _xf(st, root + "/Arm")
            arm.AddTranslateOp().Set(Gf.Vec3d(0.24, 0.26, 0.03))
            box(st, root + "/Arm/Beam", (-0.06, -0.06, 0.04), (0.16, 0.03, 0.02), m["black"])
            b = _xf(st, root + "/Arm/Brush")
            op = b.AddRotateZOp()
            for k in range(4):
                box(st, f"{root}/Arm/Brush/Bristle_{k}", (0, 0, 0), (0.22, 0.012, 0.01), m["brush"], rot_z=k * 45)
            spin.append((op, 150.0))
            lamp_z = 0.23
        else:  # hauler
            box(st, root + "/Chassis", (0, 0, 0.22), (1.0, 0.72, 0.3), body)
            box(st, root + "/Bin", (-0.08, 0, 0.55), (0.72, 0.64, 0.38), m["black"])
            box(st, root + "/Hitch", (-0.56, 0, 0.2), (0.14, 0.12, 0.08), m["white"])
            for sx in (-0.35, 0.35):
                for sy in (-0.37, 0.37):
                    cyl(st, f"{root}/Wheel_{sx}_{sy}", (sx, sy, 0.1), 0.1, 0.07, m["rubber"], axis="Y")
            sphere(st, root + "/Beacon", (0.35, 0, 0.42), 0.06, m["beacon_amber"])
            lamp_z = 0.4
        lamp = sphere(st, root + "/StatusLamp", (0.0, 0.0, lamp_z + 0.03), 0.045, self._status_mats["idle"])
        fail = sphere(st, root + "/FailBeacon", (0, 0, lamp_z + 0.16), 0.08, self._m["beacon_red"])
        fail.GetPrim().GetAttribute("visibility").Set("invisible")
        return {"t": t_op, "rz": rz_op, "lamp": lamp, "status": "idle", "spin": spin, "fail": fail, "failed": False,
                "angles": [0.0] * len(spin), "t_last": self.sim.t}

    # ------------------------------------------------------------- people
    def _make_person(self, p):
        return self.humans.build(f"/World/Swarm/People/P_{p.id}", p.id, p.carry)

    # ------------------------------------------------------------- messes
    def _make_mess(self, m):
        st = self.stage
        root = f"/World/Swarm/Messes/S_{m.id}"
        x = UsdGeom.Xform.Define(st, root)
        x.AddTranslateOp().Set(Gf.Vec3d(m.x, m.y, 0.0))
        x.AddRotateZOp().Set(math.degrees(m.heading))
        decal = UsdGeom.Xform.Define(st, root + "/DecalXf")
        s_op = decal.AddScaleOp()
        s_op.Set(Gf.Vec3f(m.radius, m.radius, 1))
        if m.kind == "litter":
            self.litter.build(root + "/Item", m.litter or "paper", m.id)
            s_op = None
        elif m.kind != "bin_full":
            z = 0.002 + (m.id % 9) * 0.0003  # avoid z-fighting between overlapping decals
            w, h = (2.0, 0.5) if m.kind == "edge_dust" else (2.0, 2.0)
            quad(st, root + "/DecalXf/Decal", (0, 0, z), w, h, "+Z", self._mess_mats[(m.kind, m.variant % dirt.VARIANTS)])
            if m.kind in ("crumbs", "food_spill") and self.detail != "low":
                self.litter.crumbs3d(root + "/Bits", m.radius, m.id, food=m.kind == "food_spill",
                                     count=6 if self.detail == "medium" else 12)
        else:
            s_op = None
        marker = UsdGeom.Cone.Define(st, root + "/Marker")
        marker.GetRadiusAttr().Set(0.12)
        marker.GetHeightAttr().Set(0.25)
        xm = UsdGeom.Xformable(marker)
        mt = xm.AddTranslateOp()
        xm.AddRotateXOp().Set(180)
        marker.GetPrim().GetAttribute("visibility").Set("invisible")
        x.GetPrim().GetAttribute("visibility").Set("invisible" if m.appear_t > self.sim.t else "inherited")
        return {"x": x, "s": s_op, "marker": marker, "mt": mt, "mstate": "hidden", "shown": m.appear_t <= self.sim.t}

    # ------------------------------------------------------------- spill FX
    def _start_fx(self, p):
        """Falling cup + splash droplets, played from the passenger's hand to the floor."""
        root = f"/World/Swarm/FX/Spill_{p.id}_{int(p.spill_t * 10)}"
        fx = {"root": root, "t0": p.spill_t, "from": p.spill_from, "at": p.spill_at, "cup": p.spill_cup,
              "drops": self.litter.splash(root, count=14 if p.spill_kind == "liquid" else 6), "seed": p.id}
        if p.spill_cup:
            g = UsdGeom.Xform.Define(self.stage, _clean(root + "/Cup"))
            fx["cup_t"] = g.AddTranslateOp()
            fx["cup_r"] = g.AddRotateXYZOp()
            self.litter.build(root + "/Cup/Item", "cup", p.id)
        self.fx[root] = fx

    def _update_fx(self):
        now = self.sim.t
        for key, fx in list(self.fx.items()):
            age = now - fx["t0"]
            if age > 1.6:
                self.stage.RemovePrim(_clean(key))
                del self.fx[key]
                continue
            px, py, yaw = fx["from"]
            c, s = math.cos(yaw), math.sin(yaw)
            hand = (px + c * 0.35 - s * 0.2, py + s * 0.35 + c * 0.2, 1.05)
            ax, ay = fx["at"]
            if fx.get("cup") is not None:
                k = min(1.0, age / 0.5)
                cx, cy = fx["cup"]
                z = hand[2] * (1 - k) + 0.6 * math.sin(math.pi * k) * 0.35
                fx["cup_t"].Set(Gf.Vec3d(hand[0] + (cx - hand[0]) * k, hand[1] + (cy - hand[1]) * k, max(0.0, z)))
                fx["cup_r"].Set(Gf.Vec3f(0, 0, math.degrees(yaw)) if k >= 1 else Gf.Vec3f(400 * k, 90 * k, math.degrees(yaw)))
                if k >= 1:  # the cup litter mess takes over at the landing spot
                    self.stage.GetPrimAtPath(_clean(key + "/Cup")).GetAttribute("visibility").Set("invisible")
            # droplets leave the cup, arc forward and splash out radially from the impact point
            n = len(fx["drops"])
            for i, op in enumerate(fx["drops"]):
                a = yaw + (i - n / 2) * 0.32
                if age < 0.45:
                    k = age / 0.45
                    op.Set(Gf.Vec3d(hand[0] + (ax - hand[0]) * k + 0.05 * math.cos(a), hand[1] + (ay - hand[1]) * k + 0.05 * math.sin(a),
                                    hand[2] * (1 - k) + 0.25 * math.sin(math.pi * k)))
                else:
                    t2 = age - 0.45
                    sp = 0.8 + 0.6 * ((i * 7 + fx["seed"]) % 5) / 5
                    z = 0.35 * sp * t2 - 4.9 * t2 * t2
                    op.Set(Gf.Vec3d(ax + math.cos(a) * sp * t2, ay + math.sin(a) * sp * t2, max(-0.05, z)))

    # --------------------------------------------------------------- sync
    def sync(self, t_wall):
        sim = self.sim
        # robots
        line_pts, counts = [], []
        for r in sim.robots:
            v = self.robots[r.id]
            v["t"].Set(Gf.Vec3d(r.x, r.y, 0.0))
            v["rz"].Set(math.degrees(r.yaw))
            status = "failed" if r.failure and r.status not in ("repair",) else r.status
            if status not in STATUS_COLORS:
                status = "travel"
            if status != v["status"]:
                bind(v["lamp"], self._status_mats[status])
                v["status"] = status
            failed = r.failure is not None
            if failed != v["failed"]:
                v["fail"].GetPrim().GetAttribute("visibility").Set("inherited" if failed else "invisible")
                v["failed"] = failed
            # brushes turn at their real speed (rpm) against simulation time, only while cleaning
            dt_sim = max(0.0, sim.t - v["t_last"])
            v["t_last"] = sim.t
            if r.cleaning and dt_sim > 0:
                for k, (op, rpm) in enumerate(v["spin"]):
                    v["angles"][k] = (v["angles"][k] + rpm * 6.0 * dt_sim) % 360.0
                    op.Set(v["angles"][k])
            if self.show_lines and r.task is not None and r.task in sim.messes:
                m = sim.messes[r.task]
                line_pts += [Gf.Vec3f(r.x, r.y, 0.06), Gf.Vec3f(m.est_x, m.est_y, 0.06)]
                counts.append(2)
            if self.show_lines and r.special and r.special.get("kind") == "tow":
                tgt = sim.robots[r.special["target"]]
                line_pts += [Gf.Vec3f(r.x, r.y, 0.08), Gf.Vec3f(tgt.x, tgt.y, 0.08)]
                counts.append(2)
        if counts:
            self._lines.GetPointsAttr().Set(Vt.Vec3fArray(line_pts))
            self._lines.GetCurveVertexCountsAttr().Set(counts)
            self._lines.GetWidthsAttr().Set(Vt.FloatArray([0.035] * len(line_pts)))
            self._lines.GetPrim().GetAttribute("visibility").Set("inherited")
        else:
            self._lines.GetPrim().GetAttribute("visibility").Set("invisible")

        # people
        alive = set()
        for p in sim.peds:
            if p.external:
                if p.spill_t is not None and sim.t - p.spill_t < 0.2 and self._fx_seen.get(p.id) != p.spill_t:
                    self._fx_seen[p.id] = p.spill_t
                    self._start_fx(p)
                continue
            alive.add(p.id)
            v = self.people.get(p.id)
            if v is not None and v["carry"] != p.carry and not (v["carry"] == "cup" and p.carry is None):
                self.stage.RemovePrim(f"/World/Swarm/People/P_{p.id}")  # picked up a coffee: rebuild with it
                v = None
            if v is None:
                v = self.people[p.id] = self._make_person(p)
            if p.spill_t is not None and sim.t - p.spill_t < 0.2 and v.get("spilled") != p.spill_t:
                v["spilled"] = p.spill_t
                if "cup" in v["props"]:
                    v["props"]["cup"].GetPrim().GetAttribute("visibility").Set("invisible")
                    v["carry"] = None
                self._start_fx(p)
            v["t"].Set(Gf.Vec3d(p.x, p.y, 0.0))
            v["rz"].Set(math.degrees(p.yaw))
            HumanFactory.animate(v, p, sim.t)
        for pid in [k for k in self.people if k not in alive]:
            self.stage.RemovePrim(f"/World/Swarm/People/P_{pid}")
            del self.people[pid]
        self._update_fx()

        # messes
        for m in list(sim.messes.values()):
            if m.phantom:
                continue
            v = self.messes.get(m.id)
            if v is None:
                if not m.open:
                    continue
                v = self.messes[m.id] = self._make_mess(m)
            if m.open:
                if not v["shown"]:
                    if m.appear_t > sim.t:
                        continue
                    v["x"].GetPrim().GetAttribute("visibility").Set("inherited")
                    v["shown"] = True
                if v["s"] is not None:
                    f = 0.25 + 0.75 * math.sqrt(m.remaining_fraction)
                    grow = min(1.0, (sim.t - m.appear_t) / GROW_S)
                    f *= 0.15 + 0.85 * (1 - (1 - grow) ** 3)  # ease-out spread of a fresh spill
                    v["s"].Set(Gf.Vec3f(m.radius * f, m.radius * f, 1))
                state = "hidden" if m.detected_t is None else ("cleaning" if m.stage_started else
                                                                 ("travel" if m.assigned is not None else "failed"))
                if state != v["mstate"]:
                    vis = v["marker"].GetPrim().GetAttribute("visibility")
                    if state == "hidden":
                        vis.Set("invisible")
                    else:
                        vis.Set("inherited")
                        bind(v["marker"], self._status_mats[state])
                    v["mstate"] = state
                v["mt"].Set(Gf.Vec3d(0, 0, 0.9 + 0.08 * math.sin(t_wall * 3 + m.id) if m.kind != "bin_full" else 1.6))
            elif m.id not in self._mess_gone:
                self._mess_gone[m.id] = t_wall
                v["x"].GetPrim().GetAttribute("visibility").Set("invisible")
        for mid, v in self.messes.items():
            if mid not in sim.messes and mid not in self._mess_gone:  # pruned by the sim
                self._mess_gone[mid] = t_wall
                v["x"].GetPrim().GetAttribute("visibility").Set("invisible")
        for mid, t0 in list(self._mess_gone.items()):
            if t_wall - t0 > 2.0:
                self.stage.RemovePrim(f"/World/Swarm/Messes/S_{mid}")
                self.messes.pop(mid, None)
                del self._mess_gone[mid]
        for i, bag in self._bin_bags.items():
            bag.GetPrim().GetAttribute("visibility").Set("inherited" if i in sim.bin_task else "invisible")

    def set_ceiling(self, visible):
        prim = self.stage.GetPrimAtPath("/World/Station/Cutaway")
        if prim:
            prim.GetAttribute("visibility").Set("inherited" if visible else "invisible")
