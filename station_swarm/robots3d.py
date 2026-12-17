"""3D models of the SoftBank Robotics cleaning robots (pure pxr).

Proportions follow the published dimensions (W x L x H): Whiz 455x474x653 mm,
Vacuum 40 730x790x900 mm, Scrubber 50 Pro 700x810x1070 mm, Phantas
445x585x619 mm. Shapes are simplified primitives in each product's colour
scheme, without logos. Robot frame: +X forward, Z up, origin on the floor
under the centre of the footprint.

Brushes return ``(rotate_op, rpm)``: a positive rpm turns counter-clockwise
seen from above. Side brushes sweep debris inward toward the suction inlet, so
the left brush turns clockwise and the right brush counter-clockwise.
Typical commercial speeds: side brushes ~120 rpm, disc scrub brushes ~180 rpm.
"""
from __future__ import annotations

from pxr import Gf, UsdGeom

from .isaac_scene import _clean, box, cyl, material, sphere


class SoftBankModels:
    def __init__(self, stage):
        st = stage
        self.stage = stage
        self.m = {
            "white": material(st, "SB_White", (0.93, 0.94, 0.95), rough=0.3),
            "pearl": material(st, "SB_Pearl", (0.86, 0.88, 0.90), rough=0.35),
            "bluegrey": material(st, "SB_BlueGrey", (0.55, 0.62, 0.70), rough=0.4),
            "slate": material(st, "SB_Slate", (0.30, 0.33, 0.37), rough=0.45),
            "black": material(st, "SB_Black", (0.05, 0.05, 0.06), rough=0.4),
            "rubber": material(st, "SB_Rubber", (0.03, 0.03, 0.03), rough=0.85),
            "glass": material(st, "SB_SensorGlass", (0.02, 0.02, 0.03), rough=0.05, metal=0.3),
            "red": material(st, "SB_EStop", (0.85, 0.05, 0.05), rough=0.3),
            "screen": material(st, "SB_Screen", (0.05, 0.15, 0.3), emissive=(0.3, 0.8, 1.6)),
            "blue_pad": material(st, "SB_MopPad", (0.12, 0.30, 0.65), rough=0.9),
            "bristle": material(st, "SB_Bristle", (0.12, 0.12, 0.13), rough=0.9),
            "disc": material(st, "SB_DiscBrush", (0.10, 0.20, 0.45), rough=0.8),
            "accent": material(st, "SB_Accent", (0.0, 0.55, 0.85), rough=0.3),
        }

    # -------------------------------------------------------------- helpers
    def _xf(self, path, pos):
        x = UsdGeom.Xform.Define(self.stage, _clean(path))
        x.AddTranslateOp().Set(Gf.Vec3d(*pos))
        return x

    def _side_brush(self, path, pos, rpm, arms=3, length=0.17):
        x = self._xf(path, pos)
        op = x.AddRotateZOp()
        cyl(self.stage, path + "/Hub", (0, 0, 0.012), 0.025, 0.02, self.m["black"])
        for k in range(arms):
            box(self.stage, f"{path}/Arm_{k}", (length / 2 * 0.0, 0, 0.004), (length, 0.012, 0.006),
                self.m["bristle"], rot_z=k * 360.0 / arms)
        return (op, rpm)

    def _handle(self, root, x, z, width, depth=0.04):
        st, m = self.stage, self.m
        for side in (-1, 1):
            box(st, f"{root}/HandlePost_{side}", (x, side * width / 2, z - 0.05), (depth, 0.03, 0.10), m["slate"])
        box(st, root + "/HandleBar", (x, 0, z), (depth, width + 0.03, 0.03), m["slate"])

    # -------------------------------------------------------------- models
    def build(self, root, model):
        return getattr(self, "_" + model)(root)

    def _whiz(self, root):
        """Rounded white tower on a blue-grey skirt; round dust-bin door at the front."""
        st, m = self.stage, self.m
        cyl(st, root + "/Skirt", (0, 0, 0.09), 0.232, 0.18, m["bluegrey"])
        cyl(st, root + "/LidarBand", (0, 0, 0.215), 0.228, 0.035, m["glass"])
        c = cyl(st, root + "/Body", (0, 0, 0.405), 0.222, 0.38, m["white"])
        UsdGeom.Xformable(c).AddScaleOp().Set(Gf.Vec3f(1.0, 0.96, 1.0))
        cyl(st, root + "/DustDoor", (0.205, 0, 0.40), 0.115, 0.03, m["pearl"], axis="X")
        cyl(st, root + "/DustDoorRing", (0.198, 0, 0.40), 0.122, 0.02, m["bluegrey"], axis="X")
        box(st, root + "/Head", (0, 0, 0.625), (0.34, 0.37, 0.07), m["bluegrey"])
        box(st, root + "/Camera", (0.17, 0, 0.62), (0.03, 0.12, 0.05), m["glass"])
        box(st, root + "/Display", (-0.04, 0, 0.661), (0.12, 0.16, 0.006), m["screen"])
        cyl(st, root + "/EStop", (0.09, 0, 0.665), 0.025, 0.02, m["red"])
        self._handle(root, -0.15, 0.70, 0.30)
        return {"spin": [], "lamp_z": 0.68}

    def _vacuum40(self, root):
        """Tall white body on a wide black base; two front side brushes; top handle loop."""
        st, m = self.stage, self.m
        box(st, root + "/Base", (-0.02, 0, 0.12), (0.72, 0.70, 0.20), m["black"])
        for side in (-1, 1):
            cyl(st, f"{root}/BaseNose_{side}", (0.26, side * 0.2, 0.12), 0.15, 0.20, m["black"])
        box(st, root + "/LidarSlot", (0.36, 0, 0.17), (0.02, 0.4, 0.04), m["glass"])
        c = cyl(st, root + "/Body", (0.0, 0, 0.53), 0.31, 0.62, m["white"])
        UsdGeom.Xformable(c).AddScaleOp().Set(Gf.Vec3f(1.12, 0.98, 1.0))
        box(st, root + "/BodyBack", (-0.18, 0, 0.53), (0.30, 0.58, 0.62), m["white"])
        box(st, root + "/TopCap", (-0.03, 0, 0.865), (0.56, 0.56, 0.05), m["black"])
        box(st, root + "/Display", (0.06, 0, 0.892), (0.16, 0.22, 0.006), m["screen"])
        cyl(st, root + "/EStop", (0.18, 0, 0.895), 0.022, 0.02, m["red"])
        box(st, root + "/DepthCam", (0.345, 0, 0.62), (0.02, 0.14, 0.05), m["glass"])
        cyl(st, root + "/MopPad", (0.18, 0, 0.006), 0.26, 0.008, m["blue_pad"])
        self._handle(root, -0.33, 0.95, 0.44)
        spin = [self._side_brush(root + "/SideBrushL", (0.36, 0.30, 0.0), -120.0),
                self._side_brush(root + "/SideBrushR", (0.36, -0.30, 0.0), 120.0)]
        return {"spin": spin, "lamp_z": 0.92}

    def _scrubber50(self, root):
        """Upright ride-free scrubber: white upper housing, dark chassis, front disc brush, rear squeegee."""
        st, m = self.stage, self.m
        box(st, root + "/Chassis", (0.0, 0, 0.20), (0.80, 0.68, 0.30), m["slate"])
        box(st, root + "/Bumper", (0.40, 0, 0.12), (0.04, 0.66, 0.14), m["black"])
        box(st, root + "/SensorWindow", (0.41, 0, 0.27), (0.02, 0.50, 0.06), m["glass"])
        box(st, root + "/Housing", (-0.04, 0, 0.70), (0.66, 0.64, 0.72), m["white"])
        box(st, root + "/HousingAccent", (0.29, 0, 0.62), (0.01, 0.60, 0.04), m["accent"])
        box(st, root + "/Top", (-0.04, 0, 1.065), (0.62, 0.60, 0.03), m["slate"])
        box(st, root + "/Display", (0.12, 0, 1.083), (0.18, 0.26, 0.006), m["screen"])
        cyl(st, root + "/EStop", (0.24, 0.2, 1.09), 0.025, 0.02, m["red"])
        box(st, root + "/TopCamera", (0.27, 0, 0.98), (0.03, 0.16, 0.06), m["glass"])
        self._handle(root, -0.38, 1.10, 0.52)
        # disc scrub brush under the front (partly visible below the skirt)
        x = self._xf(root + "/DiscBrush", (0.18, 0, 0.025))
        op = x.AddRotateZOp()
        cyl(st, root + "/DiscBrush/Disc", (0, 0, 0), 0.23, 0.03, m["disc"])
        box(st, root + "/DiscBrush/Mark", (0.11, 0, 0.017), (0.2, 0.03, 0.004), m["pearl"])
        # rear squeegee: curved blade approximated by three segments, with castor wheels
        for k, (dx, dy, yaw) in enumerate(((-0.44, 0.0, 0.0), (-0.41, 0.25, -18.0), (-0.41, -0.25, 18.0))):
            box(st, f"{root}/Squeegee_{k}", (dx, dy, 0.035), (0.04, 0.26 if k else 0.26, 0.05), m["black"], rot_z=yaw)
            box(st, f"{root}/SqueegeeBlade_{k}", (dx - 0.022, dy, 0.012), (0.008, 0.26, 0.025), m["rubber"], rot_z=yaw)
        for side in (-1, 1):
            cyl(st, f"{root}/SqueegeeWheel_{side}", (-0.43, side * 0.37, 0.03), 0.03, 0.02, m["rubber"], axis="Y")
        return {"spin": [(op, 180.0)], "lamp_z": 1.10}

    def _phantas(self, root):
        """Compact multi-mode cleaner: low dark base, white body, front-right side brush, rear mop pad."""
        st, m = self.stage, self.m
        box(st, root + "/Base", (-0.03, 0, 0.10), (0.52, 0.44, 0.17), m["slate"])
        cyl(st, root + "/Nose", (0.20, 0, 0.10), 0.22, 0.17, m["slate"])
        box(st, root + "/LidarSlot", (0.40, 0, 0.13), (0.03, 0.30, 0.035), m["glass"])
        box(st, root + "/Body", (-0.05, 0, 0.38), (0.46, 0.42, 0.40), m["white"])
        c = cyl(st, root + "/BodyNose", (0.17, 0, 0.38), 0.21, 0.40, m["white"])
        UsdGeom.Xformable(c).AddScaleOp().Set(Gf.Vec3f(0.75, 1.0, 1.0))
        box(st, root + "/Top", (-0.04, 0, 0.592), (0.48, 0.40, 0.025), m["slate"])
        box(st, root + "/Display", (-0.10, 0, 0.607), (0.14, 0.18, 0.006), m["screen"])
        cyl(st, root + "/EStop", (0.08, 0.12, 0.61), 0.02, 0.02, m["red"])
        box(st, root + "/FrontCamera", (0.33, 0, 0.45), (0.02, 0.12, 0.04), m["glass"])
        box(st, root + "/MopPad", (-0.17, 0, 0.006), (0.18, 0.36, 0.01), m["blue_pad"])
        spin = [self._side_brush(root + "/SideBrushR", (0.30, -0.20, 0.0), 120.0, arms=3, length=0.15)]
        return {"spin": spin, "lamp_z": 0.62}
