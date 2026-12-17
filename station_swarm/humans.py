"""Articulated procedural passengers with a walking gait (pure pxr).

Each person is a small joint hierarchy built from capsules and spheres:
pelvis -> spine -> neck/head, shoulders -> elbows -> hands, hips -> knees -> ankles.
Animation is procedural: a gait cycle drives hip, knee, ankle, shoulder and
elbow angles plus pelvis bob, scaled by walking speed. Standing people idle,
phone users hold the phone up, and a spill plays a short "oops" animation
(arm jerks forward, body recoils) while the cup falls.

Outfits vary per person: suits, coats, skirts, hoodies, school uniforms;
hair styles, skin tones, bags, coffee cups, phones and umbrellas in the rain.
"""
from __future__ import annotations

import math

from pxr import Gf, UsdGeom

from .isaac_scene import _clean, bind, box, material, sphere

SKIN = [(0.94, 0.80, 0.69), (0.87, 0.71, 0.58), (0.78, 0.60, 0.46), (0.62, 0.45, 0.33), (0.45, 0.31, 0.22)]
HAIR = [(0.04, 0.03, 0.03), (0.10, 0.07, 0.05), (0.22, 0.14, 0.08), (0.45, 0.32, 0.18), (0.55, 0.55, 0.55)]
OUTFITS = [
    # name, top, bottom, shoes, coat?, skirt?
    ("salaryman", (0.10, 0.11, 0.14), (0.10, 0.11, 0.14), (0.05, 0.04, 0.04), False, False),
    ("salaryman_grey", (0.30, 0.31, 0.33), (0.28, 0.29, 0.31), (0.06, 0.05, 0.05), False, False),
    ("office_lady", (0.92, 0.92, 0.90), (0.12, 0.13, 0.17), (0.10, 0.08, 0.08), False, True),
    ("beige_coat", (0.70, 0.60, 0.45), (0.15, 0.15, 0.17), (0.35, 0.22, 0.14), True, False),
    ("navy_coat", (0.12, 0.16, 0.28), (0.20, 0.20, 0.22), (0.05, 0.05, 0.05), True, False),
    ("student", (0.08, 0.10, 0.20), (0.08, 0.10, 0.20), (0.05, 0.05, 0.05), False, False),
    ("student_skirt", (0.95, 0.95, 0.95), (0.15, 0.17, 0.30), (0.30, 0.18, 0.10), False, True),
    ("hoodie", (0.55, 0.12, 0.14), (0.18, 0.24, 0.40), (0.90, 0.90, 0.90), False, False),
    ("casual_green", (0.32, 0.40, 0.28), (0.60, 0.55, 0.45), (0.25, 0.20, 0.18), False, False),
    ("tourist", (0.95, 0.70, 0.20), (0.22, 0.30, 0.45), (0.85, 0.85, 0.85), False, False),
]
BAG = [(0.08, 0.07, 0.07), (0.45, 0.28, 0.14), (0.20, 0.30, 0.45), (0.75, 0.70, 0.62)]


def _capsule(stage, path, center, r, h, mat, scale=None, axis="Z"):
    c = UsdGeom.Capsule.Define(stage, _clean(path))
    c.GetRadiusAttr().Set(r)
    c.GetHeightAttr().Set(h)
    c.GetAxisAttr().Set(axis)
    x = UsdGeom.Xformable(c)
    x.AddTranslateOp().Set(Gf.Vec3d(*center))
    if scale:
        x.AddScaleOp().Set(Gf.Vec3f(*scale))
    bind(c, mat)
    return c


def _joint(stage, path, pos):
    x = UsdGeom.Xform.Define(stage, _clean(path))
    x.AddTranslateOp().Set(Gf.Vec3d(*pos))
    ry = x.AddRotateYOp()
    return x, ry


class HumanFactory:
    def __init__(self, stage, detail="medium"):
        self.stage = stage
        self.detail = detail
        self.skin = [material(stage, f"HSkin{k}", c, rough=0.55) for k, c in enumerate(SKIN)]
        self.hair = [material(stage, f"HHair{k}", c, rough=0.45) for k, c in enumerate(HAIR)]
        self.cloth = {}
        for name, top, bottom, shoes, _coat, _skirt in OUTFITS:
            self.cloth[name] = (material(stage, f"HTop_{name}", top, rough=0.8),
                                material(stage, f"HBottom_{name}", bottom, rough=0.85),
                                material(stage, f"HShoes_{name}", shoes, rough=0.35))
        self.bag = [material(stage, f"HBag{k}", c, rough=0.5) for k, c in enumerate(BAG)]
        self.eye = material(stage, "HEye", (0.03, 0.03, 0.04), rough=0.1)
        self.cup = material(stage, "HCoffeeCup", (0.93, 0.92, 0.88), rough=0.4)
        self.sleeve = material(stage, "HCupSleeve", (0.45, 0.28, 0.15), rough=0.7)
        self.lid = material(stage, "HCupLid", (0.15, 0.12, 0.10), rough=0.3)
        self.phone = material(stage, "HPhone", (0.05, 0.05, 0.06), rough=0.1, metal=0.4)
        self.screen = material(stage, "HPhoneScreen", (0.3, 0.5, 0.9), emissive=(0.6, 1.0, 2.0))
        self.umbrella = material(stage, "HUmbrella", (0.10, 0.12, 0.35), rough=0.3)

    def build(self, root, pid, carry=None):
        st = self.stage
        h = 0.92 + 0.14 * ((pid * 37) % 11) / 10  # body scale 0.92 - 1.07
        outfit = OUTFITS[(pid * 7) % len(OUTFITS)]
        name, _t, _b, _s, coat, skirt = outfit
        top, bottom, shoes = self.cloth[name]
        skin = self.skin[(pid * 3) % len(self.skin)]
        hair = self.hair[(pid * 5) % len(self.hair)]
        high = self.detail == "high"
        low = self.detail == "low"

        rootx = UsdGeom.Xform.Define(st, _clean(root))
        t_op = rootx.AddTranslateOp()
        rz_op = rootx.AddRotateZOp()
        rootx.AddScaleOp().Set(Gf.Vec3f(h, h, h))
        j = {}

        pelvis = UsdGeom.Xform.Define(st, _clean(root + "/Pelvis"))
        pel_t = pelvis.AddTranslateOp()
        pel_t.Set(Gf.Vec3d(0, 0, 0.95))
        pel_rz = pelvis.AddRotateZOp()
        sphere(st, root + "/Pelvis/Hips", (0, 0, 0.0), 0.16, bottom, scale=(0.85, 1.15, 0.75))

        spine, spine_ry = _joint(st, root + "/Pelvis/Spine", (0, 0, 0.05))
        _capsule(st, root + "/Pelvis/Spine/Torso", (0, 0, 0.24), 0.155, 0.26, top, scale=(0.72, 1.0, 1.0))
        if coat:
            c = UsdGeom.Cylinder.Define(st, _clean(root + "/Pelvis/Spine/CoatSkirt"))
            c.GetRadiusAttr().Set(0.19); c.GetHeightAttr().Set(0.62)
            UsdGeom.Xformable(c).AddTranslateOp().Set(Gf.Vec3d(0, 0, -0.18))
            UsdGeom.Xformable(c).AddScaleOp().Set(Gf.Vec3f(0.78, 1.0, 1.0))
            bind(c, top)
        if skirt:
            c = UsdGeom.Cone.Define(st, _clean(root + "/Pelvis/Spine/Skirt"))
            c.GetRadiusAttr().Set(0.21); c.GetHeightAttr().Set(0.5)
            UsdGeom.Xformable(c).AddTranslateOp().Set(Gf.Vec3d(0, 0, -0.2))
            UsdGeom.Xformable(c).AddScaleOp().Set(Gf.Vec3f(0.85, 1.0, 1.0))
            bind(c, bottom)
        # neck + head
        _capsule(st, root + "/Pelvis/Spine/Neck", (0.0, 0, 0.5), 0.045, 0.06, skin)
        head, head_ry = _joint(st, root + "/Pelvis/Spine/Head", (0.01, 0, 0.6))
        sphere(st, root + "/Pelvis/Spine/Head/Skull", (0, 0, 0.06), 0.1, skin, scale=(1.0, 0.86, 1.18))
        style = (pid * 11) % 4
        if style == 0:      # short hair
            sphere(st, root + "/Pelvis/Spine/Head/Hair", (-0.012, 0, 0.1), 0.1, hair, scale=(1.02, 0.9, 0.9))
        elif style == 1:    # long hair
            sphere(st, root + "/Pelvis/Spine/Head/Hair", (-0.02, 0, 0.08), 0.104, hair, scale=(1.02, 0.92, 1.05))
            _capsule(st, root + "/Pelvis/Spine/Head/HairBack", (-0.07, 0, -0.04), 0.07, 0.12, hair, scale=(0.6, 1.1, 1.0))
        elif style == 2:    # bun
            sphere(st, root + "/Pelvis/Spine/Head/Hair", (-0.012, 0, 0.1), 0.1, hair, scale=(1.02, 0.9, 0.88))
            sphere(st, root + "/Pelvis/Spine/Head/Bun", (-0.09, 0, 0.14), 0.045, hair)
        else:               # cap / bald-ish with dark hair line
            sphere(st, root + "/Pelvis/Spine/Head/Hair", (-0.02, 0, 0.11), 0.098, hair, scale=(1.0, 0.92, 0.8))
        if not low:
            for side in (-1, 1):
                sphere(st, f"{root}/Pelvis/Spine/Head/Eye_{side}", (0.088, side * 0.033, 0.075), 0.011, self.eye)
            sphere(st, root + "/Pelvis/Spine/Head/Nose", (0.1, 0, 0.045), 0.016, skin, scale=(1.0, 0.8, 1.2))

        # arms
        arms = {}
        for side in (-1, 1):
            s = "L" if side > 0 else "R"
            base = f"{root}/Pelvis/Spine/Shoulder{s}"
            sh = UsdGeom.Xform.Define(st, _clean(base))
            sh.AddTranslateOp().Set(Gf.Vec3d(0, side * 0.205, 0.42))
            sh_rx = sh.AddRotateXOp()   # abduction (arm away from body)
            sh_ry = sh.AddRotateYOp()   # swing forward/back
            sh_rx.Set(side * 7.0)
            sphere(st, base + "/Deltoid", (0, 0, 0), 0.06, top)
            _capsule(st, base + "/UpperArm", (0, 0, -0.14), 0.047, 0.2, top)
            el, el_ry = _joint(st, base + "/Elbow", (0, 0, -0.29))
            _capsule(st, base + "/Elbow/Forearm", (0, 0, -0.12), 0.04, 0.18, top if coat or name.startswith("sal") else skin)
            hand, hand_ry = _joint(st, base + "/Elbow/Hand", (0, 0, -0.27))
            sphere(st, base + "/Elbow/Hand/Palm", (0.0, 0, -0.03), 0.042, skin, scale=(0.75, 0.55, 1.15))
            arms[s] = (sh_ry, el_ry, hand_ry, base)

        # legs
        legs = {}
        for side in (-1, 1):
            s = "L" if side > 0 else "R"
            base = f"{root}/Pelvis/Hip{s}"
            hp, hip_ry = _joint(st, base, (0, side * 0.09, -0.02))
            _capsule(st, base + "/Thigh", (0, 0, -0.21), 0.072, 0.3, bottom)
            kn, knee_ry = _joint(st, base + "/Knee", (0, 0, -0.44))
            _capsule(st, base + "/Knee/Shin", (0, 0, -0.2), 0.055, 0.3, bottom if not skirt else skin)
            an, ankle_ry = _joint(st, base + "/Knee/Ankle", (0, 0, -0.42))
            box(st, base + "/Knee/Ankle/Shoe", (0.05, 0, -0.04), (0.25, 0.095, 0.075), shoes)
            legs[s] = (hip_ry, knee_ry, ankle_ry)

        # carried items
        props = {}
        if carry == "cup":
            hand = arms["R"][3] + "/Elbow/Hand"
            g = UsdGeom.Xform.Define(st, _clean(hand + "/Cup"))
            g.AddTranslateOp().Set(Gf.Vec3d(0.03, 0, -0.07))
            c = UsdGeom.Cylinder.Define(st, _clean(hand + "/Cup/Body")); c.GetRadiusAttr().Set(0.038); c.GetHeightAttr().Set(0.12)
            bind(c, self.cup)
            c2 = UsdGeom.Cylinder.Define(st, _clean(hand + "/Cup/Sleeve")); c2.GetRadiusAttr().Set(0.04); c2.GetHeightAttr().Set(0.045)
            bind(c2, self.sleeve)
            c3 = UsdGeom.Cylinder.Define(st, _clean(hand + "/Cup/Lid")); c3.GetRadiusAttr().Set(0.041); c3.GetHeightAttr().Set(0.015)
            UsdGeom.Xformable(c3).AddTranslateOp().Set(Gf.Vec3d(0, 0, 0.065)); bind(c3, self.lid)
            props["cup"] = g
        elif carry == "phone":
            hand = arms["R"][3] + "/Elbow/Hand"
            box(st, hand + "/Phone", (0.03, 0, -0.06), (0.012, 0.075, 0.15), self.phone)
            box(st, hand + "/PhoneScreen", (0.037, 0, -0.06), (0.002, 0.066, 0.135), self.screen)
        elif carry == "umbrella":
            hand = arms["L"][3] + "/Elbow/Hand"
            c = UsdGeom.Cylinder.Define(st, _clean(hand + "/Umbrella")); c.GetRadiusAttr().Set(0.03); c.GetHeightAttr().Set(0.8)
            UsdGeom.Xformable(c).AddTranslateOp().Set(Gf.Vec3d(0.02, 0, -0.38)); bind(c, self.umbrella)
        if not low and (carry == "bag" or (pid % 3 == 0 and carry is None)):
            bmat = self.bag[pid % len(self.bag)]
            if pid % 2:   # shoulder bag hanging at the hip
                box(st, root + "/Pelvis/Spine/Bag", (-0.02, -0.21, -0.08), (0.28, 0.09, 0.24), bmat)
            else:         # backpack
                box(st, root + "/Pelvis/Spine/Backpack", (-0.17, 0, 0.27), (0.13, 0.28, 0.36), bmat)
        return {"t": t_op, "rz": rz_op, "pel_t": pel_t, "pel_rz": pel_rz, "spine": spine_ry, "head": head_ry,
                "arms": arms, "legs": legs, "props": props, "carry": carry}

    @staticmethod
    def animate(rig, p, now_sim):
        """Drive joint angles from the pedestrian state (phase, speed, dwell, spill)."""
        moving = p.dwell <= 0
        amp = min(1.0, p.speed / 1.3) if moving else 0.0
        ph = p.phase
        spill_age = now_sim - p.spill_t if p.spill_t is not None else 99.0
        # legs
        for s, off in (("L", 0.0), ("R", math.pi)):
            q = ph + off
            hip_a = 24.0 * amp * math.sin(q)
            knee_a = 4.0 + amp * 55.0 * max(0.0, math.sin(q + 1.3)) ** 2
            ankle_a = -0.35 * knee_a + 10.0 * amp * math.sin(q - 0.6)
            hip_ry, knee_ry, ankle_ry = rig["legs"][s]
            hip_ry.Set(-hip_a)
            knee_ry.Set(knee_a)
            ankle_ry.Set(ankle_a * 0.5)
        # arms swing opposite to legs
        phone = rig["carry"] == "phone"
        for s, off in (("L", math.pi), ("R", 0.0)):
            q = ph + off
            sh_ry, el_ry, hand_ry, _ = rig["arms"][s]
            swing = 20.0 * amp * math.sin(q)
            elbow = 12.0 + 18.0 * amp * max(0.0, math.sin(q))
            if s == "R" and phone:
                swing, elbow = -25.0, 95.0
            if s == "R" and rig["carry"] == "cup":
                swing, elbow = -10.0 + 5.0 * amp * math.sin(q), 80.0
            if s == "R" and spill_age < 1.4:
                # oops: arm jerks forward and up, then drops
                k = spill_age / 1.4
                swing = -75.0 * math.sin(math.pi * min(1.0, k * 1.6))
                elbow = 25.0
            if not moving and not (s == "R" and (phone or spill_age < 1.4)):
                swing = 3.0 * math.sin(now_sim * 0.7 + p.id)
                elbow = 10.0
            sh_ry.Set(-swing)
            el_ry.Set(-elbow)
        # pelvis bob / sway, spine lean
        bob = 0.022 * amp * math.cos(2 * ph)
        rig["pel_t"].Set(Gf.Vec3d(0, 0, 0.95 + bob))
        rig["pel_rz"].Set(6.0 * amp * math.sin(ph))
        lean = 4.0 * amp
        if spill_age < 1.4:
            lean = -12.0 * math.sin(math.pi * spill_age / 1.4)  # recoil
        rig["spine"].Set(lean)
        rig["head"].Set(18.0 if phone else (8.0 if spill_age < 2.5 else 0.0))  # look down at phone / the spill
