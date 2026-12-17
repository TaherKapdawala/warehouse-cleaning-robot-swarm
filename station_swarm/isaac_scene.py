"""Build the station concourse as USD (pure pxr - testable without Kit or a GPU).

Detail scales with the preset's ``decor_level`` (1 light, 2 balanced, 3 ultra):
light keeps prim counts and lights low for 8 GB GPUs; ultra adds shelving,
locker doors, extra lights, fixtures and higher-resolution textures.
"""
from __future__ import annotations

import math
from pathlib import Path

from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdShade, Vt

from . import layout as L

# ---------------------------------------------------------------- materials
_MATS: dict = {}
# Decals use alpha cutout: alpha-blended UsdPreviewSurface decals render black under RealTimePathTracing.
OPACITY_THRESHOLD = 0.3


def material(stage, name, color=(0.5, 0.5, 0.5), rough=0.5, metal=0.0, opacity=1.0, emissive=None,
             tex=None, rough_tex=None, opacity_from_tex=False, clearcoat=0.0, emissive_tex=False):
    if name in _MATS and _MATS[name][0] is stage:
        return _MATS[name][1]
    path = f"/World/Looks/{name}"
    mat = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, path + "/Surface")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(rough)
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metal)
    if clearcoat:
        sh.CreateInput("clearcoat", Sdf.ValueTypeNames.Float).Set(clearcoat)
        sh.CreateInput("clearcoatRoughness", Sdf.ValueTypeNames.Float).Set(0.02)
    if emissive and not emissive_tex:
        sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*emissive))
    if tex:
        st = UsdShade.Shader.Define(stage, path + "/ST")
        st.CreateIdAttr("UsdPrimvarReader_float2")
        st.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
        tx = UsdShade.Shader.Define(stage, path + "/Albedo")
        tx.CreateIdAttr("UsdUVTexture")
        tx.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(str(tex)))
        tx.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(st.ConnectableAPI(), "result")
        tx.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("repeat")
        tx.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("repeat")
        tx.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
        rgb = tx.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
        sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(rgb)
        if emissive_tex:
            sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(rgb)
        if opacity_from_tex:
            a = tx.CreateOutput("a", Sdf.ValueTypeNames.Float)
            sh.CreateInput("opacity", Sdf.ValueTypeNames.Float).ConnectToSource(a)
            sh.CreateInput("opacityThreshold", Sdf.ValueTypeNames.Float).Set(OPACITY_THRESHOLD)
        if rough_tex:
            rt = UsdShade.Shader.Define(stage, path + "/Rough")
            rt.CreateIdAttr("UsdUVTexture")
            rt.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(str(rough_tex)))
            rt.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(st.ConnectableAPI(), "result")
            rt.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("repeat")
            rt.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("repeat")
            rt.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("raw")
            sh.GetInput("roughness").ConnectToSource(rt.CreateOutput("r", Sdf.ValueTypeNames.Float))
    else:
        sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    if opacity < 1.0 and not opacity_from_tex:
        sh.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(opacity)
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    _MATS[name] = (stage, mat)
    return mat


def bind(prim, mat):
    UsdShade.MaterialBindingAPI.Apply(prim.GetPrim() if hasattr(prim, "GetPrim") else prim).Bind(mat)


# ---------------------------------------------------------------- geometry
def _clean(path):
    return path.replace("-", "m").replace(".", "_").replace(" ", "_")


def box(stage, path, center, size, mat=None, rot_z=0.0):
    c = UsdGeom.Cube.Define(stage, _clean(path))
    c.GetSizeAttr().Set(1.0)
    x = UsdGeom.Xformable(c)
    x.AddTranslateOp().Set(Gf.Vec3d(*center))
    if rot_z:
        x.AddRotateZOp().Set(rot_z)
    x.AddScaleOp().Set(Gf.Vec3f(*size))
    if mat is not None:
        bind(c, mat)
    return c


def cyl(stage, path, center, r, h, mat=None, axis="Z"):
    c = UsdGeom.Cylinder.Define(stage, _clean(path))
    c.GetRadiusAttr().Set(r)
    c.GetHeightAttr().Set(h)
    c.GetAxisAttr().Set(axis)
    UsdGeom.Xformable(c).AddTranslateOp().Set(Gf.Vec3d(*center))
    if mat is not None:
        bind(c, mat)
    return c


def sphere(stage, path, center, r, mat=None, scale=None):
    s = UsdGeom.Sphere.Define(stage, _clean(path))
    s.GetRadiusAttr().Set(r)
    x = UsdGeom.Xformable(s)
    x.AddTranslateOp().Set(Gf.Vec3d(*center))
    if scale:
        x.AddScaleOp().Set(Gf.Vec3f(*scale))
    if mat is not None:
        bind(s, mat)
    return s


def quad(stage, path, center, w, h, normal="+Y", mat=None, uv=(1, 1)):
    """Textured rectangle. normal: +Y/-Y (vertical, facing y), +X/-X, or +Z (floor decal)."""
    m = UsdGeom.Mesh.Define(stage, _clean(path))
    cx, cy, cz = center
    hw, hh = w / 2, h / 2
    if normal in ("+Y", "-Y"):
        s = 1 if normal == "-Y" else -1
        pts = [(cx - hw * s, cy, cz - hh), (cx + hw * s, cy, cz - hh), (cx + hw * s, cy, cz + hh), (cx - hw * s, cy, cz + hh)]
    elif normal in ("+X", "-X"):
        s = 1 if normal == "+X" else -1
        pts = [(cx, cy - hw * s, cz - hh), (cx, cy + hw * s, cz - hh), (cx, cy + hw * s, cz + hh), (cx, cy - hw * s, cz + hh)]
    else:
        pts = [(cx - hw, cy - hh, cz), (cx + hw, cy - hh, cz), (cx + hw, cy + hh, cz), (cx - hw, cy + hh, cz)]
    m.GetPointsAttr().Set(Vt.Vec3fArray([Gf.Vec3f(*p) for p in pts]))
    m.GetFaceVertexCountsAttr().Set([4])
    m.GetFaceVertexIndicesAttr().Set([0, 1, 2, 3])
    m.GetSubdivisionSchemeAttr().Set("none")
    st = UsdGeom.PrimvarsAPI(m).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
    st.Set(Vt.Vec2fArray([Gf.Vec2f(0, 0), Gf.Vec2f(uv[0], 0), Gf.Vec2f(uv[0], uv[1]), Gf.Vec2f(0, uv[1])]))
    if mat is not None:
        bind(m, mat)
    return m


def floor_mesh(stage, path, holes, mat, tile=2.0, z=0.0, extent=(L.XMIN, L.XMAX, L.YMIN, L.YMAX)):
    """1 m quad grid over the hall with stairwell holes; UVs in world metres / tile."""
    x0, x1, y0, y1 = extent
    pts, counts, idx, uvs = [], [], [], []
    xs = [x0 + i for i in range(int(x1 - x0) + 1)]
    ys = [y0 + j for j in range(int(y1 - y0) + 1)]
    for x in xs[:-1]:
        for y in ys[:-1]:
            cx, cy = x + 0.5, y + 0.5
            if any(abs(cx - h.cx) < h.sx / 2 and abs(cy - h.cy) < h.sy / 2 for h in holes):
                continue
            base = len(pts)
            for px, py in ((x, y), (x + 1, y), (x + 1, y + 1), (x, y + 1)):
                pts.append(Gf.Vec3f(px, py, z))
                uvs.append(Gf.Vec2f(px / tile, py / tile))
            counts.append(4)
            idx.extend([base, base + 1, base + 2, base + 3])
    m = UsdGeom.Mesh.Define(stage, path)
    m.GetPointsAttr().Set(Vt.Vec3fArray(pts))
    m.GetFaceVertexCountsAttr().Set(counts)
    m.GetFaceVertexIndicesAttr().Set(idx)
    m.GetSubdivisionSchemeAttr().Set("none")
    UsdGeom.PrimvarsAPI(m).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex).Set(Vt.Vec2fArray(uvs))
    bind(m, mat)
    return m


def look_at_xform(cam_prim, eye, target):
    x = UsdGeom.Xformable(cam_prim)
    x.ClearXformOpOrder()
    x.AddTransformOp().Set(look_at_matrix(eye, target))


def look_at_matrix(eye, target):
    eye, target = Gf.Vec3d(*eye), Gf.Vec3d(*target)
    fwd = (target - eye).GetNormalized()
    up = Gf.Vec3d(0, 0, 1)
    if abs(Gf.Dot(fwd, up)) > 0.999:
        up = Gf.Vec3d(0, 1, 0)
    right = Gf.Cross(fwd, up).GetNormalized()
    cam_up = Gf.Cross(right, fwd)
    return Gf.Matrix4d(right[0], right[1], right[2], 0, cam_up[0], cam_up[1], cam_up[2], 0,
                       -fwd[0], -fwd[1], -fwd[2], 0, eye[0], eye[1], eye[2], 1)


def camera(stage, path, eye, target, focal=18.0):
    cam = UsdGeom.Camera.Define(stage, path)
    cam.GetFocalLengthAttr().Set(focal)
    cam.GetHorizontalApertureAttr().Set(36.0)
    cam.GetVerticalApertureAttr().Set(20.25)
    cam.GetClippingRangeAttr().Set(Gf.Vec2f(0.05, 400.0))
    look_at_xform(cam, eye, target)
    return cam


# ---------------------------------------------------------------- station
def build_station(stage, preset: dict, tex: dict, exposure: float = 1.0):
    """Author the full concourse under /World/Station. Returns dict of useful prim paths."""
    _MATS.clear()
    lvl = preset["decor_level"]
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(stage.GetPrimAtPath("/World"))
    UsdGeom.Xform.Define(stage, "/World/Station")
    UsdGeom.Xform.Define(stage, "/World/Station/Cutaway")

    M = {
        "terrazzo": material(stage, "Terrazzo", tex=tex["terrazzo_albedo"], rough_tex=tex["terrazzo_rough"], rough=0.2),
        "plaza": material(stage, "GranitePlaza", (0.36, 0.36, 0.37), rough=0.55),
        "wall_panel": material(stage, "WallStonePanel", (0.78, 0.77, 0.74), rough=0.45),
        "wall_upper": material(stage, "WallWhite", (0.90, 0.90, 0.89), rough=0.6),
        "ceiling": material(stage, "CeilingAluminium", (0.80, 0.81, 0.82), rough=0.35, metal=0.6),
        "steel": material(stage, "BrushedSteel", (0.62, 0.63, 0.65), rough=0.28, metal=1.0),
        "dark_steel": material(stage, "DarkSteel", (0.18, 0.19, 0.21), rough=0.35, metal=0.8),
        "glass": material(stage, "Glass", (0.75, 0.85, 0.88), rough=0.03, opacity=0.18),
        "gate_body": material(stage, "GateBody", (0.86, 0.87, 0.88), rough=0.3, metal=0.2),
        "gate_top": material(stage, "GateTopBlue", (0.05, 0.25, 0.55), rough=0.3, emissive=(0.0, 0.35, 1.0)),
        "gate_ok": material(stage, "GateGreenLamp", (0.1, 0.9, 0.3), emissive=(0.2, 4.0, 0.8)),
        "flap": material(stage, "GateFlap", (0.95, 0.55, 0.1), rough=0.4, opacity=0.85),
        "wood": material(stage, "BenchWood", (0.45, 0.30, 0.18), rough=0.5),
        "pillar": material(stage, "PillarCladding", (0.86, 0.85, 0.82), rough=0.25, metal=0.1),
        "light_panel": material(stage, "LightPanel", (1, 1, 1), emissive=(9.0, 8.6, 7.8)),
        "tactile": material(stage, "TactilePaving", tex=tex["tactile"], rough=0.6),
        "screen": material(stage, "ScreenBlue", (0.05, 0.1, 0.2), emissive=(0.2, 0.5, 1.2)),
        "store_wall": material(stage, "StoreWall", (0.93, 0.93, 0.92), rough=0.5),
        "shelf": material(stage, "ShelfWhite", (0.88, 0.88, 0.88), rough=0.4),
        "stair": material(stage, "StairTread", (0.42, 0.42, 0.43), rough=0.7),
        "stair_nosing": material(stage, "StairNosingYellow", (0.95, 0.75, 0.1), rough=0.5),
        "void": material(stage, "PlatformDark", (0.05, 0.05, 0.06), rough=0.9),
        "locker": material(stage, "LockerBlue", (0.20, 0.38, 0.62), rough=0.4, metal=0.3),
        "bin_red": material(stage, "BinBurnable", (0.75, 0.15, 0.12), rough=0.4),
        "bin_blue": material(stage, "BinPET", (0.12, 0.35, 0.75), rough=0.4),
        "bin_yellow": material(stage, "BinCans", (0.95, 0.75, 0.10), rough=0.4),
        "dock": material(stage, "DockPad", (0.05, 0.3, 0.28), rough=0.4, emissive=(0.0, 1.6, 1.3)),
        "depot_floor": material(stage, "DepotFloor", (0.28, 0.30, 0.31), rough=0.5),
        "hazard_line": material(stage, "HazardLine", (0.95, 0.8, 0.1), rough=0.6),
        "vending": material(stage, "VendingFront", tex=tex["vending"], rough=0.2, emissive_tex=True),
        "board": material(stage, "DepartureBoard", tex=tex["board"], rough=0.3, emissive_tex=True),
        "cctv": material(stage, "CctvDome", (0.1, 0.1, 0.12), rough=0.1),
    }
    for k in ("sign_gates", "sign_exit", "sign_p1", "sign_p2", "sign_p3", "sign_store", "sign_kiosk",
              "sign_tickets", "sign_waiting", "sign_lockers", "sign_depot"):
        M[k] = material(stage, k.title().replace("_", ""), tex=tex[k], rough=0.4, emissive_tex=True)

    S = "/World/Station"
    holes = [o for o in L.OBSTACLES if getattr(o, "kind", "") == "stairwell"]
    floor_mesh(stage, f"{S}/Floor", holes, M["terrazzo"])
    # street plaza outside the entrances
    box(stage, f"{S}/Plaza", (0, L.YMIN - 4.0, -0.06), (L.XMAX - L.XMIN + 1, 7.6, 0.1), M["plaza"])
    # robot depot floor zone + hazard border
    box(stage, f"{S}/Depot/Floor", (-32.0, -13.7, 0.002), (8.0, 4.4, 0.004), M["depot_floor"])
    for k, (dx, dy) in enumerate(L.DOCKS):
        box(stage, f"{S}/Depot/Dock_{k}", (dx, dy, 0.012), (0.8, 0.8, 0.02), M["dock"])
    box(stage, f"{S}/Depot/Line", (-32.0, -11.48, 0.006), (8.0, 0.08, 0.008), M["hazard_line"])
    quad(stage, f"{S}/Depot/Sign", (-33.5, -11.32, 1.6), 4.0, 0.9, "-Y", M["sign_depot"])

    # tactile paving guide lines
    for n, pl in enumerate(L.TACTILE_PATHS):
        for k, (a, b) in enumerate(zip(pl, pl[1:])):
            length = math.dist(a, b)
            cx, cy = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
            horiz = abs(b[0] - a[0]) > abs(b[1] - a[1])
            w, h = (length + 0.3, 0.3) if horiz else (0.3, length + 0.3)
            quad(stage, f"{S}/Tactile/P{n}_{k}", (cx, cy, 0.004), w, h, "+Z", M["tactile"],
                 uv=((w / 0.3), 1) if horiz else (1, h / 0.3))

    # walls, glass entrances, ceiling (south wall + ceiling are in the cutaway group)
    for k, o in enumerate(L.OBSTACLES):
        if o.kind != "wall":
            continue
        group = f"{S}/Cutaway" if o.cy < 0 else f"{S}/Walls"
        box(stage, f"{group}/WallLow_{k}", (o.cx, o.cy, 1.5), (o.sx, o.sy, 3.0), M["wall_panel"])
        box(stage, f"{group}/WallHigh_{k}", (o.cx, o.cy, 4.75), (o.sx, o.sy, 3.5), M["wall_upper"])
    for k, x in enumerate((-24.0, 0.0, 24.0)):
        g = f"{S}/Cutaway/Entrance_{k}"
        box(stage, f"{g}/Header", (x, L.YMIN - 0.2, 4.6), (6.0, 0.4, 3.8), M["wall_upper"])
        for dx in (-3.0, -1.0, 1.0, 3.0):
            box(stage, f"{g}/Mullion_{dx}", (x + dx, L.YMIN - 0.2, 1.35), (0.08, 0.12, 2.7), M["dark_steel"])
        quad(stage, f"{g}/ExitSign", (x, L.YMIN + 0.02, 3.2), 2.6, 0.65, "+Y", M["sign_exit"])
    box(stage, f"{S}/Cutaway/Ceiling", (0, 0, L.CEILING_Z + 0.1), (L.XMAX - L.XMIN, L.YMAX - L.YMIN, 0.2), M["ceiling"])

    # ceiling light panels + rect lights
    stride = preset["ceiling_light_stride"]
    UsdGeom.Xform.Define(stage, "/World/Lighting")
    intensity = 20000.0 * stride * exposure
    xs = list(range(-33, 34, 6))
    ys = [-12.0, -6.0, 3.0, 8.5, 13.5]
    n = 0
    for i, x in enumerate(xs):
        for j, y in enumerate(ys):
            box(stage, f"{S}/Cutaway/LightPanels/P_{i}_{j}", (x, y, L.CEILING_Z - 0.02), (3.0, 0.5, 0.04), M["light_panel"])
            if (i + j) % stride == 0:
                lt = UsdLux.RectLight.Define(stage, f"/World/Lighting/Ceiling_{i}_{j}")
                lt.CreateWidthAttr(3.0)
                lt.CreateHeightAttr(0.5)
                lt.CreateIntensityAttr(intensity)
                lt.CreateColorTemperatureAttr(4500.0)
                lt.CreateEnableColorTemperatureAttr(True)
                UsdGeom.Xformable(lt).AddTranslateOp().Set(Gf.Vec3d(x, y, L.CEILING_Z - 0.06))
                n += 1
    dome = UsdLux.DomeLight.Define(stage, "/World/Lighting/Sky")
    dome.CreateIntensityAttr(120.0 * exposure)
    dome.CreateColorAttr(Gf.Vec3f(0.78, 0.84, 0.95))
    sun = UsdLux.DistantLight.Define(stage, "/World/Lighting/Daylight")
    sun.CreateIntensityAttr(500.0 * exposure)
    sun.CreateAngleAttr(1.0)
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-55, 0, 30))

    # fare gates, fences, gate signage and departure boards
    for k, o in enumerate(L.OBSTACLES):
        if o.kind == "gate":
            g = f"{S}/Gates/Gate_{k}"
            box(stage, f"{g}/Body", (o.cx, o.cy, 0.5), (o.sx, o.sy, 1.0), M["gate_body"])
            box(stage, f"{g}/Top", (o.cx, o.cy, 1.01), (o.sx * 0.9, o.sy * 0.9, 0.02), M["gate_top"])
            box(stage, f"{g}/ICReader", (o.cx, o.cy - 0.55, 1.03), (o.sx * 0.7, 0.22, 0.03), M["gate_ok"])
            for side in (-1, 1):
                box(stage, f"{g}/Flap_{side}", (o.cx + side * (o.sx / 2 + 0.07), o.cy, 0.75), (0.12, 0.02, 0.35), M["flap"])
        elif o.kind == "fence":
            box(stage, f"{S}/Fence/Glass_{k}", (o.cx, o.cy, 0.55), (o.sx, 0.02, 1.0), M["glass"])
            box(stage, f"{S}/Fence/Rail_{k}", (o.cx, o.cy, 1.08), (o.sx, 0.06, 0.05), M["steel"])
    # double-sided gate sign (readable from both the street side and the platform side)
    quad(stage, f"{S}/Signs/GatesS", (0.0, -0.33, 3.4), 4.0, 1.0, "-Y", M["sign_gates"])
    quad(stage, f"{S}/Signs/GatesN", (0.0, -0.27, 3.4), 4.0, 1.0, "+Y", M["sign_gates"])
    box(stage, f"{S}/Signs/GatesFrame", (0.0, -0.3, 3.4), (4.1, 0.05, 1.08), M["dark_steel"])
    for k, x in enumerate((-12.0, 12.0)):
        quad(stage, f"{S}/Signs/Board_{k}", (x, 0.25, 3.3), 4.5, 1.4, "-Y", M["board"])
        box(stage, f"{S}/Signs/BoardFrame_{k}", (x, 0.32, 3.3), (4.7, 0.08, 1.55), M["dark_steel"])

    # pillars, benches, bins
    for k, o in enumerate(L.OBSTACLES):
        if o.kind == "pillar":
            cyl(stage, f"{S}/Pillars/P_{k}", (o.cx, o.cy, L.CEILING_Z / 2), o.r, L.CEILING_Z, M["pillar"])
            if lvl >= 2:
                cyl(stage, f"{S}/Pillars/Band_{k}", (o.cx, o.cy, 2.6), o.r + 0.02, 0.5, M["dark_steel"])
        elif o.kind == "bench":
            b = f"{S}/Benches/B_{k}"
            for s in range(3 if lvl >= 2 else 1):
                box(stage, f"{b}/Slat_{s}", (o.cx, o.cy - 0.15 + 0.15 * s if lvl >= 2 else o.cy, 0.44),
                    (o.sx, 0.13 if lvl >= 2 else o.sy, 0.04), M["wood"])
            for dx in (-0.75, 0.75):
                box(stage, f"{b}/Leg_{dx}", (o.cx + dx, o.cy, 0.21), (0.06, o.sy * 0.9, 0.42), M["steel"])
        elif o.kind == "bin":
            b = f"{S}/Bins/Bin_{k}"
            for s, m in enumerate(("bin_red", "bin_blue", "bin_yellow")):
                box(stage, f"{b}/Slot_{s}", (o.cx - 0.43 + 0.43 * s, o.cy, 0.5), (0.4, o.sy, 1.0), M["steel"])
                box(stage, f"{b}/Label_{s}", (o.cx - 0.43 + 0.43 * s, o.cy - o.sy / 2 - 0.005, 0.85), (0.3, 0.01, 0.12), M[m])

    # unpaid-side fixtures
    for o in L.OBSTACLES:
        if o.kind == "ticket_machines":
            for k in range(6):
                x = o.cx - o.sx / 2 + 0.5 + k
                box(stage, f"{S}/Tickets/M_{k}", (x, o.cy, 0.9), (0.9, o.sy, 1.8), M["gate_body"])
                quad(stage, f"{S}/Tickets/Screen_{k}", (x, o.cy - o.sy / 2 - 0.01, 1.15), 0.55, 0.4, "-Y", M["screen"])
            quad(stage, f"{S}/Signs/Tickets", (o.cx, o.cy - 0.1, 2.6), 3.2, 0.8, "-Y", M["sign_tickets"])
        elif o.kind == "vending":
            for k in range(3):
                x = o.cx - 1.0 + k
                box(stage, f"{S}/Vending/V_{k}", (x, o.cy, 0.92), (0.95, o.sy, 1.85), M["store_wall"])
                quad(stage, f"{S}/Vending/Front_{k}", (x, o.cy - o.sy / 2 - 0.01, 1.0), 0.85, 1.65, "-Y", M["vending"])
        elif o.kind == "store":
            g = f"{S}/Store"
            box(stage, f"{g}/Back", (o.cx, o.cy + o.sy / 2 - 0.1, 1.6), (o.sx, 0.2, 3.2), M["store_wall"])
            for side in (-1, 1):
                box(stage, f"{g}/Side_{side}", (o.cx + side * (o.sx / 2 - 0.1), o.cy, 1.6), (0.2, o.sy, 3.2), M["store_wall"])
            box(stage, f"{g}/Glass", (o.cx, o.cy - o.sy / 2, 1.3), (o.sx, 0.04, 2.6), M["glass"])
            box(stage, f"{g}/Fascia", (o.cx, o.cy - o.sy / 2, 2.9), (o.sx, 0.3, 0.6), M["store_wall"])
            quad(stage, f"{g}/Sign", (o.cx, o.cy - o.sy / 2 - 0.16, 2.9), 4.0, 0.55, "-Y", M["sign_store"])
            box(stage, f"{g}/Roof", (o.cx, o.cy, 3.22), (o.sx, o.sy, 0.05), M["store_wall"])
            for k in range(3 if lvl == 1 else 6):
                box(stage, f"{g}/Shelf_{k}", (o.cx - 3.8 + k * (7.6 / max(1, (3 if lvl == 1 else 6) - 1)), o.cy + 0.6, 0.8),
                    (0.5, 3.2, 1.6), M["shelf"])
            lt = UsdLux.RectLight.Define(stage, "/World/Lighting/StoreInterior")
            lt.CreateWidthAttr(8.0); lt.CreateHeightAttr(4.0); lt.CreateIntensityAttr(6000.0 * exposure)
            UsdGeom.Xformable(lt).AddTranslateOp().Set(Gf.Vec3d(o.cx, o.cy, 3.15))
        elif o.kind == "lockers":
            box(stage, f"{S}/Lockers/Body", (o.cx, o.cy, o.h / 2), (o.sx, o.sy, o.h), M["locker"])
            if lvl >= 2:
                for r in range(5):
                    for c in range(12):
                        box(stage, f"{S}/Lockers/Door_{r}_{c}", (o.cx + o.sx / 2 + 0.005, o.cy - o.sy / 2 + 0.25 + 0.5 * c, 0.2 + 0.36 * r),
                            (0.01, 0.46, 0.32), M["steel"])
            quad(stage, f"{S}/Signs/Lockers", (o.cx + 0.37, o.cy, 2.4), 2.6, 0.6, "+X", M["sign_lockers"])
        elif o.kind == "info_board":
            box(stage, f"{S}/Info/Body", (o.cx, o.cy, o.h / 2), (o.sx, o.sy, o.h), M["dark_steel"])
            quad(stage, f"{S}/Info/Map", (o.cx, o.cy - o.sy / 2 - 0.01, 1.5), 0.6, 1.2, "-Y", M["board"])
        elif o.kind == "depot_wall":
            box(stage, f"{S}/Depot/Wall", (o.cx, o.cy, o.h / 2), (o.sx, o.sy, o.h), M["gate_body"])

    # paid side: stairwells to platforms, kiosk, waiting room
    plat_signs = ["sign_p1", "sign_p2", "sign_p3"]
    for k, o in enumerate([o for o in L.OBSTACLES if o.kind == "stairwell"]):
        g = f"{S}/Stairs/Stair_{k}"
        y_top = o.cy - o.sy / 2
        steps = 16 if lvl >= 2 else 8
        rise, run = 0.17 * (16 / steps), 0.3 * (16 / steps)
        for s in range(steps):
            z = -rise * (s + 1)
            box(stage, f"{g}/Step_{s}", (o.cx, y_top + run * (s + 0.5), z + rise / 2 - 0.25), (o.sx - 0.3, run, 0.5), M["stair"])
            if lvl >= 2:
                box(stage, f"{g}/Nosing_{s}", (o.cx, y_top + run * s + 0.03, z + rise + 0.002 - 0.0), (o.sx - 0.3, 0.05, 0.005), M["stair_nosing"])
        box(stage, f"{g}/Void", (o.cx, o.cy, -3.5), (o.sx, o.sy, 0.2), M["void"])
        for side in (-1, 1):
            box(stage, f"{g}/Glass_{side}", (o.cx + side * o.sx / 2, o.cy, 0.55), (0.03, o.sy, 1.0), M["glass"])
            box(stage, f"{g}/Rail_{side}", (o.cx + side * o.sx / 2, o.cy, 1.08), (0.06, o.sy, 0.05), M["steel"])
            box(stage, f"{g}/Wall_{side}", (o.cx + side * o.sx / 2, o.cy, -1.8), (0.2, o.sy, 3.6), M["wall_panel"])
        quad(stage, f"{g}/Sign", (o.cx, y_top - 0.1, 3.4), 3.6, 0.9, "-Y", M[plat_signs[k]])
    for o in L.OBSTACLES:
        if o.kind == "kiosk":
            g = f"{S}/Kiosk"
            box(stage, f"{g}/Counter", (o.cx, o.cy - o.sy / 2 + 0.35, 0.5), (o.sx, 0.7, 1.0), M["wood"])
            box(stage, f"{g}/Back", (o.cx, o.cy + o.sy / 2 - 0.3, 1.2), (o.sx, 0.6, 2.4), M["shelf"])
            box(stage, f"{g}/Canopy", (o.cx, o.cy, 2.55), (o.sx + 0.2, o.sy + 0.2, 0.12), M["store_wall"])
            quad(stage, f"{g}/Sign", (o.cx, o.cy - o.sy / 2 - 0.11, 2.35), 2.4, 0.45, "-Y", M["sign_kiosk"])
        elif o.kind == "waiting_room":
            g = f"{S}/WaitingRoom"
            for side, (cx, cy, sx, sy) in enumerate([(o.cx, o.cy - o.sy / 2, o.sx, 0.04), (o.cx, o.cy + o.sy / 2, o.sx, 0.04),
                                                      (o.cx - o.sx / 2, o.cy + 0.8, 0.04, o.sy - 1.6), (o.cx + o.sx / 2, o.cy, 0.04, o.sy)]):
                box(stage, f"{g}/Glass_{side}", (cx, cy, 1.4), (sx, sy, 2.8), M["glass"])
            box(stage, f"{g}/Roof", (o.cx, o.cy, 2.82), (o.sx, o.sy, 0.05), M["dark_steel"])
            quad(stage, f"{g}/Sign", (o.cx - o.sx / 2 - 0.03, o.cy - 1.8, 2.5), 1.8, 0.45, "-X", M["sign_waiting"])
            for b in range(2):
                box(stage, f"{g}/Bench_{b}", (o.cx + 0.6, o.cy - 1.2 + 2.4 * b, 0.44), (4.0, 0.5, 0.06), M["wood"])

    # CCTV domes and cameras
    UsdGeom.Xform.Define(stage, "/World/Cameras")
    for k, (name, cx, cy, cz, lx, ly, _r) in enumerate(L.CCTV):
        sphere(stage, f"{S}/CCTV/Dome_{k}", (cx, cy, min(cz + 0.3, L.CEILING_Z - 0.1)), 0.12, M["cctv"], scale=(1, 1, 0.7))
        camera(stage, f"/World/Cameras/CCTV_{k + 1:02d}", (cx, cy, cz), (lx, ly, 0.0), focal=12.0)
    camera(stage, "/World/Cameras/Overview", (0.0, -40.0, 34.0), (0.0, 0.0, 0.0), focal=24.0)
    camera(stage, "/World/Cameras/Concourse", (-31.0, -13.5, 1.9), (8.0, 2.0, 0.9), focal=18.0)
    camera(stage, "/World/Cameras/Gates", (6.0, -7.5, 2.6), (-1.0, 0.5, 0.6), focal=20.0)
    camera(stage, "/World/Cameras/Follow", (0.0, -5.0, 2.0), (0.0, 0.0, 0.3), focal=18.0)
    return {"lights": n, "materials": len(_MATS)}


def count_prims(stage):
    return sum(1 for _ in stage.Traverse())
