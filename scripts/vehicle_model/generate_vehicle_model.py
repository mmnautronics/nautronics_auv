#!/usr/bin/env python3
"""Turn the vehicle's SolidWorks STEP export into everything the simulator needs.

    python3 generate_vehicle_model.py "/path/to/Arac 2026.STEP"

Writes, under auv_description/models/prototype_vehicle/:

  meshes/vehicle_2026.glb   coloured PBR visual mesh of the whole vehicle
  meshes/torpedo_dart.glb   one torpedo dart, in its own frame
  config/vehicle_2026.yaml  every number the xacro and the launch file read:
                            mass, centre of mass, inertia, centre of buoyancy,
                            buoyancy/collision primitives, thruster poses,
                            6x6 fluid added mass, drag coefficients

The numbers are derived from the CAD geometry; the assumptions behind them
(materials, drag coefficients, trim) are listed in README.md next to this file
and are all constants at the top of this script.

Needs (not ROS dependencies, only for regenerating):
  pip install cadquery-ocp trimesh fast-simplification numpy scipy
Reading and meshing the 150 MB STEP takes about 2 minutes; the tessellation is
cached in ~/.cache (--cache) so later runs that only change constants are
fast: run without the STEP argument to reuse it.
"""

from __future__ import annotations

import argparse
import datetime
import math
import pickle
import sys
from pathlib import Path

import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[2]
MODEL_DIR = REPO / 'auv_description' / 'models' / 'prototype_vehicle'

RHO = 1000.0  # kg/m3, fresh water (pool)

# --- STEP frame -> base_link -------------------------------------------------
# SolidWorks model: +Z forward (clear front window, torpedo tips), +Y up,
# +X to the vehicle's left. base_link (REP-103): x forward, y left, z up.
# Origin is kept: it is the centre of the main pressure hull.
STEP_TO_BASE = np.array([[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
MM = 1e-3

# --- Parts that need a role this script cannot guess --------------------------
# Shell ids of this CAD revision (print them with --list). Re-check after a
# new STEP export.
TORPEDO_DART_SHELLS = (214, 205)  # white finned darts; fired, so separate models

# --- Mass model assumptions --------------------------------------------------
# The STEP carries no materials and no electronics, so the mass is not taken
# from it. Instead the vehicle is assumed TRIMMED like the real one: total mass
# = displaced water - NET_BUOYANCY_KG (slightly positive, so it surfaces when
# the thrusters stop), and the part we cannot see (electronics, batteries,
# ballast) is placed so the centre of mass lies straight under the centre of
# buoyancy - which is what trimming a real vehicle with weights achieves.
NET_BUOYANCY_KG = 0.20
# The vehicle's thrusters (CubeMars W30): mass in air and displaced volume
# from the thruster block of their table (w30_table.py: 420 g in air, 200 g in
# water). The CAD's thruster shells are the W30's outline (100 x 107 mm).
THRUSTER_TABLE = 'w30_performance.yaml'
_THR = yaml.safe_load((MODEL_DIR / 'config' / THRUSTER_TABLE).read_text())['thruster']
THRUSTER_MASS = float(_THR['mass'])
THRUSTER_DISPLACEMENT = float(_THR['displacement'])
# What the CAD does not show, as the team builds and trims the real vehicle:
# the battery (1.2 kg) lies in the middle of the tube, the electronics stack
# sits in the tube with it, and whatever mass is still missing to reach the
# trimmed total is the lead the team adds by hand - bolted to the bottom of
# the frame, fore/aft and left/right where it makes the vehicle sit level.
BATTERY_MASS = 1.2
BATTERY_Z = -0.02  # battery tray just below the tube axis
BATTERY_SIZE = (0.14, 0.07, 0.05)  # m, for its inertia
ELECTRONICS_MASS = 0.6  # Jetson, Pixhawk, ESCs, power board, wiring (estimate)
ELECTRONICS_Z = 0.01
BALLAST_ABOVE_BOTTOM = 0.015  # m: centre of the lead above the frame's lowest point
# DVL-A50 puck (macros/dvl_macro.xacro) is not in the CAD but has a collision,
# so it displaces water in the sim; count it.
DVL_VOLUME = math.pi * 0.0368**2 * 0.04
DVL_MASS = 0.20
DVL_POS = np.array([0.0, 0.0, -0.111])

# name: (density kg/m3, metallic, roughness, alpha) keyed by STEP face colour.
MATERIALS = {
    'hull_acrylic': (1190, 0.0, 0.08, 0.65),  # clear tube: visible, still see-through
    'endcap_alu': (2700, 0.7, 0.35, 1.0),
    'frame': (1410, 0.0, 0.55, 1.0),  # black frame plates, assumed POM
    'thruster': (1200, 0.0, 0.45, 1.0),
    'steel': (7850, 0.95, 0.3, 1.0),
    'copper': (8900, 1.0, 0.3, 1.0),
    'aluminium': (2700, 0.85, 0.35, 1.0),
    'plastic': (1240, 0.0, 0.5, 1.0),  # PLA / PETG printed parts
    'clear_plastic': (1190, 0.0, 0.1, 0.55),
}


def material_for(rgb, shell_role):
    if shell_role == 'hull_tube':
        return 'hull_acrylic'
    if shell_role == 'endcap':
        return 'hull_acrylic' if min(rgb) > 0.9 else 'endcap_alu'
    if shell_role == 'thruster':
        return 'thruster'
    r, g, b = rgb
    if abs(r - 0.565) < 0.02 and abs(g - 0.533) < 0.02:
        return 'steel'
    if r > 0.85 and g > 0.7 and b < 0.45:
        return 'copper'
    if abs(r - 0.784) < 0.02 and abs(b - 0.847) < 0.02:
        return 'aluminium'
    if abs(r - 0.591) < 0.02 and abs(b - 0.855) < 0.02:
        return 'clear_plastic'
    if max(rgb) < 0.12:
        return 'frame'
    return 'plastic'


# --- Hydrodynamic assumptions -----------------------------------------------
# Quadratic drag D = 0.5 rho Cd A |u| u, A = projected area from the CAD
# silhouette. Open-frame bluff body values.
CD = {'x': 0.9, 'y': 1.1, 'z': 1.1}
# Linear damping: crossover speed where linear == quadratic damping, as in
# measured BlueROV2 data (Wu 2018: ~0.2 m/s translation, ~0.05 rad/s rotation).
LIN_CROSSOVER_TRANS = 0.2
LIN_CROSSOVER_ROT = 0.05
ROT_QUAD_MIN = -1.55  # N*m*s^2/rad^2, BlueROV2 Heavy, identified (K, M, N alike)
ROT_LIN_MIN = -0.07  # N*m*s/rad, same source
# Slender-body coefficients for the hull (prolate spheroid of the same L/D).
HULL_AXIAL_K = 0.14
HULL_TRANSVERSE_K = 0.80
# Rectangular plate added mass, DNV-RP-C205 table: C(b/a), m = C rho pi/4 a^2 b
DNV_PLATE = [(1.0, 0.579), (1.25, 0.642), (1.5, 0.690), (2.0, 0.757), (2.5, 0.801),
             (3.0, 0.830), (4.0, 0.871), (5.0, 0.895), (8.0, 0.934), (10.0, 0.950),
             (1e9, 1.0)]
# Thruster nozzle: water inside and around the duct moves with it.
THRUSTER_ADDED_AXIAL = 0.30
THRUSTER_ADDED_RADIAL = 0.15

# Thin parts (side plates) act as low aspect-ratio wings when the vehicle
# moves with sideslip or turns: lift slope from Helmbold's formula. A part
# counts as a plate when its thickness is below this fraction of its next
# smallest extent.
PLATE_THINNESS = 0.2

HULL_SLABS = 6  # horizontal slices of the hull tube (buoyancy/waterline)
SMALL_PART_VOLUME = 2e-6  # m3; closed parts below this are lumped together
VISUAL_TRIANGLE_BUDGET = 220_000


# =============================================================================
# 1. STEP -> per-shell triangles (cached)
# =============================================================================
def tessellate_step(step_path: str, lin_defl_mm=0.3, ang_defl=0.3):
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.Quantity import Quantity_Color
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDF import TDF_LabelSequence
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SHELL
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS
    from OCP.XCAFApp import XCAFApp_Application
    from OCP.XCAFDoc import XCAFDoc_ColorGen, XCAFDoc_ColorSurf, XCAFDoc_DocumentTool

    app = XCAFApp_Application.GetApplication_s()
    doc = TDocStd_Document(TCollection_ExtendedString('XmlXCAF'))
    app.InitDocument(doc)
    reader = STEPCAFControl_Reader()
    reader.SetColorMode(True)
    if reader.ReadFile(step_path) != IFSelect_RetDone:
        sys.exit(f'cannot read {step_path}')
    reader.Transfer(doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    roots = TDF_LabelSequence()
    st.GetFreeShapes(roots)
    shape = st.GetShape_s(roots.Value(1))
    BRepMesh_IncrementalMesh(shape, lin_defl_mm, False, ang_defl, True)

    def face_color(face):
        c = Quantity_Color()
        for kind in (XCAFDoc_ColorSurf, XCAFDoc_ColorGen):
            if ct.GetColor(face, kind, c):
                return (c.Red(), c.Green(), c.Blue())
        return (0.7, 0.7, 0.7)

    shells = []
    ex = TopExp_Explorer(shape, TopAbs_SHELL)
    sid = 0
    while ex.More():
        shell = TopoDS.Shell_s(ex.Current())
        verts, tris, cols = [], [], []
        nv = 0
        fe = TopExp_Explorer(shell, TopAbs_FACE)
        while fe.More():
            face = TopoDS.Face_s(fe.Current())
            loc = TopLoc_Location()
            tri = BRep_Tool.Triangulation_s(face, loc)
            if tri is not None and tri.NbTriangles() > 0:
                tr = loc.Transformation()
                pts = np.array([tri.Node(i).Transformed(tr).Coord()
                                for i in range(1, tri.NbNodes() + 1)])
                idx = np.array([tri.Triangle(i).Get()
                                for i in range(1, tri.NbTriangles() + 1)]) - 1
                if face.Orientation() == TopAbs_REVERSED:
                    idx = idx[:, [0, 2, 1]]
                verts.append(pts)
                tris.append(idx + nv)
                cols.append(np.tile(face_color(face), (len(idx), 1)))
                nv += len(pts)
            fe.Next()
        if verts:
            shells.append(dict(id=sid, closed=bool(BRep_Tool.IsClosed_s(shell)),
                               verts=np.vstack(verts), tris=np.vstack(tris),
                               cols=np.vstack(cols)))
        sid += 1
        ex.Next()
    return shells


# =============================================================================
# 2. Geometry helpers
# =============================================================================
def mesh_props(v, t):
    """Volume, centroid and inertia (about centroid, density 1) of a closed
    triangle soup, by signed tetrahedra. Orientation-normalised."""
    a, b, c = v[t[:, 0]], v[t[:, 1]], v[t[:, 2]]
    d = np.einsum('ij,ij->i', a, np.cross(b, c)) / 6.0
    vol = d.sum()
    sign = 1.0 if vol >= 0 else -1.0
    d, vol = d * sign, vol * sign
    if vol <= 0:
        return 0.0, v.mean(0), np.zeros((3, 3))
    com = (d[:, None] * (a + b + c) / 4.0).sum(0) / vol
    # second moments about origin of each tetra (O,a,b,c)
    s = np.zeros((3, 3))
    for i in range(3):
        for j in range(3):
            s[i, j] = (d * (2 * a[:, i] * a[:, j] + 2 * b[:, i] * b[:, j] + 2 * c[:, i] * c[:, j]
                            + a[:, i] * b[:, j] + b[:, i] * a[:, j] + a[:, i] * c[:, j]
                            + c[:, i] * a[:, j] + b[:, i] * c[:, j] + c[:, i] * b[:, j])).sum() / 20
    s -= vol * np.outer(com, com)
    inertia = np.trace(s) * np.eye(3) - s
    return vol, com, inertia


def silhouette(v, t, axis, pix=0.002, rng=None):
    """Orthographic silhouette along body axis (0,1,2): returns the (u, w)
    coordinates (m) of every covered pixel centre, and the pixel area."""
    rng = rng or np.random.default_rng(0)
    keep = [i for i in range(3) if i != axis]
    p = v[:, keep]
    a, b, c = p[t[:, 0]], p[t[:, 1]], p[t[:, 2]]
    area = 0.5 * np.abs((b - a)[:, 0] * (c - a)[:, 1] - (b - a)[:, 1] * (c - a)[:, 0])
    n = np.minimum(np.ceil(area / pix**2 * 4).astype(int), 4000) + 3
    ti = np.repeat(np.arange(len(t)), n)
    r1, r2 = rng.random(len(ti)), rng.random(len(ti))
    s = np.sqrt(r1)
    q = (1 - s)[:, None] * a[ti] + (s * (1 - r2))[:, None] * b[ti] + (s * r2)[:, None] * c[ti]
    q = np.vstack([q, p])  # vertices too, so thin edges are not lost
    cells = np.unique(np.floor(q / pix).astype(np.int64), axis=0)
    return (cells + 0.5) * pix, pix * pix


def plate_coefficient(ratio):
    xs, ys = zip(*DNV_PLATE)
    return float(np.interp(ratio, xs, ys))


def helmbold_lift_slope(aspect_ratio):
    """dCL/dalpha per radian of a plate wing; pi AR / 2 for small AR (Jones)."""
    a = aspect_ratio
    return 2 * math.pi * a / (2 + math.sqrt(a * a + 4))


def perforation_factor(solidity):
    """Added mass of a perforated plate over that of the solid plate.

    DNV-RP-H103 (2011) 4.6.4.1, from model tests (with a safety margin, so it
    tends to overestimate): A/A0 = 1 for P < 5 %, 0.7 + 0.3 cos(pi (P - 5) / 34)
    for 5 < P < 34 %, exp((10 - P) / 28) above, P = open area in percent. The
    water flows through the holes, so the added mass drops much faster than
    the solid area does.
    """
    p = 100.0 * (1.0 - solidity)
    if p < 5.0:
        return 1.0
    if p < 34.0:
        return 0.7 + 0.3 * math.cos(math.pi * (p - 5.0) / 34.0)
    return math.exp((10.0 - p) / 28.0)


def skew(c):
    return np.array([[0, -c[2], c[1]], [c[2], 0, -c[0]], [-c[1], c[0], 0]])


def added_mass_at_origin(A, c):
    """6x6 added mass (about the link origin) of a translational added mass
    tensor A (3x3, body axes) whose fluid moves with the point c."""
    J = np.hstack([np.eye(3), -skew(c)])
    return J.T @ A @ J


# =============================================================================
# 3. Classify shells
# =============================================================================
def classify(shells):
    for s in shells:
        s['v'] = s['verts'] @ STEP_TO_BASE.T * MM
        s['vol'], s['com'], s['I1'] = mesh_props(s['v'], s['tris']) if s['closed'] else (
            0.0, s['v'].mean(0), np.zeros((3, 3)))
        s['role'] = 'part'
    # Thrusters: eight identical closed shells about 0.1 m across.
    vols = np.array([round(s['vol'] * 1e7) for s in shells])
    for s, key in zip(shells, vols):
        ext = s['v'].max(0) - s['v'].min(0)
        if key > 0 and (vols == key).sum() == 8 and 0.08 < ext.max() < 0.13:
            s['role'] = 'thruster'
    # Pressure hull: the biggest closed shell (the acrylic tube) plus whatever
    # sits on its axis at either end (square end-cap flanges, front window).
    tube = max((s for s in shells if s['closed']), key=lambda s: s['vol'])
    tube['role'] = 'hull_tube'
    r_hull = np.hypot(tube['v'][:, 1], tube['v'][:, 2]).max()
    x0, x1 = tube['v'][:, 0].min(), tube['v'][:, 0].max()
    for s in shells:
        if s['role'] != 'part' or not s['closed'] or s['vol'] < 20e-6:
            continue
        ext = s['v'].max(0) - s['v'].min(0)
        centred = abs(s['com'][1]) < 0.005 and abs(s['com'][2]) < 0.005
        at_end = s['v'][:, 0].min() < x0 + 0.03 or s['v'][:, 0].max() > x1 - 0.03
        if centred and at_end and ext[0] < 0.05 and ext[1] > 1.8 * r_hull:
            s['role'] = 'endcap'
    for s in shells:
        if s['id'] in TORPEDO_DART_SHELLS:
            s['role'] = 'torpedo_dart'
    return r_hull


# =============================================================================
# 4. Visual meshes
# =============================================================================
def build_visuals(shells, out_glb, budget):
    import fast_simplification
    import trimesh
    from trimesh.visual.material import PBRMaterial

    groups = {}  # material key -> list of (v, f)
    total = sum(len(s['tris']) for s in shells if s['role'] != 'torpedo_dart')
    ratio = min(1.0, budget / total)
    for s in shells:
        if s['role'] == 'torpedo_dart':
            continue
        colors = np.round(s['cols'], 3)
        for col in np.unique(colors, axis=0):
            sel = np.all(colors == col, axis=1)
            m = trimesh.Trimesh(s['v'], s['tris'][sel], process=True)
            if len(m.faces) > 800 and ratio < 1.0:
                target = 1.0 - max(ratio, 400 / len(m.faces))
                pts, faces = fast_simplification.simplify(
                    m.vertices.astype(np.float32), m.faces.astype(np.int32), target)
                m = trimesh.Trimesh(pts.astype(np.float64), faces, process=True)
            mat = material_for(tuple(col), s['role'])
            key = (mat, tuple(col))
            groups.setdefault(key, []).append(m)
    scene = trimesh.Scene()
    ntri = 0
    for (mat, col), meshes in sorted(groups.items()):
        m = trimesh.util.concatenate(meshes)
        m = trimesh.graph.smooth_shade(m, angle=np.radians(35))
        _, metal, rough, alpha = MATERIALS[mat]
        base = list(col) + [alpha]
        if mat == 'hull_acrylic':
            base = [0.80, 0.92, 1.0, alpha]  # faint blue of thick acrylic
        m.visual = trimesh.visual.TextureVisuals(material=PBRMaterial(
            name=f'{mat}_{"".join(f"{int(c * 255):02x}" for c in col)}',
            baseColorFactor=base, metallicFactor=metal, roughnessFactor=rough,
            alphaMode='BLEND' if alpha < 1 else 'OPAQUE', doubleSided=alpha < 1))
        scene.add_geometry(m, geom_name=m.visual.material.name)
        ntri += len(m.faces)
    out_glb.write_bytes(scene.export(file_type='glb'))
    return ntri


def build_dart_visual(shells, out_glb):
    import trimesh
    from trimesh.visual.material import PBRMaterial
    s = next(s for s in shells if s['id'] == TORPEDO_DART_SHELLS[0])
    m = trimesh.Trimesh(s['v'] - s['com'], s['tris'], process=True)
    m = trimesh.graph.smooth_shade(m, angle=np.radians(35))
    m.visual = trimesh.visual.TextureVisuals(material=PBRMaterial(
        name='torpedo_dart', baseColorFactor=[1.0, 0.45, 0.05, 1.0],
        metallicFactor=0.0, roughnessFactor=0.4))
    scene = trimesh.Scene()
    scene.add_geometry(m, geom_name='torpedo_dart')
    out_glb.write_bytes(scene.export(file_type='glb'))
    ext = m.vertices.max(0) - m.vertices.min(0)
    return ext


# =============================================================================
# 5. Physics model
# =============================================================================
def thruster_frame(s):
    v, t = s['v'], s['tris']
    a, b, c = v[t[:, 0]], v[t[:, 1]], v[t[:, 2]]
    w = np.linalg.norm(np.cross(b - a, c - a), axis=1)
    ctr = (a + b + c) / 3
    cen = (ctr * w[:, None]).sum(0) / w.sum()
    d = ctr - cen
    cov = (d * w[:, None]).T @ d / w.sum()
    ev, V = np.linalg.eigh(cov)
    k = int(np.argmax([abs(ev[j] - np.mean(np.delete(ev, j))) for j in range(3)]))
    axis = V[:, k]
    # Snap to the nearest 45 deg direction: the mount bracket biases the fit.
    if abs(axis[2]) > 0.9:
        axis = np.array([0.0, 0.0, 1.0])
    else:
        ang = round(math.atan2(axis[1], axis[0]) / (math.pi / 4)) * (math.pi / 4)
        axis = np.array([math.cos(ang), math.sin(ang), 0.0])
    bb = (v.min(0) + v.max(0)) / 2
    return np.array([cen[0], cen[1], bb[2]]), axis


def physics(shells, r_hull):
    hull = [s for s in shells if s['role'] in ('hull_tube', 'endcap')]
    hv = np.vstack([s['v'] for s in hull])
    hx0, hx1 = hv[:, 0].min(), hv[:, 0].max()
    # Everything on the hull's axis at each end (flange + window) is one sealed
    # block; the tube between the inner faces of the flanges is a cylinder.
    front = [s for s in hull if s['role'] == 'endcap' and s['com'][0] > 0]
    rear = [s for s in hull if s['role'] == 'endcap' and s['com'][0] < 0]
    fx0 = min(s['v'][:, 0].min() for s in front) if front else hx1
    rx1 = max(s['v'][:, 0].max() for s in rear) if rear else hx0
    # NOTE: no primitive may be rotated. gz-sim 8's GRADED buoyancy (the one
    # with a water surface) ignores a collision's orientation when it cuts the
    # shape with the surface: a horizontal cylinder is treated as a vertical
    # one, so the vehicle stalls under water with a phantom part "above" the
    # surface. Fully submerged it is fine, which is why it hides. So the
    # horizontal tube is a stack of axis-aligned slabs whose widths give each
    # height band the exact area of the circle there (exact volume, exact
    # centroid height, and a realistic waterline when it surfaces).
    prims = []  # buoyancy/collision primitives
    tube_len = fx0 - rx1
    xc = (fx0 + rx1) / 2
    for i in range(HULL_SLABS):
        z0 = -r_hull + 2 * r_hull * i / HULL_SLABS
        z1 = z0 + 2 * r_hull / HULL_SLABS

        def seg(z):  # area of the circle below height z
            z = max(-r_hull, min(r_hull, z))
            return r_hull**2 * math.acos(-z / r_hull) + z * math.sqrt(r_hull**2 - z * z)
        area = seg(z1) - seg(z0)
        width = area / (z1 - z0)
        prims.append(dict(name=f'hull_tube_{i}', type='box', size=[tube_len, width, z1 - z0],
                          xyz=[xc, 0.0, (z0 + z1) / 2], rpy=[0.0, 0.0, 0.0],
                          volume=tube_len * area))
    for name, group, xa, xb in (('hull_front_cap', front, fx0, hx1),
                                ('hull_rear_cap', rear, hx0, rx1)):
        if not group:
            continue
        gv = np.vstack([s['v'] for s in group])
        size = [xb - xa, gv[:, 1].max() - gv[:, 1].min(), gv[:, 2].max() - gv[:, 2].min()]
        prims.append(dict(name=name, type='box', size=size, xyz=[(xa + xb) / 2, 0.0, 0.0],
                          rpy=[0.0, 0.0, 0.0], volume=float(np.prod(size))))
    hull_len = hx1 - hx0

    thrusters = []
    t_shells = sorted((s for s in shells if s['role'] == 'thruster'),
                      key=lambda s: (thruster_frame(s)[1][2] > 0.5, -s['com'][0], s['com'][1]))
    for s in t_shells:
        pos, axis = thruster_frame(s)
        thrusters.append(dict(pos=pos, axis=axis))
        name = f'thruster_{len(thrusters)}'
        if abs(axis[2]) > 0.9:  # vertical: the duct as an unrotated disc
            r = 0.05
            prims.append(dict(name=name, type='cylinder', radius=r,
                              length=THRUSTER_DISPLACEMENT / (math.pi * r * r),
                              xyz=pos.tolist(), rpy=[0.0, 0.0, 0.0], volume=THRUSTER_DISPLACEMENT))
        else:  # horizontal at 45 deg: cannot rotate (see above), use a sphere
            prims.append(dict(name=name, type='sphere',
                              radius=(3 * THRUSTER_DISPLACEMENT / (4 * math.pi)) ** (1 / 3),
                              xyz=pos.tolist(), rpy=[0.0, 0.0, 0.0], volume=THRUSTER_DISPLACEMENT))

    small_v, small_c = 0.0, np.zeros(3)
    parts = [s for s in shells if s['role'] == 'part' and s['closed'] and s['vol'] > 0]
    for s in parts:
        if s['vol'] < SMALL_PART_VOLUME:
            small_v += s['vol']
            small_c += s['vol'] * s['com']
            continue
        # Axis-aligned box over the part, thinned along its thinnest side to
        # the part's real volume (unrotated, see the note on the hull).
        center = (s['v'].min(0) + s['v'].max(0)) / 2
        ext = s['v'].max(0) - s['v'].min(0)
        k = int(np.argmin(ext))
        ext[k] = max(s['vol'] / np.prod(np.delete(ext, k)), 1e-3)
        prims.append(dict(name=f'part_{s["id"]}', type='box', size=ext.tolist(),
                          xyz=center.tolist(), rpy=[0.0, 0.0, 0.0], volume=float(np.prod(ext))))
    if small_v > 0:
        prims.append(dict(name='small_parts', type='sphere',
                          radius=(3 * small_v / (4 * math.pi)) ** (1 / 3),
                          xyz=(small_c / small_v).tolist(), rpy=[0, 0, 0], volume=small_v))

    x_vert = float(np.mean([t['pos'][0] for t in thrusters if abs(t['axis'][2]) > 0.9]))

    vol = sum(p['volume'] for p in prims) + DVL_VOLUME
    cob = (sum(p['volume'] * np.array(p['xyz']) for p in prims) + DVL_VOLUME * DVL_POS) / vol
    mass = RHO * vol - NET_BUOYANCY_KG

    # ---- mass distribution ----
    items = []  # (mass, com, inertia about own com)
    for s in shells:
        if not s['closed'] or s['vol'] <= 0 or s['role'] == 'torpedo_dart':
            continue
        if s['role'] == 'thruster':
            continue
        rho = MATERIALS[material_for(tuple(np.round(np.median(s['cols'], 0), 3)), s['role'])][0]
        items.append((rho * s['vol'], s['com'], rho * s['I1']))
    for t in thrusters:
        items.append((THRUSTER_MASS, t['pos'], np.eye(3) * THRUSTER_MASS * 0.045**2 * 0.5))
    items.append((DVL_MASS, DVL_POS, np.eye(3) * 2e-4))
    known = sum(m for m, _, _ in items)

    def box_inertia(m, size):
        a, b, c = size
        return np.diag([b * b + c * c, a * a + c * c, a * a + b * b]) * m / 12

    m_ball = mass - known - BATTERY_MASS - ELECTRONICS_MASS
    if m_ball <= 0:
        sys.exit(f'CAD parts + battery + electronics ({mass - m_ball:.2f} kg) exceed the '
                 f'trimmed mass ({mass:.2f} kg): no room for trim weights')
    # Trim as the team does it: the lead goes on the bottom of the frame where
    # it levels the vehicle (centre of mass straight under the centre of
    # buoyancy); if the frame ends before that point, the lead goes to its end
    # and the battery slides along the tube for the rest.
    frame = np.vstack([s['v'] for s in shells if s['role'] == 'part'])
    z_bottom = frame[:, 2].min()
    rails = frame[frame[:, 2] < z_bottom + 0.02]
    # Trimmed in the water, the vehicle rises slowly (slightly positive) and
    # the team adds weight until it rises level: the surplus buoyancy at the
    # CoB is then balanced by the heave drag, which acts over the vertical
    # thrusters (see the drag lines below), so the CoM sits a hair off the CoB.
    target = cob[:2] + NET_BUOYANCY_KG / mass * (cob[:2] - np.array([x_vert, 0.0]))
    moment = sum(m * c for m, c, _ in items)[:2]
    xc_tube = (fx0 + rx1) / 2
    m_in = BATTERY_MASS + ELECTRONICS_MASS
    need = mass * target - moment - m_in * np.array([xc_tube, 0.0])  # for the lead
    p_ball = need / m_ball
    p_ball = np.clip(p_ball, rails[:, :2].min(0) + 0.03, rails[:, :2].max(0) - 0.03)
    shift = (need - m_ball * p_ball) / m_in  # left for battery + electronics
    half = (fx0 - rx1) / 2 - BATTERY_SIZE[0] / 2
    if abs(shift[0]) > half:
        sys.exit(f'cannot trim level: battery would have to move {shift[0]:+.3f} m')
    batt = np.array([xc_tube + shift[0], shift[1], BATTERY_Z])
    elec = np.array([xc_tube + shift[0], shift[1], ELECTRONICS_Z])
    items.append((BATTERY_MASS, batt, box_inertia(BATTERY_MASS, BATTERY_SIZE)))
    items.append((ELECTRONICS_MASS, elec, box_inertia(ELECTRONICS_MASS, (0.2, 0.08, 0.06))))
    p_ball = np.array([p_ball[0], p_ball[1], z_bottom + BALLAST_ABOVE_BOTTOM])
    items.append((m_ball, p_ball, box_inertia(m_ball, (0.06, 0.04, 0.02))))
    print(f'trim: lead {m_ball:.2f} kg at {np.round(p_ball, 3)}, battery at {np.round(batt, 3)}')
    m_int, p_int = m_ball, p_ball
    com = sum(m * c for m, c, _ in items) / mass
    inertia = np.zeros((3, 3))
    for m, c, i1 in items:
        d = c - com
        inertia += i1 + m * (d @ d * np.eye(3) - np.outer(d, d))

    # ---- added mass (about base_link origin) ----
    M6 = np.zeros((6, 6))
    n_sl = 24
    xs = np.linspace(hx0, hx1, n_sl + 1)
    disp_hull = math.pi * r_hull**2 * hull_len
    for i in range(n_sl):
        xc = (xs[i] + xs[i + 1]) / 2
        dl = xs[i + 1] - xs[i]
        trans = HULL_TRANSVERSE_K * RHO * math.pi * r_hull**2 * dl
        ax = HULL_AXIAL_K * RHO * disp_hull / n_sl
        M6 += added_mass_at_origin(np.diag([ax, trans, trans]), np.array([xc, 0, 0]))
    for t in thrusters:
        a = t['axis']
        A = THRUSTER_ADDED_RADIAL * np.eye(3) + (THRUSTER_ADDED_AXIAL - THRUSTER_ADDED_RADIAL) * np.outer(a, a)
        M6 += added_mass_at_origin(A, t['pos'])
    rng = np.random.default_rng(1)
    for s in parts:
        if s['vol'] < SMALL_PART_VOLUME:
            continue
        ext = s['v'].max(0) - s['v'].min(0)
        diag = np.zeros(3)
        for i in range(3):
            a_, b_ = sorted(np.delete(ext, i))
            if a_ < 1e-3:
                continue
            pts, pa = silhouette(s['v'], s['tris'], i, pix=0.002, rng=rng)
            solidity = min(1.0, len(pts) * pa / (a_ * b_))
            diag[i] = (plate_coefficient(b_ / a_) * RHO * math.pi / 4 * a_**2 * b_
                       * perforation_factor(solidity))
        # spread along the longest extent so the part also adds rotational inertia
        k = int(np.argmax(ext))
        lo, hi = s['v'][:, k].min(), s['v'][:, k].max()
        for f in (np.arange(5) + 0.5) / 5:
            c = s['com'].copy()
            c[k] = lo + f * (hi - lo)
            M6 += added_mass_at_origin(np.diag(diag) / 5, c)
    M6 = (M6 + M6.T) / 2

    # ---- drag from silhouettes of the whole vehicle ----
    allv = np.vstack([s['v'] for s in shells if s['role'] != 'torpedo_dart'])
    allt, off = [], 0
    for s in shells:
        if s['role'] == 'torpedo_dart':
            continue
        allt.append(s['tris'] + off)
        off += len(s['v'])
    allt = np.vstack(allt)
    sil = {}
    for i, name in enumerate('xyz'):
        pts, pa = silhouette(allv, allt, i, pix=0.002, rng=rng)
        sil[name] = (pts, pa)
    area = {k: len(p) * pa for k, (p, pa) in sil.items()}
    # Where each drag force acts: the centroid of the silhouette it comes
    # from (x drag: (y, z) of the front view, etc.).
    drag_at = {k: p.mean(0) for k, (p, _) in sil.items()}
    print('drag centres: x-drag at (y, z) =', np.round(drag_at['x'], 4),
          ' y-drag at (x, z) =', np.round(drag_at['y'], 4),
          ' z-drag at (x, y) =', np.round(drag_at['z'], 4))
    quad = {
        'xUabsU': -0.5 * RHO * CD['x'] * area['x'],
        'yVabsV': -0.5 * RHO * CD['y'] * area['y'],
        'zWabsW': -0.5 * RHO * CD['z'] * area['z'],
    }

    # Rotational drag by strip theory, part by part: in rotation the parts on
    # opposite sides move in opposite directions, so one part does not shield
    # another the way it does in translation (the whole-vehicle silhouette
    # would count the two side plates once).
    # silhouette coords: along x -> (y, z); along y -> (x, z); along z -> (x, y)
    m3 = {(a, k): 0.0 for a in 'xyz' for k in (0, 1)}
    for s in shells:
        if s['role'] == 'torpedo_dart':
            continue
        for i, a in enumerate('xyz'):
            pts, pa = silhouette(s['v'], s['tris'], i, pix=0.003, rng=rng)
            for k in (0, 1):
                m3[(a, k)] += (np.abs(pts[:, k]) ** 3).sum() * pa
    half = 0.5 * RHO
    quad['kPabsP'] = -half * (CD['y'] * m3[('y', 1)] + CD['z'] * m3[('z', 1)])
    quad['mQabsQ'] = -half * (CD['x'] * m3[('x', 1)] + CD['z'] * m3[('z', 0)])
    quad['nRabsR'] = -half * (CD['x'] * m3[('x', 0)] + CD['y'] * m3[('y', 0)])
    # Strip theory over the solid parts misses most of the rotational drag of
    # an open frame (vortex shedding off every plate edge and hole, thruster
    # ducts, cables). Use at least what was measured on a BlueROV2 Heavy, a
    # frame of the same size (Wu 2018; von Benzon et al. 2022): without it
    # the vehicle rocks for a dozen periods after every push.
    for k in ('kPabsP', 'mQabsQ', 'nRabsR'):
        quad[k] = min(quad[k], ROT_QUAD_MIN)
    quad = {k: float(v) for k, v in quad.items()}
    lin = {
        'xU': quad['xUabsU'] * LIN_CROSSOVER_TRANS,
        'yV': quad['yVabsV'] * LIN_CROSSOVER_TRANS,
        'zW': quad['zWabsW'] * LIN_CROSSOVER_TRANS,
        'kP': min(quad['kPabsP'] * LIN_CROSSOVER_ROT, ROT_LIN_MIN),
        'mQ': min(quad['mQabsQ'] * LIN_CROSSOVER_ROT, ROT_LIN_MIN),
        'nR': min(quad['nRabsR'] * LIN_CROSSOVER_ROT, ROT_LIN_MIN),
    }
    cross, plates = plate_lift_terms(parts, rng)
    # Hull tube: slender-body theory (Allen & Perkins) puts the potential
    # side force of a body with a blunt base at the base, F = -U w m'(x_base),
    # m' = sectional added mass. The tube ends in a flat flange, so the rear
    # end lifts and the front one is part of the Munk moment already counted.
    m_base = HULL_TRANSVERSE_K * RHO * math.pi * r_hull**2
    xb = float(hx0)
    for key, val in (('yVabsU', -m_base), ('yRabsU', -m_base * xb),
                     ('nVabsU', -m_base * xb), ('nRabsU', -m_base * xb * xb),
                     ('zWabsU', -m_base), ('zQabsU', m_base * xb),
                     ('mWabsU', m_base * xb), ('mQabsU', -m_base * xb * xb)):
        cross[key] = cross.get(key, 0.0) + val
    plates.append(dict(normal='hull base', area=math.pi * r_hull**2, x=xb, k=-m_base))
    # gz's Hydrodynamics applies its force at the link ORIGIN, not where the
    # drag acts. The real vehicle goes straight forward, sideways and up/down
    # in MANUAL. In steady motion thrust and drag are equal and opposite, so
    # that only works if each axis' drag acts on the line of the thrusters
    # that drive it (they are not on the CoM: the verticals are 3 cm aft of
    # it, the horizontals 3 cm above it). Moment terms put each drag force
    # there. The silhouette centroids, which weigh the open plates like
    # solid ones, are 2 cm off and make the vehicle pitch over in a climb or
    # at full surge (printed above, for reference).
    hor = [t['pos'] for t in thrusters if abs(t['axis'][2]) < 0.1]
    x_hor, z_hor = float(np.mean([p_[0] for p_ in hor])), float(np.mean([p_[2] for p_ in hor]))
    yx, zx = 0.0, z_hor  # surge drag
    xy, zy = x_hor, z_hor  # sway drag
    xz, yz = x_vert, 0.0  # heave drag
    print(f'drag lines: surge z = {zx:.4f}, sway x = {xy:.4f} z = {zy:.4f}, heave x = {xz:.4f}')
    for abs_, d in (('', lin), ('abs', quad)):
        def term(f, v):  # e.g. ('m', 'W') -> 'mW' or 'mWabsW'
            return f + v + (abs_ + v if abs_ else '')
        for key, val in ((term('m', 'U'), zx * d[term('x', 'U')]),
                         (term('n', 'U'), -yx * d[term('x', 'U')]),
                         (term('k', 'V'), -zy * d[term('y', 'V')]),
                         (term('n', 'V'), xy * d[term('y', 'V')]),
                         (term('k', 'W'), yz * d[term('z', 'W')]),
                         (term('m', 'W'), -xz * d[term('z', 'W')])):
            if val:
                cross[key] = cross.get(key, 0.0) + float(val)
    return dict(prims=prims, thrusters=thrusters, volume=vol, cob=cob, mass=mass,
                com=com, inertia=inertia, internal=(m_int, p_int), known=known,
                added_mass=M6, quad=quad, lin=lin, area=area, cross=cross, plates=plates,
                bbox=(allv.min(0), allv.max(0)))


def plate_lift_terms(parts, rng):
    """Lift of the thin plates in forward motion, as |u|-scaled damping terms.

    The fluid added mass (integrated by the physics engine) produces the Munk
    moment (Y_vdot - X_udot) u v, a pure couple that turns the vehicle
    broadside: in slender-body terms a force -U v m' at the leading edge of
    each part and +U v m' at its trailing edge. At a sharp or blunt trailing
    edge the flow separates and the rear force is not there (Kutta condition;
    Jones' slender-wing theory, the same for a blunt base in Allen & Perkins'
    body theory). What is left is the lift: it resists sideslip, and since it
    sits at the leading edge the turning moment is much smaller than the
    bare Munk moment. So each plate gets F_n = k |u| w_l at its TRAILING edge
    x_te, cancelling the rear half of the couple, with k = -0.5 rho S dCL/da
    (Helmbold; = -rho pi b^2 / 4, Jones, for a low aspect-ratio plate),
    S = solid area, w_l = cross-flow at x_te (w_n + omega x r):
      normal y (side plate):  yVabsU = k, yRabsU = k x_te,
                              nVabsU = k x_te, nRabsU = k x_te^2
      normal z (flat plate):  zWabsU = k, zQabsU = -k x_te,
                              mWabsU = -k x_te, mQabsU = k x_te^2
    (force_i = coef * |u| * vel_j, the Hydrodynamics plugin's iJabsK terms.)
    """
    cross = {}
    plates = []

    def add(key, val):
        cross[key] = cross.get(key, 0.0) + val

    for s in parts:
        if s['vol'] < SMALL_PART_VOLUME:
            continue
        ext = s['v'].max(0) - s['v'].min(0)
        i = int(np.argmin(ext))
        rest = sorted(np.delete(ext, i))
        if i == 0 or ext[i] > PLATE_THINNESS * rest[0]:
            continue  # not a plate, or faces the flow (no lift in surge)
        chord = ext[0]
        span = ext[3 - i]  # the extent that is neither x nor the normal
        pts, pa = silhouette(s['v'], s['tris'], i, pix=0.002, rng=rng)
        solid = len(pts) * pa
        k = -0.5 * RHO * solid * helmbold_lift_slope(span / chord)
        xc = float(s['v'][:, 0].min())  # trailing edge in forward motion
        if i == 1:
            add('yVabsU', k)
            add('yRabsU', k * xc)
            add('nVabsU', k * xc)
            add('nRabsU', k * xc * xc)
        else:
            add('zWabsU', k)
            add('zQabsU', -k * xc)
            add('mWabsU', -k * xc)
            add('mQabsU', k * xc * xc)
        plates.append(dict(normal='xyz'[i], chord=chord, span=span, area=solid, x=xc, k=k))
    return cross, plates


# =============================================================================
# 6. Output
# =============================================================================
def r6(x):
    return [round(float(v), 6) for v in x]


def write_yaml(path, P, dart, dart_ext, step_name):
    am = P['added_mass']
    idx = 'xyzpqr'
    fam = {idx[i] + idx[j]: round(float(am[i, j]), 6) for i in range(6) for j in range(i, 6)}
    thr = []
    for t in P['thrusters']:
        thr.append(dict(xyz=r6(t['pos']), axis=r6(t['axis']), prop=t['prop']))
    data = {
        'source': {'step_file': step_name, 'generated': datetime.date.today().isoformat(),
                   'generator': 'scripts/vehicle_model/generate_vehicle_model.py'},
        'mass': round(float(P['mass']), 4),
        'com': r6(P['com']),
        'inertia': {'ixx': round(float(P['inertia'][0, 0]), 6),
                    'iyy': round(float(P['inertia'][1, 1]), 6),
                    'izz': round(float(P['inertia'][2, 2]), 6),
                    'ixy': round(float(P['inertia'][0, 1]), 6),
                    'ixz': round(float(P['inertia'][0, 2]), 6),
                    'iyz': round(float(P['inertia'][1, 2]), 6)},
        'displaced_volume': round(float(P['volume']), 7),
        'cob': r6(P['cob']),
        'net_buoyancy_kg': NET_BUOYANCY_KG,
        'fluid_added_mass': fam,
        'damping_linear': {k: round(float(v), 4) for k, v in P['lin'].items()},
        'damping_quadratic': {k: round(float(v), 4) for k, v in P['quad'].items()},
        # Speed-proportional plate lift (see plate_lift_terms): Hydrodynamics
        # plugin parameter name -> value.
        'damping_cross': [dict(name=k, value=round(float(v), 4))
                          for k, v in P['cross'].items()],
        'projected_area': {k: round(float(v), 5) for k, v in P['area'].items()},
        # Ordered like ArduSub's vectored-6DOF frame: 1 FR, 2 FL, 3 RR, 4 RL
        # (horizontal), 5 FR, 6 FL, 7 RR, 8 RL (vertical). axis = direction a
        # positive command pushes the vehicle.
        'thrusters': thr,
        'torpedo_darts': [dict(xyz=r6(d)) for d in dart],
        'torpedo_dart_size': r6(dart_ext),
        'collisions': [
            {k: (r6(v) if isinstance(v, (list, np.ndarray)) else
                 (round(float(v), 6) if isinstance(v, float) else v))
             for k, v in p.items() if k != 'volume'} for p in P['prims']],
    }
    header = ('# GENERATED by scripts/vehicle_model/generate_vehicle_model.py - do not edit by\n'
              '# hand; change the constants in that script and regenerate. Frame: base_link\n'
              '# (x forward, y left, z up; origin = centre of the pressure hull). SI units.\n')
    path.write_text(header + yaml.safe_dump(data, sort_keys=False, width=100, allow_unicode=True),
                    encoding='utf-8')


# Direction a POSITIVE command pushes the vehicle, and propeller handedness,
# per ArduSub vectored-6DOF motor number. Taken unchanged from the previous
# hand-written model (BlueROV2 Heavy layout) that the ArduSub SITL parameters
# were set up for; the CAD only supplies positions and the axis line, and must
# agree with these (checked below).
S2 = 1 / math.sqrt(2)
ARDUSUB_THRUST_DIRS = [(-S2, -S2, 0), (-S2, S2, 0), (S2, -S2, 0), (S2, S2, 0),
                       (0, 0, -1), (0, 0, -1), (0, 0, -1), (0, 0, -1)]
ARDUSUB_PROP_TYPES = ['ccw', 'ccw', 'cw', 'cw', 'ccw', 'cw', 'cw', 'ccw']


def order_thrusters(thrusters):
    """ArduSub vectored-6DOF numbering, matching the existing ArduPilot params:
    1 front-right, 2 front-left, 3 rear-right, 4 rear-left horizontal; 5-8 the
    same order for the vertical ones."""
    def key(t):
        vert = abs(t['axis'][2]) > 0.5
        return (vert, t['pos'][0] < 0, t['pos'][1] > 0)
    out = sorted(thrusters, key=key)
    for i, t in enumerate(out):
        d = np.array(ARDUSUB_THRUST_DIRS[i])
        if abs(float(np.dot(t['axis'], d))) < 0.99:
            sys.exit(f'thruster {i + 1} at {t["pos"]}: CAD axis {t["axis"]} is not along the '
                     f'ArduSub direction {d}; the frame layout changed, update ARDUSUB_* too')
        t['axis'] = d
        t['prop'] = ARDUSUB_PROP_TYPES[i]
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('step', nargs='?', help='STEP file (omit to reuse --cache)')
    ap.add_argument('--cache', default=str(Path.home() / '.cache' / 'nautronics_step_cache.pkl'))
    ap.add_argument('--list', action='store_true', help='print shells and exit')
    ap.add_argument('--no-visual', action='store_true')
    args = ap.parse_args()
    cache = Path(args.cache)
    if args.step:
        shells = tessellate_step(args.step)
        with open(cache, 'wb') as f:
            pickle.dump(shells, f)
        step_name = Path(args.step).name
        cache.with_suffix('.source').write_text(step_name)
    else:
        with open(cache, 'rb') as f:
            shells = pickle.load(f)
        src = cache.with_suffix('.source')
        step_name = src.read_text().strip() if src.exists() else 'cached'
    r_hull = classify(shells)
    if args.list:
        for s in shells:
            ext = s['v'].max(0) - s['v'].min(0)
            print(s['id'], s['role'], int(s['closed']), f'{s["vol"] * 1e6:.1f}cm3',
                  np.round(s['com'], 3), np.round(ext, 3), np.round(np.median(s['cols'], 0), 2))
        return
    (MODEL_DIR / 'meshes').mkdir(exist_ok=True)
    (MODEL_DIR / 'config').mkdir(exist_ok=True)
    if not args.no_visual:
        n = build_visuals(shells, MODEL_DIR / 'meshes' / 'vehicle_2026.glb',
                          VISUAL_TRIANGLE_BUDGET)
        print(f'visual: {n} triangles')
    dart_ext = build_dart_visual(shells, MODEL_DIR / 'meshes' / 'torpedo_dart.glb')
    P = physics(shells, r_hull)
    P['thrusters'] = order_thrusters(P['thrusters'])
    darts = [next(s for s in shells if s['id'] == i)['com'] for i in TORPEDO_DART_SHELLS]
    write_yaml(MODEL_DIR / 'config' / 'vehicle_2026.yaml', P, darts, dart_ext, step_name)

    np.set_printoptions(precision=4, suppress=True)
    lo, hi = P['bbox']
    print(f'size (m): {hi - lo}  (x {lo[0]:.3f}..{hi[0]:.3f}, z {lo[2]:.3f}..{hi[2]:.3f})')
    print(f'displaced volume {P["volume"] * 1e3:.2f} L -> mass {P["mass"]:.2f} kg '
          f'(CAD parts {P["known"]:.2f} kg + battery {BATTERY_MASS} + electronics '
          f'{ELECTRONICS_MASS} + trim weights {P["internal"][0]:.2f} kg at '
          f'{np.round(P["internal"][1], 3)})')
    print(f'CoB {P["cob"]}  CoM {P["com"]}  BG {P["cob"][2] - P["com"][2]:.4f} m')
    print('inertia\n', P['inertia'])
    print('added mass diag', np.diag(P['added_mass']))
    print('projected areas', P['area'])
    print('quadratic', P['quad'])
    print('linear', P['lin'])
    for pl in P['plates']:
        print('lifting plate', {k: (round(v, 4) if isinstance(v, float) else v) for k, v in pl.items()})
    print('cross (plate lift)', {k: round(v, 3) for k, v in P['cross'].items()})
    for i, t in enumerate(P['thrusters'], 1):
        print(f'thruster {i}: pos {t["pos"]} axis {t["axis"]}')
    print(f'{len(P["prims"])} collision primitives')


if __name__ == '__main__':
    main()
