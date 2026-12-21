"""
Brain keychain enclosure, v2.
Top half   : the real brain surface (crown), hollow, holds the battery and the keyring lug.
Bottom half: a smooth, slightly rounded plate that follows the brain's outline, with the screen set into it.
The brain is scaled so the underside has room for the 38.5 mm glass plus a bezel.

Variants: big (1000 mAh, 9 x 30 x 44) and small (500 mAh, 5 x 30 x 35).
Outputs: out_brain/brain_<variant>_top.stl, brain_<variant>_bottom.stl
Run: python brain_case.py   (needs trimesh, manifold3d, cadquery, shapely; Brain_Keychain.stl next to this file)
"""
import os, numpy as np, trimesh
import cadquery as cq

HERE = os.path.dirname(os.path.abspath(__file__))
MESH = os.path.join(HERE, "Brain_Keychain.stl")
OUT = os.path.join(HERE, "out_brain"); os.makedirs(OUT, exist_ok=True)

WALL = 2.0
CLEAR = 0.3
GLASS_D, GLASS_TOP, PCB_BOT, COMP_BOT = 38.51, 2.02, -2.98, -6.38
LIP, LIP_T = 1.4, 1.2
BEZEL_MARGIN = 5.0
TAB_PTS = [(-13.9, -13.5), (-11.9, -16.0), (-9.9, -18.0), (-8.7, -19.0), (-7.6, -20.0), (-7.0, -21.0), (-5.0, -21.6), (-5.0, -22.5),
           ( 5.0, -22.5), ( 5.0, -21.6), ( 7.0, -21.0), ( 7.6, -20.0), ( 8.7, -19.0), ( 9.9, -18.0), (11.9, -16.0), (13.9, -13.5)]
VARIANTS = {"big": (30.0, 44.0, 9.0), "small": (30.0, 35.0, 5.0)}

def M(w):
    path = os.path.join(OUT, "_tmp.stl"); cq.exporters.export(w, path, tolerance=0.02, angularTolerance=0.1)
    return trimesh.load(path)

def zbox(z0, z1):
    return trimesh.creation.box(extents=(400, 400, z1 - z0), transform=trimesh.transformations.translation_matrix((0, 0, (z0 + z1) / 2)))

def load_brain():
    m = trimesh.load(MESH)
    m.merge_vertices(); m.update_faces(m.nondegenerate_faces()); m.update_faces(m.unique_faces()); m.fill_holes()
    if not m.is_watertight:
        m = m.voxelized(pitch=0.4).fill().marching_cubes; m.merge_vertices()
    m.apply_transform(trimesh.transformations.rotation_matrix(np.radians(90), [0, 1, 0]))   # underside -> -z
    m.apply_translation(-m.bounds.mean(axis=0))
    return m

def section_width(m, z):
    sec = m.section(plane_origin=[0, 0, z], plane_normal=[0, 0, 1])
    if sec is None: return None, None
    v = sec.vertices[:, :2]; return v.max(0) - v.min(0), v.mean(0)

def build(variant):
    bw, bl, bt = VARIANTS[variant]
    brain = load_brain()
    stack = (PCB_BOT - COMP_BOT) + 0.3 + 0.6 + bt + CLEAR + WALL      # height above the cut that the crown must hold
    need_w = GLASS_D + 2 * BEZEL_MARGIN
    # scale so that a horizontal cut about 30% up the brain is at least need_w wide in both axes
    zmin, zmax = brain.bounds[0][2], brain.bounds[1][2]
    w, _ = section_width(brain, zmin + 0.3 * (zmax - zmin))
    s = max(need_w / w[0], need_w / w[1], 1.0)
    brain.apply_scale(s)
    zmin, zmax = brain.bounds[0][2], brain.bounds[1][2]
    cut_z = None
    for z in np.arange(zmin + 1, zmax - 10, 0.5):
        w, c = section_width(brain, z)
        if w is not None and w[0] >= need_w and w[1] >= need_w: cut_z = z; break
    w, c = section_width(brain, cut_z)
    brain.apply_translation((-c[0], -c[1], -cut_z))
    zmax = brain.bounds[1][2]
    if zmax < stack + 3:
        brain.apply_scale((1, 1, (stack + 3) / zmax)); zmax = brain.bounds[1][2]
    print(f"[{variant}] scale x{s:.2f}; footprint at cut {w.round(1)}; crown height {zmax:.1f}; needs {stack:.1f}")

    # outline polygon at the cut
    sec = brain.section(plane_origin=[0, 0, 0.6], plane_normal=[0, 0, 1])
    path2d, _ = sec.to_planar()
    poly = max(path2d.polygons_full, key=lambda p: p.area)
    hull = poly.convex_hull.buffer(2.0).simplify(0.3)
    pts = [(float(x), float(y)) for x, y in hull.exterior.coords][:-1]

    # ---------------- TOP ----------------
    crown = trimesh.boolean.intersection([brain, zbox(0, 300)], engine="manifold")
    inner = crown.copy(); inner.vertices -= inner.vertex_normals * WALL
    inner = trimesh.Trimesh(inner.vertices, inner.faces, process=True)
    inner = trimesh.boolean.intersection([inner, zbox(-10, 300)], engine="manifold")
    top = trimesh.boolean.difference([crown, inner], engine="manifold")
    comp_top = (PCB_BOT - COMP_BOT) + 0.3
    bat_z0 = comp_top + 0.6
    r_b = GLASS_D / 2 + 3.5
    bpts = [(r_b * np.cos(a), r_b * np.sin(a)) for a in np.radians([45, 135, 225, 315])]
    bosses = cq.Workplane("XY").workplane(offset=0).pushPoints(bpts).circle(2.8).extrude(bat_z0 + bt + 1.5)
    pilots = cq.Workplane("XY").workplane(offset=-0.5).pushPoints(bpts).circle(0.8).extrude(8)
    bat_pocket = cq.Workplane("XY").workplane(offset=bat_z0).rect(bw + 2 * CLEAR, bl + 2 * CLEAR).extrude(bt + CLEAR)
    comp_cav = cq.Workplane("XY").workplane(offset=-0.5).circle(GLASS_D / 2 - 1).extrude(bat_z0 + 0.5)
    ly = brain.bounds[1][1] - 1.5
    lug = cq.Workplane("XY").workplane(offset=1.5).center(0, ly).rect(11, 11).extrude(5).edges("|Z").fillet(4)
    lug_hole = cq.Workplane("XZ").workplane(offset=-(ly + 9)).center(0, 4.0).circle(2.25).extrude(20)
    top = trimesh.boolean.union([top, M(bosses), M(lug)], engine="manifold")
    top = trimesh.boolean.difference([top, M(bat_pocket), M(comp_cav), M(pilots), M(lug_hole)], engine="manifold")

    # ---------------- BOTTOM ----------------
    PLATE_T = LIP_T + (GLASS_TOP - PCB_BOT) + 0.8
    # plate: outline extruded, then intersected with a large sphere so the underside is a gentle dome
    plate = cq.Workplane("XY").workplane(offset=-PLATE_T).polyline(pts).close().extrude(PLATE_T)
    DOME_R = 220.0                                            # bigger = flatter; 220 gives ~2 mm of rise over 60 mm
    dome = cq.Workplane("XY").sphere(DOME_R).translate((0, 0, DOME_R - PLATE_T - 1.6))
    plate = plate.intersect(dome)
    try: plate = plate.edges("<Z").fillet(1.5)
    except Exception: pass
    PLATE_T = PLATE_T + 1.6                                   # the dome adds height at the centre; the glass face is at the dome's lowest point
    glass_pocket = cq.Workplane("XY").workplane(offset=-PLATE_T + LIP_T).circle(GLASS_D / 2 + CLEAR).extrude(PLATE_T)
    tab = cq.Workplane("XY").workplane(offset=-PLATE_T + LIP_T).polyline(TAB_PTS).close().extrude(PLATE_T)
    window = cq.Workplane("XY").workplane(offset=-PLATE_T - 1).circle(GLASS_D / 2 - LIP).extrude(LIP_T + 2)
    usb_zc = -PLATE_T + LIP_T + (GLASS_TOP - (-4.15))
    usb = cq.Workplane("XZ").workplane(offset=0).center(0, usb_zc).rect(10.0, 7.0).extrude(-80)
    holes = cq.Workplane("XY").workplane(offset=-PLATE_T - 1).pushPoints(bpts).circle(1.15).extrude(PLATE_T + 2)
    heads = cq.Workplane("XY").workplane(offset=-PLATE_T - 0.01).pushPoints(bpts).circle(2.1).extrude(1.2)
    bottom = M(plate.cut(glass_pocket).cut(tab).cut(window).cut(usb).cut(holes).cut(heads))
    # also need the usb slot through the crown wall where the plug passes above z=0
    top = trimesh.boolean.difference([top, M(cq.Workplane("XZ").workplane(offset=0).center(0, 2.0).rect(10.0, 5.0).extrude(-80))], engine="manifold")

    for name, part in (("top", top), ("bottom", bottom)):
        part.export(os.path.join(OUT, f"brain_{variant}_{name}.stl"))
        print(f"  {name}: {part.extents.round(1)} mm, watertight={part.is_watertight}")
    return top, bottom

if __name__ == "__main__":
    for v in VARIANTS: build(v)
    print("done ->", OUT)
