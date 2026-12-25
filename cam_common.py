# -*- coding: utf-8 -*-
"""My5AxisCAM v2.6.2_Universal Shared CAM Helpers, Multi-Job Resolution, Spatial Grids & Full Job.Model Obstacle Builder.

Consolidates shared FreeCAD utilities across Swarf, 3+2/3+1 Positional, 3D Ball Surface,
Commands, UI Helpers, and Simulator so there are zero cross-module helper duplicates:
 - icon_path()
 - Selection-aware multi-job find_active_job() & find_parent_job()
 - ToolController inspection (inspect_tool_controller) & feedrate helpers
 - Stock corner / bounding-box / cylinder / swing-clearance / tilted-Zmax helpers
 - Outward-normal and BaseFaces target collection helpers
 - Multi-body Job.Model obstacle tessellation with CAM Model clone deduplication
 - Shared obstacle cache signature + 3D uniform spatial triangle grid & AABB/point queries
"""

import math
import os
import numpy as np

try:
    import FreeCAD as App
    import FreeCADGui as Gui
except ImportError:
    App = None
    Gui = None

import kinematics


def icon_path(name="my5axiscam.svg"):
    """Resolve an icon path inside icons/<name>, falling back to my5axiscam.svg."""
    base = os.path.dirname(os.path.abspath(__file__))
    if name and name != "my5axiscam.svg":
        p = os.path.join(base, "icons", name)
        if os.path.exists(p):
            return p
    fb = os.path.join(base, "my5axiscam.svg")
    return fb if os.path.exists(fb) else ""


def _is_cam_job(obj):
    if obj is None:
        return False
    return bool(hasattr(obj, "Operations") and (hasattr(obj, "Stock") or hasattr(obj, "Tools")))


def _iter_clone_links(obj):
    """Return direct underlying source objects for FreeCAD CAM Model clones / Draft clones."""
    links = []
    if obj is None:
        return links
    base = getattr(obj, "Base", None)
    if base is not None:
        links.append(base)
    objs = getattr(obj, "Objects", None)
    if isinstance(objs, (list, tuple)):
        links.extend(o for o in objs if o is not None)
    return links


def _shapes_match_as_clone(obj_a, obj_b):
    """Return True if obj_a and obj_b represent the same solid (e.g., original part & Job.Model clone)."""
    if obj_a is None or obj_b is None:
        return False
    if obj_a is obj_b or id(obj_a) == id(obj_b):
        return True
    name_a = getattr(obj_a, "Name", None)
    name_b = getattr(obj_b, "Name", None)
    if name_a and name_b and name_a == name_b:
        return True

    # Direct Base / Objects clone link check (either direction)
    for src in _iter_clone_links(obj_a):
        if src is obj_b or (name_b and getattr(src, "Name", None) == name_b):
            return True
    for src in _iter_clone_links(obj_b):
        if src is obj_a or (name_a and getattr(src, "Name", None) == name_a):
            return True

    # Geometric clone match (same face count + coincident BoundBox + matching volume)
    sa = getattr(obj_a, "Shape", None)
    sb = getattr(obj_b, "Shape", None)
    if sa is None or sb is None:
        return False
    try:
        fa = getattr(sa, "Faces", None)
        fb = getattr(sb, "Faces", None)
        if fa is None or fb is None or len(fa) == 0 or len(fa) != len(fb):
            return False
        ba = sa.BoundBox
        bb = sb.BoundBox
        if (
            abs(ba.XMin - bb.XMin) > 0.05
            or abs(ba.XMax - bb.XMax) > 0.05
            or abs(ba.YMin - bb.YMin) > 0.05
            or abs(ba.YMax - bb.YMax) > 0.05
            or abs(ba.ZMin - bb.ZMin) > 0.05
            or abs(ba.ZMax - bb.ZMax) > 0.05
        ):
            return False
        va = float(getattr(sa, "Volume", 0.0))
        vb = float(getattr(sb, "Volume", 0.0))
        if va > 1e-3 and vb > 1e-3:
            if abs(va - vb) > 0.002 * max(va, vb):
                return False
        return True
    except Exception:
        return False


def _job_owns_object(job, cand):
    """Return True if cand is the job itself, an op in the job, or part of job.Model / job.Stock."""
    if job is None or cand is None:
        return False
    if cand is job:
        return True
    visited = set()
    frontier = list(getattr(cand, "InList", []) or [])
    for _ in range(4):
        nxt = []
        for o in frontier:
            if o is None or id(o) in visited:
                continue
            visited.add(id(o))
            if o is job:
                return True
            nxt.extend(getattr(o, "InList", []) or [])
        frontier = nxt

    ops_grp = getattr(getattr(job, "Operations", None), "Group", None) or []
    for op in ops_grp:
        if op is cand:
            return True

    model_grp = getattr(getattr(job, "Model", None), "Group", None) or []
    for m in model_grp:
        if _shapes_match_as_clone(m, cand):
            return True

    if getattr(job, "Stock", None) is cand:
        return True
    return False


def find_active_job(doc, sel=None):
    """Locate the most relevant CAM Job in doc (selection-aware for multi-job documents)."""
    if doc is None:
        return None
    jobs = [o for o in getattr(doc, "Objects", []) if _is_cam_job(o)]
    if not jobs:
        return None
    if len(jobs) == 1:
        return jobs[0]

    sel_list = sel
    if sel_list is None and Gui is not None:
        try:
            sel_list = Gui.Selection.getSelectionEx()
        except Exception:
            sel_list = None

    if sel_list:
        for s in sel_list:
            s_obj = getattr(s, "Object", s)
            for j in jobs:
                if _job_owns_object(j, s_obj):
                    return j

    # Prefer objects explicitly named like a Job if multiple matches exist
    for j in jobs:
        if "Job" in getattr(j, "Name", ""):
            return j
    return jobs[0]


def find_parent_job(obj, doc=None):
    """Locate the CAM Job owning obj, falling back to selection-aware find_active_job."""
    if obj is not None:
        if _is_cam_job(obj):
            return obj
        visited = set()
        frontier = list(getattr(obj, "InList", []) or [])
        for _ in range(4):
            nxt = []
            for o in frontier:
                if o is None or id(o) in visited:
                    continue
                visited.add(id(o))
                if _is_cam_job(o):
                    return o
                nxt.extend(getattr(o, "InList", []) or [])
            frontier = nxt

    target_doc = doc
    if target_doc is None and obj is not None:
        target_doc = getattr(obj, "Document", None)
    if target_doc is None and App is not None:
        target_doc = App.ActiveDocument
    return find_active_job(target_doc)


def inspect_tool_controller(tc, default_rad=3.0):
    """Return (tool_radius_mm, is_ball_detected, tool_label) for a FreeCAD ToolController."""
    rad = float(default_rad)
    is_ball = False
    label = "Unknown"
    if tc is not None and hasattr(tc, "Tool") and tc.Tool is not None:
        t = tc.Tool
        label = str(getattr(t, "Label", getattr(t, "Name", "Tool")))
        if hasattr(t, "Diameter"):
            try:
                rad = float(t.Diameter.Value) / 2.0
            except AttributeError:
                rad = float(t.Diameter) / 2.0
        shape_name = str(getattr(t, "ShapeName", "")).lower()
        t_type = str(getattr(t, "ToolType", "")).lower()
        tc_lbl = str(getattr(tc, "Label", getattr(tc, "Name", ""))).lower()
        if "ball" in shape_name or "ball" in label.lower() or "ball" in t_type or "ball" in tc_lbl:
            is_ball = True
    return rad, is_ball, label


def get_camera_spindle_axis(as_vector=False):
    """Return unit world spindle direction pointing from the part toward the active 3D viewport camera.

    Looking straight down the desired spindle approach direction means the outward tool axis
    (+Z in the indexed plane) is the opposite of FreeCAD's ActiveView.getViewDirection().
    Returns (vx, vy, vz) tuple by default, or App.Vector when as_vector=True (and FreeCAD is loaded).
    """
    ax = (0.0, 0.0, 1.0)
    if App is not None and getattr(App, "GuiUp", False) and Gui is not None:
        try:
            view = Gui.ActiveDocument.ActiveView if Gui.ActiveDocument else None
            if view is not None:
                if hasattr(view, "getViewDirection"):
                    vdir = view.getViewDirection()
                    vx, vy, vz = -float(vdir.x), -float(vdir.y), -float(vdir.z)
                    l = math.sqrt(vx * vx + vy * vy + vz * vz)
                    if l > 1e-6:
                        ax = (vx / l, vy / l, vz / l)
                elif hasattr(view, "getCameraNode"):
                    cam = view.getCameraNode()
                    q = cam.orientation.getValue().getValue()
                    rot = App.Rotation(q[0], q[1], q[2], q[3])
                    z_cam = rot.multVec(App.Vector(0.0, 0.0, 1.0))
                    ax = kinematics._v_norm((float(z_cam.x), float(z_cam.y), float(z_cam.z)))
        except Exception:
            ax = (0.0, 0.0, 1.0)
    if as_vector and App is not None:
        return App.Vector(ax[0], ax[1], ax[2])
    return ax


def get_feedrate_mm_min(obj, default=400.0):
    """Return feedrate in mm/min from ToolController.HorizFeed (if > 0) or obj.FeedRate."""
    tc = getattr(obj, "ToolController", None)
    if tc and hasattr(tc, "HorizFeed"):
        try:
            val = float(tc.HorizFeed.getValueAs("mm/min").Value)
            if val > 0.0:
                return val
        except Exception:
            pass
    return max(float(getattr(obj, "FeedRate", default)), 1.0)


def auto_outward_sign(parent_obj, face, p_mid=None, n_unit=None):
    """Return +1.0 if n_unit (or face normal) points outside parent_obj's solid, -1.0 if inside."""
    shape = getattr(parent_obj, "Shape", None)
    if shape is None or not getattr(shape, "Solids", None):
        return 1.0
    try:
        if p_mid is None:
            u_min, u_max, v_min, v_max = face.ParameterRange
            u_m, v_m = 0.5 * (u_min + u_max), 0.5 * (v_min + v_max)
            p_mid = face.valueAt(u_m, v_m)
            n_chk = App.Vector(face.normalAt(u_m, v_m) if n_unit is None else n_unit)
        else:
            if n_unit is None:
                u_min, u_max, v_min, v_max = face.ParameterRange
                n_chk = App.Vector(face.normalAt(0.5 * (u_min + u_max), 0.5 * (v_min + v_max)))
            else:
                n_chk = App.Vector(n_unit)
        n_chk.normalize()
        eps = 0.05
        in_plus = shape.isInside(p_mid + (n_chk * eps), 1e-4, False)
        in_minus = shape.isInside(p_mid - (n_chk * eps), 1e-4, False)
        if in_plus and not in_minus:
            return -1.0
        if in_minus and not in_plus:
            return 1.0
    except Exception:
        pass
    return 1.0


def collect_target_faces(obj, allow_legacy_baseface=False):
    """Return list of (parent_obj, sub_name, face) from obj.BaseFaces (and optional legacy BaseFace)."""
    targets = []
    base_faces = getattr(obj, "BaseFaces", None)
    if base_faces:
        for parent_obj, sub_names in base_faces:
            if not parent_obj or not sub_names:
                continue
            if isinstance(sub_names, str):
                sub_names = [sub_names]
            for sname in sub_names:
                try:
                    sub = parent_obj.getSubObject(sname)
                    if sub is not None and hasattr(sub, "ParameterRange"):
                        targets.append((parent_obj, sname, sub))
                except Exception:
                    pass
    if allow_legacy_baseface and not targets:
        legacy = getattr(obj, "BaseFace", None)
        if legacy and legacy[0] and legacy[1]:
            parent_obj = legacy[0]
            sub_names = legacy[1] if isinstance(legacy[1], (list, tuple)) else [legacy[1]]
            for sname in sub_names:
                try:
                    sub = parent_obj.getSubObject(sname)
                    if sub is not None and hasattr(sub, "ParameterRange"):
                        targets.append((parent_obj, sname, sub))
                except Exception:
                    pass
    return targets


def get_stock_bbox_tuple(obj_or_job):
    """Return (xmin, xmax, ymin, ymax, zmin, zmax) of Job.Stock.Shape.BoundBox, or None."""
    job = obj_or_job if _is_cam_job(obj_or_job) else find_parent_job(obj_or_job)
    if job is None:
        return None
    stock = getattr(job, "Stock", None)
    if stock is None or not hasattr(stock, "Shape"):
        return None
    try:
        bb = stock.Shape.BoundBox
        if bb.XLength < 0.1 or bb.YLength < 0.1 or bb.ZLength < 0.1:
            return None
        return (
            float(bb.XMin),
            float(bb.XMax),
            float(bb.YMin),
            float(bb.YMax),
            float(bb.ZMin),
            float(bb.ZMax),
        )
    except Exception:
        return None


def get_stock_cylinder_info(obj_or_job):
    """Detect cylindrical Job.Stock and return {center, axis, radius, half_len, bbox}, or None.

    Works for FreeCAD CAM CreateCylinder stock as well as StockFromExisting round bar stock
    along any axis (Z, X, Y, or arbitrary orientation), verifying exact cylinder volume so
    bored tubes or boxes with holes are never misclassified.
    """
    job = obj_or_job if _is_cam_job(obj_or_job) else find_parent_job(obj_or_job)
    if job is None:
        return None
    stock = getattr(job, "Stock", None)
    if stock is None or not hasattr(stock, "Shape"):
        return None
    shape = stock.Shape
    if shape is None or getattr(shape, "isNull", lambda: False)():
        return None

    try:
        faces = list(getattr(shape, "Faces", []) or [])
        if len(faces) != 3:
            return None

        cyl_faces = []
        plane_faces = []
        for f in faces:
            surf = getattr(f, "Surface", None)
            sname = type(surf).__name__ if surf is not None else ""
            if sname == "Cylinder" or (hasattr(surf, "Radius") and hasattr(surf, "Axis") and hasattr(surf, "Center")):
                cyl_faces.append(f)
            elif sname == "Plane" or (hasattr(surf, "Axis") and not hasattr(surf, "Radius")):
                plane_faces.append(f)

        if len(cyl_faces) != 1 or len(plane_faces) != 2:
            return None

        cf = cyl_faces[0]
        csurf = cf.Surface
        rad = float(csurf.Radius)
        if rad <= 1e-3:
            return None

        # Verify full 360-deg cylindrical face
        u_min, u_max, _, _ = cf.ParameterRange
        if abs(float(u_max) - float(u_min)) < (2.0 * math.pi - 0.08):
            return None

        ax_raw = kinematics._to_xyz(csurf.Axis)
        ax = kinematics._v_norm(ax_raw, fallback=(0.0, 0.0, 1.0))

        # Verify both end caps are perpendicular to the cylinder axis
        for pf in plane_faces:
            pn = kinematics._v_norm(kinematics._to_xyz(pf.Surface.Axis), fallback=(0.0, 0.0, 1.0))
            if abs(kinematics._v_dot(pn, ax)) < 0.995:
                return None

        c0 = kinematics._to_xyz(csurf.Center)
        v_pts = []
        for pf in plane_faces:
            for v in getattr(pf, "Vertexes", []) or []:
                v_pts.append(kinematics._to_xyz(v.Point))
        if not v_pts:
            for v in getattr(shape, "Vertexes", []) or []:
                v_pts.append(kinematics._to_xyz(v.Point))
        if not v_pts:
            return None

        s_vals = [kinematics._v_dot(kinematics._v_sub(p, c0), ax) for p in v_pts]
        s_min = min(s_vals)
        s_max = max(s_vals)
        height = s_max - s_min
        if height <= 1e-3:
            return None

        # Verify solid volume matches solid cylinder within 1.5%
        vol = float(getattr(shape, "Volume", 0.0))
        if vol > 1e-3:
            exp_vol = math.pi * rad * rad * height
            if abs(vol - exp_vol) > 0.015 * exp_vol:
                return None

        s_mid = 0.5 * (s_min + s_max)
        center = kinematics._v_add(c0, kinematics._v_scale(ax, s_mid))
        bb = shape.BoundBox
        bbox = (
            float(bb.XMin),
            float(bb.XMax),
            float(bb.YMin),
            float(bb.YMax),
            float(bb.ZMin),
            float(bb.ZMax),
        )
        return {
            "center": center,
            "axis": ax,
            "radius": rad,
            "half_len": 0.5 * height,
            "bbox": bbox,
        }
    except Exception:
        return None


def get_stock_corners(obj_or_job, as_vectors=False):
    """Return the 8 corners of Job.Stock.Shape.BoundBox as (x,y,z) tuples or App.Vectors, or None."""
    bbox = get_stock_bbox_tuple(obj_or_job)
    if bbox is None:
        return None
    xmin, xmax, ymin, ymax, zmin, zmax = bbox
    corners = []
    for x in (xmin, xmax):
        for y in (ymin, ymax):
            for z in (zmin, zmax):
                if as_vectors and App is not None:
                    corners.append(App.Vector(x, y, z))
                else:
                    corners.append((x, y, z))
    return corners


def compute_stock_swing_clearance(stock_corners, pivot_len=0.0, margin=5.0, min_clearance=-1e9):
    """Return safe machine Z height guaranteed above all 8 rotating stock corners."""
    if not stock_corners:
        return float(min_clearance)
    p_len = float(pivot_len)
    max_r = 0.0
    for c in stock_corners:
        x, y, z = kinematics._to_xyz(c)
        r = math.sqrt(x * x + y * y + (z + p_len) ** 2)
        if r > max_r:
            max_r = r
    return max(float(min_clearance), max_r - p_len + float(margin))


def compute_tilted_stock_zmax(
    stock_corners, a_deg, b_deg, c_deg, pivot_len=0.0, machine_mode="5Axis_AC", use_rtcp=False
):
    """Return max machine-space (or part-space if use_rtcp) Z of Job.Stock at rotary pose, or None."""
    if not stock_corners:
        return None
    max_z = -1e9
    for c in stock_corners:
        x, y, z = kinematics._to_xyz(c)
        _, _, mz = kinematics.forward_machine_transform(
            a_deg, b_deg, c_deg, x, y, z,
            pivot_len=pivot_len, machine_mode=machine_mode, use_rtcp=use_rtcp,
        )
        if mz > max_z:
            max_z = mz
    return max_z


def compute_along_axis_clear_distance(p_tip, v_axis, stock_corners, margin=3.0, min_pull=4.0):
    """Return distance along +v_axis from p_tip needed to clear all Job.Stock corners by margin."""
    pull = float(min_pull)
    if not stock_corners:
        return pull
    px, py, pz = kinematics._to_xyz(p_tip)
    vx, vy, vz = kinematics._v_norm(kinematics._to_xyz(v_axis))
    for c in stock_corners:
        cx, cy, cz = kinematics._to_xyz(c)
        d = (cx - px) * vx + (cy - py) * vy + (cz - pz) * vz + float(margin)
        if d > pull:
            pull = d
    return pull


def build_obstacle_cache_signature(targets, parent_job=None, extra_key=None):
    """Build a hashable signature of selected targets & Job.Model bounds for obstacle mesh caching."""
    t_sig = tuple((getattr(p, "Name", id(p)), sn) for p, sn, _ in targets)
    m_sig = []
    try:
        m_grp = getattr(getattr(parent_job, "Model", None), "Group", None) or []
        for mobj in m_grp:
            sh = getattr(mobj, "Shape", None)
            if sh is not None:
                bb = sh.BoundBox
                m_sig.append((
                    getattr(mobj, "Name", id(mobj)),
                    len(getattr(sh, "Faces", ())),
                    round(float(bb.XMin), 2), round(float(bb.XMax), 2),
                    round(float(bb.YMin), 2), round(float(bb.YMax), 2),
                    round(float(bb.ZMin), 2), round(float(bb.ZMax), 2),
                ))
    except Exception:
        pass
    return (t_sig, tuple(m_sig), extra_key)


def _iter_obstacle_faces(targets, job=None):
    """Yield (solid_shape, face) for every non-selected face across target parents and Job.Model bodies.

    Automatically deduplicates FreeCAD CAM Model clones of selected parent solids so:
    - Selected target faces never self-collide against their CAM Model clone.
    - Non-selected faces of target solids are never tessellated twice.
    - Other solids in Job.Model (multi-body assemblies, fixtures, or real parts underneath
      a helper drive surface) ARE included in full as collision obstacles.
    """
    selected_by_parent = {}
    for parent_obj, sname, _ in targets:
        entry = selected_by_parent.setdefault(id(parent_obj), [parent_obj, set()])
        entry[1].add(sname)

    selected_parents = [entry[0] for entry in selected_by_parent.values()]

    # 1. Non-selected faces of every selected parent solid
    for parent_obj, sel_names in selected_by_parent.values():
        shape = getattr(parent_obj, "Shape", None)
        if shape is None or not hasattr(shape, "Faces"):
            continue
        for idx, f in enumerate(shape.Faces, start=1):
            if f"Face{idx}" in sel_names:
                continue
            yield shape, f

    # 2. Additional bodies in Job.Model (skipping clones of already-processed selected parents)
    if job is not None and hasattr(job, "Model") and getattr(job.Model, "Group", None):
        seen_model_objs = list(selected_parents)
        for m_obj in job.Model.Group:
            if m_obj is None:
                continue
            if any(_shapes_match_as_clone(m_obj, p_obj) for p_obj in seen_model_objs):
                continue
            seen_model_objs.append(m_obj)
            shape = getattr(m_obj, "Shape", None)
            if shape is None or not hasattr(shape, "Faces"):
                continue
            for f in shape.Faces:
                yield shape, f


def build_obstacle_triangles(targets, job=None, deflection=0.2, include_normals=True):
    """Tessellate obstacle faces across parent solids and Job.Model into exact triangle arrays.

    Returns dict {a, b, c, bmin, bmax[, n]} of (T, 3) float32 arrays, or None if no obstacles exist.
    """
    if not targets:
        return None

    a_list, b_list, c_list, n_list = [], [], [], []
    defl = float(deflection)
    for shape, f in _iter_obstacle_faces(targets, job=job):
        try:
            verts, tris = f.tessellate(defl)
            if not verts or not tris:
                continue
            v_arr = np.array([(v.x, v.y, v.z) for v in verts], dtype=np.float32)
            t_idx = np.array(tris, dtype=np.int32)
            fa = v_arr[t_idx[:, 0]]
            fb = v_arr[t_idx[:, 1]]
            fc = v_arr[t_idx[:, 2]]
            if include_normals:
                fn_raw = np.cross(fb - fa, fc - fa)
                fn_len = np.linalg.norm(fn_raw, axis=1)
                valid = fn_len > 1e-8
                if not np.any(valid):
                    continue
                fa, fb, fc = fa[valid], fb[valid], fc[valid]
                fn = fn_raw[valid] / fn_len[valid, None]

                if bool(getattr(shape, "Solids", None)) and App is not None:
                    c0 = (fa[0] + fb[0] + fc[0]) / 3.0
                    n0 = fn[0]
                    p_plus = App.Vector(
                        float(c0[0] + n0[0] * 0.05),
                        float(c0[1] + n0[1] * 0.05),
                        float(c0[2] + n0[2] * 0.05),
                    )
                    p_minus = App.Vector(
                        float(c0[0] - n0[0] * 0.05),
                        float(c0[1] - n0[1] * 0.05),
                        float(c0[2] - n0[2] * 0.05),
                    )
                    try:
                        if shape.isInside(p_plus, 1e-4, False) and (not shape.isInside(p_minus, 1e-4, False)):
                            fn = -fn
                    except Exception:
                        pass
                n_list.append(fn.astype(np.float32))

            a_list.append(fa)
            b_list.append(fb)
            c_list.append(fc)
        except Exception:
            pass

    if not a_list:
        return None

    ta = np.concatenate(a_list, axis=0)
    tb = np.concatenate(b_list, axis=0)
    tc = np.concatenate(c_list, axis=0)
    bmin = np.minimum(np.minimum(ta, tb), tc)
    bmax = np.maximum(np.maximum(ta, tb), tc)
    out = {"a": ta, "b": tb, "c": tc, "bmin": bmin, "bmax": bmax}
    if include_normals:
        out["n"] = np.concatenate(n_list, axis=0)
    return out


def build_tri_spatial_grid(tri_data, pad_r=0.0, crop_min=None, crop_max=None, cell_size=None):
    """Crop tri_data to optional AABB and index triangles into a fast 3D uniform spatial grid.

    - pad_r > 0: inserts each triangle padded by pad_r so point-radius queries (r <= pad_r)
      resolve via a single O(1) dict lookup (used by op_surface ball-gouge checks).
    - pad_r == 0: inserts exact triangle AABBs for general AABB queries via query_tri_grid_aabb()
      (used by op_swarf flat-endmill cylinder/floor checks).
    - Huge triangles spanning >16 cells (e.g. wide base plates) stay in a tiny `_large` array
      so grid construction stays <15 ms even on dense multi-body solids.
    """
    if tri_data is None:
        return None
    bmin = tri_data["bmin"]
    bmax = tri_data["bmax"]
    if bmin.shape[0] == 0:
        return None

    r = max(0.0, float(pad_r))
    if crop_min is not None and crop_max is not None:
        mask = (
            (bmax[:, 0] >= crop_min[0]) & (bmin[:, 0] <= crop_max[0])
            & (bmax[:, 1] >= crop_min[1]) & (bmin[:, 1] <= crop_max[1])
            & (bmax[:, 2] >= crop_min[2]) & (bmin[:, 2] <= crop_max[2])
        )
        if not np.any(mask):
            return None
        ta = np.ascontiguousarray(tri_data["a"][mask])
        tb = np.ascontiguousarray(tri_data["b"][mask])
        tc = np.ascontiguousarray(tri_data["c"][mask])
        tn = np.ascontiguousarray(tri_data["n"][mask]) if tri_data.get("n") is not None else None
        bmin = np.ascontiguousarray(bmin[mask])
        bmax = np.ascontiguousarray(bmax[mask])
    else:
        ta, tb, tc = tri_data["a"], tri_data["b"], tri_data["c"]
        tn = tri_data.get("n")

    cell_sz = float(cell_size) if (cell_size is not None and float(cell_size) > 0.5) else max(r * 2.5, 5.0)
    inv_c = 1.0 / cell_sz
    c0 = np.floor((bmin - r) * inv_c).astype(np.int32)
    c1 = np.floor((bmax + r) * inv_c).astype(np.int32)
    spans = (c1[:, 0] - c0[:, 0] + 1) * (c1[:, 1] - c0[:, 1] + 1) * (c1[:, 2] - c0[:, 2] + 1)
    large_idxs = np.where(spans > 16)[0].astype(np.int32)
    small_idxs = np.where(spans <= 16)[0]

    grid = {}
    for idx in small_idxs:
        ii = int(idx)
        x0, y0, z0 = int(c0[ii, 0]), int(c0[ii, 1]), int(c0[ii, 2])
        x1, y1, z1 = int(c1[ii, 0]), int(c1[ii, 1]), int(c1[ii, 2])
        for ix in range(x0, x1 + 1):
            for iy in range(y0, y1 + 1):
                for iz in range(z0, z1 + 1):
                    key = (ix, iy, iz)
                    lst = grid.get(key)
                    if lst is None:
                        grid[key] = [ii]
                    else:
                        lst.append(ii)

    grid_packed = {k: np.array(v, dtype=np.int32) for k, v in grid.items()}
    return {
        "a": ta,
        "b": tb,
        "c": tc,
        "n": tn,
        "bmin": bmin,
        "bmax": bmax,
        "_grid": grid_packed,
        "_grid_inv": inv_c,
        "_grid_pad": r,
        "_large": large_idxs,
    }


def query_tri_grid_aabb(tri_data, qmin, qmax):
    """Return int32 array of triangle indices overlapping AABB [qmin, qmax] using spatial grid if present."""
    if tri_data is None:
        return np.empty((0,), dtype=np.int32)
    bmin = tri_data["bmin"]
    bmax = tri_data["bmax"]
    if bmin.shape[0] == 0:
        return np.empty((0,), dtype=np.int32)

    q0x, q0y, q0z = float(qmin[0]), float(qmin[1]), float(qmin[2])
    q1x, q1y, q1z = float(qmax[0]), float(qmax[1]), float(qmax[2])

    grid = tri_data.get("_grid")
    if grid is not None:
        inv_c = float(tri_data["_grid_inv"])
        x0 = int(math.floor(q0x * inv_c))
        x1 = int(math.floor(q1x * inv_c))
        y0 = int(math.floor(q0y * inv_c))
        y1 = int(math.floor(q1y * inv_c))
        z0 = int(math.floor(q0z * inv_c))
        z1 = int(math.floor(q1z * inv_c))

        chunks = []
        if (x1 - x0 + 1) * (y1 - y0 + 1) * (z1 - z0 + 1) <= 128:
            for ix in range(x0, x1 + 1):
                for iy in range(y0, y1 + 1):
                    for iz in range(z0, z1 + 1):
                        arr = grid.get((ix, iy, iz))
                        if arr is not None:
                            chunks.append(arr)
            large = tri_data["_large"]
            if large.size > 0:
                chunks.append(large)
            if not chunks:
                return np.empty((0,), dtype=np.int32)
            cands = chunks[0] if len(chunks) == 1 else np.unique(np.concatenate(chunks))
            cb0 = bmin[cands]
            cb1 = bmax[cands]
            mask = (
                (cb1[:, 0] >= q0x) & (cb0[:, 0] <= q1x)
                & (cb1[:, 1] >= q0y) & (cb0[:, 1] <= q1y)
                & (cb1[:, 2] >= q0z) & (cb0[:, 2] <= q1z)
            )
            return cands[mask]

    mask = (
        (bmax[:, 0] >= q0x) & (bmin[:, 0] <= q1x)
        & (bmax[:, 1] >= q0y) & (bmin[:, 1] <= q1y)
        & (bmax[:, 2] >= q0z) & (bmin[:, 2] <= q1z)
    )
    return np.flatnonzero(mask).astype(np.int32)
