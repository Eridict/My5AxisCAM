# -*- coding: utf-8 -*-
"""Multi-Face 4/5-Axis Swarf Milling Operation (v2.6.2_Universal: 5-Axis A/C & 4-Axis X/Y, Geometric Flat-Plane Fast-Path, Concave Corner Bowtie Trimming, Safe Midpoint Lead-In/Out, Spatial-Grid Adjacent-Face Gouge Guard, Ruled-Surface Guard, Non-TCP Linearization & G93)."""

import math
import time
import numpy as np
import FreeCAD as App
import FreeCADGui as Gui
import Part
import Path

try:
    from PySide6 import QtWidgets
except ImportError:
    from PySide import QtWidgets

import cam_common
import kinematics
import ui_helpers


def _get_tool_radius(obj):
    rad, _, _ = cam_common.inspect_tool_controller(getattr(obj, "ToolController", None), default_rad=3.175)
    return rad


def _compute_auto_stock_distance_planar(p_ref, n_out, stock_corners):
    """Project all 8 Stock corners onto n_out beyond planar wall point p_ref."""
    if not stock_corners:
        return 0.0
    max_d = 0.0
    for c in stock_corners:
        d = (c - p_ref).dot(n_out)
        if d > max_d:
            max_d = d
    return max(0.0, max_d)


def _compute_auto_stock_distance_curved(raw_samples, stock_corners):
    """Compute max outward radial stock thickness beyond a curved wall along its outward normals."""
    if not stock_corners or not raw_samples:
        return 0.0
    max_d = 0.0
    stride = max(1, len(raw_samples) // 25)
    for p_bot, _, _, n_out in raw_samples[::stride]:
        for c in stock_corners:
            d = (c - p_bot).dot(n_out)
            if d > max_d:
                max_d = d
    p_bot, _, _, n_out = raw_samples[-1]
    for c in stock_corners:
        d = (c - p_bot).dot(n_out)
        if d > max_d:
            max_d = d
    return max(0.0, max_d)


def _check_ruled_deviation(face, use_u_as_path, n_stations=9):
    """Measure max perpendicular deviation (mm) of mid-height surface points from straight rulings."""
    try:
        u_min, u_max, v_min, v_max = face.ParameterRange
        max_dev = 0.0
        for i in range(n_stations):
            t = i / float(max(1, n_stations - 1))
            if use_u_as_path:
                u = u_min + (u_max - u_min) * t
                p0 = face.valueAt(u, v_min)
                p1 = face.valueAt(u, v_max)
                p_mid = face.valueAt(u, 0.5 * (v_min + v_max))
            else:
                v = v_min + (v_max - v_min) * t
                p0 = face.valueAt(u_min, v)
                p1 = face.valueAt(u_max, v)
                p_mid = face.valueAt(0.5 * (u_min + u_max), v)
            seg = p1 - p0
            seg_len = seg.Length
            if seg_len < 1e-5:
                continue
            seg_u = seg * (1.0 / seg_len)
            rel = p_mid - p0
            proj = seg_u * rel.dot(seg_u)
            dev = (rel - proj).Length
            if dev > max_dev:
                max_dev = dev
        return max_dev
    except Exception:
        return 0.0


# =============================================================================
# 3-MODE PASS SCHEDULER (SingleFinish / RadialPeel / AxialStepdown)
# =============================================================================


def _build_radial_offsets(radial_stock, stepover, finish_allow):
    """Build outer-to-inner radial offset schedule (mm) ending at 0.0 (finished wall)."""
    stock = max(0.0, float(radial_stock))
    woc = max(0.05, float(stepover))
    fin = max(0.0, float(finish_allow))

    if stock <= 1e-4 and fin <= 1e-4:
        return [0.0]

    if stock <= 1e-4:
        return [round(fin, 4), 0.0]

    if fin > 1e-4 and fin < stock - 1e-4:
        rough_span = stock - fin
        n_rough = max(1, int(math.ceil(rough_span / woc)))
        offsets = [round(stock - (k / float(n_rough)) * rough_span, 4) for k in range(1, n_rough + 1)]
        offsets.append(0.0)
        return offsets

    n_passes = max(1, int(math.ceil(stock / woc)))
    offsets = [round(stock - (k / float(n_passes)) * stock, 4) for k in range(1, n_passes + 1)]
    if not offsets or abs(offsets[-1]) > 1e-4:
        offsets.append(0.0)
    else:
        offsets[-1] = 0.0
    return offsets


def _build_axial_offsets(wall_height, axial_stepdown):
    """Build top-to-bottom tool-axis offsets (mm) above the finished bottom pass, ending at 0.0.

    Matches op_surface's tool-axis roughing schedule: every layer removes <= axial_stepdown
    without cutting empty air at the top of the wall.
    """
    h = max(0.0, float(wall_height))
    doc = max(0.0, float(axial_stepdown))
    if doc <= 1e-4 or h <= doc + 1e-4:
        return [0.0]
    n_layers = max(1, int(math.ceil(h / doc)))
    offsets = [round(h - (k / float(n_layers)) * h, 4) for k in range(1, n_layers + 1)]
    offsets[-1] = 0.0
    return offsets


def _build_mode_schedule(obj, wall_height, auto_stock_dist):
    """Build [(axial_offset_mm, extra_radial_mm, is_finish_pass), ...] for the active PassMode."""
    pass_mode = str(getattr(obj, "PassMode", "SingleFinish"))
    step_size = max(0.05, float(getattr(obj, "StepSize", 1.0)))

    if pass_mode == "RadialPeel":
        use_auto = bool(getattr(obj, "AutoStockDistance", False))
        if use_auto and auto_stock_dist > 1e-3:
            stock = auto_stock_dist
        else:
            stock = max(0.0, float(getattr(obj, "RadialStock", 3.0)))
        fin = max(0.0, float(getattr(obj, "FinishAllowance", 0.0)))
        r_offsets = _build_radial_offsets(stock, step_size, fin)
        return [
            (0.0, r_off, (i == len(r_offsets) - 1) and (abs(r_off) <= 1e-4))
            for i, r_off in enumerate(r_offsets)
        ]

    if pass_mode == "AxialStepdown":
        a_offsets = _build_axial_offsets(wall_height, step_size)
        return [
            (a_off, 0.0, (i == len(a_offsets) - 1) and (abs(a_off) <= 1e-4))
            for i, a_off in enumerate(a_offsets)
        ]

    return [(0.0, 0.0, True)]


def _radial_offset_vector(n_out, tool_rad, extra_radial):
    """Compute part-space radial offset vector for tool radius + extra roughing stock."""
    base_vec = n_out * float(tool_rad)
    extra = float(extra_radial)
    if abs(extra) <= 1e-6:
        return base_vec
    if n_out.z < -1e-4:
        l_xy2 = n_out.x * n_out.x + n_out.y * n_out.y
        if l_xy2 > 0.09:
            scale = extra / l_xy2
            return base_vec + App.Vector(n_out.x * scale, n_out.y * scale, 0.0)
    return base_vec + (n_out * extra)


def _want_climb_for_pass(cut_mode, pass_idx, is_finish):
    """Return True if this pass should cut Climb, False for Conventional."""
    if cut_mode == "Conventional":
        return False
    if cut_mode == "ZigZagClimbFinish":
        if is_finish:
            return True
        return (pass_idx % 2) == 0
    return True


# =============================================================================
# PLANAR GEOMETRY HELPERS & BASE FACE MODEL EXTRACTION
# =============================================================================


def _fit_plane_from_pts(pts):
    """Compute exact unit normal and max out-of-plane deviation (mm) from 3D wire vertices."""
    if len(pts) < 3:
        return None, 1e9

    cx = sum(p.x for p in pts) / float(len(pts))
    cy = sum(p.y for p in pts) / float(len(pts))
    cz = sum(p.z for p in pts) / float(len(pts))
    centroid = App.Vector(cx, cy, cz)

    nx = ny = nz = 0.0
    n_pts = len(pts)
    for i in range(n_pts):
        p1 = pts[i]
        p2 = pts[(i + 1) % n_pts]
        nx += (p1.y - p2.y) * (p1.z + p2.z)
        ny += (p1.z - p2.z) * (p1.x + p2.x)
        nz += (p1.x - p2.x) * (p1.y + p2.y)

    nv = App.Vector(nx, ny, nz)
    if nv.Length < 1e-6:
        best_v = None
        best_l = 0.0
        for i in range(1, n_pts - 1):
            v = pts[i].sub(pts[0]).cross(pts[i + 1].sub(pts[0]))
            if v.Length > best_l:
                best_l = v.Length
                best_v = v
        if best_v is None or best_l < 1e-6:
            return None, 1e9
        nv = best_v

    n_unit = App.Vector(nv)
    n_unit.normalize()
    max_dev = max(abs(p.sub(centroid).dot(n_unit)) for p in pts)
    return n_unit, max_dev


def _slice_planar_polygon(pts, v_tool, h_climb, s_cut, tol=0.05):
    """Intersect a 3D planar vertex ring with plane (p . v_tool == s_cut)."""
    hits = []
    n_pts = len(pts)
    s_list = [p.dot(v_tool) for p in pts]

    for i in range(n_pts):
        p1 = pts[i]
        p2 = pts[(i + 1) % n_pts]
        s1 = s_list[i]
        s2 = s_list[(i + 1) % n_pts]

        if abs(s1 - s_cut) <= tol:
            hits.append(p1)
        if abs(s2 - s_cut) <= tol:
            hits.append(p2)

        if (s1 - s_cut) * (s2 - s_cut) < 0.0:
            ds = s2 - s1
            if abs(ds) > 1e-7:
                u = (s_cut - s1) / ds
                hits.append(p1 + ((p2 - p1) * u))

    if len(hits) < 2:
        return None

    hits.sort(key=lambda p: p.dot(h_climb))
    p_start, p_end = hits[0], hits[-1]
    if (p_end - p_start).Length < 0.25:
        return None
    return p_start, p_end


def _outer_wire_edges_are_straight(wire, chord_tol=0.03):
    """Return True if all edges on wire are straight line segments within chord_tol (mm).

    Rejects wavy-top or curved-base faces so they keep full curved B-Rep UV sampling.
    """
    edges = getattr(wire, "Edges", None) if wire is not None else None
    if not edges:
        return True
    for e in edges:
        verts = getattr(e, "Vertexes", None)
        if not verts or len(verts) < 2:
            continue
        p0, p1 = verts[0].Point, verts[-1].Point
        seg = p1 - p0
        seg_len = seg.Length
        if seg_len < 1e-4:
            continue
        if hasattr(e, "FirstParameter") and hasattr(e, "LastParameter") and hasattr(e, "valueAt"):
            try:
                t0, t1 = float(e.FirstParameter), float(e.LastParameter)
                seg_u = seg * (1.0 / seg_len)
                for f in (0.25, 0.5, 0.75):
                    pm = e.valueAt(t0 + (t1 - t0) * f)
                    rel = pm - p0
                    perp = rel - (seg_u * rel.dot(seg_u))
                    if perp.Length > chord_tol:
                        return False
            except Exception:
                pass
    return True


def _verify_geometrically_planar_surface(face, n_fit, p_ref, pos_tol=0.02, norm_tol_deg=0.5):
    """Verify a face is genuinely flat across a 4x4 interior grid (even if stored as a lofted BSpline).

    Rejects curved, conical, cylindrical, or twisted ruled faces strictly by point-to-plane
    deviation and surface normal consistency.
    """
    try:
        u_min, u_max, v_min, v_max = face.ParameterRange
        cos_n = math.cos(math.radians(norm_tol_deg))
        checked = 0
        for fu in (0.15, 0.38, 0.62, 0.85):
            u = u_min + (u_max - u_min) * fu
            for fv in (0.15, 0.38, 0.62, 0.85):
                v = v_min + (v_max - v_min) * fv
                p_chk = face.valueAt(u, v)
                if hasattr(face, "isInside"):
                    try:
                        if not face.isInside(p_chk, 0.02, True):
                            continue
                    except Exception:
                        pass
                if abs((p_chk - p_ref).dot(n_fit)) > pos_tol:
                    return False
                if hasattr(face, "normalAt"):
                    n_c = App.Vector(face.normalAt(u, v))
                    if n_c.Length > 1e-6:
                        n_c.normalize()
                        if abs(n_c.dot(n_fit)) < cos_n:
                            return False
                checked += 1
        if checked == 0:
            p_mid = face.valueAt(0.5 * (u_min + u_max), 0.5 * (v_min + v_max))
            if abs((p_mid - p_ref).dot(n_fit)) > pos_tol:
                return False
        return True
    except Exception:
        return False


def _face_bboxes_touch(fa, fb, tol=0.6):
    try:
        ba, bb = fa.BoundBox, fb.BoundBox
        return not (
            ba.XMax < bb.XMin - tol or bb.XMax < ba.XMin - tol
            or ba.YMax < bb.YMin - tol or bb.YMax < ba.YMin - tol
            or ba.ZMax < bb.ZMin - tol or bb.ZMax < ba.ZMin - tol
        )
    except Exception:
        return True


def _faces_share_boundary(pa, fa, pb, fb, tol=0.5):
    """Return True if fa and fb share a topological edge or meet within tol along a boundary edge."""
    if not _face_bboxes_touch(fa, fb, tol=max(tol, 0.5)):
        return False
    ea_list = getattr(fa, "Edges", None) or []
    eb_list = getattr(fb, "Edges", None) or []
    same_parent = (pa is pb) or (id(pa) == id(pb)) or (
        getattr(pa, "Name", None) and getattr(pa, "Name", None) == getattr(pb, "Name", None)
    )
    if same_parent and ea_list and eb_list:
        for ea in ea_list:
            is_same = getattr(ea, "isSame", None)
            for eb in eb_list:
                if ea is eb:
                    return True
                if callable(is_same):
                    try:
                        if is_same(eb):
                            return True
                    except Exception:
                        pass
    # Geometric vertex/midpoint fallback for edges from separate shapes or synthetic faces
    va = [v.Point for v in (getattr(fa, "Vertexes", None) or [])]
    vb = [v.Point for v in (getattr(fb, "Vertexes", None) or [])]
    if va and vb:
        shared_v = 0
        for p1 in va:
            for p2 in vb:
                if (p1 - p2).Length <= tol:
                    shared_v += 1
                    if shared_v >= 2:
                        return True
                    break
    return False


def _probe_ruling_open_air_vote(parent_obj, p_a, p_b, n_out):
    """Return +1 if p_a -> p_b points out of solid into open air, -1 if opposite, 0 if inconclusive."""
    shape = getattr(parent_obj, "Shape", None)
    if shape is None or not getattr(shape, "Solids", None) or not hasattr(shape, "isInside"):
        return 0
    v = p_b - p_a
    if v.Length < 1e-4:
        return 0
    v_u = App.Vector(v)
    v_u.normalize()
    n_u = App.Vector(n_out)
    if n_u.Length < 1e-6:
        return 0
    n_u.normalize()

    vote = 0
    for eps_n in (0.25, 0.80):
        for eps_a in (0.25, 1.0, 2.5):
            q_a = p_a + (n_u * eps_n) - (v_u * eps_a)
            q_b = p_b + (n_u * eps_n) + (v_u * eps_a)
            try:
                in_a = shape.isInside(q_a, 1e-4, False)
                in_b = shape.isInside(q_b, 1e-4, False)
                if in_a and not in_b:
                    vote += 1
                elif in_b and not in_a:
                    vote -= 1
            except Exception:
                pass
    if vote > 0:
        return 1
    if vote < 0:
        return -1
    return 0


def _orient_component_axis(comp_targets, axis_unit, obj):
    """Orient unit feature axis_unit to point from closed floor/root toward open air / spindle."""
    ax = App.Vector(axis_unit)
    if ax.Length < 1e-6:
        return App.Vector(0.0, 0.0, 1.0)
    ax.normalize()

    auto_out = bool(getattr(obj, "AutoOutwardNormal", True))
    inv_off = bool(getattr(obj, "InvertOffset", False))
    total_vote = 0
    comp_pts = []
    solid_centers = []

    for parent_obj, _, face in comp_targets:
        try:
            u_min, u_max, v_min, v_max = face.ParameterRange
            u_m, v_m = 0.5 * (u_min + u_max), 0.5 * (v_min + v_max)
            p_mid = face.valueAt(u_m, v_m)
            n_raw = App.Vector(face.normalAt(u_m, v_m))
            if n_raw.Length < 1e-6:
                continue
            n_raw.normalize()
            out_s = cam_common.auto_outward_sign(parent_obj, face, p_mid=p_mid, n_unit=n_raw) if auto_out else 1.0
            n_out = n_raw * (-1.0 if (inv_off ^ (out_s < 0.0)) else 1.0)
            n_out.normalize()

            f_pts = [v.Point for v in (getattr(face, "Vertexes", None) or [])]
            if not f_pts:
                f_pts = [
                    face.valueAt(u_min, v_min),
                    face.valueAt(u_max, v_min),
                    face.valueAt(u_min, v_max),
                    face.valueAt(u_max, v_max),
                ]
            comp_pts.extend(f_pts)
            s_vals = [p.dot(ax) for p in f_pts]
            s_min, s_max = min(s_vals), max(s_vals)
            if (s_max - s_min) < 1e-3:
                continue
            s_mid = p_mid.dot(ax)
            p_lo = p_mid + (ax * (s_min - s_mid))
            p_hi = p_mid + (ax * (s_max - s_mid))
            total_vote += _probe_ruling_open_air_vote(parent_obj, p_lo, p_hi, n_out)

            shp = getattr(parent_obj, "Shape", None)
            if shp is not None and hasattr(shp, "BoundBox"):
                bb = shp.BoundBox
                solid_centers.append(
                    App.Vector(0.5 * (bb.XMin + bb.XMax), 0.5 * (bb.YMin + bb.YMax), 0.5 * (bb.ZMin + bb.ZMax))
                )
        except Exception:
            continue

    if total_vote < 0:
        ax = ax * -1.0
    elif total_vote == 0:
        if abs(ax.z) > 0.15:
            if ax.z < 0.0:
                ax = ax * -1.0
        elif comp_pts and solid_centers:
            c_comp = App.Vector(
                sum(p.x for p in comp_pts) / float(len(comp_pts)),
                sum(p.y for p in comp_pts) / float(len(comp_pts)),
                sum(p.z for p in comp_pts) / float(len(comp_pts)),
            )
            c_sol = solid_centers[0]
            if (c_comp - c_sol).dot(ax) < -1e-3:
                ax = ax * -1.0
    return ax


def _infer_component_reference_axes(targets, obj):
    """Infer a consistent feature tool-axis per connected face group (supports side/tilted pockets & bosses).

    - Multi-face groups with curved ruled faces (e.g. corner fillets of a horizontal or tilted pocket):
      extracts the unambiguous straight ruling axis of the curved faces and orients it toward open air.
    - Pure-planar multi-face groups (e.g. sharp-cornered rectangular side pocket):
      computes the wall-normal nullspace axis (preserving pure world +Z on vertical drafted bosses).
    - Single isolated faces: returns None (preserves standard world +Z default).
    """
    n = len(targets)
    ref_axes = [None] * n
    if n < 2:
        return ref_axes

    adj = [[] for _ in range(n)]
    for i in range(n):
        pa, _, fa = targets[i]
        for j in range(i + 1, n):
            pb, _, fb = targets[j]
            if _faces_share_boundary(pa, fa, pb, fb, tol=0.5):
                adj[i].append(j)
                adj[j].append(i)

    visited = [False] * n
    components = []
    for i in range(n):
        if visited[i]:
            continue
        comp = []
        stack = [i]
        visited[i] = True
        while stack:
            u = stack.pop()
            comp.append(u)
            for v in adj[u]:
                if not visited[v]:
                    visited[v] = True
                    stack.append(v)
        components.append(comp)

    def _mid_dev(p1, p2, p3):
        return (p2 - ((p1 + p3) * 0.5)).Length

    for comp in components:
        if len(comp) < 2:
            continue

        curved_dirs = []
        all_normals = []

        for idx in comp:
            parent_obj, _, face = targets[idx]
            try:
                u_min, u_max, v_min, v_max = face.ParameterRange
                u_m, v_m = 0.5 * (u_min + u_max), 0.5 * (v_min + v_max)
                n_raw = App.Vector(face.normalAt(u_m, v_m))
                if n_raw.Length > 1e-6:
                    n_raw.normalize()
                    all_normals.append(n_raw)

                dev_u = max(
                    _mid_dev(face.valueAt(u_min, v_min), face.valueAt(u_m, v_min), face.valueAt(u_max, v_min)),
                    _mid_dev(face.valueAt(u_min, v_max), face.valueAt(u_m, v_max), face.valueAt(u_max, v_max)),
                )
                dev_v = max(
                    _mid_dev(face.valueAt(u_min, v_min), face.valueAt(u_min, v_m), face.valueAt(u_min, v_max)),
                    _mid_dev(face.valueAt(u_max, v_min), face.valueAt(u_max, v_m), face.valueAt(u_max, v_max)),
                )
                if max(dev_u, dev_v) >= 1e-3:
                    # Straight ruling is along the NON-curved parameter direction
                    if dev_u >= dev_v:
                        r_vec = face.valueAt(u_m, v_max) - face.valueAt(u_m, v_min)
                    else:
                        r_vec = face.valueAt(u_max, v_m) - face.valueAt(u_min, v_m)
                    if r_vec.Length > 1e-4:
                        r_u = App.Vector(r_vec)
                        r_u.normalize()
                        curved_dirs.append(r_u)
            except Exception:
                continue

        inferred_ax = None
        if curved_dirs:
            # Align curved ruling vectors to the same hemisphere and average
            ref0 = curved_dirs[0]
            sx = sy = sz = 0.0
            for d in curved_dirs:
                s = -1.0 if d.dot(ref0) < 0.0 else 1.0
                sx += d.x * s
                sy += d.y * s
                sz += d.z * s
            avg = App.Vector(sx, sy, sz)
            if avg.Length > 1e-4:
                avg.normalize()
                inferred_ax = avg
        elif len(all_normals) >= 2:
            n_mat = np.array([(nv.x, nv.y, nv.z) for nv in all_normals], dtype=np.float64)
            try:
                _, svals, vh = np.linalg.svd(n_mat, full_matrices=True)
                if svals.shape[0] >= 2 and float(svals[1]) >= 0.35:
                    s2 = float(svals[2]) if svals.shape[0] >= 3 else 0.0
                    if (s2 / max(float(svals[1]), 1e-6)) <= 0.65:
                        ax_np = vh[2]
                        cand = App.Vector(float(ax_np[0]), float(ax_np[1]), float(ax_np[2]))
                        if cand.Length > 1e-6:
                            cand.normalize()
                            # Preserve pure vertical Z on 2-wall drafted vertical bosses (no diagonal skew)
                            if abs(cand.z) >= 0.906 and all(abs(nv.z) < 0.70 for nv in all_normals):
                                cand = App.Vector(0.0, 0.0, 1.0)
                            inferred_ax = cand
            except Exception:
                pass

        if inferred_ax is not None:
            comp_targets = [targets[idx] for idx in comp]
            oriented_ax = _orient_component_axis(comp_targets, inferred_ax, obj)
            for idx in comp:
                ref_axes[idx] = oriented_ax

    return ref_axes


def _planar_endpoint_top(pts, p_bot, v_tool, h_climb, fallback_h):
    """Find exact top point on planar polygon directly along +v_tool from p_bot (handles sloped mouths)."""
    h_val = p_bot.dot(h_climb)
    s_bot = p_bot.dot(v_tool)
    best_s = s_bot
    n_pts = len(pts)
    hs = [p.dot(h_climb) for p in pts]
    ss = [p.dot(v_tool) for p in pts]
    for i in range(n_pts):
        h1, s1 = hs[i], ss[i]
        h2, s2 = hs[(i + 1) % n_pts], ss[(i + 1) % n_pts]
        if abs(h1 - h_val) <= 0.05 and s1 > best_s:
            best_s = s1
        if abs(h2 - h_val) <= 0.05 and s2 > best_s:
            best_s = s2
        if (h1 - h_val) * (h2 - h_val) < 0.0:
            dh = h2 - h1
            if abs(dh) > 1e-7:
                u = (h_val - h1) / dh
                s_hit = s1 + (s2 - s1) * u
                if s_hit > best_s:
                    best_s = s_hit
    h_local = best_s - s_bot
    if h_local < 1e-3:
        h_local = fallback_h
    return p_bot + (v_tool * h_local)


def _extract_planar_face_model(parent_obj, face, obj, stock_corners, ref_axis=None):
    """Extract canonical Climb flat-plane model for any geometrically flat straight-edged wall.

    Handles vertical walls, horizontal/tilted side-pocket walls, drafted trapezoids, sloped-mouth
    flat walls, and flat lofted BSpline walls using ref_axis (or world +Z fallback) projected onto
    the plane (fixed A + fixed C, zero sideways ruling fan, pure straight G94 moves).
    """
    # Fast-reject obvious analytical curved primitives before touching vertices or 4x4 grids
    surf_cls_name = type(getattr(face, "Surface", None)).__name__
    if surf_cls_name in ("Cylinder", "Cone", "Sphere", "Toroid", "SurfaceOfRevolution"):
        return None

    pts = []
    wire = getattr(face, "OuterWire", None)
    if wire is not None and not _outer_wire_edges_are_straight(wire, chord_tol=0.03):
        return None
    if wire is not None and getattr(wire, "OrderedVertexes", None):
        pts = [v.Point for v in wire.OrderedVertexes]
    elif wire is not None and getattr(wire, "Vertexes", None):
        pts = [v.Point for v in wire.Vertexes]
    elif getattr(face, "Vertexes", None):
        pts = [v.Point for v in face.Vertexes]

    if len(pts) < 3:
        return None

    n_fit, max_dev = _fit_plane_from_pts(pts)
    if n_fit is None or max_dev > 0.02:
        return None

    if not _verify_geometrically_planar_surface(face, n_fit, pts[0], pos_tol=0.02, norm_tol_deg=0.5):
        return None

    u_min, u_max, v_min, v_max = face.ParameterRange
    try:
        n_face = App.Vector(face.normalAt(0.5 * (u_min + u_max), 0.5 * (v_min + v_max)))
        n_face.normalize()
        if n_fit.dot(n_face) < 0.0:
            n_fit = n_fit * -1.0
    except Exception:
        pass

    ref_v = App.Vector(ref_axis) if ref_axis is not None else App.Vector(0.0, 0.0, 1.0)
    if ref_v.Length < 1e-6:
        ref_v = App.Vector(0.0, 0.0, 1.0)
    ref_v.normalize()

    if abs(n_fit.dot(ref_v)) > 0.999:
        return None

    outward_sign = (
        cam_common.auto_outward_sign(parent_obj, face, n_unit=n_fit)
        if bool(getattr(obj, "AutoOutwardNormal", True))
        else 1.0
    )
    direction = -1.0 if (bool(obj.InvertOffset) ^ (outward_sign < 0.0)) else 1.0
    n_out = App.Vector(n_fit) * direction
    n_out.normalize()

    v_up = ref_v - (n_out * ref_v.dot(n_out))
    if v_up.Length < 1e-4:
        return None
    v_tool = App.Vector(v_up)
    v_tool.normalize()

    if bool(getattr(obj, "SwapUV", False)):
        v_tool = n_out.cross(v_tool)
        if v_tool.Length < 1e-4:
            return None
        v_tool.normalize()
    if bool(getattr(obj, "FlipRails", False)):
        v_tool = v_tool * -1.0

    # Universal CW-spindle Climb feed direction: n_out x v_tool
    h_climb = n_out.cross(v_tool)
    if h_climb.Length < 1e-4:
        return None
    h_climb = App.Vector(h_climb)
    h_climb.normalize()

    s_vals = [p.dot(v_tool) for p in pts]
    s_min, s_max = min(s_vals), max(s_vals)
    wall_h = s_max - s_min
    if wall_h < 1e-3:
        return None

    # Require a genuine bottom/floor edge perpendicular to v_tool; sloped-bottom walls fall back to UV
    bot_slice = _slice_planar_polygon(pts, v_tool, h_climb, s_min, tol=0.05)
    if bot_slice is None:
        return None
    p_bot0, p_bot1 = bot_slice
    p_top0 = _planar_endpoint_top(pts, p_bot0, v_tool, h_climb, wall_h)
    p_top1 = _planar_endpoint_top(pts, p_bot1, v_tool, h_climb, wall_h)

    # Sanity check: ensure transformed plane normal is orthogonal to cut direction
    m_mode = str(getattr(obj, "MachineMode", "5Axis_AC"))
    mx0, my0, mz0, _, _, _, _, _ = kinematics.solve_machine_pose(
        p_bot0.x, p_bot0.y, p_bot0.z, v_tool.x, v_tool.y, v_tool.z,
        prev_c=float(obj.StartC), pivot_len=0.0,
        a_min=float(obj.AMin), a_max=float(obj.AMax), machine_mode=m_mode,
    )
    mx1, my1, mz1, _, _, _, _, _ = kinematics.solve_machine_pose(
        p_bot1.x, p_bot1.y, p_bot1.z, v_tool.x, v_tool.y, v_tool.z,
        prev_c=float(obj.StartC), pivot_len=0.0,
        a_min=float(obj.AMin), a_max=float(obj.AMax), machine_mode=m_mode,
    )
    nmx, nmy, nmz, _, _, _, _, _ = kinematics.solve_machine_pose(
        n_out.x, n_out.y, n_out.z, v_tool.x, v_tool.y, v_tool.z,
        prev_c=float(obj.StartC), pivot_len=0.0,
        a_min=float(obj.AMin), a_max=float(obj.AMax), machine_mode=m_mode,
    )
    if abs((mx1 - mx0) * nmx + (my1 - my0) * nmy + (mz1 - mz0) * nmz) > 0.02:
        return None

    auto_stock = _compute_auto_stock_distance_planar(pts[0], n_out, stock_corners)
    return {
        "is_planar": True,
        "parent_obj": parent_obj,
        "face": face,
        "ref_axis": ref_axis,
        "pts": pts,
        "v_tool": v_tool,
        "h_climb": h_climb,
        "n_out": n_out,
        "s_min": s_min,
        "s_max": s_max,
        "wall_h": wall_h,
        "auto_stock": auto_stock,
        "ruled_dev": 0.0,
        "samples": [
            (p_bot0, p_top0, v_tool, n_out),
            (p_bot1, p_top1, v_tool, n_out),
        ],
    }


def _extract_face_model(parent_obj, face, obj, stock_corners, allow_planar=True, ref_axis=None):
    """Extract canonical Climb base geometry [(p_bot, p_top, v_unit, n_out), ...] for any face."""
    if allow_planar and bool(getattr(obj, "PlanarFastPath", True)):
        pm = _extract_planar_face_model(parent_obj, face, obj, stock_corners, ref_axis=ref_axis)
        if pm is not None:
            return pm

    u_min, u_max, v_min, v_max = face.ParameterRange
    steps = max(int(obj.Steps), 2)

    def get_mid_dev(p1, p2, p3):
        return (p2 - ((p1 + p3) * 0.5)).Length

    dev_u = max(
        get_mid_dev(
            face.valueAt(u_min, v_min),
            face.valueAt((u_min + u_max) / 2.0, v_min),
            face.valueAt(u_max, v_min),
        ),
        get_mid_dev(
            face.valueAt(u_min, v_max),
            face.valueAt((u_min + u_max) / 2.0, v_max),
            face.valueAt(u_max, v_max),
        ),
    )
    dev_v = max(
        get_mid_dev(
            face.valueAt(u_min, v_min),
            face.valueAt(u_min, (v_min + v_max) / 2.0),
            face.valueAt(u_min, v_max),
        ),
        get_mid_dev(
            face.valueAt(u_max, v_min),
            face.valueAt(u_max, (v_min + v_max) / 2.0),
            face.valueAt(u_max, v_max),
        ),
    )

    ref_v = App.Vector(ref_axis) if ref_axis is not None else App.Vector(0.0, 0.0, 1.0)
    if ref_v.Length < 1e-6:
        ref_v = App.Vector(0.0, 0.0, 1.0)
    ref_v.normalize()

    if max(dev_u, dev_v) < 1e-3:
        du_vec = face.valueAt(u_max, v_min) - face.valueAt(u_min, v_min)
        dv_vec = face.valueAt(u_min, v_max) - face.valueAt(u_min, v_min)
        align_u = abs(du_vec.dot(ref_v)) / max(du_vec.Length, 1e-6)
        align_v = abs(dv_vec.dot(ref_v)) / max(dv_vec.Length, 1e-6)
        use_u_as_path = align_u <= align_v
    else:
        use_u_as_path = dev_u >= dev_v

    if obj.SwapUV:
        use_u_as_path = not use_u_as_path

    ruled_dev = _check_ruled_deviation(face, use_u_as_path)

    len_rail1, len_rail2 = 0.0, 0.0
    sum_z1, sum_z2 = 0.0, 0.0
    p_last1, p_last2 = None, None
    ruling_sum = App.Vector(0.0, 0.0, 0.0)
    p1_mid = p2_mid = None
    for k in range(6):
        t = k / 5.0
        if use_u_as_path:
            u = u_min + (u_max - u_min) * t
            p1, p2 = face.valueAt(u, v_min), face.valueAt(u, v_max)
        else:
            v = v_min + (v_max - v_min) * t
            p1, p2 = face.valueAt(u_min, v), face.valueAt(u_max, v)
        sum_z1 += p1.z
        sum_z2 += p2.z
        ruling_sum += (p2 - p1)
        if k == 2:
            p1_mid, p2_mid = p1, p2
        if k > 0:
            len_rail1 += p1.sub(p_last1).Length
            len_rail2 += p2.sub(p_last2).Length
        p_last1, p_last2 = p1, p2

    outward_sign_pre = (
        cam_common.auto_outward_sign(parent_obj, face)
        if bool(getattr(obj, "AutoOutwardNormal", True))
        else 1.0
    )
    dir_pre = -1.0 if (bool(obj.InvertOffset) ^ (outward_sign_pre < 0.0)) else 1.0

    if ref_axis is not None and ruling_sum.Length > 1e-5:
        initial_flip = ruling_sum.dot(ref_v) < 0.0
    else:
        open_vote = 0
        if p1_mid is not None and p2_mid is not None:
            try:
                n_mid = App.Vector(face.normalAt(0.5 * (u_min + u_max), 0.5 * (v_min + v_max))) * dir_pre
                open_vote = _probe_ruling_open_air_vote(parent_obj, p1_mid, p2_mid, n_mid)
            except Exception:
                open_vote = 0
        if open_vote != 0:
            initial_flip = (open_vote < 0)
        else:
            avg_z1, avg_z2 = sum_z1 / 6.0, sum_z2 / 6.0
            if abs(avg_z1 - avg_z2) > 1e-3:
                initial_flip = avg_z1 > avg_z2
            else:
                initial_flip = len_rail1 > len_rail2
    use_flip = initial_flip ^ bool(obj.FlipRails)

    # Scale curved sample count by actual rail arc length so tiny 4 mm corner fillets don't spawn 101
    # sub-0.05 mm stations (keeps >=12 stations on fillets, full `steps` on wide walls, and honors high Steps).
    max_rail_len = max(len_rail1, len_rail2)
    if steps > 12 and max_rail_len > 1e-3:
        min_chord = min(0.25, 25.0 / float(steps))
        eff_steps = max(12, min(steps, int(math.ceil(max_rail_len / min_chord))))
    else:
        eff_steps = steps

    direction = dir_pre

    # Detect untrimmed 4-edge faces once so we can skip thousands of redundant OCCT isInside() calls
    need_trim_clip = hasattr(face, "isInside")
    if need_trim_clip:
        try:
            wires_f = getattr(face, "Wires", None)
            if wires_f is not None and len(wires_f) == 1:
                all_in = True
                for fp in (0.0, 0.33, 0.67, 1.0):
                    up = u_min + (u_max - u_min) * fp
                    vp = v_min + (v_max - v_min) * fp
                    if not (
                        face.isInside(face.valueAt(up, v_min), 1e-3, True)
                        and face.isInside(face.valueAt(up, v_max), 1e-3, True)
                        and face.isInside(face.valueAt(u_min, vp), 1e-3, True)
                        and face.isInside(face.valueAt(u_max, vp), 1e-3, True)
                    ):
                        all_in = False
                        break
                if all_in:
                    need_trim_clip = False
        except Exception:
            need_trim_clip = True

    prev_bracket = [None]

    def _bisect_edge(eval_fn, r_out, r_in, tol_in, iters=8):
        lo_out, hi_in = r_out, r_in
        for _ in range(iters):
            mid = 0.5 * (lo_out + hi_in)
            if face.isInside(eval_fn(mid), tol_in, True):
                hi_in = mid
            else:
                lo_out = mid
        return hi_in

    def _clip_ruling_to_trimmed_face(eval_fn, r_min, r_max):
        """Clip [r_min, r_max] to the actual trimmed face boundary via warm-started isInside + bisection."""
        if not need_trim_clip:
            return r_min, r_max, True
        try:
            tol_in = 1e-4
            in0 = face.isInside(eval_fn(r_min), tol_in, True)
            in1 = face.isInside(eval_fn(r_max), tol_in, True)
            if in0 and in1:
                prev_bracket[0] = (r_min, r_max)
                return r_min, r_max, True

            span_r = abs(r_max - r_min)
            pb_prev = prev_bracket[0]
            if pb_prev is not None and span_r > 1e-9:
                pa_p, pb_p = pb_prev
                win = 0.08 * (r_max - r_min)
                a_out = None
                b_out = None
                if in0:
                    a_out = r_min
                else:
                    r_lo = max(r_min, pa_p - win)
                    r_hi = min(r_max, pa_p + win)
                    if (not face.isInside(eval_fn(r_lo), tol_in, True)) and face.isInside(eval_fn(r_hi), tol_in, True):
                        a_out = _bisect_edge(eval_fn, r_lo, r_hi, tol_in, iters=8)
                if in1:
                    b_out = r_max
                else:
                    r_lo = max(r_min, pb_p - win)
                    r_hi = min(r_max, pb_p + win)
                    if face.isInside(eval_fn(r_lo), tol_in, True) and (not face.isInside(eval_fn(r_hi), tol_in, True)):
                        b_out = _bisect_edge(eval_fn, r_hi, r_lo, tol_in, iters=8)
                if a_out is not None and b_out is not None and (b_out - a_out) > 1e-6 * max(1.0, span_r):
                    prev_bracket[0] = (a_out, b_out)
                    return a_out, b_out, True

            n_probe = 24
            r_vals = [r_min + (r_max - r_min) * (k / float(n_probe)) for k in range(n_probe + 1)]
            in_flags = [in0] + [face.isInside(eval_fn(rv), tol_in, True) for rv in r_vals[1:-1]] + [in1]
            inside_idx = [k for k, ok in enumerate(in_flags) if ok]
            if not inside_idx:
                return r_min, r_max, False

            k_lo = inside_idx[0]
            k_hi = inside_idx[-1]
            a_out = r_min if (in0 or k_lo == 0) else _bisect_edge(eval_fn, r_vals[k_lo - 1], r_vals[k_lo], tol_in, iters=8)
            b_out = r_max if (in1 or k_hi == n_probe) else _bisect_edge(eval_fn, r_vals[k_hi + 1], r_vals[k_hi], tol_in, iters=8)
            ok_span = (b_out - a_out) > 1e-6 * max(1.0, span_r)
            if ok_span:
                prev_bracket[0] = (a_out, b_out)
            return a_out, b_out, ok_span
        except Exception:
            return r_min, r_max, True

    raw_samples = []
    max_wall_h = 0.0
    for i in range(eff_steps + 1):
        t = i / float(eff_steps)
        t_cands = (t, 1e-4) if i == 0 else ((t, 1.0 - 1e-4) if i == eff_steps else (t,))
        pa = pb = n_raw = None
        for t_try in t_cands:
            if use_u_as_path:
                u = u_min + (u_max - u_min) * t_try
                va, vb, valid = _clip_ruling_to_trimmed_face(
                    lambda rv, uu=u: face.valueAt(uu, rv), v_min, v_max
                )
                if not valid:
                    continue
                pa, pb = face.valueAt(u, va), face.valueAt(u, vb)
                n_raw = face.normalAt(u, 0.5 * (va + vb))
                break
            else:
                v = v_min + (v_max - v_min) * t_try
                ua, ub, valid = _clip_ruling_to_trimmed_face(
                    lambda ru, vv=v: face.valueAt(ru, vv), u_min, u_max
                )
                if not valid:
                    continue
                pa, pb = face.valueAt(ua, v), face.valueAt(ub, v)
                n_raw = face.normalAt(0.5 * (ua + ub), v)
                break
        if pa is None:
            continue

        p_bot, p_top = (pb, pa) if use_flip else (pa, pb)
        v_vec = p_top - p_bot
        h_seg = v_vec.Length
        if h_seg < 1e-3:
            continue
        if h_seg > max_wall_h:
            max_wall_h = h_seg
        v_unit = App.Vector(v_vec)
        v_unit.normalize()

        n_out = App.Vector(n_raw) * direction
        n_out.normalize()
        raw_samples.append((p_bot, p_top, v_unit, n_out))

    # Normalize to canonical Climb direction (n_out x v_tool)
    climb_score = 0.0
    for i in range(len(raw_samples) - 1):
        dp = raw_samples[i + 1][0] - raw_samples[i][0]
        t_climb = raw_samples[i][3].cross(raw_samples[i][2])
        climb_score += dp.dot(t_climb)
    if climb_score < 0.0:
        raw_samples.reverse()

    auto_stock = _compute_auto_stock_distance_curved(raw_samples, stock_corners)
    return {
        "is_planar": False,
        "parent_obj": parent_obj,
        "face": face,
        "ref_axis": ref_axis,
        "wall_h": max_wall_h,
        "auto_stock": auto_stock,
        "ruled_dev": ruled_dev,
        "samples": raw_samples,
    }


# =============================================================================
# TANGENT CHAIN BUILDER, CONCAVE BOWTIE TRIMMER & SAFE MIDPOINT LEAD-IN/OUT
# =============================================================================


def _build_tangent_chains(
    face_models,
    chain_enabled=True,
    gap_tol=0.60,
    norm_tol_deg=5.0,
    ruling_tol_deg=12.0,
):
    """Group face models into ordered open tangent chains and closed tangent loops.

    Works identically regardless of CW, CCW, or random user selection order.
    Matches seams by wall-contact proximity (gap_tol) + G1 surface-normal tangency (norm_tol_deg)
    + ruling compatibility (ruling_tol_deg); mild ruling skews across G1-tangent BSpline/fillet
    seams are subsequently smoothed by _blend_chained_seam_rulings().
    """
    n = len(face_models)
    if n == 0:
        return []

    cos_n = math.cos(math.radians(norm_tol_deg))
    cos_v = math.cos(math.radians(ruling_tol_deg))

    def _is_self_closed(fm):
        s0, s1 = fm["samples"][0], fm["samples"][-1]
        return (s1[0] - s0[0]).Length <= gap_tol and s0[2].dot(s1[2]) >= cos_v and s0[3].dot(s1[3]) >= cos_n

    if not chain_enabled or n == 1:
        return [{"faces": [fm], "is_closed": _is_self_closed(fm)} for fm in face_models]

    ends = []
    for fm in face_models:
        s0, s1 = fm["samples"][0], fm["samples"][-1]
        ends.append((s0[0], s0[2], s0[3], s1[0], s1[2], s1[3]))

    next_of = {}
    prev_of = {}
    for i in range(n):
        _, _, _, p_end_i, v_end_i, n_end_i = ends[i]
        best_j = None
        best_d = gap_tol
        for j in range(n):
            if i == j or j in prev_of:
                continue
            p_start_j, v_start_j, n_start_j = ends[j][0], ends[j][1], ends[j][2]
            d = (p_start_j - p_end_i).Length
            if d <= best_d and n_end_i.dot(n_start_j) >= cos_n and v_end_i.dot(v_start_j) >= cos_v:
                best_d = d
                best_j = j
        if best_j is not None:
            next_of[i] = best_j
            prev_of[best_j] = i

    visited = set()
    chains = []

    # 1) Open chains starting from heads (no predecessor)
    for i in range(n):
        if i not in visited and i not in prev_of:
            idxs = []
            cur = i
            while cur is not None and cur not in visited:
                visited.add(cur)
                idxs.append(cur)
                cur = next_of.get(cur)
            is_cl = (len(idxs) == 1 and _is_self_closed(face_models[idxs[0]]))
            chains.append({"faces": [face_models[k] for k in idxs], "is_closed": is_cl})

    # 2) Closed loops starting from earliest selected face in each loop
    for i in range(n):
        if i not in visited:
            idxs = []
            cur = i
            while cur is not None and cur not in visited:
                visited.add(cur)
                idxs.append(cur)
                cur = next_of.get(cur)
            is_cl = (len(idxs) >= 2 and next_of.get(idxs[-1]) == idxs[0]) or (
                len(idxs) == 1 and _is_self_closed(face_models[idxs[0]])
            )
            chains.append({"faces": [face_models[k] for k in idxs], "is_closed": is_cl})

    return chains


def _downgrade_mismatched_planar_faces(face_models, obj, stock_corners, gap_tol=0.65, norm_tol_deg=5.5, ruling_tol_deg=3.0):
    """If a planar fast-path face meets an adjacent face with matching position & normal but mismatched
    ruling angle, re-extract it via trim-aware B-Rep UV rulings so chains stay intact and miter-safe.
    """
    if len(face_models) < 2:
        return face_models
    cos_n = math.cos(math.radians(norm_tol_deg))
    cos_v = math.cos(math.radians(ruling_tol_deg))
    downgrade_idx = set()

    for i, fmi in enumerate(face_models):
        if not fmi.get("is_planar"):
            continue
        si0, si1 = fmi["samples"][0], fmi["samples"][-1]
        for j, fmj in enumerate(face_models):
            if i == j:
                continue
            sj0, sj1 = fmj["samples"][0], fmj["samples"][-1]
            for (pa, va, na), (pb, vb, nb) in (
                ((si1[0], si1[2], si1[3]), (sj0[0], sj0[2], sj0[3])),
                ((si0[0], si0[2], si0[3]), (sj1[0], sj1[2], sj1[3])),
            ):
                if (pb - pa).Length <= gap_tol and na.dot(nb) >= cos_n and va.dot(vb) < cos_v:
                    downgrade_idx.add(i)
                    break
            if i in downgrade_idx:
                break

    if not downgrade_idx:
        return face_models

    updated = list(face_models)
    for idx in sorted(downgrade_idx):
        fm = face_models[idx]
        uv_fm = _extract_face_model(
            fm.get("parent_obj"),
            fm.get("face"),
            obj,
            stock_corners,
            allow_planar=False,
            ref_axis=fm.get("ref_axis"),
        )
        if uv_fm and uv_fm.get("samples"):
            updated[idx] = uv_fm
    return updated


def _tangent_unit(p_from, p_to, n_out):
    t = p_to - p_from
    t = t - (n_out * t.dot(n_out))
    if t.Length > 1e-6:
        t.normalize()
        return t
    return None


def _blend_chained_seam_rulings(segs, is_closed=False, blend_win_mm=3.5, max_ruling_diff_deg=12.5):
    """Smooth ruling-skew discontinuities across G1-tangent curved seams (eliminates C-axis twitches).

    Every blended tool axis is re-projected strictly orthogonal to the local face normal n_out
    (v . n_out == 0) so the cutter flank remains tangent to the wall with zero gouging.
    """
    n_segs = len(segs)
    if n_segs < 2:
        return

    cos_n_lim = math.cos(math.radians(5.5))
    cos_v_min = math.cos(math.radians(max_ruling_diff_deg))
    cos_v_max = math.cos(math.radians(0.05))

    def _proj_tangent(v_tuple, n_vec):
        n_t = (n_vec.x, n_vec.y, n_vec.z)
        dot_vn = kinematics._v_dot(v_tuple, n_t)
        vp = (
            v_tuple[0] - dot_vn * n_t[0],
            v_tuple[1] - dot_vn * n_t[1],
            v_tuple[2] - dot_vn * n_t[2],
        )
        vu = kinematics._v_norm(vp, fallback=v_tuple)
        return App.Vector(vu[0], vu[1], vu[2])

    pairs = [(i, i + 1) for i in range(n_segs - 1)]
    if is_closed:
        pairs.append((n_segs - 1, 0))

    for ia, ib in pairs:
        sa, sb = segs[ia], segs[ib]
        if sa["is_planar"] or sb["is_planar"]:
            continue
        pts_a, pts_b = sa["pts"], sb["pts"]
        if len(pts_a) < 2 or len(pts_b) < 2:
            continue

        pa_end, va_end, na_end = pts_a[-1][0], pts_a[-1][1], pts_a[-1][2]
        pb_start, vb_start, nb_start = pts_b[0][0], pts_b[0][1], pts_b[0][2]
        if (pb_start - pa_end).Length > 0.65:
            continue
        if na_end.dot(nb_start) < cos_n_lim:
            continue

        dot_v = va_end.dot(vb_start)
        if dot_v < cos_v_min or dot_v > cos_v_max:
            continue

        v_mid = kinematics.slerp_unit_vec(va_end, vb_start, 0.5)

        s_acc = 0.0
        for k in range(len(pts_a) - 1, -1, -1):
            if k < len(pts_a) - 1:
                s_acc += (pts_a[k + 1][0] - pts_a[k][0]).Length
            if s_acc > blend_win_mm:
                break
            w = (1.0 - s_acc / blend_win_mm) ** 2
            st = pts_a[k]
            v_bl = kinematics.slerp_unit_vec(st[1], v_mid, w)
            pts_a[k] = (st[0], _proj_tangent(v_bl, st[2]), st[2]) + st[3:]

        s_acc = 0.0
        for k in range(len(pts_b)):
            if k > 0:
                s_acc += (pts_b[k][0] - pts_b[k - 1][0]).Length
            if s_acc > blend_win_mm:
                break
            w = (1.0 - s_acc / blend_win_mm) ** 2
            st = pts_b[k]
            v_bl = kinematics.slerp_unit_vec(st[1], v_mid, w)
            pts_b[k] = (st[0], _proj_tangent(v_bl, st[2]), st[2]) + st[3:]


def _seg_intersect_2d(a0, a1, b0, b1):
    """Return (t, u) in [0, 1]^2 if 2D segments a0->a1 and b0->b1 intersect, else None."""
    r0, r1 = a1[0] - a0[0], a1[1] - a0[1]
    s0, s1 = b1[0] - b0[0], b1[1] - b0[1]
    denom = r0 * s1 - r1 * s0
    if abs(denom) < 1e-10:
        return None
    q0, q1 = b0[0] - a0[0], b0[1] - a0[1]
    t = (q0 * s1 - q1 * s0) / denom
    u = (q0 * r1 - q1 * r0) / denom
    if -1e-6 <= t <= 1.0 + 1e-6 and -1e-6 <= u <= 1.0 + 1e-6:
        return max(0.0, min(1.0, t)), max(0.0, min(1.0, u))
    return None


def _trim_concave_offset_bowties(stations, is_closed=False, pivot_step_deg=3.0):
    """Trim self-intersecting concave corner bowties on an offset Swarf lap.

    Whenever tool_rad + r_extra exceeds an internal corner fillet's radius, point-by-point
    normal offsetting folds backward into a swallowtail/bowtie. This trims each local
    self-intersection to its exact miter point and inserts a smooth in-place rotary pivot
    between the incoming and outgoing wall tool axes.

    stations: list of (p_lvl, p_off, v_unit, n_out, h_station) where first 4 are App.Vectors and h_station is float.
    Returns (cleaned_stations, n_trimmed_corners, collapsed_bool).
    """
    n = len(stations)
    if n < 4:
        return stations, 0, False

    def _to_np(v):
        return np.array([float(v.x), float(v.y), float(v.z)], dtype=np.float64)

    def _to_app(arr):
        return App.Vector(float(arr[0]), float(arr[1]), float(arr[2]))

    def _slerp_np(a, b, f):
        vt = kinematics.slerp_unit_vec((a[0], a[1], a[2]), (b[0], b[1], b[2]), f)
        return np.array([vt[0], vt[1], vt[2]], dtype=np.float64)

    np_sts = [
        (_to_np(st[0]), _to_np(st[1]), _to_np(st[2]), _to_np(st[3]), float(st[4]))
        for st in stations
    ]

    v_avg = np.mean([s[2] for s in np_sts], axis=0)
    vn = float(np.linalg.norm(v_avg))
    v_avg = (v_avg / vn) if vn >= 1e-6 else np.array([0.0, 0.0, 1.0])
    ref = np.array([1.0, 0.0, 0.0]) if abs(v_avg[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    ux = np.cross(v_avg, ref)
    ux /= max(float(np.linalg.norm(ux)), 1e-12)
    uy = np.cross(v_avg, ux)
    uy /= max(float(np.linalg.norm(uy)), 1e-12)

    def _proj2(p):
        return (float(np.dot(p, ux)), float(np.dot(p, uy)))

    def _signed_area(pts2):
        area = 0.0
        m = len(pts2)
        for k in range(m):
            x0, y0 = pts2[k]
            x1, y1 = pts2[(k + 1) % m]
            area += x0 * y1 - x1 * y0
        return 0.5 * area

    wall_area = _signed_area([_proj2(s[0]) for s in np_sts]) if is_closed else 0.0

    # Fast exit: on convex external bosses/walls, normal offsetting expands arcs and never
    # folds backward. Only run bowtie trimming if at least one segment actually inverted
    # relative to the wall direction (dot(dp_off, dp_wall) < 0).
    work = [[s[0], s[1], s[2], s[3], s[2], s[3], s[4]] for s in np_sts]
    closed_dup = False
    if is_closed and len(work) >= 4 and float(np.linalg.norm(work[-1][1] - work[0][1])) < 0.65:
        work = work[:-1]
        closed_dup = True

    def _has_concave_inversion(nodes):
        m_n = len(nodes)
        n_s = m_n if is_closed else (m_n - 1)
        for k in range(n_s):
            k1 = (k + 1) % m_n
            dw = nodes[k1][0] - nodes[k][0]
            do = nodes[k1][1] - nodes[k][1]
            if float(np.dot(dw, do)) < -1e-4:
                return True
        return False

    if not _has_concave_inversion(work):
        return stations, 0, False

    def _interp_edge(na, nb, f):
        p_l = na[0] + (nb[0] - na[0]) * f
        p_o = na[1] + (nb[1] - na[1]) * f
        v = _slerp_np(na[4], nb[2], f)
        n_o = _slerp_np(na[5], nb[3], f)
        p_p = na[6] + (nb[6] - na[6]) * f
        return p_l, p_o, v, n_o, p_p

    trimmed_corners = 0
    for _ in range(64):
        m = len(work)
        if m < 4:
            break
        pts2 = [_proj2(nd[1]) for nd in work]
        n_segs = m if is_closed else (m - 1)
        if n_segs < 3:
            break

        # Vectorized 2D segment AABB overlap pre-filter (reduces O(N^2) Python checks to only overlapping pairs)
        p2_arr = np.asarray(pts2, dtype=np.float64)
        idx_s = np.arange(n_segs, dtype=np.int32)
        idx_e = (idx_s + 1) % m
        sa_arr = p2_arr[idx_s]
        sb_arr = p2_arr[idx_e]
        seg_len2 = np.sum((sb_arr - sa_arr) ** 2, axis=1)
        s_min_x = np.minimum(sa_arr[:, 0], sb_arr[:, 0]) - 1e-6
        s_max_x = np.maximum(sa_arr[:, 0], sb_arr[:, 0]) + 1e-6
        s_min_y = np.minimum(sa_arr[:, 1], sb_arr[:, 1]) - 1e-6
        s_max_y = np.maximum(sa_arr[:, 1], sb_arr[:, 1]) + 1e-6

        seg_inv = [
            float(np.dot(work[(k + 1) % m][0] - work[k][0], work[(k + 1) % m][1] - work[k][1])) < -1e-4
            for k in range(n_segs)
        ]

        ov = (
            (s_max_x[:, None] >= s_min_x[None, :])
            & (s_min_x[:, None] <= s_max_x[None, :])
            & (s_max_y[:, None] >= s_min_y[None, :])
            & (s_min_y[:, None] <= s_max_y[None, :])
        )
        ii_cand, jj_cand = np.nonzero(np.triu(ov, k=2))

        best = None
        for k_pair in range(ii_cand.shape[0]):
            i = int(ii_cand[k_pair])
            j = int(jj_cand[k_pair])
            if is_closed and i == 0 and j == n_segs - 1:
                continue
            if seg_len2[i] < 1e-10 or seg_len2[j] < 1e-10:
                continue
            hit = _seg_intersect_2d(pts2[i], pts2[(i + 1) % m], pts2[j], pts2[(j + 1) % m])
            if hit is None:
                continue
            t, u = hit
            span_fwd = j - i
            span_wrap = (m - span_fwd) if is_closed else (m + 1)
            if is_closed and span_wrap < span_fwd:
                span = span_wrap
                wrap_flag = True
            else:
                span = span_fwd
                wrap_flag = False
            if best is not None and span >= best[0]:
                continue
            if not wrap_flag:
                has_inv = any(seg_inv[k] for k in range(i, min(j + 1, n_segs)))
            else:
                has_inv = any(seg_inv[k] for k in range(j, n_segs)) or any(seg_inv[k] for k in range(0, min(i + 1, n_segs)))
            if not has_inv:
                continue
            best = (span, i, j, t, u, wrap_flag)

        if best is None:
            break

        _, i, j, t, u, wrap_flag = best
        i1 = (i + 1) % m
        j1 = (j + 1) % m
        pl_a, po_a, v_a, n_a, pp_a = _interp_edge(work[i], work[i1], t)
        pl_b, po_b, v_b, n_b, pp_b = _interp_edge(work[j], work[j1], u)
        p_miter_off = 0.5 * (po_a + po_b)
        p_miter_lvl = 0.5 * (pl_a + pl_b)
        p_miter_prev = 0.5 * (pp_a + pp_b)

        if not wrap_flag:
            miter_node = [p_miter_lvl, p_miter_off, v_a, n_a, v_b, n_b, p_miter_prev]
            prefix = work[:i] if t < 1e-4 else work[: i + 1]
            suffix = (
                work[j + 2 :]
                if (u > 1.0 - 1e-4 and j + 1 < m)
                else (work[j + 1 :] if j + 1 < m else [])
            )
            if t < 1e-4 and i < m:
                miter_node[2], miter_node[3] = work[i][2], work[i][3]
            if u > 1.0 - 1e-4 and j1 < m:
                miter_node[4], miter_node[5] = work[j1][4], work[j1][5]
            work = prefix + [miter_node] + suffix
        else:
            miter_node = [p_miter_lvl, p_miter_off, v_b, n_b, v_a, n_a, p_miter_prev]
            mid_slice = work[i + 1 : j + 1]
            if not mid_slice:
                return [], trimmed_corners + 1, True
            work = [miter_node] + mid_slice

        trimmed_corners += 1

    if is_closed:
        if len(work) < 3:
            return [], trimmed_corners, True
        off_area = _signed_area([_proj2(nd[1]) for nd in work])
        if abs(wall_area) > 1e-3 and (wall_area * off_area <= 0.0 or abs(off_area) < 0.005 * abs(wall_area)):
            return [], trimmed_corners, True

    # Expand miter nodes into smooth in-place rotary pivot stations (driven by tool-axis angle change)
    out = []
    for nd in work:
        p_l, p_o, v_in, n_in, v_out, n_out, h_s = nd
        ang_v = math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(v_in, v_out))))))
        if ang_v > 0.25:
            n_piv = max(1, int(math.ceil(ang_v / max(0.5, float(pivot_step_deg)))))
            for k in range(n_piv + 1):
                f = k / float(n_piv)
                out.append(
                    (
                        _to_app(p_l),
                        _to_app(p_o),
                        _to_app(_slerp_np(v_in, v_out, f)),
                        _to_app(_slerp_np(n_in, n_out, f)),
                        float(h_s),
                    )
                )
        else:
            out.append((_to_app(p_l), _to_app(p_o), _to_app(v_in), _to_app(n_in), float(h_s)))

    if is_closed and closed_dup and out:
        out.append(out[0])

    return out, trimmed_corners, False


def _rotate_closed_loop_to_safe_midpoint(stations):
    """Rotate a closed loop so index 0 sits at the midpoint of the longest flat/gentle run.

    Prevents closed-loop plunges, helical ramps, and lead-in/out moves from ever landing on a
    corner seam where adjacent walls meet.
    stations: list of (p_lvl, p_off, v_unit, n_out, h_station) with stations[-1] ~= stations[0].
    """
    if len(stations) < 4:
        return stations

    has_dup = (stations[-1][1] - stations[0][1]).Length < 0.65
    ring = list(stations[:-1]) if has_dup else list(stations)
    m = len(ring)
    if m < 3:
        return stations

    # Classify each edge k -> (k+1)%m as part of a straight/low-curvature run (normal delta < 1.5 deg)
    cos_flat = math.cos(math.radians(1.5))
    edge_len = []
    edge_flat = []
    for k in range(m):
        k1 = (k + 1) % m
        d = (ring[k1][1] - ring[k][1]).Length
        edge_len.append(d)
        is_f = (d > 1e-4) and (ring[k][3].dot(ring[k1][3]) >= cos_flat) and (ring[k][2].dot(ring[k1][2]) >= cos_flat)
        edge_flat.append(is_f)

    # Find longest contiguous flat run (handling wrap-around)
    best_run_len = -1.0
    best_mid_idx = 0
    best_insert_mid = None  # (idx_after, frac) if a single long 2-point segment is longest

    if any(edge_flat):
        # Find a non-flat edge to start scanning from, or scan 0..m if all flat
        start_scan = 0
        for k in range(m):
            if not edge_flat[k]:
                start_scan = (k + 1) % m
                break
        visited = 0
        cur_k = start_scan
        while visited < m:
            if not edge_flat[cur_k]:
                cur_k = (cur_k + 1) % m
                visited += 1
                continue
            run_edges = []
            run_len = 0.0
            while visited < m and edge_flat[cur_k]:
                run_edges.append(cur_k)
                run_len += edge_len[cur_k]
                cur_k = (cur_k + 1) % m
                visited += 1
            if run_len > best_run_len:
                best_run_len = run_len
                half_s = 0.5 * run_len
                acc = 0.0
                for ek in run_edges:
                    if acc + edge_len[ek] >= half_s:
                        frac = (half_s - acc) / max(edge_len[ek], 1e-6)
                        if frac <= 0.15:
                            best_mid_idx = ek
                            best_insert_mid = None
                        elif frac >= 0.85:
                            best_mid_idx = (ek + 1) % m
                            best_insert_mid = None
                        else:
                            best_mid_idx = ek
                            best_insert_mid = (ek, frac)
                        break
                    acc += edge_len[ek]
    else:
        # Pure curved loop (e.g. cylinder/cone): pick vertex with lowest local curvature
        best_dot = -2.0
        for k in range(m):
            kp = (k - 1) % m
            kn = (k + 1) % m
            score = ring[kp][3].dot(ring[kn][3])
            if score > best_dot:
                best_dot = score
                best_mid_idx = k

    if best_insert_mid is not None:
        ek, frac = best_insert_mid
        ek1 = (ek + 1) % m
        sa, sb = ring[ek], ring[ek1]
        p_l = sa[0] + ((sb[0] - sa[0]) * frac)
        p_o = sa[1] + ((sb[1] - sa[1]) * frac)
        vt = kinematics.slerp_unit_vec(sa[2], sb[2], frac)
        nt = kinematics.slerp_unit_vec(sa[3], sb[3], frac)
        h_m = float(sa[4]) + (float(sb[4]) - float(sa[4])) * frac
        mid_st = (p_l, p_o, App.Vector(vt[0], vt[1], vt[2]), App.Vector(nt[0], nt[1], nt[2]), h_m)
        rotated = [mid_st] + ring[ek + 1 :] + ring[: ek + 1] + [mid_st]
        return rotated

    rotated = ring[best_mid_idx:] + ring[:best_mid_idx]
    rotated.append(rotated[0])
    return rotated


def _compute_cavity_clearance_along_normal(p_off, n_out, stations):
    """Estimate distance from p_off along +n_out to the opposite side of the same loop (or 1e9 if open)."""
    min_d = 1e9
    for st in stations:
        rel = st[1] - p_off
        proj = rel.dot(n_out)
        if proj <= 1.0:
            continue
        perp = rel - (n_out * proj)
        if perp.Length <= max(3.0, proj * 0.35):
            if proj < min_d:
                min_d = proj
    return min_d


def _is_lead_pose_clear(p_cand, v_unit, tool_rad, obstacle_tris, wall_h):
    """Return True if a candidate lead-in/out tool-tip pose clears adjacent obstacles cleanly."""
    if obstacle_tris is None:
        return True
    lift_mm, side_hit = _compute_flat_endmill_floor_lift(
        p_cand, v_unit, tool_rad, obstacle_tris, wall_h=wall_h
    )
    return (not side_hit) and (lift_mm <= 0.15)


def _compute_safe_lead_offset(
    p_anchor,
    t_dir,
    v_unit,
    n_out,
    lead_ext,
    tool_rad,
    obstacle_tris,
    wall_h,
    cavity_clear=1e9,
    prefer_perpendicular=False,
):
    """Compute an obstacle- and cavity-safe lead-in or lead-out point from p_anchor.

    - Closed loops (prefer_perpendicular=True): pulls gently along +n_out (away from the wall
      into open air/pocket) with a subtle tangent lead, capped to <= 0.35 * cavity_clear so it
      never crosses a tight pocket into an opposing wall or central boss.
    - Open chains (prefer_perpendicular=False): tries tangent extension first (ideal for external
      walls), and if blocked by an adjacent corner wall (internal pocket), falls back to a clean
      perpendicular pull along +n_out!
    Returns p_lead (App.Vector) or None if even a tiny pull is blocked.
    """
    ext = float(lead_ext)
    if ext <= 1e-4:
        return None

    eff_rad_cap = min(ext, max(0.3, 0.35 * float(cavity_clear)))
    candidates = []
    if prefer_perpendicular:
        # Closed loop at wall midpoint: stay inside open cavity, never overshoot into a corner
        for scale in (1.0, 0.6, 0.35):
            r_pull = eff_rad_cap * scale
            t_pull = min(r_pull * 0.5, ext * 0.5 * scale)
            if t_dir is not None:
                candidates.append(p_anchor + (t_dir * t_pull) + (n_out * r_pull))
            candidates.append(p_anchor + (n_out * r_pull))
    else:
        # Open chain: try tangent extension first (external walls), then angled/perpendicular fallback
        if t_dir is not None:
            candidates.append(p_anchor + (t_dir * ext))
            candidates.append(p_anchor + (t_dir * (ext * 0.5)) + (n_out * (eff_rad_cap * 0.5)))
        for scale in (1.0, 0.6, 0.35):
            candidates.append(p_anchor + (n_out * (eff_rad_cap * scale)))

    for p_cand in candidates:
        if _is_lead_pose_clear(p_cand, v_unit, tool_rad, obstacle_tris, wall_h):
            return p_cand
    return None


def _offset_and_clip_axial_stations(base_stations, axial_offset_mm, is_closed=False, bridge_gap_mm=8.0):
    """Shift finished bottom stations upward along each station's tool axis v_unit and clip to wall height.

    P_layer = P_fin + d * v_unit (op_surface-style multi-pass roughing).
    - Short seam-sliver height dropouts (<= 2 stations or <= bridge_gap_mm arc length) between
      active stations are bridged so slanted miter seams on internal pockets never shatter closed loops.
    - Genuine sloped/wavy-top regions whose wall height drops below d are clipped cleanly with
      exact boundary interpolation.
    Returns list of (sub_pts, sub_is_closed) where sub_pts is [(p_off, v_unit, n_out), ...].
    """
    d = float(axial_offset_mm)
    if len(base_stations) < 2:
        return []

    if d <= 1e-4:
        return [([(st[0], st[1], st[2]) for st in base_stations], bool(is_closed))]

    work = list(base_stations)
    if is_closed and len(work) >= 4 and (work[-1][0] - work[0][0]).Length < 0.65:
        work = work[:-1]

    m = len(work)
    if m < 2:
        return []

    active = [float(st[3]) >= (d + 0.05) for st in work]
    if not any(active):
        return []

    # Bridge short inactive seam-sliver gaps sitting between active runs (e.g. mitered corner seams)
    if (not all(active)) and float(bridge_gap_mm) > 1e-3:
        gap_lim = float(bridge_gap_mm)
        if is_closed:
            first_act = next(i for i, ok in enumerate(active) if ok)
            pos = 0
            while pos < m:
                idx = (first_act + pos) % m
                if active[idx]:
                    pos += 1
                    continue
                run_idxs = []
                while pos < m and not active[(first_act + pos) % m]:
                    run_idxs.append((first_act + pos) % m)
                    pos += 1
                prev_i = (run_idxs[0] - 1) % m
                next_i = (run_idxs[-1] + 1) % m
                if active[prev_i] and active[next_i]:
                    chain_pts = [prev_i] + run_idxs + [next_i]
                    arc_l = sum(
                        (work[chain_pts[k + 1]][0] - work[chain_pts[k]][0]).Length
                        for k in range(len(chain_pts) - 1)
                    )
                    if len(run_idxs) <= 2 or arc_l <= gap_lim:
                        for ri in run_idxs:
                            active[ri] = True
        else:
            k = 0
            while k < m:
                if active[k]:
                    k += 1
                    continue
                start_k = k
                while k < m and not active[k]:
                    k += 1
                if start_k > 0 and k < m and active[start_k - 1] and active[k]:
                    arc_l = sum(
                        (work[j + 1][0] - work[j][0]).Length
                        for j in range(start_k - 1, k)
                    )
                    if (k - start_k) <= 2 or arc_l <= gap_lim:
                        for j in range(start_k, k):
                            active[j] = True

    def _shift(st):
        return (st[0] + (st[1] * d), st[1], st[2])

    def _interp_boundary(st_a, st_b):
        ha, hb = float(st_a[3]), float(st_b[3])
        dh = hb - ha
        u = max(0.0, min(1.0, (d - ha) / dh)) if abs(dh) > 1e-6 else 0.5
        p_fin = st_a[0] + ((st_b[0] - st_a[0]) * u)
        vt = kinematics.slerp_unit_vec(st_a[1], st_b[1], u)
        nt = kinematics.slerp_unit_vec(st_a[2], st_b[2], u)
        v_u = App.Vector(vt[0], vt[1], vt[2])
        n_o = App.Vector(nt[0], nt[1], nt[2])
        return (p_fin + (v_u * d), v_u, n_o)

    if all(active):
        shifted = [_shift(st) for st in work]
        if is_closed:
            shifted.append(shifted[0])
        return [(shifted, bool(is_closed))]

    if is_closed:
        start_idx = 0
        for k in range(m):
            if not active[k]:
                start_idx = (k + 1) % m
                break
        ordered_idx = [(start_idx + k) % m for k in range(m)]
        runs = []
        cur = []
        for pos, idx in enumerate(ordered_idx):
            prev_idx = ordered_idx[(pos - 1) % m]
            if active[idx]:
                if (not cur) and (not active[prev_idx]):
                    cur.append(_interp_boundary(work[prev_idx], work[idx]))
                cur.append(_shift(work[idx]))
            else:
                if cur:
                    cur.append(_interp_boundary(work[prev_idx], work[idx]))
                    if len(cur) >= 2:
                        runs.append((cur, False))
                    cur = []
        if cur:
            last_idx = ordered_idx[-1]
            next_idx = ordered_idx[0]
            if not active[next_idx]:
                cur.append(_interp_boundary(work[last_idx], work[next_idx]))
            if len(cur) >= 2:
                runs.append((cur, False))
        return runs

    runs = []
    cur = []
    for k in range(m):
        if active[k]:
            if (not cur) and k > 0 and (not active[k - 1]):
                cur.append(_interp_boundary(work[k - 1], work[k]))
            cur.append(_shift(work[k]))
        else:
            if cur:
                cur.append(_interp_boundary(work[k - 1], work[k]))
                if len(cur) >= 2:
                    runs.append((cur, False))
                cur = []
    if len(cur) >= 2:
        runs.append((cur, False))
    return runs


def _attach_safe_leads_to_lap(cut_pts, is_closed, is_planar, lead_ext, tool_rad, obstacle_tris, chain_wall_h):
    """Attach obstacle- and cavity-checked lead-in/lead-out segments onto a single lap when lead_ext > 0."""
    out_segs = [{"is_planar": bool(is_planar), "pts": list(cut_pts)}]
    has_radial_exit = False
    n_out_end = cut_pts[-1][2] if cut_pts else None

    if lead_ext > 1e-4 and len(cut_pts) >= 2:
        cav_ref = [(None, p, v, n) for p, v, n in cut_pts]
        p0, v0, n0 = cut_pts[0]
        t0 = _tangent_unit(p0, cut_pts[1][0], n0)
        cav_in = _compute_cavity_clearance_along_normal(p0, n0, cav_ref) if is_closed else 1e9
        p_in = _compute_safe_lead_offset(
            p0, (t0 * -1.0) if t0 is not None else None, v0, n0, lead_ext, tool_rad,
            obstacle_tris, chain_wall_h, cavity_clear=cav_in, prefer_perpendicular=is_closed
        )
        if p_in is not None:
            out_segs.insert(0, {"is_planar": True, "pts": [(p_in, v0, n0), (p0, v0, n0)]})

        pn, vn, nn = cut_pts[-1]
        tn = _tangent_unit(cut_pts[-2][0], pn, nn)
        cav_out = _compute_cavity_clearance_along_normal(pn, nn, cav_ref) if is_closed else 1e9
        p_out = _compute_safe_lead_offset(
            pn, tn, vn, nn, lead_ext, tool_rad,
            obstacle_tris, chain_wall_h, cavity_clear=cav_out, prefer_perpendicular=is_closed
        )
        if p_out is not None:
            out_segs.append({"is_planar": True, "pts": [(pn, vn, nn), (p_out, vn, nn)]})
            has_radial_exit = True

    return out_segs, has_radial_exit, n_out_end


def _prepare_chain_base_stations(chain, want_climb, tool_rad, r_extra):
    """Build seam-blended, radially offset, bowtie-trimmed, midpoint-rotated base stations (d=0).

    Cached across AxialStepdown layers with identical (chain, want_climb, r_extra) so seam
    blending and bowtie trimming run once instead of repeating on every Z depth.
    """
    faces = chain["faces"]
    is_closed = chain["is_closed"]
    ordered_faces = list(faces) if want_climb else list(reversed(faces))
    rev = not want_climb
    is_single_planar = (len(ordered_faces) == 1 and ordered_faces[0]["is_planar"])

    if is_single_planar:
        return {
            "kind": "single_planar",
            "fm": ordered_faces[0],
            "rev": rev,
            "is_closed": False,
            "trimmed_corners": 0,
            "collapsed": False,
        }

    eval_segs = []
    for fm in ordered_faces:
        samps = list(fm["samples"])
        if rev:
            samps.reverse()
        seg_pts = []
        for p_bot, p_top, v_u, n_o in samps:
            h_st = (p_top - p_bot).Length
            seg_pts.append((p_bot, v_u, n_o, h_st))
        if len(seg_pts) >= 2:
            eval_segs.append({"is_planar": fm["is_planar"], "pts": seg_pts})

    if not eval_segs:
        return {"kind": "empty", "trimmed_corners": 0, "collapsed": False}

    _blend_chained_seam_rulings(eval_segs, is_closed=is_closed)

    flat_stations = []
    for seg in eval_segs:
        for p_bot, v_u, n_o, h_st in seg["pts"]:
            p_off = p_bot + _radial_offset_vector(n_o, tool_rad, r_extra)
            if flat_stations:
                prev_st = flat_stations[-1]
                if (p_off - prev_st[1]).Length < 1e-3 and v_u.dot(prev_st[2]) > 0.99995:
                    continue
            flat_stations.append((p_bot, p_off, v_u, n_o, h_st))

    if len(flat_stations) < 2:
        return {"kind": "empty", "trimmed_corners": 0, "collapsed": False}

    cleaned, n_trimmed, collapsed = _trim_concave_offset_bowties(
        flat_stations, is_closed=is_closed, pivot_step_deg=3.0
    )
    if collapsed or len(cleaned) < 2:
        return {"kind": "empty", "trimmed_corners": n_trimmed, "collapsed": True}

    if is_closed:
        cleaned = _rotate_closed_loop_to_safe_midpoint(cleaned)

    base_stations = [(p_off, v_u, n_o, float(h_st)) for _, p_off, v_u, n_o, h_st in cleaned]
    return {
        "kind": "curved",
        "base_stations": base_stations,
        "is_closed": is_closed,
        "trimmed_corners": n_trimmed,
        "collapsed": False,
    }


def _build_chain_lap_stations(
    chain,
    axial_offset_mm,
    want_climb,
    lead_ext,
    tool_rad,
    r_extra,
    obstacle_tris,
    chain_wall_h,
    prepared_base=None,
):
    """Build offset, bowtie-trimmed, floor-lifted, tool-axis-offset cutting laps for one pass.

    Shifts prepared base stations upward along each station's tool axis
    (P_layer = P_fin + axial_offset_mm * v_unit), clips cleanly to wall height, and applies
    per-layer floor-lift protection.

    Returns (laps_list, lap_meta) where each entry in laps_list is
    {"segments": [...], "has_radial_exit": bool, "n_out_end": Vec}
    and lap_meta reports {"trimmed_corners": int, "collapsed": bool, "lifted_pts": int, "max_lift": float, "side_hits": int}.
    """
    prep = (
        prepared_base
        if prepared_base is not None
        else _prepare_chain_base_stations(chain, want_climb, tool_rad, r_extra)
    )
    meta = {
        "trimmed_corners": int(prep.get("trimmed_corners", 0)),
        "collapsed": bool(prep.get("collapsed", False)),
        "lifted_pts": 0,
        "max_lift": 0.0,
        "side_hits": 0,
    }
    kind = prep.get("kind", "empty")
    if kind == "empty":
        return [], meta

    if kind == "single_planar":
        fm_p = prep["fm"]
        rev = prep["rev"]
        v_t = fm_p["v_tool"]
        n_o = fm_p["n_out"]
        s_cut = float(fm_p["s_min"]) + float(axial_offset_mm)
        if s_cut > float(fm_p["s_max"]) - 0.05:
            return [], meta

        sliced = _slice_planar_polygon(fm_p["pts"], v_t, fm_p["h_climb"], s_cut, tol=0.05)
        if sliced is None:
            return [], meta
        p_w0, p_w1 = (sliced[1], sliced[0]) if rev else (sliced[0], sliced[1])
        r_vec = _radial_offset_vector(n_o, tool_rad, r_extra)
        p_a = p_w0 + r_vec
        p_b = p_w1 + r_vec

        if obstacle_tris is not None:
            span_samples = max(2, min(16, int(math.ceil((p_b - p_a).Length / max(tool_rad, 1.0)))))
            span_lift = 0.0
            for si in range(span_samples + 1):
                u_s = si / float(span_samples)
                p_chk = p_a + ((p_b - p_a) * u_s)
                l_s, sh_s = _compute_flat_endmill_floor_lift(
                    p_chk, v_t, tool_rad, obstacle_tris, wall_h=chain_wall_h
                )
                if l_s > span_lift:
                    span_lift = l_s
                if sh_s:
                    meta["side_hits"] += 1
            if span_lift > 1e-4:
                p_a = p_a + (v_t * span_lift)
                p_b = p_b + (v_t * span_lift)
                meta["lifted_pts"] += 2
                meta["max_lift"] = max(meta["max_lift"], span_lift)

        sub_pts = [(p_a, v_t, n_o), (p_b, v_t, n_o)]
        segs, has_rad, n_end = _attach_safe_leads_to_lap(
            sub_pts, False, True, lead_ext, tool_rad, obstacle_tris, chain_wall_h
        )
        return [{"segments": segs, "has_radial_exit": has_rad, "n_out_end": n_end}], meta

    is_closed = bool(prep["is_closed"])
    base_stations = prep["base_stations"]
    bridge_mm = max(tool_rad * 3.0, 8.0)
    sub_laps = _offset_and_clip_axial_stations(
        base_stations, axial_offset_mm, is_closed=is_closed, bridge_gap_mm=bridge_mm
    )

    out_laps = []
    for sub_pts, sub_cl in sub_laps:
        # Apply floor-lift per layer so upper axial passes stay dead-flat and never inherit
        # bottom-pass deck-clearance lifts from overhanging corners.
        if obstacle_tris is not None:
            lifted_pts = []
            for p_off, v_u, n_o in sub_pts:
                lift_mm, side_hit = _compute_flat_endmill_floor_lift(
                    p_off, v_u, tool_rad, obstacle_tris, wall_h=chain_wall_h
                )
                if lift_mm > 1e-4:
                    p_off = p_off + (v_u * lift_mm)
                    meta["lifted_pts"] += 1
                    if lift_mm > meta["max_lift"]:
                        meta["max_lift"] = lift_mm
                if side_hit:
                    meta["side_hits"] += 1
                lifted_pts.append((p_off, v_u, n_o))
            sub_pts = lifted_pts

        segs, has_rad, n_end = _attach_safe_leads_to_lap(
            sub_pts, sub_cl, False, lead_ext, tool_rad, obstacle_tris, chain_wall_h
        )
        out_laps.append({"segments": segs, "has_radial_exit": has_rad, "n_out_end": n_end})
    return out_laps, meta


def _chain_is_internal_cavity(chain):
    """Return True if a closed chain's outward normals point inward toward the loop centroid."""
    if not chain.get("is_closed"):
        return False
    pts = []
    norms = []
    for fm in chain["faces"]:
        for s in fm["samples"]:
            pts.append(s[0])
            norms.append(s[3])
    if len(pts) < 3:
        return False
    cx = sum(p.x for p in pts) / float(len(pts))
    cy = sum(p.y for p in pts) / float(len(pts))
    cz = sum(p.z for p in pts) / float(len(pts))
    inward_votes = 0
    for p, n in zip(pts, norms):
        to_c = App.Vector(cx - p.x, cy - p.y, cz - p.z)
        if to_c.dot(n) > 0.0:
            inward_votes += 1
    return inward_votes > (0.6 * len(pts))


# =============================================================================
# ADJACENT-FACE / JOINED HUB GOUGE GUARD (EXACT FLAT-ENDMILL DISC VS TRIANGLES)
# =============================================================================


def _compute_flat_endmill_floor_lift(
    p_off,
    v_unit,
    tool_rad,
    tri_data,
    wall_h=20.0,
    edge_tol=0.05,
    floor_tol=0.02,
):
    """Compute exact axial lift along v_unit so flat endmill bottom disc clears joined hub/floor faces.

    Filters triangles by surface normal (|n_tri . v_unit| >= 0.45) so vertical blade edges
    and neighboring side walls never cause upward spikes, while curved or flat hub/floor
    triangles intersecting the cutter's circular footprint lift the endmill cleanly.

    Returns (lift_mm, has_side_collision).
    """
    if tri_data is None:
        return 0.0, False

    r_eff = max(0.05, float(tool_rad) - float(edge_tol))
    r2_eff = r_eff * r_eff
    r_side = max(0.05, float(tool_rad) - max(0.18, float(edge_tol) * 3.5))
    r2_side = r_side * r_side
    h_check = max(float(wall_h), float(tool_rad) * 3.0, 10.0)
    max_floor_lift = min(float(wall_h) * 0.65, max(float(tool_rad) * 2.5, 8.0))

    p0 = np.array([p_off.x, p_off.y, p_off.z], dtype=np.float32)
    vz = np.array([v_unit.x, v_unit.y, v_unit.z], dtype=np.float32)
    v_len = float(np.linalg.norm(vz))
    if v_len < 1e-7:
        return 0.0, False
    vz = vz / v_len

    p_lo = p0 - vz * float(tool_rad)
    p_hi = p0 + vz * h_check
    pad = float(tool_rad) + 0.25
    qmin = np.minimum(p_lo, p_hi) - pad
    qmax = np.maximum(p_lo, p_hi) + pad

    hit_idxs = cam_common.query_tri_grid_aabb(tri_data, qmin, qmax)
    if hit_idxs.size == 0:
        return 0.0, False

    ta = tri_data["a"][hit_idxs] - p0[None, :]
    tb = tri_data["b"][hit_idxs] - p0[None, :]
    tc = tri_data["c"][hit_idxs] - p0[None, :]

    tn_pre = tri_data.get("n")
    if tn_pre is not None:
        cos_floor = np.abs(tn_pre[hit_idxs] @ vz)
    else:
        tri_n = np.cross(tb - ta, tc - ta)
        tri_n_len = np.linalg.norm(tri_n, axis=1)
        valid_n = tri_n_len > 1e-8
        if not np.any(valid_n):
            return 0.0, False
        ta, tb, tc = ta[valid_n], tb[valid_n], tc[valid_n]
        cos_floor = np.abs((tri_n[valid_n] / tri_n_len[valid_n, None]) @ vz)

    ref = np.array([1.0, 0.0, 0.0], dtype=np.float32) if abs(float(vz[0])) < 0.9 else np.array([0.0, 1.0, 0.0], dtype=np.float32)
    vx = np.cross(vz, ref)
    vx = vx / float(np.linalg.norm(vx))
    vy = np.cross(vz, vx)

    ax, ay, at = ta @ vx, ta @ vy, ta @ vz
    bx, by, bt = tb @ vx, tb @ vy, tb @ vz
    cx, cy, ct = tc @ vx, tc @ vy, tc @ vz

    # Vectorized 3D cylinder-box rejection in local tool coordinates before entering Python loop
    t_tri_max = np.maximum(np.maximum(at, bt), ct)
    t_tri_min = np.minimum(np.minimum(at, bt), ct)
    keep = (
        (t_tri_max > float(floor_tol))
        & (t_tri_min < h_check)
        & (np.maximum(np.maximum(ax, bx), cx) >= -r_eff)
        & (np.minimum(np.minimum(ax, bx), cx) <= r_eff)
        & (np.maximum(np.maximum(ay, by), cy) >= -r_eff)
        & (np.minimum(np.minimum(ay, by), cy) <= r_eff)
    )
    if not np.any(keep):
        return 0.0, False

    ax, ay, at = ax[keep], ay[keep], at[keep]
    bx, by, bt = bx[keep], by[keep], bt[keep]
    cx, cy, ct = cx[keep], cy[keep], ct[keep]
    cos_floor = cos_floor[keep]

    best_floor_lift = 0.0
    side_collision = False
    n_tri = ax.shape[0]

    for i in range(n_tri):
        is_floor_tri = (float(cos_floor[i]) >= 0.45)

        x0, y0, t0 = float(ax[i]), float(ay[i]), float(at[i])
        x1, y1, t1 = float(bx[i]), float(by[i]), float(bt[i])
        x2, y2, t2 = float(cx[i]), float(cy[i]), float(ct[i])

        if max(x0, x1, x2) < -r_eff or min(x0, x1, x2) > r_eff:
            continue
        if max(y0, y1, y2) < -r_eff or min(y0, y1, y2) > r_eff:
            continue

        t_hits = []

        if (x0 * x0 + y0 * y0) <= r2_eff:
            t_hits.append(t0)
        if (x1 * x1 + y1 * y1) <= r2_eff:
            t_hits.append(t1)
        if (x2 * x2 + y2 * y2) <= r2_eff:
            t_hits.append(t2)

        for (px, py, pt, qx, qy, qt) in (
            (x0, y0, t0, x1, y1, t1),
            (x1, y1, t1, x2, y2, t2),
            (x2, y2, t2, x0, y0, t0),
        ):
            dx = qx - px
            dy = qy - py
            a_q = dx * dx + dy * dy
            if a_q < 1e-12:
                continue
            b_q = 2.0 * (px * dx + py * dy)
            c_q = (px * px + py * py) - r2_eff
            disc = b_q * b_q - 4.0 * a_q * c_q
            if disc >= 0.0:
                sq = math.sqrt(disc)
                inv2a = 0.5 / a_q
                for u in ((-b_q - sq) * inv2a, (-b_q + sq) * inv2a):
                    if 0.0 <= u <= 1.0:
                        t_hits.append(pt + (qt - pt) * u)

        e1x, e1y = x1 - x0, y1 - y0
        e2x, e2y = x2 - x0, y2 - y0
        det = e1x * e2y - e2x * e1y
        if abs(det) > 1e-9:
            inv_det = 1.0 / det
            u0 = (-x0 * e2y + y0 * e2x) * inv_det
            v0 = (-e1x * y0 + e1y * x0) * inv_det
            if u0 >= -1e-6 and v0 >= -1e-6 and (u0 + v0) <= 1.0 + 1e-6:
                t_hits.append(t0 + u0 * (t1 - t0) + v0 * (t2 - t0))

            dt1 = t1 - t0
            dt2 = t2 - t0
            gx = (dt1 * e2y - dt2 * e1y) * inv_det
            gy = (e1x * dt2 - e2x * dt1) * inv_det
            g_len = math.hypot(gx, gy)
            if g_len > 1e-9:
                rx = r_eff * (gx / g_len)
                ry = r_eff * (gy / g_len)
                ur = ((rx - x0) * e2y - (ry - y0) * e2x) * inv_det
                vr = (e1x * (ry - y0) - e1y * (rx - x0)) * inv_det
                if ur >= -1e-6 and vr >= -1e-6 and (ur + vr) <= 1.0 + 1e-6:
                    t_hits.append(t0 + ur * dt1 + vr * dt2)

        if not t_hits:
            continue

        local_t_max = max(t_hits)
        local_t_min = min(t_hits)

        if local_t_max <= float(floor_tol):
            continue

        if is_floor_tri and local_t_max <= max_floor_lift:
            if local_t_max > best_floor_lift:
                best_floor_lift = local_t_max
        elif local_t_min < h_check and local_t_max > float(floor_tol):
            intrudes_side = False
            if (x0 * x0 + y0 * y0) <= r2_side and float(floor_tol) < t0 < h_check:
                intrudes_side = True
            elif (x1 * x1 + y1 * y1) <= r2_side and float(floor_tol) < t1 < h_check:
                intrudes_side = True
            elif (x2 * x2 + y2 * y2) <= r2_side and float(floor_tol) < t2 < h_check:
                intrudes_side = True
            else:
                for (px, py, pt, qx, qy, qt) in (
                    (x0, y0, t0, x1, y1, t1),
                    (x1, y1, t1, x2, y2, t2),
                    (x2, y2, t2, x0, y0, t0),
                ):
                    dx = qx - px
                    dy = qy - py
                    a_q = dx * dx + dy * dy
                    if a_q < 1e-12:
                        continue
                    b_q = 2.0 * (px * dx + py * dy)
                    c_q = (px * px + py * py) - r2_side
                    disc = b_q * b_q - 4.0 * a_q * c_q
                    if disc >= 0.0:
                        sq = math.sqrt(disc)
                        inv2a = 0.5 / a_q
                        for u in ((-b_q - sq) * inv2a, (-b_q + sq) * inv2a):
                            if 0.0 <= u <= 1.0:
                                tu = pt + (qt - pt) * u
                                if float(floor_tol) < tu < h_check:
                                    intrudes_side = True
                                    break
                        if intrudes_side:
                            break
            if (not intrudes_side) and abs(det) > 1e-9:
                if u0 >= -1e-6 and v0 >= -1e-6 and (u0 + v0) <= 1.0 + 1e-6:
                    t_center = t0 + u0 * (t1 - t0) + v0 * (t2 - t0)
                    if float(floor_tol) < t_center < h_check:
                        intrudes_side = True
            if intrudes_side:
                side_collision = True

    if best_floor_lift > float(floor_tol):
        return best_floor_lift + 0.03, side_collision
    return 0.0, side_collision


# =============================================================================
# SWARF PATH OBJECT, VIEWPROVIDER & SETTINGS DIALOG
# =============================================================================


class SwarfObject:
    def __init__(self, obj):
        obj.Proxy = self
        self._obs_cache_key = None
        self._obs_cache_tris = None
        self.init_props(obj)

    def init_props(self, obj):
        props = [
            ("App::PropertyBool", "Active", "Path", "Enable or disable this operation", True),
            ("App::PropertyFloat", "PivotLength", "CAM", "Tool-tip to rotary pivot length (mm)", 0.0),
            ("App::PropertyInteger", "Steps", "CAM", "Maximum interpolation steps per curved face", 100),
            ("App::PropertyBool", "PlanarFastPath", "CAM", "Cut flat walls (including trapezoids/sloped-top flats) as straight G94 moves at fixed A/C", True),
            ("App::PropertyBool", "AutoOutwardNormal", "CAM", "Auto-orient each face normal outside the solid", True),
            ("App::PropertyBool", "InvertOffset", "CAM", "Flip tool radius offset inside/outside", False),
            ("App::PropertyBool", "SwapUV", "CAM", "Swap U/V path and rail direction (curved faces)", False),
            ("App::PropertyBool", "FlipRails", "CAM", "Flip top/bottom rails (curved faces)", False),
            ("App::PropertyBool", "ChainTangentFaces", "CAM", "Chain tangent faces continuously across all modes (SingleFinish, RadialPeel, AxialStepdown)", True),
            ("App::PropertyBool", "AvoidAdjacentGouge", "CAM", "Automatically lift flat endmill along its axis to clear joined hub/floor faces without gouging", True),
            ("App::PropertyFloat", "StartC", "CAM", "Starting C-axis angle (deg)", 0.0),
            ("App::PropertyFloat", "ClearanceHeight", "CAM", "Safe rapid clearance Z height (mm)", 50.0),
            ("App::PropertyFloat", "SafeHeight", "CAM", "Approach Z height above cut (mm)", 20.0),
            ("App::PropertyFloat", "AMin", "CAM", "Minimum A-axis travel limit (deg)", -140.0),
            ("App::PropertyFloat", "AMax", "CAM", "Maximum A-axis travel limit (deg)", 140.0),
            ("App::PropertyFloat", "FeedRate", "CAM", "Fallback cutting feedrate (mm/min)", 500.0),
            ("App::PropertyBool", "UseInverseTime", "CAM", "Use G93 Inverse Time Feedrate for continuous 5-axis rotary cuts", False),
            ("App::PropertyBool", "ReturnRotaryToZero", "CAM", "Return rotary axes to 0 deg at ClearanceHeight after the operation finishes", True),
            ("App::PropertyBool", "LinearizeNonTCP", "CAM", "Recursively subdivide curved 5-axis moves for non-TCP accuracy", True),
            ("App::PropertyFloat", "LinearizeTol", "CAM", "Max part-space midpoint error for non-TCP linearization (mm)", 0.01),
            ("App::PropertyFloat", "StepSize", "MultiPass", "Radial stepover (WOC) in RadialPeel mode or axial stepdown (DOC) in AxialStepdown mode (mm)", 1.0),
            ("App::PropertyBool", "AutoStockDistance", "MultiPass", "Auto-detect radial stock thickness from Job.Stock bounding box in RadialPeel mode (external walls only)", False),
            ("App::PropertyFloat", "RadialStock", "MultiPass", "Manual radial stock thickness when AutoStockDistance is off (mm)", 3.0),
            ("App::PropertyFloat", "FinishAllowance", "MultiPass", "Optional thin finish pass stock allowance in RadialPeel mode (mm)", 0.0),
            ("App::PropertyFloat", "LeadExtension", "MultiPass", "Lead-in/lead-out extension (applied safely at wall midpoint on closed loops or chain ends) (mm)", 2.0),
            ("App::PropertyLink", "ToolController", "CAM", "Tool Controller for diameter and feedrate", None),
            ("App::PropertyLinkSubList", "BaseFaces", "CAM", "Target ruled/side-wall faces", []),
        ]
        for ptype, pname, pgroup, pdoc, pval in props:
            if not hasattr(obj, pname):
                obj.addProperty(ptype, pname, pgroup, pdoc)
                setattr(obj, pname, pval)

        if not hasattr(obj, "PassMode"):
            obj.addProperty(
                "App::PropertyEnumeration",
                "PassMode",
                "MultiPass",
                "SingleFinish (1 pass), RadialPeel (side-milling inward from stock), or AxialStepdown (top-to-bottom layers)",
            )
            obj.PassMode = ["SingleFinish", "RadialPeel", "AxialStepdown"]
            obj.PassMode = "SingleFinish"

        if not hasattr(obj, "CutMode"):
            obj.addProperty(
                "App::PropertyEnumeration",
                "CutMode",
                "MultiPass",
                "Unified cutting direction for both planar and curved faces",
            )
            obj.CutMode = ["Climb", "Conventional", "ZigZagClimbFinish"]
            obj.CutMode = "Climb"

        if not hasattr(obj, "UseRTCP"):
            obj.addProperty(
                "App::PropertyBool",
                "UseRTCP",
                "CAM",
                "Emit part-space X/Y/Z with G43.4/G49 for controllers with RTCP/TCPC (skips non-TCP linearization)",
            )
            obj.UseRTCP = False

        if not hasattr(obj, "MachineMode"):
            obj.addProperty(
                "App::PropertyEnumeration",
                "MachineMode",
                "CAM",
                "Machine kinematic profile (5-Axis Trunnion/Head-Table/Head-Head or 4-Axis X/Y)",
            )
            obj.MachineMode = list(kinematics.MACHINE_MODE_KEYS)
            obj.MachineMode = "5Axis_AC"
        else:
            try:
                cur_mm = str(obj.MachineMode)
                if list(obj.getEnumerationsOfProperty("MachineMode")) != list(kinematics.MACHINE_MODE_KEYS):
                    obj.MachineMode = list(kinematics.MACHINE_MODE_KEYS)
                    obj.MachineMode = cur_mm if cur_mm in kinematics.MACHINE_MODE_KEYS else "5Axis_AC"
            except Exception:
                pass

    def onDocumentRestored(self, obj):
        self._obs_cache_key = None
        self._obs_cache_tris = None
        self.init_props(obj)

    def dumps(self):
        return None

    def loads(self, state):
        return None

    def __getstate__(self):
        return None

    def __setstate__(self, state):
        return None

    def execute(self, obj):
        if not getattr(obj, "Active", True):
            obj.Path = Path.Path([])
            return

        targets = cam_common.collect_target_faces(obj, allow_legacy_baseface=True)
        if not targets:
            obj.Path = Path.Path([])
            return

        tool_rad = _get_tool_radius(obj)
        feed_mm_min = cam_common.get_feedrate_mm_min(obj, default=500.0)
        f_norm_internal = round(feed_mm_min / 60.0, 4)

        t_start = time.perf_counter()
        use_g93_global = bool(getattr(obj, "UseInverseTime", False))
        use_rtcp = bool(getattr(obj, "UseRTCP", False))
        lin_nontcp = False if use_rtcp else bool(getattr(obj, "LinearizeNonTCP", True))
        lin_tol = max(0.001, float(getattr(obj, "LinearizeTol", 0.01)))
        chain_tangent = bool(getattr(obj, "ChainTangentFaces", True))
        pass_mode = str(getattr(obj, "PassMode", "SingleFinish"))
        cut_mode = str(getattr(obj, "CutMode", "Climb"))
        lead_ext = max(0.0, float(getattr(obj, "LeadExtension", 2.0)))
        pivot_len = 0.0 if use_rtcp else float(obj.PivotLength)
        a_min, a_max = float(obj.AMin), float(obj.AMax)
        start_c = float(obj.StartC)
        machine_mode = str(getattr(obj, "MachineMode", "5Axis_AC"))
        prof = kinematics.get_machine_profile(machine_mode)
        need_axis_retract = use_rtcp or (prof["kin"] != "table_table")

        parent_job = cam_common.find_parent_job(obj)
        stock_corners = cam_common.get_stock_corners(parent_job, as_vectors=True)
        avoid_adj = bool(getattr(obj, "AvoidAdjacentGouge", True))

        # Cache tessellated obstacle triangles (with precomputed normals) across dialog Apply clicks
        if avoid_adj:
            obs_key = cam_common.build_obstacle_cache_signature(targets, parent_job)
            if obs_key == getattr(self, "_obs_cache_key", None) and getattr(self, "_obs_cache_tris", None) is not None:
                obstacle_tris = self._obs_cache_tris
            else:
                obstacle_tris = cam_common.build_obstacle_triangles(
                    targets, job=parent_job, deflection=0.2, include_normals=True
                )
                self._obs_cache_key = obs_key
                self._obs_cache_tris = obstacle_tris
        else:
            obstacle_tris = None
        t_obs = time.perf_counter()

        # 1. Infer feature reference axes per connected face group (handles horizontal/tilted pockets & bosses)
        comp_ref_axes = _infer_component_reference_axes(targets, obj)

        face_models = []
        max_pose_z = -1e9

        for t_idx, (parent_obj, sname, face) in enumerate(targets):
            fm = _extract_face_model(
                parent_obj, face, obj, stock_corners, allow_planar=True, ref_axis=comp_ref_axes[t_idx]
            )
            if fm and fm["samples"]:
                face_models.append(fm)
                if not fm["is_planar"] and fm.get("ruled_dev", 0.0) > 0.05:
                    App.Console.PrintWarning(
                        f"[My5AxisCAM] Swarf Guard: '{sname}' deviates {fm['ruled_dev']:.3f} mm from a straight ruled surface — "
                        f"flank milling may gouge! Consider using '5X Surf (Exp)' (ball-nose surfacing) instead.\n"
                    )
            try:
                if face.BoundBox.ZMax > max_pose_z:
                    max_pose_z = face.BoundBox.ZMax
            except Exception:
                pass

        if not face_models:
            obj.Path = Path.Path([])
            return

        # Downgrade any planar fast-path face whose steepest-ascent ruling conflicts with an adjacent mitered face
        if chain_tangent and len(face_models) > 1:
            face_models = _downgrade_mismatched_planar_faces(face_models, obj, stock_corners)

        planar_face_count = sum(1 for fm in face_models if fm.get("is_planar"))

        # 2. Group into ordered tangent chains (works CW, CCW, or random selection order)
        chains = _build_tangent_chains(face_models, chain_enabled=chain_tangent)
        t_extract = time.perf_counter()

        # 3. Derive multi-pass laps directly from each chain with cached base geometry, spatial-grid
        #    obstacle checks, concave bowtie trimming & continuous rotary tracking (zero 360-deg unwinds)
        solved_laps = []
        total_clamped = 0
        max_off_plane_deg = 0.0
        total_lifted_pts = 0
        max_lift_mm = 0.0
        total_side_hits = 0
        total_bowties_trimmed = 0
        total_finish_bowties = 0
        total_collapsed_passes = 0
        current_machine_abc = (0.0, 0.0, start_c)

        for chain in chains:
            chain_wall_h = max(fm["wall_h"] for fm in chain["faces"])
            chain_auto_stock = max(fm["auto_stock"] for fm in chain["faces"])
            if (
                pass_mode == "RadialPeel"
                and bool(getattr(obj, "AutoStockDistance", False))
                and _chain_is_internal_cavity(chain)
            ):
                App.Console.PrintWarning(
                    f"[My5AxisCAM] Swarf Auto-Stock Warning: detected an internal pocket/cavity "
                    f"(auto distance={chain_auto_stock:.1f} mm projects through the part). "
                    f"Over-offset passes will be skipped; prefer Manual Side Stock for internal features!\n"
                )
            schedule = _build_mode_schedule(obj, chain_wall_h, chain_auto_stock)

            chain_obs_tris = obstacle_tris
            if obstacle_tris is not None:
                c_pts = []
                for fm in chain["faces"]:
                    for s in fm["samples"]:
                        c_pts.append((s[0].x, s[0].y, s[0].z))
                        c_pts.append((s[1].x, s[1].y, s[1].z))
                if c_pts:
                    c_np = np.asarray(c_pts, dtype=np.float32)
                    max_r_off = max(r_ex for _, r_ex, _ in schedule) if schedule else 0.0
                    pad_xy = float(tool_rad) * 3.0 + float(max_r_off) + float(lead_ext) + 2.0
                    pad_z = max(float(chain_wall_h), float(tool_rad) * 3.0, 10.0) + float(tool_rad) + 2.0
                    pad_vec = np.array([pad_xy, pad_xy, pad_z], dtype=np.float32)
                    chain_obs_tris = cam_common.build_tri_spatial_grid(
                        obstacle_tris,
                        pad_r=0.0,
                        crop_min=c_np.min(axis=0) - pad_vec,
                        crop_max=c_np.max(axis=0) + pad_vec,
                        cell_size=max(float(tool_rad) * 3.0, 6.0),
                    )

            prep_cache = {}
            counted_prep_keys = set()

            for p_idx, (axial_off, r_extra, is_fin) in enumerate(schedule):
                want_climb = _want_climb_for_pass(cut_mode, p_idx, is_fin)
                prep_key = (want_climb, round(float(r_extra), 4))
                prep_base = prep_cache.get(prep_key)
                if prep_base is None:
                    prep_base = _prepare_chain_base_stations(chain, want_climb, tool_rad, r_extra)
                    prep_cache[prep_key] = prep_base

                built_laps, lap_meta = _build_chain_lap_stations(
                    chain=chain,
                    axial_offset_mm=axial_off,
                    want_climb=want_climb,
                    lead_ext=lead_ext,
                    tool_rad=tool_rad,
                    r_extra=r_extra,
                    obstacle_tris=chain_obs_tris,
                    chain_wall_h=chain_wall_h,
                    prepared_base=prep_base,
                )
                if prep_key not in counted_prep_keys:
                    counted_prep_keys.add(prep_key)
                    total_bowties_trimmed += int(lap_meta.get("trimmed_corners", 0))
                total_lifted_pts += int(lap_meta.get("lifted_pts", 0))
                if float(lap_meta.get("max_lift", 0.0)) > max_lift_mm:
                    max_lift_mm = float(lap_meta.get("max_lift", 0.0))
                total_side_hits += int(lap_meta.get("side_hits", 0))
                if is_fin and abs(r_extra) <= 1e-4:
                    total_finish_bowties += int(lap_meta.get("trimmed_corners", 0))
                if lap_meta.get("collapsed"):
                    total_collapsed_passes += 1
                    continue
                if not built_laps:
                    continue

                for lap_entry in built_laps:
                    lap_segs = lap_entry["segments"]
                    prev_a_s, prev_b_s, prev_c_s = current_machine_abc
                    prev_lap_pose = None
                    prev_lap_v = None
                    solved_segs = []

                    for seg in lap_segs:
                        seg_poses = []
                        prev_v_unit = None
                        for p_off, v_unit, n_out in seg["pts"]:
                            mx, my, mz, ba, bb, bc, clamped, off_deg = kinematics.solve_machine_pose(
                                p_off.x, p_off.y, p_off.z,
                                v_unit.x, v_unit.y, v_unit.z,
                                prev_a=prev_a_s, prev_b=prev_b_s, prev_c=prev_c_s,
                                pivot_len=pivot_len, a_min=a_min, a_max=a_max,
                                machine_mode=machine_mode, use_rtcp=use_rtcp,
                            )
                            if clamped:
                                total_clamped += 1
                            if off_deg > max_off_plane_deg:
                                max_off_plane_deg = off_deg
                            pose = (mx, my, mz, ba, bb, bc, p_off)
                            if (
                                (not seg_poses)
                                and lin_nontcp
                                and prev_lap_pose is not None
                                and prev_lap_v is not None
                            ):
                                d_rot_seam = max(
                                    abs(ba - prev_lap_pose[3]),
                                    abs(bb - prev_lap_pose[4]),
                                    abs(bc - prev_lap_pose[5]),
                                )
                                if d_rot_seam > 0.1:
                                    bridge_poses = kinematics.subdivide_5axis_segment(
                                        prev_lap_pose[6], prev_lap_v, prev_lap_pose,
                                        p_off, v_unit, pose,
                                        pivot_len=pivot_len, is_ball=False,
                                        lin_tol_mm=lin_tol, a_min=a_min, a_max=a_max,
                                        machine_mode=machine_mode,
                                    )
                                    for sp in bridge_poses:
                                        if sp[2] > max_pose_z:
                                            max_pose_z = sp[2]
                                    solved_segs.append({"is_planar": False, "poses": bridge_poses})
                                    pose = bridge_poses[-1]
                                    ba, bb, bc = pose[3], pose[4], pose[5]

                            need_subdiv = False
                            if lin_nontcp and (not seg["is_planar"]) and seg_poses and prev_v_unit is not None:
                                p_prev_pose = seg_poses[-1]
                                d_rot_deg = max(
                                    abs(ba - p_prev_pose[3]),
                                    abs(bb - p_prev_pose[4]),
                                    abs(bc - p_prev_pose[5]),
                                )
                                if d_rot_deg >= 0.05:
                                    arm_r = math.sqrt(
                                        p_off.x * p_off.x
                                        + p_off.y * p_off.y
                                        + (p_off.z + pivot_len) * (p_off.z + pivot_len)
                                    ) + tool_rad
                                    d_rad = math.radians(d_rot_deg)
                                    if (0.25 * arm_r * d_rad * d_rad) >= lin_tol:
                                        need_subdiv = True

                            if need_subdiv:
                                sub_poses = kinematics.subdivide_5axis_segment(
                                    seg_poses[-1][6], prev_v_unit, seg_poses[-1],
                                    p_off, v_unit, pose,
                                    pivot_len=pivot_len, is_ball=False,
                                    lin_tol_mm=lin_tol, a_min=a_min, a_max=a_max,
                                    machine_mode=machine_mode,
                                )
                                for sp in sub_poses:
                                    if sp[2] > max_pose_z:
                                        max_pose_z = sp[2]
                                    seg_poses.append(sp)
                                last_sp = sub_poses[-1]
                                prev_a_s, prev_b_s, prev_c_s = last_sp[3], last_sp[4], last_sp[5]
                            else:
                                if pose[2] > max_pose_z:
                                    max_pose_z = pose[2]
                                prev_a_s, prev_b_s, prev_c_s = ba, bb, bc
                                seg_poses.append(pose)
                            prev_v_unit = v_unit
                        if seg_poses:
                            solved_segs.append({"is_planar": seg["is_planar"], "poses": seg_poses})
                            prev_lap_pose = seg_poses[-1]
                            prev_lap_v = prev_v_unit

                    if solved_segs:
                        current_machine_abc = (prev_a_s, prev_b_s, prev_c_s)
                        v_lap_start = lap_segs[0]["pts"][0][1]
                        v_lap_end = lap_segs[-1]["pts"][-1][1]
                        solved_laps.append(
                            {"segments": solved_segs, "v_start": v_lap_start, "v_end": v_lap_end}
                        )
        t_laps = time.perf_counter()

        if total_collapsed_passes > 0:
            App.Console.PrintMessage(
                f"[My5AxisCAM] Swarf Cavity Guard: skipped {total_collapsed_passes} outer roughing pass(es) "
                f"whose offset exceeded the internal pocket width.\n"
            )
        if total_bowties_trimmed > 0:
            App.Console.PrintMessage(
                f"[My5AxisCAM] Swarf Concave Corner Trim: miter-trimmed {total_bowties_trimmed} self-intersecting "
                f"internal corner offset(s) with smooth rotary pivots.\n"
            )
        if total_finish_bowties > 0:
            App.Console.PrintWarning(
                f"[My5AxisCAM] Swarf Tool Radius Note: tool radius (R={tool_rad:.2f} mm) exceeds "
                f"{total_finish_bowties} concave corner fillet(s) on the finish pass — corners were miter-trimmed cleanly.\n"
            )
        if total_clamped > 0:
            App.Console.PrintWarning(
                f"[My5AxisCAM] Swarf: {total_clamped} step(s) hit A-axis limit "
                f"[{obj.AMin:.1f}, {obj.AMax:.1f}] deg and were clamped.\n"
            )
        if total_lifted_pts > 0:
            App.Console.PrintMessage(
                f"[My5AxisCAM] Swarf Adjacent-Face Guard: lifted {total_lifted_pts} station(s) "
                f"(max +{max_lift_mm:.2f} mm along tool axis) to clear joined hub/floor faces.\n"
            )
        if total_side_hits > 0:
            App.Console.PrintWarning(
                f"[My5AxisCAM] Swarf Adjacent-Face Guard: {total_side_hits} station(s) show flank/body "
                f"interference with a neighboring wall or blade — check tool diameter and verify in 5X Sim!\n"
            )
        if (not kinematics.is_5axis_mode(machine_mode)) and max_off_plane_deg > 1.5:
            rot_lbl = "Y (B-axis)" if machine_mode == "4Axis_B_Y" else "X (A-axis)"
            App.Console.PrintWarning(
                f"[My5AxisCAM] 4-Axis Swarf ({rot_lbl}): selected wall leans {max_off_plane_deg:.1f} deg "
                f"out of the rotary plane — a 4th-axis machine cannot tilt to match this wall angle.\n"
            )

        if not solved_laps:
            obj.Path = Path.Path([])
            return

        if use_rtcp:
            stock_z_top = max((c.z for c in stock_corners), default=-1e9) + 10.0 if stock_corners else -1e9
            clearance_z = round(max(float(obj.ClearanceHeight), max_pose_z + 5.0, stock_z_top), 4)
        else:
            stock_swing_z = cam_common.compute_stock_swing_clearance(stock_corners, pivot_len=pivot_len, margin=5.0)
            clearance_z = round(max(float(obj.ClearanceHeight), max_pose_z + 5.0, stock_swing_z), 4)
        safe_z = round(float(obj.SafeHeight), 4)

        t_end_prep = time.perf_counter()
        rtcp_tag = " [RTCP]" if use_rtcp else ""
        App.Console.PrintMessage(
            f"[My5AxisCAM] Swarf ({pass_mode}, {machine_mode}{rtcp_tag}): {len(face_models)} face(s) ({planar_face_count} planar) "
            f"in {len(chains)} chain(s), {len(solved_laps)} pass(es), "
            f"CutMode={cut_mode}, Feed={feed_mm_min:.1f} mm/min | "
            f"Time {t_end_prep - t_start:.2f}s (obs={t_obs - t_start:.2f}s, "
            f"extract={t_extract - t_obs:.2f}s, laps+ik={t_laps - t_extract:.2f}s).\n"
        )

        # 4. Emit G-code: continuous cutting within each lap, safe ClearanceHeight retract between laps
        cmds = [
            Path.Command("G17"),
            Path.Command("G90"),
            Path.Command("G21"),
            Path.Command("G94"),
            Path.Command("G0", {"Z": clearance_z}),
        ]
        if use_rtcp:
            cmds.append(Path.Command("G43.4"))

        in_g93 = False

        def _rot_dict(a_val, b_val, c_val):
            return kinematics.format_rotary_words(a_val, b_val, c_val, machine_mode=machine_mode, decimals=4)

        prev_lap_end_pose = None
        prev_lap_v_end = None

        for lap_idx, lap in enumerate(solved_laps):
            segs = lap["segments"]
            first_pose = segs[0]["poses"][0]
            x0, y0, z0, a0, b0, c0, p_off0 = first_pose

            if in_g93:
                cmds.append(Path.Command("G94"))
                in_g93 = False

            if lap_idx > 0:
                if need_axis_retract and prev_lap_end_pose is not None and prev_lap_v_end is not None:
                    pull_r = cam_common.compute_along_axis_clear_distance(
                        prev_lap_end_pose[6], prev_lap_v_end, stock_corners, margin=3.0, min_pull=5.0
                    )
                    p_ret_part = prev_lap_end_pose[6] + (prev_lap_v_end * pull_r)
                    rx, ry, rz = kinematics.forward_machine_transform(
                        prev_lap_end_pose[3], prev_lap_end_pose[4], prev_lap_end_pose[5],
                        p_ret_part.x, p_ret_part.y, p_ret_part.z,
                        pivot_len=pivot_len, machine_mode=machine_mode, use_rtcp=use_rtcp,
                    )
                    cmds.append(Path.Command("G0", {"X": round(rx, 4), "Y": round(ry, 4), "Z": round(rz, 4)}))
                cmds.append(Path.Command("G0", {"Z": clearance_z}))

            cmds.append(Path.Command("G0", _rot_dict(a0, b0, c0)))
            if need_axis_retract and lap.get("v_start") is not None:
                v_st = lap["v_start"]
                pull_a = cam_common.compute_along_axis_clear_distance(
                    p_off0, v_st, stock_corners, margin=3.0, min_pull=5.0
                )
                p_app_part = p_off0 + (v_st * pull_a)
                ax, ay, az = kinematics.forward_machine_transform(
                    a0, b0, c0, p_app_part.x, p_app_part.y, p_app_part.z,
                    pivot_len=pivot_len, machine_mode=machine_mode, use_rtcp=use_rtcp,
                )
                cmds.append(Path.Command("G0", {"X": round(ax, 4), "Y": round(ay, 4)}))
                cmds.append(Path.Command("G0", {"Z": round(az, 4)}))
            else:
                cmds.append(Path.Command("G0", {"X": round(x0, 4), "Y": round(y0, 4)}))
                rot_stock_zmax = cam_common.compute_tilted_stock_zmax(
                    stock_corners, a0, b0, c0, pivot_len=pivot_len, machine_mode=machine_mode, use_rtcp=use_rtcp
                )
                approach_z = max(
                    safe_z,
                    (rot_stock_zmax + 3.0) if rot_stock_zmax is not None else safe_z,
                    z0 + 3.0,
                )
                if approach_z > z0 + 0.5 and approach_z < clearance_z - 0.5:
                    cmds.append(Path.Command("G0", {"Z": round(approach_z, 4)}))

            cmds.append(
                Path.Command(
                    "G1",
                    {"X": round(x0, 4), "Y": round(y0, 4), "Z": round(z0, 4), "F": f_norm_internal},
                )
            )

            prev_p_off = p_off0
            prev_a, prev_b, prev_c = a0, b0, c0

            for s_idx, seg in enumerate(segs):
                seg_poses = seg["poses"]
                is_planar = seg["is_planar"]
                seg_use_g93 = use_g93_global and (not is_planar)

                if seg_use_g93 and not in_g93:
                    cmds.append(Path.Command("G93"))
                    in_g93 = True
                elif (not seg_use_g93) and in_g93:
                    cmds.append(Path.Command("G94"))
                    in_g93 = False

                d_rot0 = max(abs(seg_poses[0][3] - prev_a), abs(seg_poses[0][4] - prev_b), abs(seg_poses[0][5] - prev_c))
                start_k = 1 if (s_idx == 0 or (seg_poses[0][6].sub(prev_p_off).Length < 1e-3 and d_rot0 < 1e-3)) else 0
                for mx, my, mz, ma, mb, mc, p_off in seg_poses[start_k:]:
                    d_rot = max(abs(ma - prev_a), abs(mb - prev_b), abs(mc - prev_c))
                    if seg_use_g93:
                        d_part = p_off.sub(prev_p_off).Length
                        f_inv = kinematics.compute_inverse_time_feed(
                            d_part, feed_mm_min, delta_rot_deg=d_rot
                        )
                        params = {"X": round(mx, 4), "Y": round(my, 4), "Z": round(mz, 4)}
                        params.update(_rot_dict(ma, mb, mc))
                        params["F"] = round(f_inv / 60.0, 5)
                        cmds.append(Path.Command("G1", params))
                    elif is_planar and d_rot < 1e-3:
                        cmds.append(
                            Path.Command(
                                "G1",
                                {"X": round(mx, 4), "Y": round(my, 4), "Z": round(mz, 4), "F": f_norm_internal},
                            )
                        )
                    else:
                        params = {"X": round(mx, 4), "Y": round(my, 4), "Z": round(mz, 4)}
                        params.update(_rot_dict(ma, mb, mc))
                        params["F"] = f_norm_internal
                        cmds.append(Path.Command("G1", params))
                    prev_p_off = p_off
                    prev_a, prev_b, prev_c = ma, mb, mc



            prev_lap_end_pose = segs[-1]["poses"][-1]
            prev_lap_v_end = lap.get("v_end")

        if in_g93:
            cmds.append(Path.Command("G94"))
        if need_axis_retract and prev_lap_end_pose is not None and prev_lap_v_end is not None:
            pull_r = cam_common.compute_along_axis_clear_distance(
                prev_lap_end_pose[6], prev_lap_v_end, stock_corners, margin=3.0, min_pull=5.0
            )
            p_ret_part = prev_lap_end_pose[6] + (prev_lap_v_end * pull_r)
            rx, ry, rz = kinematics.forward_machine_transform(
                prev_lap_end_pose[3], prev_lap_end_pose[4], prev_lap_end_pose[5],
                p_ret_part.x, p_ret_part.y, p_ret_part.z,
                pivot_len=pivot_len, machine_mode=machine_mode, use_rtcp=use_rtcp,
            )
            cmds.append(Path.Command("G0", {"X": round(rx, 4), "Y": round(ry, 4), "Z": round(rz, 4)}))
        cmds.append(Path.Command("G0", {"Z": clearance_z}))
        if bool(getattr(obj, "ReturnRotaryToZero", True)):
            cmds.append(Path.Command("G0", kinematics.get_zero_rotary_words(machine_mode)))
        if use_rtcp:
            cmds.append(Path.Command("G49"))
        obj.Path = Path.Path(cmds)


class SwarfViewProvider:
    def __init__(self, vobj):
        vobj.Proxy = self

    def setEdit(self, vobj, mode):
        open_swarf_dialog(vobj.Object)
        return False

    def getIcon(self):
        return cam_common.icon_path("icon_swarf.svg")

    def dumps(self):
        return None

    def loads(self, state):
        return None

    def __getstate__(self):
        return None

    def __setstate__(self, state):
        return None


_SWARF_SNAPSHOT_PROPS = (
    "ToolController",
    "BaseFaces",
    "PassMode",
    "CutMode",
    "StepSize",
    "AutoStockDistance",
    "RadialStock",
    "FinishAllowance",
    "LeadExtension",
    "PlanarFastPath",
    "SwapUV",
    "FlipRails",
    "InvertOffset",
    "AvoidAdjacentGouge",
    "ChainTangentFaces",
    "MachineMode",
    "UseRTCP",
    "PivotLength",
    "AMin",
    "AMax",
    "Steps",
    "ClearanceHeight",
    "LinearizeTol",
    "UseInverseTime",
    "ReturnRotaryToZero",
)


class SwarfDialog(QtWidgets.QDialog):
    _PASS_MODES = [
        ("SingleFinish", "Single Finish Pass"),
        ("RadialPeel", "Radial Peel (Side-Mill Inward)"),
        ("AxialStepdown", "Axial Stepdown (Top-to-Bottom)"),
    ]
    _CUT_MODES = [
        ("Climb", "Climb Milling"),
        ("Conventional", "Conventional Milling"),
        ("ZigZagClimbFinish", "Zig-Zag Rough + Climb Finish"),
    ]

    def __init__(self, obj):
        super().__init__(Gui.getMainWindow())
        self.obj = obj
        self._snapshot = ui_helpers.snapshot_obj_props(obj, _SWARF_SNAPSHOT_PROPS)
        self._applied = False
        self._committed = False

        self.setMinimumWidth(450)
        layout = QtWidgets.QVBoxLayout(self)

        tabs = QtWidgets.QTabWidget()
        layout.addWidget(tabs)

        # =====================================================================
        # TAB 1: CUTTING (Tool + Everyday Settings)
        # =====================================================================
        tab_cut = QtWidgets.QWidget()
        cut_layout = QtWidgets.QVBoxLayout(tab_cut)

        self.cut_form = QtWidgets.QFormLayout()
        self.cut_form.setVerticalSpacing(4)

        self.tc_cb = QtWidgets.QComboBox()
        ui_helpers.populate_tool_controller_combo(self.tc_cb, obj)
        self.tc_cb.setToolTip("Tool Controller supplying cutter diameter and horizontal feedrate.")
        self.cut_form.addRow("Tool Controller:", self.tc_cb)

        self.pass_mode_cb = QtWidgets.QComboBox()
        for val, label in self._PASS_MODES:
            self.pass_mode_cb.addItem(label, val)
        self.pass_mode_cb.setToolTip(
            "Single Finish: 1 pass right on the finished wall.\n"
            "Radial Peel: side-mills inward from outer stock (concave corners are miter-trimmed automatically).\n"
            "Axial Stepdown: steps top-to-bottom along the tool axis, clipped to wall height."
        )
        cur_pm = str(getattr(obj, "PassMode", "SingleFinish"))
        idx_pm = self.pass_mode_cb.findData(cur_pm)
        self.pass_mode_cb.setCurrentIndex(idx_pm if idx_pm >= 0 else 0)
        self.cut_form.addRow("Pass Strategy:", self.pass_mode_cb)

        self.cut_mode_cb = QtWidgets.QComboBox()
        for val, label in self._CUT_MODES:
            self.cut_mode_cb.addItem(label, val)
        self.cut_mode_cb.setToolTip(
            "Climb: best surface finish on rigid setups.\n"
            "Conventional: useful on lighter setups or wood/plastics.\n"
            "Zig-Zag Rough + Climb Finish: alternates roughing passes, finishes in Climb."
        )
        cur_cm = str(getattr(obj, "CutMode", "Climb"))
        idx_cm = self.cut_mode_cb.findData(cur_cm)
        self.cut_mode_cb.setCurrentIndex(idx_cm if idx_cm >= 0 else 0)
        self.cut_form.addRow("Cut Direction:", self.cut_mode_cb)

        self.step_size_lbl = QtWidgets.QLabel("Radial Stepover (WOC):")
        self.step_size = QtWidgets.QDoubleSpinBox()
        self.step_size.setRange(0.05, 100.0)
        self.step_size.setDecimals(2)
        self.step_size.setSuffix(" mm")
        self.step_size.setValue(float(getattr(obj, "StepSize", 1.0)))
        self.step_size.setToolTip("Width of cut per radial peel pass, or depth of cut per axial stepdown.")
        self.cut_form.addRow(self.step_size_lbl, self.step_size)

        self.auto_stock_cb = QtWidgets.QCheckBox("Auto-Detect Stock from Job Stock (External Walls Only)")
        self.auto_stock_cb.setChecked(bool(getattr(obj, "AutoStockDistance", False)))
        self.auto_stock_cb.setToolTip(
            "Projects outward to the Job.Stock bounding box. Great for external bosses/walls, "
            "but on internal pockets it projects across the entire part — leave unchecked and use "
            "Manual Side Stock for internal features."
        )
        self.cut_form.addRow("", self.auto_stock_cb)

        self.auto_stock_warn_lbl = QtWidgets.QLabel(
            "External walls only: on internal pockets, auto-stock projects through the entire part. "
            "Use Manual Side Stock for internal walls."
        )
        self.auto_stock_warn_lbl.setWordWrap(True)
        self.auto_stock_warn_lbl.setStyleSheet(
            "QLabel { background: #451a03; color: #fde68a; border: 1px solid #f59e0b; "
            "padding: 5px; border-radius: 4px; font-size: 11px; }"
        )
        self.auto_stock_warn_lbl.setVisible(False)
        self.cut_form.addRow("", self.auto_stock_warn_lbl)

        self.rad_stock = QtWidgets.QDoubleSpinBox()
        self.rad_stock.setRange(0.0, 200.0)
        self.rad_stock.setDecimals(2)
        self.rad_stock.setSuffix(" mm")
        self.rad_stock.setValue(float(getattr(obj, "RadialStock", 3.0)))
        self.rad_stock.setToolTip("Total side stock to remove when Auto-Detect is unchecked.")
        self.cut_form.addRow("Manual Side Stock:", self.rad_stock)

        self.fin_allow = QtWidgets.QDoubleSpinBox()
        self.fin_allow.setRange(0.0, 50.0)
        self.fin_allow.setDecimals(2)
        self.fin_allow.setSuffix(" mm")
        self.fin_allow.setValue(float(getattr(obj, "FinishAllowance", 0.0)))
        self.fin_allow.setToolTip("Optional thin final spring/finish pass thickness (0 = disabled).")
        self.cut_form.addRow("Final Finish Pass:", self.fin_allow)

        self.lead_ext = QtWidgets.QDoubleSpinBox()
        self.lead_ext.setRange(0.0, 100.0)
        self.lead_ext.setDecimals(2)
        self.lead_ext.setSuffix(" mm")
        self.lead_ext.setValue(float(getattr(obj, "LeadExtension", 2.0)))
        self.lead_ext.setToolTip(
            "Safe lead-in/lead-out pull distance (0 = disabled). Closed loops enter at a flat wall "
            "midpoint pulling away from the wall; open chains check adjacent walls before extending."
        )

        self.clear_in = QtWidgets.QDoubleSpinBox()
        self.clear_in.setRange(-500.0, 1000.0)
        self.clear_in.setDecimals(2)
        self.clear_in.setSuffix(" mm")
        self.clear_in.setValue(float(obj.ClearanceHeight))
        self.clear_in.setToolTip("Safe Z height for rapid moves and rotary A/C indexing.")
        self.lead_clear_row, _ = ui_helpers.make_pair_row(self.lead_ext, "Clearance Z:", self.clear_in)
        self.cut_form.addRow("Lead-In / Out:", self.lead_clear_row)

        cut_layout.addLayout(self.cut_form)
        cut_layout.addStretch(1)
        tabs.addTab(tab_cut, "Cutting")

        # =====================================================================
        # TAB 2: GEOMETRY (Interactive 3D Face Picker)
        # =====================================================================
        tab_geo = QtWidgets.QWidget()
        geo_layout = QtWidgets.QVBoxLayout(tab_geo)
        self.face_picker = ui_helpers.BaseFacePickerWidget(obj, parent=tab_geo)
        geo_layout.addWidget(self.face_picker)
        tabs.addTab(tab_geo, "Geometry")

        # =====================================================================
        # TAB 3: MACHINE & SAFETY (Slimmed)
        # =====================================================================
        tab_adv = QtWidgets.QWidget()
        adv_layout = QtWidgets.QVBoxLayout(tab_adv)

        self.avoid_adj_cb = QtWidgets.QCheckBox("Protect Joined Hub / Adjacent Faces from Gouging")
        self.avoid_adj_cb.setChecked(bool(getattr(obj, "AvoidAdjacentGouge", True)))
        self.avoid_adj_cb.setToolTip(
            "Slides the flat endmill upward along its axis where a leaning wall meets a joined hub or floor."
        )
        adv_layout.addWidget(self.avoid_adj_cb)

        self.chain_cb = QtWidgets.QCheckBox("Chain Connected Tangent Faces Continuously")
        self.chain_cb.setChecked(bool(getattr(obj, "ChainTangentFaces", True)))
        self.chain_cb.setToolTip("Keeps the cutter down across smoothly connected walls.")
        adv_layout.addWidget(self.chain_cb)

        self.inv_cb = QtWidgets.QCheckBox("Invert Side (Cut Inside / Opposite Side)")
        self.inv_cb.setChecked(bool(obj.InvertOffset))
        self.inv_cb.setToolTip("Use if the toolpath is offset to the wrong side of the wall.")
        adv_layout.addWidget(self.inv_cb)

        self.swap_cb = QtWidgets.QCheckBox("Swap Cut Direction & Wall Height (Rotate 90 deg)")
        self.swap_cb.setChecked(bool(obj.SwapUV))
        self.swap_cb.setToolTip("Use if the toolpath runs vertically along the wall instead of across it.")
        adv_layout.addWidget(self.swap_cb)

        self.flip_r = QtWidgets.QCheckBox("Flip Tool Direction (180 deg)")
        self.flip_r.setChecked(bool(obj.FlipRails))
        self.flip_r.setToolTip("Use if the cutter points upward from underneath the selected face.")
        adv_layout.addWidget(self.flip_r)

        self.planar_cb = QtWidgets.QCheckBox("Planar Fast-Path (Straight G94 Cuts on Flat Walls)")
        self.planar_cb.setChecked(bool(getattr(obj, "PlanarFastPath", True)))
        self.planar_cb.setToolTip(
            "Cuts flat walls (including drafted trapezoids and sloped-top flats) as straight G94 moves "
            "with A/C locked at steepest-ascent tilt; mitered chained walls auto-switch to UV rulings."
        )
        adv_layout.addWidget(self.planar_cb)

        self.g93_cb = QtWidgets.QCheckBox("Use Inverse Time Feedrate (G93) on Curved Walls")
        self.g93_cb.setChecked(bool(obj.UseInverseTime))
        self.g93_cb.setToolTip(
            "Keeps surface cutting speed constant during simultaneous rotary motion (flat walls always use G94)."
        )
        adv_layout.addWidget(self.g93_cb)

        self.ret_zero_cb = QtWidgets.QCheckBox("Return Rotary Axes to 0 deg After Operation")
        self.ret_zero_cb.setChecked(bool(getattr(obj, "ReturnRotaryToZero", True)))
        self.ret_zero_cb.setToolTip(
            "Commands rotary axes back to 0 deg at Clearance Height once the operation finishes."
        )
        adv_layout.addWidget(self.ret_zero_cb)

        self.adv_form = QtWidgets.QFormLayout()
        self.adv_form.setVerticalSpacing(4)

        self.machine_mode_cb = QtWidgets.QComboBox()
        for val, label in kinematics.MACHINE_MODES:
            self.machine_mode_cb.addItem(label, val)
        self.machine_mode_cb.setToolTip(
            "Select your 5-Axis (A/C, B/C, Head-Table, A/B Head) or 4-Axis (X or Y) machine profile."
        )
        cur_mm = str(getattr(obj, "MachineMode", "5Axis_AC"))
        idx_mm = self.machine_mode_cb.findData(cur_mm)
        self.machine_mode_cb.setCurrentIndex(idx_mm if idx_mm >= 0 else 0)
        self.adv_form.addRow("Machine Profile:", self.machine_mode_cb)

        self.rtcp_cb = QtWidgets.QCheckBox("Use RTCP / TCP Mode (G43.4 — Part-Space XYZ)")
        self.rtcp_cb.setChecked(bool(getattr(obj, "UseRTCP", False)))
        self.rtcp_cb.setToolTip(
            "For controllers with active RTCP/TCPC (LinuxCNC, Fanuc, Masso, Haas): emits part-space "
            "X/Y/Z with G43.4/G49 and skips non-TCP linearization."
        )
        self.adv_form.addRow("", self.rtcp_cb)

        self.p_in = QtWidgets.QDoubleSpinBox()
        self.p_in.setRange(-2000.0, 2000.0)
        self.p_in.setDecimals(3)
        self.p_in.setSuffix(" mm")
        self.p_in.setValue(float(obj.PivotLength))
        self.p_in.setToolTip("Distance from tool tip to rotary pivot intersection (0 if Part 0 is at pivot).")
        self.adv_form.addRow("Pivot Length:", self.p_in)

        self.a_min = QtWidgets.QDoubleSpinBox()
        self.a_min.setRange(-180.0, 0.0)
        self.a_min.setSuffix(" deg")
        self.a_min.setValue(float(obj.AMin))

        self.a_max = QtWidgets.QDoubleSpinBox()
        self.a_max.setRange(0.0, 180.0)
        self.a_max.setSuffix(" deg")
        self.a_max.setValue(float(obj.AMax))
        self.a_limits_row, _ = ui_helpers.make_pair_row(self.a_min, "Max:", self.a_max)
        self.tilt_limits_lbl = QtWidgets.QLabel("A-Axis Limits (Min):")
        self.adv_form.addRow(self.tilt_limits_lbl, self.a_limits_row)

        self.step_in = QtWidgets.QSpinBox()
        self.step_in.setRange(2, 10000)
        self.step_in.setValue(int(obj.Steps))
        self.step_in.setToolTip("Sampling density along curved walls.")

        self.lin_tol = QtWidgets.QDoubleSpinBox()
        self.lin_tol.setRange(0.001, 1.0)
        self.lin_tol.setDecimals(3)
        self.lin_tol.setSuffix(" mm")
        self.lin_tol.setValue(float(getattr(obj, "LinearizeTol", 0.01)))
        self.lin_tol.setToolTip("Max part-space midpoint error for non-TCP curved-move subdivision.")
        self.samples_tol_row, _ = ui_helpers.make_pair_row(self.step_in, "Tol:", self.lin_tol)
        self.adv_form.addRow("Curved Samples:", self.samples_tol_row)

        adv_layout.addLayout(self.adv_form)
        adv_layout.addStretch(1)
        tabs.addTab(tab_adv, "Machine & Safety")

        self.status_lbl = QtWidgets.QLabel("")
        self.status_lbl.setStyleSheet("QLabel { color: #38bdf8; font-size: 11px; }")
        self.status_lbl.setVisible(False)
        layout.addWidget(self.status_lbl)

        btns = QtWidgets.QDialogButtonBox(
            QtWidgets.QDialogButtonBox.Ok
            | QtWidgets.QDialogButtonBox.Apply
            | QtWidgets.QDialogButtonBox.Cancel
        )
        btns.accepted.connect(self.save)
        btns.rejected.connect(self.reject)
        apply_btn = btns.button(QtWidgets.QDialogButtonBox.Apply)
        if apply_btn is not None:
            apply_btn.clicked.connect(self.apply_changes)
        layout.addWidget(btns)

        self.pass_mode_cb.currentIndexChanged.connect(self._sync_mode_widgets)
        self.auto_stock_cb.toggled.connect(self._sync_mode_widgets)
        self.machine_mode_cb.currentIndexChanged.connect(self._sync_mode_widgets)
        self.rtcp_cb.toggled.connect(self._sync_mode_widgets)
        if self.face_picker.facesChanged is not None:
            self.face_picker.facesChanged.connect(self._update_title)
        self._update_title(self.face_picker.face_count())
        self._sync_mode_widgets()
        self.adjustSize()

    def _update_title(self, face_cnt):
        lbl = getattr(self.obj, "Label", "Swarf5Axis") if ui_helpers.is_obj_alive(self.obj) else "Swarf5Axis"
        self.setWindowTitle(
            f"My 5-Axis CAM — Swarf: {lbl} ({face_cnt} face{'s' if face_cnt != 1 else ''})"
        )

    def _sync_mode_widgets(self):
        mode = self.pass_mode_cb.currentData() or "SingleFinish"
        is_radial = (mode == "RadialPeel")
        is_axial = (mode == "AxialStepdown")
        auto_st = self.auto_stock_cb.isChecked()
        ui_helpers.set_form_row_visible(self.cut_form, self.step_size, is_radial or is_axial)
        self.step_size_lbl.setText("Axial Stepdown (DOC):" if is_axial else "Radial Stepover (WOC):")
        ui_helpers.set_form_row_visible(self.cut_form, self.auto_stock_cb, is_radial)
        ui_helpers.set_form_row_visible(self.cut_form, self.auto_stock_warn_lbl, is_radial and auto_st)
        ui_helpers.set_form_row_visible(self.cut_form, self.rad_stock, is_radial and (not auto_st))
        ui_helpers.set_form_row_visible(self.cut_form, self.fin_allow, is_radial)
        m_mode = self.machine_mode_cb.currentData() or "5Axis_AC"
        is_5ax = kinematics.is_5axis_mode(m_mode)
        ui_helpers.set_form_row_visible(self.adv_form, self.a_limits_row, is_5ax)
        self.tilt_limits_lbl.setText(f"{kinematics.get_tilt_limit_label(m_mode)} Limits (Min):")
        rtcp_on = self.rtcp_cb.isChecked()
        self.p_in.setEnabled(not rtcp_on)
        self.lin_tol.setEnabled(not rtcp_on)

    def apply_changes(self):
        if not ui_helpers.is_obj_alive(self.obj):
            self.close()
            return False
        tc = self.tc_cb.currentData()
        if tc is not None and hasattr(self.obj, "ToolController"):
            self.obj.ToolController = tc
        self.obj.BaseFaces = self.face_picker.get_link_sub_list()
        self.obj.PassMode = self.pass_mode_cb.currentData() or "SingleFinish"
        self.obj.CutMode = self.cut_mode_cb.currentData() or "Climb"
        self.obj.StepSize = self.step_size.value()
        self.obj.AutoStockDistance = self.auto_stock_cb.isChecked()
        self.obj.RadialStock = self.rad_stock.value()
        self.obj.FinishAllowance = self.fin_allow.value()
        self.obj.LeadExtension = self.lead_ext.value()
        self.obj.PlanarFastPath = self.planar_cb.isChecked()
        self.obj.SwapUV = self.swap_cb.isChecked()
        self.obj.FlipRails = self.flip_r.isChecked()
        self.obj.InvertOffset = self.inv_cb.isChecked()
        self.obj.AvoidAdjacentGouge = self.avoid_adj_cb.isChecked()
        self.obj.ChainTangentFaces = self.chain_cb.isChecked()
        self.obj.MachineMode = self.machine_mode_cb.currentData() or "5Axis_AC"
        self.obj.UseRTCP = self.rtcp_cb.isChecked()
        self.obj.PivotLength = self.p_in.value()
        self.obj.AMin = self.a_min.value()
        self.obj.AMax = self.a_max.value()
        self.obj.Steps = self.step_in.value()
        self.obj.ClearanceHeight = self.clear_in.value()
        self.obj.LinearizeTol = self.lin_tol.value()
        self.obj.UseInverseTime = self.g93_cb.isChecked()
        self.obj.ReturnRotaryToZero = self.ret_zero_cb.isChecked()
        self.obj.Proxy.execute(self.obj)
        self.obj.Document.recompute()
        self._applied = True
        n_cmds = len(self.obj.Path.Commands) if getattr(self.obj, "Path", None) else 0
        self.status_lbl.setText(
            f"Applied: {self.face_picker.face_count()} face(s), {n_cmds} path command(s)."
        )
        self.status_lbl.setVisible(True)
        return True

    def save(self):
        if self.apply_changes():
            self._committed = True
            self.accept()

    def _rollback_if_needed(self):
        if (not self._committed) and self._applied and ui_helpers.is_obj_alive(self.obj):
            ui_helpers.restore_obj_props(self.obj, self._snapshot)
            try:
                self.obj.Proxy.execute(self.obj)
                self.obj.Document.recompute()
            except Exception:
                pass
            self._applied = False

    def reject(self):
        self._rollback_if_needed()
        super().reject()

    def closeEvent(self, event):
        self._rollback_if_needed()
        super().closeEvent(event)


def open_swarf_dialog(obj):
    return ui_helpers.open_non_modal_dialog("swarf", obj, SwarfDialog)


def run_swarf_milling(sel, job):
    """Create a Swarf5Axis operation on all selected faces and open its settings dialog."""
    doc = App.ActiveDocument
    face_links = []
    for s in sel:
        subs = [name for name in s.SubElementNames if name.startswith("Face")]
        if not subs and s.SubElementNames:
            subs = list(s.SubElementNames)
        if subs:
            face_links.append((s.Object, subs))

    if not face_links:
        App.Console.PrintError("[My5AxisCAM] Please select one or more faces for Swarf milling.\n")
        return None

    obj = doc.addObject("Path::FeaturePython", "Swarf5Axis")
    SwarfObject(obj)
    if App.GuiUp:
        SwarfViewProvider(obj.ViewObject)

    obj.BaseFaces = face_links

    if job and hasattr(job, "Operations"):
        job.Operations.addObject(obj)
        if hasattr(job, "Tools") and job.Tools.Group:
            obj.ToolController = job.Tools.Group[0]
        stock_bbox = cam_common.get_stock_bbox_tuple(job)
        if stock_bbox is not None:
            stock_safe = round(stock_bbox[5] + 5.0, 2)
            if stock_safe > float(obj.SafeHeight):
                obj.SafeHeight = stock_safe
            swing_z = cam_common.compute_stock_swing_clearance(
                cam_common.get_stock_corners(job), pivot_len=0.0, margin=5.0, min_clearance=stock_safe + 10.0
            )
            stock_clear = round(swing_z, 2)
            if stock_clear > float(obj.ClearanceHeight):
                obj.ClearanceHeight = stock_clear

    doc.recompute()
    if App.GuiUp:
        open_swarf_dialog(obj)
    total_faces = sum(len(subs) for _, subs in face_links)
    App.Console.PrintMessage(f"[My5AxisCAM] Swarf 5-Axis operation created ({total_faces} face(s)).\n")
    return obj
