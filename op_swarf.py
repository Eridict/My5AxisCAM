# -*- coding: utf-8 -*-
"""Multi-Face 4/5-Axis Swarf Milling Operation (v2.6.1: 5-Axis A/C & 4-Axis X/Y, Chain-First Multi-Pass, Adjacent-Face Gouge Guard, Ruled-Surface Guard, Non-TCP Linearization, Planar Fast-Path & G93)."""

import math
import numpy as np
import FreeCAD as App
import FreeCADGui as Gui
import Part
import Path

try:
    from PySide6 import QtCore, QtWidgets
except ImportError:
    from PySide import QtCore, QtWidgets

import cam_common
import kinematics
import ui_helpers


def _get_tool_radius(obj):
    tc = getattr(obj, "ToolController", None)
    if tc and hasattr(tc, "Tool") and tc.Tool and hasattr(tc.Tool, "Diameter"):
        try:
            return float(tc.Tool.Diameter.Value) / 2.0
        except AttributeError:
            return float(tc.Tool.Diameter) / 2.0
    return 3.175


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


# =============================================================================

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


def _build_depth_fractions(wall_height, axial_stepdown):
    """Build top-to-bottom depth fractions in (0, 1] for axial stepdowns."""
    h = max(0.0, float(wall_height))
    doc = max(0.0, float(axial_stepdown))
    if doc <= 1e-4 or h <= doc + 1e-4:
        return [1.0]
    n_depths = max(1, int(math.ceil(h / doc)))
    return [m / float(n_depths) for m in range(1, n_depths + 1)]


def _build_mode_schedule(obj, wall_height, auto_stock_dist):
    """Build [(depth_frac, extra_radial, is_finish_pass), ...] for the active PassMode."""
    pass_mode = str(getattr(obj, "PassMode", "SingleFinish"))
    step_size = max(0.05, float(getattr(obj, "StepSize", 1.0)))

    if pass_mode == "RadialPeel":
        use_auto = bool(getattr(obj, "AutoStockDistance", True))
        if use_auto and auto_stock_dist > 1e-3:
            stock = auto_stock_dist
        else:
            stock = max(0.0, float(getattr(obj, "RadialStock", 3.0)))
        fin = max(0.0, float(getattr(obj, "FinishAllowance", 0.0)))
        r_offsets = _build_radial_offsets(stock, step_size, fin)
        return [
            (1.0, r_off, (i == len(r_offsets) - 1) and (abs(r_off) <= 1e-4))
            for i, r_off in enumerate(r_offsets)
        ]

    if pass_mode == "AxialStepdown":
        d_fracs = _build_depth_fractions(wall_height, step_size)
        return [(d_f, 0.0, (i == len(d_fracs) - 1)) for i, d_f in enumerate(d_fracs)]

    return [(1.0, 0.0, True)]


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


def _is_true_planar_surface(face):
    """Return True ONLY if face's underlying geometry is genuinely planar (not a cylinder/cone/fillet)."""
    surf = getattr(face, "Surface", None)
    plane_cls = getattr(Part, "Plane", None)
    if plane_cls is not None and surf is not None:
        if isinstance(surf, plane_cls):
            return True
        for curved_name in (
            "Cylinder",
            "Cone",
            "Sphere",
            "Toroid",
            "SurfaceOfRevolution",
            "SurfaceOfExtrusion",
        ):
            curved_cls = getattr(Part, curved_name, None)
            if curved_cls is not None and isinstance(surf, curved_cls):
                return False

    if hasattr(face, "findPlane"):
        try:
            if face.findPlane(1e-3) is None:
                return False
        except Exception:
            pass

    return True


def _extract_planar_face_model(parent_obj, face, obj, stock_corners):
    """Extract canonical Climb base geometry for a genuine flat wall, or return None."""
    if not _is_true_planar_surface(face):
        return None

    pts = []
    wire = getattr(face, "OuterWire", None)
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

    # Verify interior surface points lie on the fitted plane
    try:
        u_min, u_max, v_min, v_max = face.ParameterRange
        p_ref = pts[0]
        for fu, fv in ((0.5, 0.5), (0.5, 0.0), (0.5, 1.0), (0.0, 0.5), (1.0, 0.5)):
            p_chk = face.valueAt(u_min + (u_max - u_min) * fu, v_min + (v_max - v_min) * fv)
            if abs((p_chk - p_ref).dot(n_fit)) > 0.02:
                return None
    except Exception:
        pass

    u_min, u_max, v_min, v_max = face.ParameterRange
    try:
        n_face = App.Vector(face.normalAt(0.5 * (u_min + u_max), 0.5 * (v_min + v_max)))
        n_face.normalize()
        if n_fit.dot(n_face) < 0.0:
            n_fit = n_fit * -1.0
    except Exception:
        pass

    if abs(n_fit.z) > 0.999:
        return None

    outward_sign = (
        cam_common.auto_outward_sign(parent_obj, face, n_unit=n_fit)
        if bool(getattr(obj, "AutoOutwardNormal", True))
        else 1.0
    )
    direction = -1.0 if (bool(obj.InvertOffset) ^ (outward_sign < 0.0)) else 1.0
    n_out = App.Vector(n_fit) * direction
    n_out.normalize()

    world_z = App.Vector(0.0, 0.0, 1.0)
    v_up = world_z - (n_out * world_z.dot(n_out))
    if v_up.Length < 1e-4:
        return None
    v_tool = App.Vector(v_up)
    v_tool.normalize()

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

    bot_slice = _slice_planar_polygon(pts, v_tool, h_climb, s_min, tol=0.05)
    if bot_slice is None:
        return None

    p_bot0, p_bot1 = bot_slice
    p_top0 = p_bot0 + (v_tool * wall_h)
    p_top1 = p_bot1 + (v_tool * wall_h)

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
        "face": face,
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


def _extract_face_model(parent_obj, face, obj, stock_corners):
    """Extract canonical Climb base geometry [(p_bot, p_top, v_unit, n_out), ...] for any face."""
    if bool(getattr(obj, "PlanarFastPath", True)):
        pm = _extract_planar_face_model(parent_obj, face, obj, stock_corners)
        if pm is not None:
            return pm

    u_min, u_max, v_min, v_max = face.ParameterRange
    steps = max(int(obj.Steps), 2)

    def get_mid_dev(p1, p2, p3):
        return (p2 - ((p1 + p3) * 0.5)).Length

    dev_u = get_mid_dev(
        face.valueAt(u_min, v_min),
        face.valueAt((u_min + u_max) / 2.0, v_min),
        face.valueAt(u_max, v_min),
    )
    dev_v = get_mid_dev(
        face.valueAt(u_min, v_min),
        face.valueAt(u_min, (v_min + v_max) / 2.0),
        face.valueAt(u_min, v_max),
    )

    if max(dev_u, dev_v) < 1e-3:
        dz_u = abs(face.valueAt(u_max, v_min).z - face.valueAt(u_min, v_min).z)
        dz_v = abs(face.valueAt(u_min, v_max).z - face.valueAt(u_min, v_min).z)
        use_u_as_path = dz_u <= dz_v
    else:
        use_u_as_path = dev_u >= dev_v

    if obj.SwapUV:
        use_u_as_path = not use_u_as_path

    ruled_dev = _check_ruled_deviation(face, use_u_as_path)

    len_rail1, len_rail2 = 0.0, 0.0
    sum_z1, sum_z2 = 0.0, 0.0
    p_last1, p_last2 = None, None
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
        if k > 0:
            len_rail1 += p1.sub(p_last1).Length
            len_rail2 += p2.sub(p_last2).Length
        p_last1, p_last2 = p1, p2

    avg_z1, avg_z2 = sum_z1 / 6.0, sum_z2 / 6.0
    if abs(avg_z1 - avg_z2) > 1e-3:
        initial_flip = avg_z1 > avg_z2
    else:
        initial_flip = len_rail1 > len_rail2
    use_flip = initial_flip ^ bool(obj.FlipRails)

    outward_sign = (
        cam_common.auto_outward_sign(parent_obj, face)
        if bool(getattr(obj, "AutoOutwardNormal", True))
        else 1.0
    )
    direction = -1.0 if (bool(obj.InvertOffset) ^ (outward_sign < 0.0)) else 1.0

    def _clip_ruling_to_trimmed_face(eval_fn, r_min, r_max):
        """Clip [r_min, r_max] to the actual trimmed face boundary via isInside + binary search."""
        if not hasattr(face, "isInside"):
            return r_min, r_max, True
        try:
            p0 = eval_fn(r_min)
            p1 = eval_fn(r_max)
            in0 = face.isInside(p0, 0.02, True)
            in1 = face.isInside(p1, 0.02, True)
            if in0 and in1:
                return r_min, r_max, True

            n_probe = 16
            r_vals = [r_min + (r_max - r_min) * (k / float(n_probe)) for k in range(n_probe + 1)]
            in_flags = [in0] + [face.isInside(eval_fn(rv), 0.02, True) for rv in r_vals[1:-1]] + [in1]
            inside_idx = [k for k, ok in enumerate(in_flags) if ok]
            if not inside_idx:
                return r_min, r_max, False

            k_lo = inside_idx[0]
            k_hi = inside_idx[-1]

            if k_lo == 0:
                a_out = r_min
            else:
                lo_out, hi_in = r_vals[k_lo - 1], r_vals[k_lo]
                for _ in range(9):
                    mid = 0.5 * (lo_out + hi_in)
                    if face.isInside(eval_fn(mid), 0.01, True):
                        hi_in = mid
                    else:
                        lo_out = mid
                a_out = hi_in

            if k_hi == n_probe:
                b_out = r_max
            else:
                lo_in, hi_out = r_vals[k_hi], r_vals[k_hi + 1]
                for _ in range(9):
                    mid = 0.5 * (lo_in + hi_out)
                    if face.isInside(eval_fn(mid), 0.01, True):
                        lo_in = mid
                    else:
                        hi_out = mid
                b_out = lo_in

            return a_out, b_out, (b_out - a_out) > 1e-6 * max(1.0, abs(r_max - r_min))
        except Exception:
            return r_min, r_max, True

    raw_samples = []
    max_wall_h = 0.0
    for i in range(steps + 1):
        t = i / float(steps)
        if use_u_as_path:
            u = u_min + (u_max - u_min) * t
            va, vb, valid = _clip_ruling_to_trimmed_face(
                lambda rv, uu=u: face.valueAt(uu, rv), v_min, v_max
            )
            if not valid:
                continue
            pa, pb = face.valueAt(u, va), face.valueAt(u, vb)
            n_raw = face.normalAt(u, 0.5 * (va + vb))
        else:
            v = v_min + (v_max - v_min) * t
            ua, ub, valid = _clip_ruling_to_trimmed_face(
                lambda ru, vv=v: face.valueAt(ru, vv), u_min, u_max
            )
            if not valid:
                continue
            pa, pb = face.valueAt(ua, v), face.valueAt(ub, v)
            n_raw = face.normalAt(0.5 * (ua + ub), v)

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
        "face": face,
        "wall_h": max_wall_h,
        "auto_stock": auto_stock,
        "ruled_dev": ruled_dev,
        "samples": raw_samples,
    }


# =============================================================================
# TANGENT CHAIN BUILDER & CHAIN-DERIVED MULTI-PASS GENERATOR
# =============================================================================

def _build_tangent_chains(face_models, tool_rad, chain_enabled=True, gap_tol=0.25, ang_tol_deg=3.0):
    """Group face models into ordered open tangent chains and closed tangent loops.

    Works identically regardless of CW, CCW, or random user selection order.
    """
    n = len(face_models)
    if n == 0:
        return []

    cos_tol = math.cos(math.radians(ang_tol_deg))

    def _is_self_closed(fm):
        s0, s1 = fm["samples"][0], fm["samples"][-1]
        p0 = s0[0] + (s0[3] * tool_rad)
        p1 = s1[0] + (s1[3] * tool_rad)
        return (p1 - p0).Length <= gap_tol and s0[2].dot(s1[2]) >= cos_tol and s0[3].dot(s1[3]) >= cos_tol

    if not chain_enabled or n == 1:
        return [{"faces": [fm], "is_closed": _is_self_closed(fm)} for fm in face_models]

    # Offset start/end points in canonical Climb order
    ends = []
    for fm in face_models:
        s0, s1 = fm["samples"][0], fm["samples"][-1]
        p0 = s0[0] + (s0[3] * tool_rad)
        p1 = s1[0] + (s1[3] * tool_rad)
        ends.append((p0, s0[2], s0[3], p1, s1[2], s1[3]))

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
            if d <= best_d and v_end_i.dot(v_start_j) >= cos_tol and n_end_i.dot(n_start_j) >= cos_tol:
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


def _tangent_unit(p_from, p_to, n_out):
    t = p_to - p_from
    t = t - (n_out * t.dot(n_out))
    if t.Length > 1e-6:
        t.normalize()
        return t
    return None


def _compute_concave_pull(p_a, p_b, p_c, n_out, lead_ext, tool_rad):
    """Return radial clearance pull-off along n_out if curve bends toward n_out (concave)."""
    d2 = (p_c - p_b) - (p_b - p_a)
    if d2.dot(n_out) > 1e-4:
        return min(lead_ext * 0.5, tool_rad)
    return 0.0


def _blend_chained_seam_rulings(segs, is_closed=False, blend_win_mm=2.5, max_ruling_diff_deg=4.0):
    """Smooth tiny ruling-skew discontinuities across G1-tangent curved seams (eliminates C-axis twitches).

    Every blended tool axis is re-projected strictly orthogonal to the local face normal n_out
    (v . n_out == 0) so the cutter flank remains tangent to the wall with zero gouging.
    """
    n_segs = len(segs)
    if n_segs < 2:
        return

    cos_n_lim = math.cos(math.radians(3.5))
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

        pa_end, va_end, na_end = pts_a[-1]
        pb_start, vb_start, nb_start = pts_b[0]
        if (pb_start - pa_end).Length > 0.35:
            continue
        if na_end.dot(nb_start) < cos_n_lim:
            continue

        dot_v = va_end.dot(vb_start)
        if dot_v < cos_v_min or dot_v > cos_v_max:
            continue

        v_mid = kinematics.slerp_unit_vec(va_end, vb_start, 0.5)

        # Blend tail of seg A backward over blend_win_mm
        s_acc = 0.0
        for k in range(len(pts_a) - 1, -1, -1):
            if k < len(pts_a) - 1:
                s_acc += (pts_a[k + 1][0] - pts_a[k][0]).Length
            if s_acc > blend_win_mm:
                break
            w = (1.0 - s_acc / blend_win_mm) ** 2
            pk, vk, nk = pts_a[k]
            v_bl = kinematics.slerp_unit_vec(vk, v_mid, w)
            pts_a[k] = (pk, _proj_tangent(v_bl, nk), nk)

        # Blend head of seg B forward over blend_win_mm
        s_acc = 0.0
        for k in range(len(pts_b)):
            if k > 0:
                s_acc += (pts_b[k][0] - pts_b[k - 1][0]).Length
            if s_acc > blend_win_mm:
                break
            w = (1.0 - s_acc / blend_win_mm) ** 2
            pk, vk, nk = pts_b[k]
            v_bl = kinematics.slerp_unit_vec(vk, v_mid, w)
            pts_b[k] = (pk, _proj_tangent(v_bl, nk), nk)


def _build_chain_lap_segments(
    chain,
    d_frac,
    prev_d_frac,
    want_climb,
    pass_mode,
    step_size,
    lead_ext,
    tool_rad,
):
    """Build ordered cutting segments for one lap around a tangent chain.

    Returns list of segments: [{"is_planar": bool, "pts": [(p_lvl, v_unit, n_out), ...]}, ...]
    Every segment connects seamlessly to the next (zero internal retracts within a lap),
    with smooth ramped lead-in on AxialStepdown and radial/tangent lead-in/out on all modes.
    """
    faces = chain["faces"]
    is_closed = chain["is_closed"]
    ordered_faces = list(faces) if want_climb else list(reversed(faces))
    rev = not want_climb
    is_single_planar = (len(ordered_faces) == 1 and ordered_faces[0]["is_planar"])

    # Step 1: Build raw segments of (p_bot, p_top, v_unit, n_out) in active travel direction
    raw_segs = []
    for fm in ordered_faces:
        if fm["is_planar"] and is_single_planar and pass_mode == "AxialStepdown":
            # Single isolated flat trapezoid: slice actual polygon at d_frac
            s_cut = fm["s_max"] - d_frac * fm["wall_h"]
            seg_pts = _slice_planar_polygon(fm["pts"], fm["v_tool"], fm["h_climb"], s_cut, tol=0.05)
            if seg_pts is not None:
                p0, p1 = (seg_pts[1], seg_pts[0]) if rev else (seg_pts[0], seg_pts[1])
                v_t, n_o = fm["v_tool"], fm["n_out"]
                # Top-of-wall reference directly above p0, p1 along v_tool
                h_above = fm["s_max"] - p0.dot(v_t)
                p0_top = p0 + (v_t * h_above)
                p1_top = p1 + (v_t * h_above)
                raw_segs.append(
                    {
                        "is_planar": True,
                        "is_pre_sliced": True,
                        "pts": [(p0, p0_top, v_t, n_o), (p1, p1_top, v_t, n_o)],
                    }
                )
                continue

        samps = list(fm["samples"])
        if rev:
            samps.reverse()
        raw_segs.append({"is_planar": fm["is_planar"], "is_pre_sliced": False, "pts": samps})

    def _eval_lvl(p_bot, p_top, frac, pre_sliced=False):
        if pre_sliced:
            # p_bot is already at d_frac; p_top is at top of wall (0.0)
            if d_frac > 1e-6:
                ratio = max(0.0, min(1.0, frac / d_frac))
                return p_top + ((p_bot - p_top) * ratio)
            return p_bot
        return p_top + ((p_bot - p_top) * frac)

    # Step 2: Build AxialStepdown with smooth ramped entry (no vertical plunge into stock)
    if pass_mode == "AxialStepdown" and is_closed:
        # Compute total loop length along the level at d_frac
        total_len = 0.0
        for rs in raw_segs:
            pts = rs["pts"]
            ps = [_eval_lvl(p[0], p[1], d_frac, rs["is_pre_sliced"]) for p in pts]
            total_len += sum((ps[k + 1] - ps[k]).Length for k in range(len(ps) - 1))

        ramp_len = min(max(lead_ext * 3.0, step_size * 2.5, 6.0), total_len * 0.45)
        if ramp_len < 0.5:
            ramp_len = min(total_len * 0.25, 2.0)

        def _interp_station(st0, st1, u):
            pb = st0[0] + ((st1[0] - st0[0]) * u)
            pt = st0[1] + ((st1[1] - st0[1]) * u)
            v = st0[2] + ((st1[2] - st0[2]) * u)
            v.normalize()
            n = st0[3] + ((st1[3] - st0[3]) * u)
            n.normalize()
            return (pb, pt, v, n)

        # Build ramped lap + full-depth overlap of the first ramp_len so ramp zone is cleaned flat
        out_segs = []
        s_acc = 0.0
        for rs in raw_segs:
            pts = rs["pts"]
            pre = rs["is_pre_sliced"]
            cur_pts = []
            for k in range(len(pts)):
                st = pts[k]
                if k == 0:
                    frac = prev_d_frac + (d_frac - prev_d_frac) * min(1.0, s_acc / max(ramp_len, 1e-6))
                    cur_pts.append((_eval_lvl(st[0], st[1], frac, pre), st[2], st[3]))
                else:
                    st_prev = pts[k - 1]
                    p_a = _eval_lvl(st_prev[0], st_prev[1], d_frac, pre)
                    p_b = _eval_lvl(st[0], st[1], d_frac, pre)
                    ds = (p_b - p_a).Length
                    s_next = s_acc + ds
                    # If ramp finishes strictly inside this sub-segment, insert exact split point
                    if s_acc < ramp_len < s_next and ds > 1e-5:
                        u_split = (ramp_len - s_acc) / ds
                        st_mid = _interp_station(st_prev, st, u_split)
                        cur_pts.append((_eval_lvl(st_mid[0], st_mid[1], d_frac, pre), st_mid[2], st_mid[3]))
                    frac = prev_d_frac + (d_frac - prev_d_frac) * min(1.0, s_next / max(ramp_len, 1e-6))
                    cur_pts.append((_eval_lvl(st[0], st[1], frac, pre), st[2], st[3]))
                    s_acc = s_next
            out_segs.append({"is_planar": rs["is_planar"], "pts": cur_pts})

        # Append full-depth overlap across the first ramp_len
        s_ov = 0.0
        for rs in raw_segs:
            if s_ov >= ramp_len - 1e-4:
                break
            pts = rs["pts"]
            pre = rs["is_pre_sliced"]
            ov_pts = [(_eval_lvl(pts[0][0], pts[0][1], d_frac, pre), pts[0][2], pts[0][3])]
            for k in range(1, len(pts)):
                st_prev = pts[k - 1]
                st = pts[k]
                p_a = _eval_lvl(st_prev[0], st_prev[1], d_frac, pre)
                p_b = _eval_lvl(st[0], st[1], d_frac, pre)
                ds = (p_b - p_a).Length
                if s_ov + ds >= ramp_len - 1e-4 and ds > 1e-5:
                    u_end = min(1.0, (ramp_len - s_ov) / ds)
                    st_end = _interp_station(st_prev, st, u_end)
                    ov_pts.append((_eval_lvl(st_end[0], st_end[1], d_frac, pre), st_end[2], st_end[3]))
                    s_ov = ramp_len
                    break
                ov_pts.append((p_b, st[2], st[3]))
                s_ov += ds
            if len(ov_pts) >= 2:
                out_segs.append({"is_planar": rs["is_planar"], "pts": ov_pts})

        _blend_chained_seam_rulings(out_segs, is_closed=False)
        return out_segs

    # Standard level evaluation for Open Chains (all modes) and Closed Loops (RadialPeel / SingleFinish)
    out_segs = []
    for rs in raw_segs:
        pre = rs["is_pre_sliced"]
        lvl_pts = [(_eval_lvl(st[0], st[1], d_frac, pre), st[2], st[3]) for st in rs["pts"]]
        out_segs.append({"is_planar": rs["is_planar"], "pts": lvl_pts})

    if not out_segs:
        return out_segs

    _blend_chained_seam_rulings(out_segs, is_closed=is_closed)

    # Step 3: Chain-level Lead-In / Lead-Out (applied ONLY at outer start & end of the chain)
    first_seg = out_segs[0]
    last_seg = out_segs[-1]
    p0, v0, n0 = first_seg["pts"][0]
    p1 = first_seg["pts"][1][0]
    t0 = _tangent_unit(p0, p1, n0)

    pn, vn, nn = last_seg["pts"][-1]
    pm = last_seg["pts"][-2][0]
    tn = _tangent_unit(pm, pn, nn)

    if is_closed:
        # Closed loop in RadialPeel / SingleFinish: smooth radial + tangent lead-in & lead-out from outside
        if lead_ext > 1e-4 and t0 is not None and tn is not None:
            p_lead_in = p0 - (t0 * lead_ext) + (n0 * lead_ext)
            p_lead_out = pn + (tn * lead_ext) + (nn * lead_ext)
            out_segs.insert(0, {"is_planar": True, "pts": [(p_lead_in, v0, n0), (p0, v0, n0)]})
            out_segs.append({"is_planar": True, "pts": [(pn, vn, nn), (p_lead_out, vn, nn)]})
    else:
        # Open chain:
        if pass_mode == "AxialStepdown":
            # Smooth ramped lead-in from prev_d_frac down to d_frac across the lead-in approach!
            eff_lead = max(lead_ext, 2.0)
            st0 = raw_segs[0]["pts"][0]
            p0_prev = _eval_lvl(st0[0], st0[1], prev_d_frac, raw_segs[0]["is_pre_sliced"])
            rad_pull = 0.0
            if not first_seg["is_planar"] and len(first_seg["pts"]) >= 3:
                rad_pull = _compute_concave_pull(
                    p0, p1, first_seg["pts"][2][0], n0, eff_lead, tool_rad
                )
            elif lead_ext <= 1e-4:
                # If user set LeadExtension=0, pull slightly outward so ramp never clips wall
                rad_pull = 1.5
            if t0 is not None:
                p_ramp_start = p0_prev - (t0 * eff_lead) + (n0 * rad_pull)
                out_segs.insert(0, {"is_planar": True, "pts": [(p_ramp_start, v0, n0), (p0, v0, n0)]})
            if lead_ext > 1e-4 and tn is not None:
                rad_pull_out = 0.0
                if not last_seg["is_planar"] and len(last_seg["pts"]) >= 3:
                    rad_pull_out = _compute_concave_pull(
                        last_seg["pts"][-3][0], pm, pn, nn, lead_ext, tool_rad
                    )
                p_out = pn + (tn * lead_ext) + (nn * rad_pull_out)
                if last_seg["is_planar"] and rad_pull_out <= 1e-6:
                    last_seg["pts"][-1] = (p_out, vn, nn)
                else:
                    last_seg["pts"].append((p_out, vn, nn))
        elif lead_ext > 1e-4:
            # RadialPeel / SingleFinish open chain: tangent lead-in on Face 1 and lead-out on Last Face
            if t0 is not None:
                rad_pull_in = 0.0
                if not first_seg["is_planar"] and len(first_seg["pts"]) >= 3:
                    rad_pull_in = _compute_concave_pull(
                        p0, p1, first_seg["pts"][2][0], n0, lead_ext, tool_rad
                    )
                p_in = p0 - (t0 * lead_ext) + (n0 * rad_pull_in)
                if first_seg["is_planar"] and rad_pull_in <= 1e-6:
                    first_seg["pts"][0] = (p_in, v0, n0)
                else:
                    first_seg["pts"].insert(0, (p_in, v0, n0))
            if tn is not None:
                rad_pull_out = 0.0
                if not last_seg["is_planar"] and len(last_seg["pts"]) >= 3:
                    rad_pull_out = _compute_concave_pull(
                        last_seg["pts"][-3][0], pm, pn, nn, lead_ext, tool_rad
                    )
                p_out = pn + (tn * lead_ext) + (nn * rad_pull_out)
                if last_seg["is_planar"] and rad_pull_out <= 1e-6:
                    last_seg["pts"][-1] = (p_out, vn, nn)
                else:
                    last_seg["pts"].append((p_out, vn, nn))

    return out_segs


# =============================================================================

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
    # Tighter inner radius for side/flank collision warnings so shared tangent fillet edges
    # and tessellation chords never trigger false flank alarms while real crashes still alert.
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

    # 3D AABB pre-filter around cutter cylinder from t = -tool_rad to t = h_check
    p_lo = p0 - vz * float(tool_rad)
    p_hi = p0 + vz * h_check
    pad = float(tool_rad) + 0.25
    qmin = np.minimum(p_lo, p_hi) - pad
    qmax = np.maximum(p_lo, p_hi) + pad

    bmin = tri_data["bmin"]
    bmax = tri_data["bmax"]
    mask = (
        (bmax[:, 0] >= qmin[0]) & (bmin[:, 0] <= qmax[0])
        & (bmax[:, 1] >= qmin[1]) & (bmin[:, 1] <= qmax[1])
        & (bmax[:, 2] >= qmin[2]) & (bmin[:, 2] <= qmax[2])
    )
    if not np.any(mask):
        return 0.0, False

    ta = tri_data["a"][mask] - p0[None, :]
    tb = tri_data["b"][mask] - p0[None, :]
    tc = tri_data["c"][mask] - p0[None, :]

    # Compute triangle unit normals to separate floor/hub faces from vertical walls/blade edges
    e1 = tb - ta
    e2 = tc - ta
    tri_n = np.cross(e1, e2)
    tri_n_len = np.linalg.norm(tri_n, axis=1)
    valid_n = tri_n_len > 1e-8
    if not np.any(valid_n):
        return 0.0, False

    ta = ta[valid_n]
    tb = tb[valid_n]
    tc = tc[valid_n]
    tri_n = tri_n[valid_n] / tri_n_len[valid_n, None]
    cos_floor = np.abs(tri_n @ vz)

    # Orthonormal basis (vx, vy, vz)
    ref = np.array([1.0, 0.0, 0.0], dtype=np.float32) if abs(float(vz[0])) < 0.9 else np.array([0.0, 1.0, 0.0], dtype=np.float32)
    vx = np.cross(vz, ref)
    vx = vx / float(np.linalg.norm(vx))
    vy = np.cross(vz, vx)

    # Local coordinates (x, y, t) for each vertex of candidate triangles
    ax, ay, at = ta @ vx, ta @ vy, ta @ vz
    bx, by, bt = tb @ vx, tb @ vy, tb @ vz
    cx, cy, ct = tc @ vx, tc @ vy, tc @ vz

    # Discard triangles completely below floor_tol or completely above h_check
    t_tri_max = np.maximum(np.maximum(at, bt), ct)
    t_tri_min = np.minimum(np.minimum(at, bt), ct)
    keep = (t_tri_max > float(floor_tol)) & (t_tri_min < h_check)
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

        # Fast 2D AABB reject against [-r_eff, +r_eff]^2
        if max(x0, x1, x2) < -r_eff or min(x0, x1, x2) > r_eff:
            continue
        if max(y0, y1, y2) < -r_eff or min(y0, y1, y2) > r_eff:
            continue

        # Collect all candidate (t) values where this triangle intersects the disc x^2 + y^2 <= r_eff^2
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
            # Only flag a flank/body collision if the triangle actually intrudes inside the
            # tighter inner cylinder (r_side), ignoring shared tangent fillet edges at r == tool_rad.
            intrudes_side = False
            if (x0 * x0 + y0 * y0) <= r2_side and float(floor_tol) < t0 < h_check:
                intrudes_side = True
            elif (x1 * x1 + y1 * y1) <= r2_side and float(floor_tol) < t1 < h_check:
                intrudes_side = True
            elif (x2 * x2 + y2 * y2) <= r2_side and float(floor_tol) < t2 < h_check:
                intrudes_side = True
            else:
                # Check edge intersections with inner disc r_side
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

# SWARF PATH OBJECT, VIEWPROVIDER & SETTINGS DIALOG
# =============================================================================

class SwarfObject:
    def __init__(self, obj):
        obj.Proxy = self
        self.init_props(obj)

    def init_props(self, obj):
        props = [
            ("App::PropertyBool", "Active", "Path", "Enable or disable this operation", True),
            ("App::PropertyFloat", "PivotLength", "CAM", "Tool-tip to rotary pivot length (mm)", 0.0),
            ("App::PropertyInteger", "Steps", "CAM", "Number of interpolation steps per curved face", 100),
            ("App::PropertyBool", "PlanarFastPath", "CAM", "Cut flat slanted walls as a single straight X/Y move at fixed A/C (G94)", True),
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
            ("App::PropertyBool", "AutoStockDistance", "MultiPass", "Auto-detect radial stock thickness from Job.Stock bounding box in RadialPeel mode", True),
            ("App::PropertyFloat", "RadialStock", "MultiPass", "Manual radial stock thickness when AutoStockDistance is off (mm)", 3.0),
            ("App::PropertyFloat", "FinishAllowance", "MultiPass", "Optional thin finish pass stock allowance in RadialPeel mode (mm)", 0.0),
            ("App::PropertyFloat", "LeadExtension", "MultiPass", "Lead-in/lead-out extension (applied at chain start/end or radial loop entry) (mm)", 2.0),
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
                "SingleFinish (1 pass), RadialPeel (side-milling inward from stock), or AxialStepdown (ramped top-to-bottom)",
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

        if not hasattr(obj, "MachineMode"):
            obj.addProperty(
                "App::PropertyEnumeration",
                "MachineMode",
                "CAM",
                "Machine rotary configuration: 5Axis_AC (A+C), 4Axis_A_X (A around X), or 4Axis_B_Y (B around Y)",
            )
            obj.MachineMode = ["5Axis_AC", "4Axis_A_X", "4Axis_B_Y"]
            obj.MachineMode = "5Axis_AC"

    def onDocumentRestored(self, obj):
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

        use_g93_global = bool(getattr(obj, "UseInverseTime", False))
        lin_nontcp = bool(getattr(obj, "LinearizeNonTCP", True))
        lin_tol = max(0.001, float(getattr(obj, "LinearizeTol", 0.01)))
        chain_tangent = bool(getattr(obj, "ChainTangentFaces", True))
        pass_mode = str(getattr(obj, "PassMode", "SingleFinish"))
        cut_mode = str(getattr(obj, "CutMode", "Climb"))
        step_size = max(0.05, float(getattr(obj, "StepSize", 1.0)))
        lead_ext = max(0.0, float(getattr(obj, "LeadExtension", 2.0)))
        pivot_len = float(obj.PivotLength)
        a_min, a_max = float(obj.AMin), float(obj.AMax)
        start_c = float(obj.StartC)
        machine_mode = str(getattr(obj, "MachineMode", "5Axis_AC"))

        parent_job = cam_common.find_parent_job(obj)
        stock_corners = cam_common.get_stock_corners(parent_job, as_vectors=True)
        avoid_adj = bool(getattr(obj, "AvoidAdjacentGouge", True))
        obstacle_tris = (
            cam_common.build_obstacle_triangles(targets, job=parent_job, deflection=0.1, include_normals=False)
            if avoid_adj
            else None
        )

        # 1. Extract canonical Climb base geometry for each face
        face_models = []
        max_pose_z = -1e9
        planar_face_count = 0

        for parent_obj, sname, face in targets:
            fm = _extract_face_model(parent_obj, face, obj, stock_corners)
            if fm and fm["samples"]:
                face_models.append(fm)
                if fm["is_planar"]:
                    planar_face_count += 1
                elif fm.get("ruled_dev", 0.0) > 0.05:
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

        # 2. Group into ordered tangent chains (works CW, CCW, or random selection order)
        chains = _build_tangent_chains(face_models, tool_rad, chain_enabled=chain_tangent)

        # 3. Derive multi-pass laps directly from each finished chain, solving IK per lap
        #    with C-axis reset to StartC at ClearanceHeight between laps (future-proof for C-limited machines).
        solved_laps = []
        total_clamped = 0
        max_off_plane_deg = 0.0
        total_lifted_pts = 0
        max_lift_mm = 0.0
        total_side_hits = 0

        for chain in chains:
            chain_wall_h = max(fm["wall_h"] for fm in chain["faces"])
            chain_auto_stock = max(fm["auto_stock"] for fm in chain["faces"])
            schedule = _build_mode_schedule(obj, chain_wall_h, chain_auto_stock)

            prev_d_frac = 0.0
            for p_idx, (d_frac, r_extra, is_fin) in enumerate(schedule):
                want_climb = _want_climb_for_pass(cut_mode, p_idx, is_fin)
                lap_segs = _build_chain_lap_segments(
                    chain=chain,
                    d_frac=d_frac,
                    prev_d_frac=prev_d_frac,
                    want_climb=want_climb,
                    pass_mode=pass_mode,
                    step_size=step_size,
                    lead_ext=lead_ext,
                    tool_rad=tool_rad,
                )
                prev_d_frac = d_frac
                if not lap_segs:
                    continue

                prev_a_s, prev_b_s, prev_c_s = 0.0, 0.0, start_c
                prev_lap_pose = None
                prev_lap_v = None
                solved_segs = []
                n_out_end = lap_segs[-1]["pts"][-1][2]

                for seg in lap_segs:
                    seg_poses = []
                    prev_v_unit = None
                    # On 2-point planar fast-path segments, check intermediate stations along the span
                    # so a domed/crowned hub under a flat wall is never clipped in the middle.
                    planar_span_lift = 0.0
                    if obstacle_tris is not None and seg["is_planar"] and len(seg["pts"]) == 2:
                        (p_a, v_a, n_a), (p_b, _, _) = seg["pts"]
                        pa_off = p_a + _radial_offset_vector(n_a, tool_rad, r_extra)
                        pb_off = p_b + _radial_offset_vector(n_a, tool_rad, r_extra)
                        span_samples = max(2, min(16, int(math.ceil((pb_off - pa_off).Length / max(tool_rad, 1.0)))))
                        for si in range(span_samples + 1):
                            u_s = si / float(span_samples)
                            p_chk = pa_off + ((pb_off - pa_off) * u_s)
                            l_s, sh_s = _compute_flat_endmill_floor_lift(
                                p_chk, v_a, tool_rad, obstacle_tris, wall_h=chain_wall_h
                            )
                            if l_s > planar_span_lift:
                                planar_span_lift = l_s
                            if sh_s:
                                total_side_hits += 1

                    for p_lvl, v_unit, n_out in seg["pts"]:
                        p_off = p_lvl + _radial_offset_vector(n_out, tool_rad, r_extra)
                        if obstacle_tris is not None:
                            if seg["is_planar"] and len(seg["pts"]) == 2:
                                lift_mm = planar_span_lift
                                side_hit = False
                            else:
                                lift_mm, side_hit = _compute_flat_endmill_floor_lift(
                                    p_off, v_unit, tool_rad, obstacle_tris, wall_h=chain_wall_h
                                )
                            if lift_mm > 1e-4:
                                p_off = p_off + (v_unit * lift_mm)
                                total_lifted_pts += 1
                                if lift_mm > max_lift_mm:
                                    max_lift_mm = lift_mm
                            if side_hit:
                                total_side_hits += 1
                        mx, my, mz, ba, bb, bc, clamped, off_deg = kinematics.solve_machine_pose(
                            p_off.x, p_off.y, p_off.z,
                            v_unit.x, v_unit.y, v_unit.z,
                            prev_a=prev_a_s, prev_b=prev_b_s, prev_c=prev_c_s,
                            pivot_len=pivot_len, a_min=a_min, a_max=a_max,
                            machine_mode=machine_mode,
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

                        if lin_nontcp and (not seg["is_planar"]) and seg_poses and prev_v_unit is not None:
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
                    has_radial_exit = (chain["is_closed"] and pass_mode != "AxialStepdown" and lead_ext >= 1.0)
                    solved_laps.append(
                        {
                            "segments": solved_segs,
                            "n_out_end": n_out_end,
                            "has_radial_exit": has_radial_exit,
                        }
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
        if machine_mode != "5Axis_AC" and max_off_plane_deg > 1.5:
            rot_lbl = "Y (B-axis)" if machine_mode == "4Axis_B_Y" else "X (A-axis)"
            App.Console.PrintWarning(
                f"[My5AxisCAM] 4-Axis Swarf ({rot_lbl}): selected wall leans {max_off_plane_deg:.1f} deg "
                f"out of the rotary plane — a 4th-axis machine cannot tilt to match this wall angle.\n"
            )

        if not solved_laps:
            obj.Path = Path.Path([])
            return

        stock_swing_z = cam_common.compute_stock_swing_clearance(stock_corners, pivot_len=pivot_len, margin=5.0)
        clearance_z = round(max(float(obj.ClearanceHeight), max_pose_z + 5.0, stock_swing_z), 4)
        safe_z = round(float(obj.SafeHeight), 4)

        App.Console.PrintMessage(
            f"[My5AxisCAM] Swarf ({pass_mode}): {len(face_models)} face(s) ({planar_face_count} planar) "
            f"in {len(chains)} chain(s), {len(solved_laps)} pass(es), "
            f"CutMode={cut_mode}, Feed={feed_mm_min:.1f} mm/min.\n"
        )

        # 4. Emit G-code: continuous cutting within each lap, safe pull-off + ClearanceHeight retract between laps
        cmds = [
            Path.Command("G17"),
            Path.Command("G90"),
            Path.Command("G21"),
            Path.Command("G94"),
            Path.Command("G0", {"Z": clearance_z}),
        ]

        in_g93 = False

        def _rot_dict(a_val, b_val, c_val):
            if machine_mode == "4Axis_A_X":
                return {"A": round(a_val, 4)}
            if machine_mode == "4Axis_B_Y":
                return {"B": round(b_val, 4)}
            return {"A": round(a_val, 4), "C": round(c_val, 4)}

        for lap_idx, lap in enumerate(solved_laps):
            segs = lap["segments"]
            first_pose = segs[0]["poses"][0]
            x0, y0, z0, a0, b0, c0, p_off0 = first_pose

            if in_g93:
                cmds.append(Path.Command("G94"))
                in_g93 = False

            if lap_idx > 0:
                cmds.append(Path.Command("G0", {"Z": clearance_z}))

            cmds.append(Path.Command("G0", _rot_dict(a0, b0, c0)))
            cmds.append(Path.Command("G0", {"X": round(x0, 4), "Y": round(y0, 4)}))
            rot_stock_zmax = cam_common.compute_tilted_stock_zmax(
                stock_corners, a0, b0, c0, pivot_len=pivot_len, machine_mode=machine_mode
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
            last_pose = first_pose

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
                    last_pose = (mx, my, mz, ma, mb, mc, p_off)

            if lead_ext > 1e-4 and (not lap["has_radial_exit"]) and lap["n_out_end"] is not None:
                if in_g93:
                    cmds.append(Path.Command("G94"))
                    in_g93 = False
                _, _, _, la, lb, lc, lp_off = last_pose
                p_pull = lp_off + (lap["n_out_end"] * min(1.5, lead_ext))
                if machine_mode == "4Axis_A_X":
                    rx, ry, rz = kinematics.rotary_4axis_transform(
                        la, p_pull.x, p_pull.y, p_pull.z, rotary_axis="X", pivot_len=pivot_len
                    )
                elif machine_mode == "4Axis_B_Y":
                    rx, ry, rz = kinematics.rotary_4axis_transform(
                        lb, p_pull.x, p_pull.y, p_pull.z, rotary_axis="Y", pivot_len=pivot_len
                    )
                else:
                    rx, ry, rz = kinematics.head_head_transform(
                        la, lc, p_pull.x, p_pull.y, p_pull.z, pivot_len=pivot_len
                    )
                cmds.append(
                    Path.Command(
                        "G1",
                        {"X": round(rx, 4), "Y": round(ry, 4), "Z": round(rz, 4), "F": f_norm_internal},
                    )
                )

        if in_g93:
            cmds.append(Path.Command("G94"))
        cmds.append(Path.Command("G0", {"Z": clearance_z}))
        if bool(getattr(obj, "ReturnRotaryToZero", True)):
            cmds.append(Path.Command("G0", _rot_dict(0.0, 0.0, 0.0)))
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
    "AutoOutwardNormal",
    "SwapUV",
    "FlipRails",
    "InvertOffset",
    "AvoidAdjacentGouge",
    "ChainTangentFaces",
    "MachineMode",
    "StartC",
    "PivotLength",
    "AMin",
    "AMax",
    "Steps",
    "ClearanceHeight",
    "SafeHeight",
    "FeedRate",
    "LinearizeNonTCP",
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

        self.setMinimumWidth(460)
        layout = QtWidgets.QVBoxLayout(self)

        tabs = QtWidgets.QTabWidget()
        layout.addWidget(tabs)

        # =====================================================================
        # TAB 1: CUTTING (Tool + Everyday Settings)
        # =====================================================================
        tab_cut = QtWidgets.QWidget()
        cut_layout = QtWidgets.QVBoxLayout(tab_cut)

        hint = QtWidgets.QLabel(
            "Cuts flat, tapered, or smoothly curved side walls using the side of an endmill. "
            "Use <b>Apply</b> to preview changes while orbiting the 3D view."
        )
        hint.setWordWrap(True)
        hint.setStyleSheet("QLabel { color: #94a3b8; padding-bottom: 4px; }")
        cut_layout.addWidget(hint)

        self.cut_form = QtWidgets.QFormLayout()

        self.tc_cb = QtWidgets.QComboBox()
        ui_helpers.populate_tool_controller_combo(self.tc_cb, obj)
        self.tc_cb.setToolTip("Tool Controller supplying cutter diameter and horizontal feedrate.")
        self.cut_form.addRow("Tool Controller:", self.tc_cb)

        self.pass_mode_cb = QtWidgets.QComboBox()
        for val, label in self._PASS_MODES:
            self.pass_mode_cb.addItem(label, val)
        self.pass_mode_cb.setToolTip(
            "Single Finish: 1 pass right on the finished wall.\n"
            "Radial Peel: side-mills inward from the outer stock edge (no slotting).\n"
            "Axial Stepdown: slices top-to-bottom with ramped entry."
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

        self.auto_stock_cb = QtWidgets.QCheckBox("Auto-Detect Stock Thickness from Job Stock")
        self.auto_stock_cb.setChecked(bool(getattr(obj, "AutoStockDistance", True)))
        self.auto_stock_cb.setToolTip(
            "Automatically starts the first peel pass at the outer edge of your Job Stock bounding box."
        )
        self.cut_form.addRow("", self.auto_stock_cb)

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
            "Extends the start and end of each chain into air so plunges happen off the wall."
        )
        self.cut_form.addRow("Lead-In / Lead-Out:", self.lead_ext)

        self.clear_in = QtWidgets.QDoubleSpinBox()
        self.clear_in.setRange(-500.0, 1000.0)
        self.clear_in.setSuffix(" mm")
        self.clear_in.setValue(float(obj.ClearanceHeight))
        self.clear_in.setToolTip("Safe Z height for rapid moves and rotary A/C indexing.")
        self.cut_form.addRow("Clearance Height:", self.clear_in)

        self.safe_in = QtWidgets.QDoubleSpinBox()
        self.safe_in.setRange(-500.0, 1000.0)
        self.safe_in.setSuffix(" mm")
        self.safe_in.setValue(float(obj.SafeHeight))
        self.safe_in.setToolTip("Rapid approach Z height before feeding down into the cut.")
        self.cut_form.addRow("Safe Approach Height:", self.safe_in)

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
        # TAB 3: MACHINE & TROUBLESHOOTING
        # =====================================================================
        tab_adv = QtWidgets.QWidget()
        adv_layout = QtWidgets.QVBoxLayout(tab_adv)

        adv_layout.addWidget(QtWidgets.QLabel("<b>Orientation &amp; Path Fixes</b>"))

        self.avoid_adj_cb = QtWidgets.QCheckBox("Protect Joined Hub / Adjacent Faces from Gouging")
        self.avoid_adj_cb.setChecked(bool(getattr(obj, "AvoidAdjacentGouge", True)))
        self.avoid_adj_cb.setToolTip(
            "Automatically slides the flat endmill upward along its axis where a leaning wall meets "
            "a joined hub or floor so the bottom of the cutter never digs into adjacent surfaces."
        )
        adv_layout.addWidget(self.avoid_adj_cb)

        self.chain_cb = QtWidgets.QCheckBox("Chain Connected Tangent Faces Continuously")
        self.chain_cb.setChecked(bool(getattr(obj, "ChainTangentFaces", True)))
        self.chain_cb.setToolTip(
            "Keeps the cutter down across smoothly connected walls (sharp corners always retract safely)."
        )
        adv_layout.addWidget(self.chain_cb)

        self.inv_cb = QtWidgets.QCheckBox("Invert Side (Cut Inside / Opposite Side)")
        self.inv_cb.setChecked(bool(obj.InvertOffset))
        self.inv_cb.setToolTip("Use if the toolpath is offset to the wrong side of the wall.")
        adv_layout.addWidget(self.inv_cb)

        self.swap_cb = QtWidgets.QCheckBox("Swap Cut Direction & Wall Height (Curved Faces)")
        self.swap_cb.setChecked(bool(obj.SwapUV))
        self.swap_cb.setToolTip("Use if the toolpath runs vertically along the wall instead of across it.")
        adv_layout.addWidget(self.swap_cb)

        self.flip_r = QtWidgets.QCheckBox("Flip Tool Upside-Down (Curved Faces)")
        self.flip_r.setChecked(bool(obj.FlipRails))
        self.flip_r.setToolTip("Use if the cutter points upward from underneath the selected face.")
        adv_layout.addWidget(self.flip_r)

        self.auto_norm_cb = QtWidgets.QCheckBox("Auto-Orient Normals Outside Solid")
        self.auto_norm_cb.setChecked(bool(getattr(obj, "AutoOutwardNormal", True)))
        self.auto_norm_cb.setToolTip("Automatically detects which side of each wall faces outside the part.")
        adv_layout.addWidget(self.auto_norm_cb)

        self.planar_cb = QtWidgets.QCheckBox("Planar Fast-Path (Straight Cuts on Flat Walls)")
        self.planar_cb.setChecked(bool(getattr(obj, "PlanarFastPath", True)))
        self.planar_cb.setToolTip("Cuts flat walls as single straight G94 moves with A/C locked.")
        adv_layout.addWidget(self.planar_cb)

        adv_layout.addWidget(QtWidgets.QLabel("<b>Machine &amp; Non-TCP Motion</b>"))
        self.adv_form = QtWidgets.QFormLayout()

        self.machine_mode_cb = QtWidgets.QComboBox()
        for val, label in kinematics.MACHINE_MODES:
            self.machine_mode_cb.addItem(label, val)
        self.machine_mode_cb.setToolTip(
            "5-Axis: uses both A (tilt around X) and C (rotary around Z).\n"
            "4-Axis Around X: emits only A (continuous 360 deg, no C word).\n"
            "4-Axis Around Y: emits only B (continuous 360 deg, no A/C words)."
        )
        cur_mm = str(getattr(obj, "MachineMode", "5Axis_AC"))
        idx_mm = self.machine_mode_cb.findData(cur_mm)
        self.machine_mode_cb.setCurrentIndex(idx_mm if idx_mm >= 0 else 0)
        self.adv_form.addRow("Machine Mode:", self.machine_mode_cb)

        self.p_in = QtWidgets.QDoubleSpinBox()
        self.p_in.setRange(-2000.0, 2000.0)
        self.p_in.setDecimals(3)
        self.p_in.setSuffix(" mm")
        self.p_in.setValue(float(obj.PivotLength))
        self.p_in.setToolTip("Distance from tool tip to rotary pivot intersection (0 if Part 0 is at pivot).")
        self.adv_form.addRow("Pivot Length:", self.p_in)

        self.c_start = QtWidgets.QDoubleSpinBox()
        self.c_start.setRange(-360.0, 360.0)
        self.c_start.setSuffix(" deg")
        self.c_start.setValue(float(obj.StartC))
        self.adv_form.addRow("Start C Angle:", self.c_start)

        self.a_min = QtWidgets.QDoubleSpinBox()
        self.a_min.setRange(-180.0, 0.0)
        self.a_min.setSuffix(" deg")
        self.a_min.setValue(float(obj.AMin))
        self.adv_form.addRow("A-Axis Min Limit:", self.a_min)

        self.a_max = QtWidgets.QDoubleSpinBox()
        self.a_max.setRange(0.0, 180.0)
        self.a_max.setSuffix(" deg")
        self.a_max.setValue(float(obj.AMax))
        self.adv_form.addRow("A-Axis Max Limit:", self.a_max)

        self.step_in = QtWidgets.QSpinBox()
        self.step_in.setRange(2, 10000)
        self.step_in.setValue(int(obj.Steps))
        self.step_in.setToolTip("Sampling density along curved walls.")
        self.adv_form.addRow("Curved Wall Samples:", self.step_in)

        self.feed_in = QtWidgets.QDoubleSpinBox()
        self.feed_in.setRange(1.0, 20000.0)
        self.feed_in.setSuffix(" mm/min")
        self.feed_in.setValue(float(obj.FeedRate))
        self.feed_in.setToolTip("Used only if the assigned Tool Controller has no horizontal feedrate.")
        self.adv_form.addRow("Fallback Feedrate:", self.feed_in)

        self.lin_cb = QtWidgets.QCheckBox("Subdivide Curved Rotary Moves (Non-TCP Accuracy)")
        self.lin_cb.setChecked(bool(getattr(obj, "LinearizeNonTCP", True)))
        self.lin_cb.setToolTip(
            "Splits simultaneous rotary moves so the tool tip stays within tolerance on non-TCP controllers."
        )
        self.adv_form.addRow("", self.lin_cb)

        self.lin_tol = QtWidgets.QDoubleSpinBox()
        self.lin_tol.setRange(0.001, 1.0)
        self.lin_tol.setDecimals(3)
        self.lin_tol.setSuffix(" mm")
        self.lin_tol.setValue(float(getattr(obj, "LinearizeTol", 0.01)))
        self.adv_form.addRow("Curved-Move Accuracy:", self.lin_tol)

        self.g93_cb = QtWidgets.QCheckBox("Use Inverse Time Feedrate (G93) on Curved Walls")
        self.g93_cb.setChecked(bool(obj.UseInverseTime))
        self.g93_cb.setToolTip(
            "Keeps surface cutting speed constant during simultaneous rotary motion (flat walls always use G94)."
        )
        self.adv_form.addRow("", self.g93_cb)

        self.ret_zero_cb = QtWidgets.QCheckBox("Return Rotary Axes to 0 deg After Operation")
        self.ret_zero_cb.setChecked(bool(getattr(obj, "ReturnRotaryToZero", True)))
        self.ret_zero_cb.setToolTip(
            "Commands rotary axes back to 0 deg at Clearance Height once the entire operation finishes "
            "(never between chained faces or passes) so subsequent 3-axis ops and tool changes start level."
        )
        self.adv_form.addRow("", self.ret_zero_cb)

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
        self.lin_cb.toggled.connect(self._sync_mode_widgets)
        self.machine_mode_cb.currentIndexChanged.connect(self._sync_mode_widgets)
        if self.face_picker.facesChanged is not None:
            self.face_picker.facesChanged.connect(self._update_title)
        self._update_title(self.face_picker.face_count())
        self._sync_mode_widgets()

    def _update_title(self, face_cnt):
        lbl = getattr(self.obj, "Label", "Swarf5Axis") if ui_helpers.is_obj_alive(self.obj) else "Swarf5Axis"
        self.setWindowTitle(
            f"My 5-Axis CAM — Swarf: {lbl} ({face_cnt} face{'s' if face_cnt != 1 else ''})"
        )

    def _sync_mode_widgets(self):
        mode = self.pass_mode_cb.currentData() or "SingleFinish"
        is_radial = (mode == "RadialPeel")
        is_axial = (mode == "AxialStepdown")
        ui_helpers.set_form_row_visible(self.cut_form, self.step_size, is_radial or is_axial)
        self.step_size_lbl.setText("Axial Stepdown (DOC):" if is_axial else "Radial Stepover (WOC):")
        ui_helpers.set_form_row_visible(self.cut_form, self.auto_stock_cb, is_radial)
        ui_helpers.set_form_row_visible(
            self.cut_form, self.rad_stock, is_radial and (not self.auto_stock_cb.isChecked())
        )
        ui_helpers.set_form_row_visible(self.cut_form, self.fin_allow, is_radial)
        ui_helpers.set_form_row_visible(self.adv_form, self.lin_tol, self.lin_cb.isChecked())
        is_5ax = ((self.machine_mode_cb.currentData() or "5Axis_AC") == "5Axis_AC")
        ui_helpers.set_form_row_visible(self.adv_form, self.c_start, is_5ax)
        ui_helpers.set_form_row_visible(self.adv_form, self.a_min, is_5ax)
        ui_helpers.set_form_row_visible(self.adv_form, self.a_max, is_5ax)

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
        self.obj.AutoOutwardNormal = self.auto_norm_cb.isChecked()
        self.obj.SwapUV = self.swap_cb.isChecked()
        self.obj.FlipRails = self.flip_r.isChecked()
        self.obj.InvertOffset = self.inv_cb.isChecked()
        self.obj.AvoidAdjacentGouge = self.avoid_adj_cb.isChecked()
        self.obj.ChainTangentFaces = self.chain_cb.isChecked()
        self.obj.MachineMode = self.machine_mode_cb.currentData() or "5Axis_AC"
        self.obj.StartC = self.c_start.value()
        self.obj.PivotLength = self.p_in.value()
        self.obj.AMin = self.a_min.value()
        self.obj.AMax = self.a_max.value()
        self.obj.Steps = self.step_in.value()
        self.obj.ClearanceHeight = self.clear_in.value()
        self.obj.SafeHeight = self.safe_in.value()
        self.obj.FeedRate = self.feed_in.value()
        self.obj.LinearizeNonTCP = self.lin_cb.isChecked()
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
        stock = getattr(job, "Stock", None)
        if stock is not None and hasattr(stock, "Shape"):
            try:
                bb = stock.Shape.BoundBox
                if bb.ZLength > 0.1:
                    stock_safe = round(bb.ZMax + 5.0, 2)
                    if stock_safe > float(obj.SafeHeight):
                        obj.SafeHeight = stock_safe
                    max_r = 0.0
                    for sx in (bb.XMin, bb.XMax):
                        for sy in (bb.YMin, bb.YMax):
                            for sz in (bb.ZMin, bb.ZMax):
                                r = math.sqrt(sx * sx + sy * sy + sz * sz)
                                if r > max_r:
                                    max_r = r
                    stock_clear = round(max(max_r + 5.0, stock_safe + 10.0), 2)
                    if stock_clear > float(obj.ClearanceHeight):
                        obj.ClearanceHeight = stock_clear
            except Exception:
                pass

    doc.recompute()
    if App.GuiUp:
        open_swarf_dialog(obj)
    total_faces = sum(len(subs) for _, subs in face_links)
    App.Console.PrintMessage(f"[My5AxisCAM] Swarf 5-Axis operation created ({total_faces} face(s)).\n")
    return obj
