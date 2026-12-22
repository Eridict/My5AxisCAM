# -*- coding: utf-8 -*-
"""My5AxisCAM v2.6.1 [EXPERIMENTAL] Continuous 4/5-Axis Ball-Nose Surfacer for Compound Curves & Fan Blades.

Supports three point-generation engines feeding one unified 5-axis ball-center -> tilted-tip pipeline:
 1. DirectUVFlowline — Zero-dependency B-Rep UV flowlines (handles twisted/cupped/undercut blades).
 2. OCLDropCutter    — Pre-indexes selected faces to average normal +Z, runs OpenCamLib BallCutter
                       DropCutter for gouge-free ball centers, projects normals, tilts & converts.
                       (Automatically falls back to DirectUVFlowline if OCL is not installed.)
 3. Wrap3DSurfaceOp  — Wraps an existing native FreeCAD 3D Surface ball-endmill op (SourceOp),
                       recovers ball centers C = P_3ax + R*z, looks up exact B-Rep face normals,
                       tilts by Lead/Tilt, and offsets P_tip = C - R*v into 5-axis X Y Z A C.

v0.2 Upgrades:
 - Continuous A/C branch tracking across passes (eliminates mid-surface 180-deg C-axis flips)
 - Push-Pull ZigZag orientation (LockZigZagOrientation keeps the same lean on return passes,
   eliminating 90-deg head flips and mid-pass A=0 singularity spins)
 - Stay-Down G1 Stepovers (StayDownStepover links adjacent ZigZag rows directly on the surface
   with non-TCP linearization instead of retracting to ClearanceHeight between every pass)
"""

import math
import numpy as np

try:
    import FreeCAD as App
    import FreeCADGui as Gui
    import Part
    import Path
except ImportError:
    App = None
    Gui = None
    Part = None
    Path = None

try:
    from PySide6 import QtCore, QtWidgets
except ImportError:
    try:
        from PySide import QtCore, QtWidgets
    except ImportError:
        QtCore = None
        QtWidgets = None

try:
    from pivy import coin
except ImportError:
    coin = None

import cam_common
import kinematics
import ui_helpers


def _get_tool_info(obj):
    """Return (tool_radius_mm, is_ball_detected, tool_label)."""
    tc = getattr(obj, "ToolController", None)
    rad = 3.0
    is_ball = False
    label = "Unknown"
    if tc and hasattr(tc, "Tool") and tc.Tool:
        t = tc.Tool
        label = str(getattr(t, "Label", getattr(t, "Name", "Tool")))
        if hasattr(t, "Diameter"):
            try:
                rad = float(t.Diameter.Value) / 2.0
            except AttributeError:
                rad = float(t.Diameter) / 2.0
        shape_name = str(getattr(t, "ShapeName", "")).lower()
        t_type = str(getattr(t, "ToolType", "")).lower()
        if "ball" in shape_name or "ball" in label.lower() or "ball" in t_type:
            is_ball = True
    return rad, is_ball, label


def build_surface_layer_allowances(stock_allowance, multi_pass=False, roughing_stock=3.0, layer_step=1.0):
    """Build outer-to-inner normal offset allowance schedule (mm) ending at stock_allowance.

    Skims outer stock evenly so every layer removes <= layer_step without cutting empty air
    at the outer stock boundary.
    """
    fin = float(stock_allowance)
    if not multi_pass:
        return [round(fin, 4)]
    top = float(roughing_stock)
    step = max(0.05, float(layer_step))
    if top <= fin + 1e-4:
        return [round(fin, 4)]
    span = top - fin
    n_layers = max(1, int(math.ceil(span / step)))
    layers = [round(top - (k / float(n_layers)) * span, 4) for k in range(1, n_layers + 1)]
    layers[-1] = round(fin, 4)
    return layers


def offset_and_clip_tool_axis_passes(
    base_passes,
    axial_offset_mm,
    stock_bbox=None,
    tool_rad=3.0,
    margin=0.5,
    stock_cyl=None,
):
    """Shift solved base passes outward along each station's verified tool axis and optionally clip to Job.Stock.

    Supports both cylindrical Job.Stock (stock_cyl) and rectangular Job.Stock (stock_bbox).
    base_passes: list of (pass_pts, axes, col_flags) where pass_pts is [(c_xyz, n_xyz), ...].
    Returns (layer_passes, n_points_clipped) in the same (pass_pts, axes, col_flags) structure.
    """
    d = float(axial_offset_mm)
    pad = float(tool_rad) + max(0.0, float(margin))
    use_cyl = (d > 1e-4) and (stock_cyl is not None)
    use_box = (d > 1e-4) and (not use_cyl) and (stock_bbox is not None)
    if use_cyl:
        scx, scy, scz = stock_cyl["center"]
        sax, say, saz = stock_cyl["axis"]
        cyl_r2 = (float(stock_cyl["radius"]) + pad) ** 2
        cyl_hl = float(stock_cyl["half_len"]) + pad
    elif use_box:
        xmin, xmax, ymin, ymax, zmin, zmax = stock_bbox
        x0, x1 = xmin - pad, xmax + pad
        y0, y1 = ymin - pad, ymax + pad
        z0, z1 = zmin - pad, zmax + pad

    out = []
    n_clipped = 0
    for pass_pts, axes, col_flags in base_passes:
        if len(pass_pts) < 2:
            continue
        if abs(d) <= 1e-5:
            out.append((pass_pts, axes, col_flags))
            continue

        cur_pts, cur_axes, cur_flags = [], [], []
        for (c_xyz, n_xyz), v_ax, c_flag in zip(pass_pts, axes, col_flags):
            cx = c_xyz[0] + v_ax[0] * d
            cy = c_xyz[1] + v_ax[1] * d
            cz = c_xyz[2] + v_ax[2] * d
            if use_cyl:
                dx = cx - scx
                dy = cy - scy
                dz = cz - scz
                s_ax = dx * sax + dy * say + dz * saz
                rx = dx - s_ax * sax
                ry = dy - s_ax * say
                rz = dz - s_ax * saz
                inside = (abs(s_ax) <= cyl_hl) and ((rx * rx + ry * ry + rz * rz) <= cyl_r2)
            elif use_box:
                inside = (x0 <= cx <= x1) and (y0 <= cy <= y1) and (z0 <= cz <= z1)
            else:
                inside = True

            if inside:
                cur_pts.append(((cx, cy, cz), n_xyz))
                cur_axes.append(v_ax)
                cur_flags.append(c_flag)
            else:
                n_clipped += 1
                if len(cur_pts) >= 2:
                    out.append((cur_pts, cur_axes, cur_flags))
                cur_pts, cur_axes, cur_flags = [], [], []
        if len(cur_pts) >= 2:
            out.append((cur_pts, cur_axes, cur_flags))

    return out, n_clipped


class _PorcupineAxisOverlay:
    """Lightweight Coin3D tool-axis needle overlay (Cyan=OK, Orange=Jump/Nudge, Red=Limit/Collision)."""

    def __init__(self):
        self.sg = None
        self.root = None
        self.active = False

    def show(self, samples, needle_len=9.0, max_normal=140, max_warn=80):
        self.detach()
        if coin is None or not samples:
            return False
        try:
            view = Gui.ActiveDocument.ActiveView
            sg = view.getSceneGraph()
            if sg is None:
                return False

            norm_s = [s for s in samples if s[2] == 0]
            warn_s = [s for s in samples if s[2] == 1]
            err_s = [s for s in samples if s[2] >= 2]

            def _decimate(seq, cap):
                if len(seq) <= cap:
                    return seq
                idx = np.linspace(0, len(seq) - 1, cap, dtype=np.int32)
                return [seq[int(i)] for i in idx]

            chosen = _decimate(norm_s, max_normal) + _decimate(warn_s, max_warn) + _decimate(err_s, max_warn)
            if not chosen:
                return False

            col_map = {
                0: (0.15, 0.85, 0.95),  # Cyan: normal
                1: (1.00, 0.60, 0.10),  # Orange: rapid jump or shank nudge
                2: (1.00, 0.15, 0.15),  # Red: A-limit clamp or unresolved collision
            }
            pts = []
            cols = []
            n_len = float(needle_len)
            for p_tip, v_ax, status in chosen:
                px, py, pz = float(p_tip[0]), float(p_tip[1]), float(p_tip[2])
                vx, vy, vz = float(v_ax[0]), float(v_ax[1]), float(v_ax[2])
                pts.append((px, py, pz))
                pts.append((px + vx * n_len, py + vy * n_len, pz + vz * n_len))
                cols.append(col_map.get(int(status), col_map[0]))

            root = coin.SoSeparator()
            ds = coin.SoDrawStyle()
            ds.lineWidth = 2.0
            root.addChild(ds)

            mb = coin.SoMaterialBinding()
            mb.value = coin.SoMaterialBinding.PER_PART
            root.addChild(mb)

            mat = coin.SoMaterial()
            mat.diffuseColor.setValues(0, len(cols), cols)
            mat.emissiveColor.setValues(0, len(cols), cols)
            root.addChild(mat)

            coords = coin.SoCoordinate3()
            coords.point.setValues(0, len(pts), pts)
            root.addChild(coords)

            lines = coin.SoLineSet()
            lines.numVertices.setValues(0, len(cols), [2] * len(cols))
            root.addChild(lines)

            sg.addChild(root)
            self.sg = sg
            self.root = root
            self.active = True
            return True
        except Exception:
            self.detach()
            return False

    def detach(self):
        if self.sg is not None and self.root is not None:
            try:
                self.sg.removeChild(self.root)
            except Exception:
                pass
        self.sg = None
        self.root = None
        self.active = False


# =============================================================================
# 1. NUMPY-VECTORIZED SHANK COLLISION CHECK & AUTO-TILT AVOIDANCE
# =============================================================================


def _point_to_triangles_dist2_np(pt_xyz, ta, tb, tc):
    """Exact squared Euclidean distance from 3D point pt_xyz to each triangle (ta, tb, tc).

    Vectorized Ericson closest-point-on-triangle algorithm (pure NumPy, zero dependencies).
    """
    p = np.asarray(pt_xyz, dtype=np.float32)
    ab = tb - ta
    ac = tc - ta
    ap = p[None, :] - ta

    d1 = np.sum(ab * ap, axis=1)
    d2 = np.sum(ac * ap, axis=1)

    bp = p[None, :] - tb
    d3 = np.sum(ab * bp, axis=1)
    d4 = np.sum(ac * bp, axis=1)

    cp = p[None, :] - tc
    d5 = np.sum(ab * cp, axis=1)
    d6 = np.sum(ac * cp, axis=1)

    vc = d1 * d4 - d3 * d2
    vb = d5 * d2 - d1 * d6
    va = d3 * d6 - d5 * d4

    # Default: interior projection onto triangle plane
    denom = va + vb + vc
    safe_denom = np.where(np.abs(denom) > 1e-12, denom, 1.0)
    v_int = vb / safe_denom
    w_int = vc / safe_denom
    closest = ta + ab * v_int[:, None] + ac * w_int[:, None]

    # Region overrides (applied in reverse priority so exact region wins)
    # Edge BC
    m_bc = (va <= 0.0) & ((d4 - d3) >= 0.0) & ((d5 - d6) >= 0.0)
    if np.any(m_bc):
        bc_den = (d4[m_bc] - d3[m_bc]) + (d5[m_bc] - d6[m_bc])
        w_bc = np.where(np.abs(bc_den) > 1e-12, (d4[m_bc] - d3[m_bc]) / bc_den, 0.0)
        closest[m_bc] = tb[m_bc] + (tc[m_bc] - tb[m_bc]) * w_bc[:, None]

    # Edge AC
    m_ac = (vb <= 0.0) & (d2 >= 0.0) & (d6 <= 0.0)
    if np.any(m_ac):
        ac_den = d2[m_ac] - d6[m_ac]
        w_ac = np.where(np.abs(ac_den) > 1e-12, d2[m_ac] / ac_den, 0.0)
        closest[m_ac] = ta[m_ac] + ac[m_ac] * w_ac[:, None]

    # Edge AB
    m_ab = (vc <= 0.0) & (d1 >= 0.0) & (d3 <= 0.0)
    if np.any(m_ab):
        ab_den = d1[m_ab] - d3[m_ab]
        v_ab = np.where(np.abs(ab_den) > 1e-12, d1[m_ab] / ab_den, 0.0)
        closest[m_ab] = ta[m_ab] + ab[m_ab] * v_ab[:, None]

    # Vertex C
    m_c = (d6 >= 0.0) & (d5 <= d6)
    if np.any(m_c):
        closest[m_c] = tc[m_c]

    # Vertex B
    m_b = (d3 >= 0.0) & (d4 <= d3)
    if np.any(m_b):
        closest[m_b] = tb[m_b]

    # Vertex A
    m_a = (d1 <= 0.0) & (d2 <= 0.0)
    if np.any(m_a):
        closest[m_a] = ta[m_a]

    diff = p[None, :] - closest
    return np.sum(diff * diff, axis=1), closest


def _closest_obstacle_tri(pt_xyz, tri_data, search_r):
    """Return (min_dist, closest_pt_np, outward_normal_np) within search_r, or (1e6, None, None)."""
    if tri_data is None:
        return 1e6, None, None
    px, py, pz = float(pt_xyz[0]), float(pt_xyz[1]), float(pt_xyz[2])
    r = float(search_r)
    bmin = tri_data["bmin"]
    bmax = tri_data["bmax"]
    mask = (
        (bmax[:, 0] >= px - r) & (bmin[:, 0] <= px + r)
        & (bmax[:, 1] >= py - r) & (bmin[:, 1] <= py + r)
        & (bmax[:, 2] >= pz - r) & (bmin[:, 2] <= pz + r)
    )
    if not np.any(mask):
        return 1e6, None, None
    d2, closest = _point_to_triangles_dist2_np(
        (px, py, pz), tri_data["a"][mask], tri_data["b"][mask], tri_data["c"][mask]
    )
    idx = int(np.argmin(d2))
    tn_arr = tri_data.get("n")
    n_obs = tn_arr[mask][idx] if tn_arr is not None else None
    return float(np.sqrt(d2[idx])), closest[idx], n_obs


def min_dist_to_obstacle_tris(pt_xyz, tri_data, search_r):
    """Return minimum distance from pt_xyz to obstacle triangles within search_r (or 1e6 if none)."""
    d, _, _ = _closest_obstacle_tri(pt_xyz, tri_data, search_r)
    return d


def _slide_ball_center_onto_fillet(c_init, n_blade, tri_data, eff_r, edge_tol=0.05, max_iters=4):
    """Roll ball center c_init tangent to blade (n_blade) onto the exact eff_r root fillet.

    Returns (c_out_tuple, status) where status is:
      "ok"     — already clear (untouched)
      "rolled" — slid smoothly along blade tangent to kiss the joined floor/hub without gouging
      "trim"   — cannot fit (e.g. narrow channel < 2*R); caller should trim this point
    """
    min_clear = max(0.05, float(eff_r) - float(edge_tol))
    search_r = float(eff_r) + 1.0
    max_slide = float(eff_r) * 2.2

    c = np.asarray(c_init, dtype=np.float32).copy()
    c0 = c.copy()
    nb = np.asarray(n_blade, dtype=np.float32)
    nb_len = float(np.linalg.norm(nb))
    if nb_len < 1e-7:
        return None, "trim"
    nb = nb / nb_len

    d0, _, _ = _closest_obstacle_tri(c, tri_data, search_r)
    if d0 >= min_clear:
        return (float(c[0]), float(c[1]), float(c[2])), "ok"

    for _ in range(max_iters):
        d, q, n_obs = _closest_obstacle_tri(c, tri_data, search_r)
        if d >= min_clear:
            return (float(c[0]), float(c[1]), float(c[2])), "rolled"

        if n_obs is not None:
            signed_d = float(np.dot(c - q, n_obs))
            gap = float(eff_r) - signed_d
            if gap > 1e-4:
                u_push = n_obs
            else:
                diff = c - q
                dl = float(np.linalg.norm(diff))
                u_push = (diff / dl) if dl > 1e-6 else n_obs
                gap = float(eff_r) - d
        else:
            diff = c - q
            dl = float(np.linalg.norm(diff))
            if dl < 1e-6:
                return None, "trim"
            u_push = diff / dl
            gap = float(eff_r) - d

        # Project push tangent to blade so ball stays tangent to blade (zero gouge, zero gap)
        t_slide = u_push - float(np.dot(u_push, nb)) * nb
        t_len = float(np.linalg.norm(t_slide))
        if t_len < 0.25:
            return None, "trim"
        t_slide = t_slide / t_len
        denom = float(np.dot(t_slide, u_push))
        if denom < 0.25:
            return None, "trim"

        step = (gap / denom) + 0.005
        c = c + t_slide * step
        if float(np.linalg.norm(c - c0)) > max_slide:
            return None, "trim"

    d_final, _, _ = _closest_obstacle_tri(c, tri_data, search_r)
    if d_final >= min_clear:
        return (float(c[0]), float(c[1]), float(c[2])), "rolled"
    return None, "trim"


def _interp_pass_pt(pt0, pt1, t):
    c0, n0 = pt0
    c1, n1 = pt1
    c = (
        c0[0] + (c1[0] - c0[0]) * t,
        c0[1] + (c1[1] - c0[1]) * t,
        c0[2] + (c1[2] - c0[2]) * t,
    )
    n = kinematics._v_norm(
        (
            n0[0] + (n1[0] - n0[0]) * t,
            n0[1] + (n1[1] - n0[1]) * t,
            n0[2] + (n1[2] - n0[2]) * t,
        ),
        fallback=n0,
    )
    return (c, n)


def _find_boundary_pt(pt_safe, pt_bad, tri_data, min_clear, search_r, iters=6):
    """Binary-search along segment pt_safe -> pt_bad for exact tangent point (dist == min_clear)."""
    lo, hi = 0.0, 1.0
    for _ in range(iters):
        mid = 0.5 * (lo + hi)
        pm = _interp_pass_pt(pt_safe, pt_bad, mid)
        if min_dist_to_obstacle_tris(pm[0], tri_data, search_r) >= min_clear:
            lo = mid
        else:
            hi = mid
    return _interp_pass_pt(pt_safe, pt_bad, lo)


def trim_passes_against_obstacles(raw_passes, tri_data, eff_r, edge_tol=0.05):
    """Protect joined/adjacent non-selected faces via root-fillet rolling with narrow-channel trim fallback.

    - Leaves convex edges untouched (dist >= eff_r - edge_tol).
    - Where a blade/wall meets a joined floor or hub, rolls the ball center smoothly tangent
      to the selected face onto the exact eff_r root fillet so no uncut corner nub is left
      and the base/hub is never gouged.
    - Where the ball physically cannot fit (e.g. narrow channel < 2*R between opposing blades),
      trims cleanly at the exact tangent boundary.

    Returns (protected_passes, n_points_trimmed, n_points_rolled).
    """
    if tri_data is None or not raw_passes:
        return raw_passes, 0, 0

    min_clear = max(0.05, float(eff_r) - float(edge_tol))
    search_r = float(eff_r) + 0.5
    protected_passes = []
    n_trimmed = 0
    n_rolled = 0

    for pass_pts, is_rev in raw_passes:
        if len(pass_pts) < 2:
            continue

        resolved_pts = []
        safe_flags = []
        for c_xyz, n_xyz in pass_pts:
            c_new, status = _slide_ball_center_onto_fillet(
                c_xyz, n_xyz, tri_data, eff_r, edge_tol=edge_tol
            )
            if status == "ok":
                resolved_pts.append((c_xyz, n_xyz))
                safe_flags.append(True)
            elif status == "rolled":
                resolved_pts.append((c_new, n_xyz))
                safe_flags.append(True)
                n_rolled += 1
            else:
                resolved_pts.append((c_xyz, n_xyz))
                safe_flags.append(False)

        if all(safe_flags):
            protected_passes.append((resolved_pts, is_rev))
            continue

        n_trimmed += sum(1 for ok in safe_flags if not ok)

        cur_seg = []
        n_pts = len(resolved_pts)
        for i in range(n_pts):
            if safe_flags[i]:
                if i > 0 and (not safe_flags[i - 1]):
                    b_pt = _find_boundary_pt(resolved_pts[i], resolved_pts[i - 1], tri_data, min_clear, search_r)
                    cur_seg.append(b_pt)
                cur_seg.append(resolved_pts[i])
            else:
                if i > 0 and safe_flags[i - 1]:
                    b_pt = _find_boundary_pt(resolved_pts[i - 1], resolved_pts[i], tri_data, min_clear, search_r)
                    cur_seg.append(b_pt)
                if len(cur_seg) >= 2:
                    protected_passes.append((cur_seg, is_rev))
                cur_seg = []

        if len(cur_seg) >= 2:
            protected_passes.append((cur_seg, is_rev))

    return protected_passes, n_trimmed, n_rolled


def check_shank_collision_np(
    ball_center,
    v_axis,
    obstacle_pts,
    tool_rad,
    flute_len=25.0,
    clearance=0.25,
):
    """Check whether tilted cutter shank (strictly above ball hemisphere) hits obstacle_pts.

    Starts axial check at t_min = max(1.25 * tool_rad, 2.0) above ball center so adjacent
    blade edges and root fillets (already handled by AvoidAdjacentBallGouge) do not trigger
    false shank alarms.
    """
    if obstacle_pts is None or obstacle_pts.shape[0] == 0:
        return False, 1e6, None

    c = np.array(ball_center, dtype=np.float32)
    v = np.array(v_axis, dtype=np.float32)
    v_norm = float(np.linalg.norm(v))
    if v_norm < 1e-7:
        return False, 1e6, None
    v = v / v_norm

    r_lim = float(tool_rad) + max(0.0, float(clearance))
    t_min = max(1.25 * float(tool_rad), 2.0)
    t_max = max(float(flute_len), t_min + 1.0)

    p1 = c + v * t_min
    p2 = c + v * t_max
    bmin = np.minimum(p1, p2) - r_lim
    bmax = np.maximum(p1, p2) + r_lim
    mask = (
        (obstacle_pts[:, 0] >= bmin[0]) & (obstacle_pts[:, 0] <= bmax[0])
        & (obstacle_pts[:, 1] >= bmin[1]) & (obstacle_pts[:, 1] <= bmax[1])
        & (obstacle_pts[:, 2] >= bmin[2]) & (obstacle_pts[:, 2] <= bmax[2])
    )
    cand = obstacle_pts[mask]
    if cand.shape[0] == 0:
        return False, 1e6, None

    d = cand - c[None, :]
    t = d @ v
    in_axial = (t >= t_min) & (t <= t_max)
    if not np.any(in_axial):
        return False, 1e6, None

    d_ax = d[in_axial]
    t_ax = t[in_axial]
    perp = d_ax - np.outer(t_ax, v)
    dist2 = np.sum(perp * perp, axis=1)
    min_d = float(np.sqrt(np.min(dist2)))
    hits = dist2 < (r_lim * r_lim)
    if np.any(hits):
        hit_pts = cand[in_axial][hits]
        centroid = tuple(float(x) for x in hit_pts.mean(axis=0))
        return True, min_d - float(tool_rad), centroid
    return False, min_d - float(tool_rad), None


def resolve_shank_collision_tilt(
    ball_center,
    v_axis,
    surf_normal,
    obstacle_pts,
    tool_rad,
    flute_len=25.0,
    clearance=0.25,
    max_tilt_nudge_deg=45.0,
    prev_axis=None,
    machine_mode="5Axis_AC",
    a_min=-140.0,
    a_max=140.0,
):
    """Smoothly tilt tool axis away from shank collision while preserving pass continuity.

    - Uses fine 2.5-deg increments and a full 8-direction ring up to max_tilt_nudge_deg (45 deg default).
    - If an aggressive lead angle leans deeply into an adjacent fin so v0 cannot clear within
      max_tilt_nudge_deg, falls back to searching from the un-leaded surface normal.
    - Scores collision-free candidates at the minimum clearing angle by continuity with prev_axis.
    - Respects 4-axis rotary-plane constraints when machine_mode != '5Axis_AC'.
    """
    v0 = kinematics.project_axis_to_machine_mode(v_axis, machine_mode=machine_mode)
    hit, _, hit_centroid = check_shank_collision_np(
        ball_center, v0, obstacle_pts, tool_rad, flute_len=flute_len, clearance=clearance
    )
    if not hit:
        return v0, False, True

    c = kinematics._to_xyz(ball_center)
    n = kinematics._v_norm(kinematics._to_xyz(surf_normal))
    # Prevent shank avoidance from flipping a cutter upside-down into the hub/table
    # or exceeding the machine's A-axis travel limits.
    if machine_mode == "5Axis_AC":
        a_lim_rad = math.radians(max(10.0, min(175.0, max(abs(float(a_min)), abs(float(a_max))))))
        cos_a_lim = math.cos(a_lim_rad)
        vz_floor = max(cos_a_lim, 0.05 if (v0[2] >= 0.0 and n[2] >= -0.15) else -0.98)
    else:
        vz_floor = -0.98

    def _cand_valid(v_c):
        return (kinematics._v_dot(v_c, n) >= 0.15) and (v_c[2] >= vz_floor)

    ref_prev = (
        kinematics.project_axis_to_machine_mode(prev_axis, machine_mode=machine_mode)
        if prev_axis is not None
        else v0
    )

    # 1. If the previous station's axis is close and already clears, blend minimally from v0 toward it
    if prev_axis is not None and _cand_valid(ref_prev):
        if kinematics._v_dot(ref_prev, v0) >= math.cos(math.radians(max_tilt_nudge_deg)):
            p_hit, _, _ = check_shank_collision_np(
                ball_center, ref_prev, obstacle_pts, tool_rad, flute_len=flute_len, clearance=clearance
            )
            if not p_hit:
                for frac in (0.25, 0.5, 0.75, 1.0):
                    v_blend = kinematics.project_axis_to_machine_mode(
                        kinematics.slerp_unit_vec(v0, ref_prev, frac), machine_mode=machine_mode
                    )
                    if not _cand_valid(v_blend):
                        continue
                    b_hit, _, _ = check_shank_collision_np(
                        ball_center, v_blend, obstacle_pts, tool_rad, flute_len=flute_len, clearance=clearance
                    )
                    if not b_hit:
                        return v_blend, True, True

    def _search_ring(base_v, h_cent):
        anchor = None
        if h_cent is not None:
            away = kinematics._v_sub(c, h_cent)
            away_perp = kinematics._v_sub(away, kinematics._v_scale(base_v, kinematics._v_dot(away, base_v)))
            if kinematics._v_len(away_perp) > 1e-5:
                anchor = kinematics._v_norm(away_perp)

        if anchor is None:
            ref = (1.0, 0.0, 0.0) if abs(base_v[0]) < 0.9 else (0.0, 1.0, 0.0)
            anchor = kinematics._v_norm(kinematics._v_cross(base_v, ref))

        ortho = kinematics._v_norm(kinematics._v_cross(base_v, anchor))
        push_dirs = []
        for k_dir in range(8):
            phi = k_dir * (math.pi / 4.0)
            cp, sp = math.cos(phi), math.sin(phi)
            pdir = (
                anchor[0] * cp + ortho[0] * sp,
                anchor[1] * cp + ortho[1] * sp,
                anchor[2] * cp + ortho[2] * sp,
            )
            push_dirs.append(kinematics._v_norm(pdir))

        step_deg = 2.5
        n_steps = max(1, int(math.ceil(max_tilt_nudge_deg / step_deg)))
        for k in range(1, n_steps + 1):
            ang_rad = math.radians(min(max_tilt_nudge_deg, k * step_deg))
            best_cand = None
            best_score = -2.0
            for pdir in push_dirs:
                rot_axis = kinematics._v_cross(base_v, pdir)
                if kinematics._v_len(rot_axis) < 1e-6:
                    continue
                rot_axis = kinematics._v_norm(rot_axis)
                v_cand = kinematics.project_axis_to_machine_mode(
                    kinematics._rodrigues_rotate(base_v, rot_axis, ang_rad),
                    machine_mode=machine_mode,
                )
                if not _cand_valid(v_cand):
                    continue
                c_hit, _, _ = check_shank_collision_np(
                    ball_center, v_cand, obstacle_pts, tool_rad, flute_len=flute_len, clearance=clearance
                )
                if not c_hit:
                    # Prefer continuity with prev_axis, with a gentle +Z tie-breaker so
                    # impeller-channel avoidance leans up and out rather than diving into the hub.
                    score = kinematics._v_dot(v_cand, ref_prev) + 0.08 * v_cand[2]
                    if score > best_score:
                        best_score = score
                        best_cand = v_cand
            if best_cand is not None:
                return best_cand
        return None

    # 2. Search outward from the nominal tilted axis v0
    found = _search_ring(v0, hit_centroid)
    if found is not None:
        return found, True, True

    # 3. Fallback: if aggressive lead/tilt pushed v0 deep into a neighboring fin, search from surface normal
    n_proj = kinematics.project_axis_to_machine_mode(n, machine_mode=machine_mode)
    if kinematics._v_dot(n_proj, v0) < 0.995:
        if _cand_valid(n_proj):
            n_hit, _, n_cent = check_shank_collision_np(
                ball_center, n_proj, obstacle_pts, tool_rad, flute_len=flute_len, clearance=clearance
            )
            if not n_hit:
                return n_proj, True, True
        else:
            n_cent = hit_centroid
        found_n = _search_ring(n_proj, n_cent)
        if found_n is not None:
            return found_n, True, True

    return v0, True, False

def smooth_axis_sequence(v_list, passes=2):
    """Apply spherical-average smoothing along a pass's tool axes (including light endpoint damping)."""
    if len(v_list) < 3 or passes <= 0:
        return list(v_list)
    cur = [kinematics._v_norm(kinematics._to_xyz(v)) for v in v_list]
    for _ in range(int(passes)):
        nxt = [
            kinematics._v_norm(
                (
                    0.70 * cur[0][0] + 0.30 * cur[1][0],
                    0.70 * cur[0][1] + 0.30 * cur[1][1],
                    0.70 * cur[0][2] + 0.30 * cur[1][2],
                ),
                fallback=cur[0],
            )
        ]
        for i in range(1, len(cur) - 1):
            avg = (
                0.25 * cur[i - 1][0] + 0.50 * cur[i][0] + 0.25 * cur[i + 1][0],
                0.25 * cur[i - 1][1] + 0.50 * cur[i][1] + 0.25 * cur[i + 1][1],
                0.25 * cur[i - 1][2] + 0.50 * cur[i][2] + 0.25 * cur[i + 1][2],
            )
            nxt.append(kinematics._v_norm(avg, fallback=cur[i]))
        nxt.append(
            kinematics._v_norm(
                (
                    0.70 * cur[-1][0] + 0.30 * cur[-2][0],
                    0.70 * cur[-1][1] + 0.30 * cur[-2][1],
                    0.70 * cur[-1][2] + 0.30 * cur[-2][2],
                ),
                fallback=cur[-1],
            )
        )
        cur = nxt
    return cur


def smooth_axis_reference_normals(pass_pts, window_mm=12.0):
    """Compute wide arc-length-smoothed reference normals for tool-axis calculation only.

    Ball centers C remain on the exact crisp surface/fillet normals, while the tool axis v
    tracks a smooth average normal across blade-to-fillet seams so the spindle does not dive
    sideways into neighboring fins when crossing small root fillets.
    """
    n_pts = len(pass_pts)
    if n_pts < 3 or float(window_mm) <= 0.1:
        return [kinematics._v_norm(n_xyz) for _, n_xyz in pass_pts]

    win = float(window_mm)
    sigma = max(0.5, 0.45 * win)
    inv_2s2 = 0.5 / (sigma * sigma)

    s_arc = [0.0] * n_pts
    for i in range(1, n_pts):
        s_arc[i] = s_arc[i - 1] + kinematics._v_len(
            kinematics._v_sub(pass_pts[i][0], pass_pts[i - 1][0])
        )

    out = []
    for i in range(n_pts):
        si = s_arc[i]
        sx = sy = sz = 0.0
        # Walk left within window
        j = i
        while j >= 0 and (si - s_arc[j]) <= win:
            ds = si - s_arc[j]
            w = math.exp(-(ds * ds) * inv_2s2)
            nx, ny, nz = pass_pts[j][1]
            sx += nx * w
            sy += ny * w
            sz += nz * w
            j -= 1
        # Walk right within window
        j = i + 1
        while j < n_pts and (s_arc[j] - si) <= win:
            ds = s_arc[j] - si
            w = math.exp(-(ds * ds) * inv_2s2)
            nx, ny, nz = pass_pts[j][1]
            sx += nx * w
            sy += ny * w
            sz += nz * w
            j += 1

        n_exact = kinematics._v_norm(pass_pts[i][1])
        n_sm = kinematics._v_norm((sx, sy, sz), fallback=n_exact)
        # Keep reference normal within the valid ball-cutting hemisphere of the exact face normal
        if kinematics._v_dot(n_sm, n_exact) < 0.25:
            for frac in (0.25, 0.5, 0.75, 1.0):
                cand = kinematics.slerp_unit_vec(n_sm, n_exact, frac)
                if kinematics._v_dot(cand, n_exact) >= 0.25:
                    n_sm = cand
                    break
        out.append(n_sm)
    return out


def ramp_axis_transitions(
    pass_pts,
    axes,
    col_flags,
    obstacle_pts,
    tool_rad,
    flute_len=25.0,
    clearance=0.25,
    max_rate_deg_per_mm=2.5,
    machine_mode="5Axis_AC",
):
    """Enforce bidirectional look-ahead tilt ramping (deg/mm) around shank-avoided zones & seams.

    - Backward pass (look-ahead): pre-tilts earlier stations smoothly toward an upcoming avoided
      or steeply tilted station so the upper flutes never take a sudden lateral bite into uncut stock.
    - Forward pass (recovery): eases stations smoothly back toward nominal after leaving an
      avoided zone at the same deg/mm rate limit.
    - Every modified station is verified against both ball-hemisphere validity and shank clearance.
    """
    n_pts = len(axes)
    if n_pts < 2 or float(max_rate_deg_per_mm) <= 0.0:
        return list(axes)

    rate = float(max_rate_deg_per_mm)
    cur = [kinematics.project_axis_to_machine_mode(v, machine_mode=machine_mode) for v in axes]
    has_obs = (obstacle_pts is not None and obstacle_pts.shape[0] > 0)

    seg_ds = [
        kinematics._v_len(kinematics._v_sub(pass_pts[i + 1][0], pass_pts[i][0]))
        for i in range(n_pts - 1)
    ]

    def _ang_deg(va, vb):
        return math.degrees(math.acos(max(-1.0, min(1.0, kinematics._v_dot(va, vb)))))

    def _is_safe_axis(idx, v_cand):
        n_exact = kinematics._v_norm(pass_pts[idx][1])
        if kinematics._v_dot(v_cand, n_exact) < 0.15:
            return False
        if has_obs:
            hit, _, _ = check_shank_collision_np(
                pass_pts[idx][0], v_cand, obstacle_pts, tool_rad,
                flute_len=flute_len, clearance=clearance,
            )
            if hit:
                return False
        return True

    def _try_tilt_toward(idx, target_v, target_frac):
        v_base = cur[idx]
        for scale in (1.0, 0.75, 0.5, 0.25):
            f = target_frac * scale
            if f <= 1e-4:
                return False
            cand = kinematics.project_axis_to_machine_mode(
                kinematics.slerp_unit_vec(v_base, target_v, f),
                machine_mode=machine_mode,
            )
            if _is_safe_axis(idx, cand):
                cur[idx] = cand
                return True
        return False

    # 1. Backward look-ahead pass: pre-tilt before upcoming avoided zones or steep seam turns
    for i in range(n_pts - 2, -1, -1):
        if col_flags[i] == 2:
            continue
        max_step = max(0.5, rate * seg_ds[i])
        ang = _ang_deg(cur[i], cur[i + 1])
        if ang > max_step + 1e-3:
            frac = 1.0 - (max_step / ang)
            _try_tilt_toward(i, cur[i + 1], frac)

    # 2. Forward recovery pass: ease smoothly back toward nominal after avoided zones
    for i in range(1, n_pts):
        if col_flags[i] == 2:
            continue
        max_step = max(0.5, rate * seg_ds[i - 1])
        ang = _ang_deg(cur[i - 1], cur[i])
        if ang > max_step + 1e-3:
            frac = 1.0 - (max_step / ang)
            _try_tilt_toward(i, cur[i - 1], frac)

    return cur


# =============================================================================
# 2. POINT GENERATORS: UV FLOWLINE / OCL DROPCUTTER / 3D SURFACE OP WRAPPER
#    Each returns list of (pass_pts, is_reversed) tuples
# =============================================================================

def enforce_top_down_pass_order(passes, zig_zag=True):
    """Reorder passes so cutting starts from the highest +Z side and progresses downward (-Z).

    Keeps the canonical forward tangent t_ref = (-tang if is_rev else +tang) strictly invariant
    to even/odd pass counts (Stepover changes) so Lead Angle and Side Tilt never flip with Stepover:
    - Orders rows from the higher-Z half toward the lower-Z half.
    - Ensures canonical t_ref slopes downward (-Z) when passes have vertical span.
    - When ZigZag is on and row #0 has is_rev=True (e.g. even row count after row reversal),
      reverses BOTH pts and is_rev together so row #0 enters from the top while keeping t_ref identical.
    """
    if not passes:
        return []

    ordered = [(list(pts), bool(is_rev)) for pts, is_rev in passes if len(pts) >= 2]
    if not ordered:
        return []

    def _avg_z(pts):
        return sum(p[0][2] for p in pts) / float(len(pts))

    # 1. Order rows from highest-Z half to lowest-Z half (immune to tiny edge slivers)
    n_ord = len(ordered)
    if n_ord >= 2:
        half = max(1, n_ord // 2)
        z_first = sum(_avg_z(pts) for pts, _ in ordered[:half]) / float(half)
        z_last = sum(_avg_z(pts) for pts, _ in ordered[n_ord - half:]) / float(half)
        if z_first < z_last - 0.05:
            ordered.reverse()

    # 2. Ensure canonical forward tangent t_ref = (-tang if is_rev else +tang) slopes downward (-Z).
    #    Reversing pts WITHOUT flipping is_rev negates t_ref cleanly while keeping ZigZag adjacency.
    fwd_dz_sum = 0.0
    for pts, is_rev in ordered:
        dz = pts[0][0][2] - pts[-1][0][2]
        fwd_dz_sum += (-dz if (zig_zag and is_rev) else dz)
    if fwd_dz_sum < -0.05:
        ordered = [(list(reversed(pts)), is_rev if zig_zag else False) for pts, is_rev in ordered]

    # 3. Normalize row #0 to is_rev=False by reversing BOTH pts AND is_rev together,
    #    which preserves canonical t_ref (and thus Lead/Side Tilt) identically for even and odd counts!
    if zig_zag:
        if ordered[0][1]:
            ordered = [(list(reversed(pts)), not is_rev) for pts, is_rev in ordered]
    else:
        ordered = [(pts, False) for pts, _ in ordered]

    return ordered


def compute_safe_lead_in_pose(
    c0,
    c1,
    v0,
    a0,
    b0,
    c_ang0,
    pivot_len,
    tool_rad,
    machine_mode="5Axis_AC",
    lead_in_mm=1.5,
    obstacle_tris=None,
):
    """Compute a gentle tangential + axial lead-in machine pose (mx, my, mz) at fixed (a0, b0, c_ang0).

    Backs off tangentially before the pass start and lifts slightly along the tool axis so the
    ball cutter eases onto the surface from open air without a vertical plunge witness mark.
    Automatically checks obstacle_tris and falls back to None (pure axial entry) if blocked.
    """
    lead = float(lead_in_mm)
    if lead <= 0.05:
        return None

    v_u = kinematics._v_norm(v0, fallback=(0.0, 0.0, 1.0))
    dc = kinematics._v_sub(c1, c0)
    # Project cut tangent orthogonal to tool axis so backoff stays clean
    t_proj = kinematics._v_sub(dc, kinematics._v_scale(v_u, kinematics._v_dot(dc, v_u)))
    if kinematics._v_len(t_proj) > 1e-5:
        t0 = kinematics._v_norm(t_proj)
    elif kinematics._v_len(dc) > 1e-5:
        t0 = kinematics._v_norm(dc)
    else:
        return None

    min_clear = max(0.05, float(tool_rad) - 0.05)
    search_r = float(tool_rad) + 0.5
    c_lead = None
    for back_f, lift_f in ((1.0, 0.35), (0.5, 0.60)):
        back = lead * back_f
        lift = lead * lift_f
        cand = (
            c0[0] - t0[0] * back + v_u[0] * lift,
            c0[1] - t0[1] * back + v_u[1] * lift,
            c0[2] - t0[2] * back + v_u[2] * lift,
        )
        if obstacle_tris is None or min_dist_to_obstacle_tris(cand, obstacle_tris, search_r) >= min_clear:
            c_lead = cand
            break

    if c_lead is None:
        return None

    p_tip = (
        c_lead[0] - v_u[0] * float(tool_rad),
        c_lead[1] - v_u[1] * float(tool_rad),
        c_lead[2] - v_u[2] * float(tool_rad),
    )
    if machine_mode == "4Axis_A_X":
        return kinematics.rotary_4axis_transform(
            a0, p_tip[0], p_tip[1], p_tip[2], rotary_axis="X", pivot_len=pivot_len
        )
    if machine_mode == "4Axis_B_Y":
        return kinematics.rotary_4axis_transform(
            b0, p_tip[0], p_tip[1], p_tip[2], rotary_axis="Y", pivot_len=pivot_len
        )
    return kinematics.head_head_transform(
        a0, c_ang0, p_tip[0], p_tip[1], p_tip[2], pivot_len=pivot_len
    )


def _measure_curve_arclength_table(eval_fn, p_min, p_max, n_probe=65):
    """Sample eval_fn along [p_min, p_max] and return (params_np, cum_arc_mm_np)."""
    params = np.linspace(float(p_min), float(p_max), max(5, int(n_probe)), dtype=np.float64)
    pts = []
    for val in params:
        try:
            p = eval_fn(float(val))
            pts.append((float(p.x), float(p.y), float(p.z)))
        except Exception:
            return params, np.zeros_like(params)
    arr = np.asarray(pts, dtype=np.float64)
    diffs = arr[1:] - arr[:-1]
    seg_lens = np.sqrt(np.sum(diffs * diffs, axis=1))
    cum = np.concatenate(([0.0], np.cumsum(seg_lens)))
    return params, cum


def _arclength_spaced_params(params_dense, cum_arc, step_mm, min_segs=2, max_segs=1000):
    """Invert a cumulative arc-length table to produce parameters spaced by <= step_mm."""
    total_len = float(cum_arc[-1]) if cum_arc.size > 0 else 0.0
    if total_len < 1e-5:
        n_segs = max(min_segs, 2)
        return np.linspace(float(params_dense[0]), float(params_dense[-1]), n_segs + 1, dtype=np.float64)
    n_segs = max(min_segs, min(max_segs, int(math.ceil(total_len / max(0.05, float(step_mm))))))
    target_s = np.linspace(0.0, total_len, n_segs + 1, dtype=np.float64)
    return np.interp(target_s, cum_arc, params_dense)


def _generate_uv_flowline_passes(targets, obj, tool_rad, stock_allowance):
    """Generate list of ([(ball_center_xyz, surf_normal_xyz), ...], is_reversed).

    In StepoverMM mode (default), measures actual 3D arc length along each face's cross-pass
    and along-pass directions and remaps UV parameters by real millimeter distance, preventing
    B-Spline UV bunching and ensuring tapered blades never exceed target Stepover.
    """
    spacing_mode = str(getattr(obj, "SpacingMode", "StepoverMM"))
    stepover_mm = max(0.05, float(getattr(obj, "Stepover", 1.0)))
    sample_mm = max(0.05, float(getattr(obj, "SampleInterval", 1.0)))
    u_steps = max(4, int(getattr(obj, "USteps", 40)))
    v_steps = max(2, int(getattr(obj, "VSteps", 20)))
    swap_uv = bool(getattr(obj, "SwapUV", False))
    zig_zag = bool(getattr(obj, "ZigZag", True))
    top_down = bool(getattr(obj, "TopDownOrder", True))
    auto_out = bool(getattr(obj, "AutoOutwardNormal", True))
    invert_n = bool(getattr(obj, "InvertNormal", False))
    eff_r = float(tool_rad) + float(stock_allowance)

    face_pass_groups = []
    for parent_obj, _, face in targets:
        face_passes = []
        u_min, u_max, v_min, v_max = face.ParameterRange
        out_sign = cam_common.auto_outward_sign(parent_obj, face) if auto_out else 1.0
        n_sign = -1.0 if (invert_n ^ (out_sign < 0.0)) else 1.0

        outer_min, outer_max = (u_min, u_max) if swap_uv else (v_min, v_max)
        inner_min, inner_max = (v_min, v_max) if swap_uv else (u_min, u_max)

        def _eval_face_pt(o_val, i_val):
            return face.valueAt(o_val, i_val) if swap_uv else face.valueAt(i_val, o_val)

        if spacing_mode == "StepoverMM":
            # Measure cross-pass 3D arc length at 5 stations along the blade and size from the widest station
            best_len = -1.0
            best_p_dense = None
            best_cum = None
            for frac in (0.0, 0.25, 0.5, 0.75, 1.0):
                in_val = inner_min + (inner_max - inner_min) * frac
                p_dense, cum = _measure_curve_arclength_table(
                    lambda ov, iv=in_val: _eval_face_pt(ov, iv),
                    outer_min,
                    outer_max,
                    n_probe=65,
                )
                if float(cum[-1]) > best_len:
                    best_len = float(cum[-1])
                    best_p_dense = p_dense
                    best_cum = cum
            outer_params = _arclength_spaced_params(
                best_p_dense, best_cum, stepover_mm, min_segs=2, max_segs=1000
            )
        else:
            outer_n = u_steps if swap_uv else v_steps
            outer_params = np.linspace(float(outer_min), float(outer_max), outer_n + 1, dtype=np.float64)

        inner_n_fixed = v_steps if swap_uv else u_steps
        reverse = False

        for o_val in outer_params:
            o_f = float(o_val)
            if spacing_mode == "StepoverMM":
                ip_dense, icum = _measure_curve_arclength_table(
                    lambda iv, ov=o_f: _eval_face_pt(ov, iv),
                    inner_min,
                    inner_max,
                    n_probe=49,
                )
                inner_params = _arclength_spaced_params(
                    ip_dense, icum, sample_mm, min_segs=4, max_segs=2000
                )
            else:
                inner_params = np.linspace(float(inner_min), float(inner_max), inner_n_fixed + 1, dtype=np.float64)

            row_segments = []
            cur_seg = []
            for i_val in inner_params:
                i_f = float(i_val)
                u = o_f if swap_uv else i_f
                v = i_f if swap_uv else o_f
                try:
                    p = face.valueAt(u, v)
                    if not face.isInside(p, 0.01, True):
                        if len(cur_seg) >= 2:
                            row_segments.append(cur_seg)
                        cur_seg = []
                        continue
                    n = App.Vector(face.normalAt(u, v)) * n_sign
                    if n.Length < 1e-6:
                        continue
                    n.normalize()
                    c = p + (n * eff_r)
                    cur_seg.append(((c.x, c.y, c.z), (n.x, n.y, n.z)))
                except Exception:
                    if len(cur_seg) >= 2:
                        row_segments.append(cur_seg)
                    cur_seg = []

            if len(cur_seg) >= 2:
                row_segments.append(cur_seg)

            if row_segments:
                is_rev = bool(reverse and zig_zag)
                if is_rev:
                    row_segments.reverse()
                    for seg in row_segments:
                        seg.reverse()
                for seg in row_segments:
                    face_passes.append((seg, is_rev))
                reverse = not reverse

        if face_passes:
            if top_down:
                face_passes = enforce_top_down_pass_order(face_passes, zig_zag=zig_zag)
            max_z_face = max(p[0][2] for pts, _ in face_passes for p in pts)
            face_pass_groups.append((max_z_face, face_passes))

    if top_down and len(face_pass_groups) > 1:
        face_pass_groups.sort(key=lambda item: item[0], reverse=True)

    all_passes = []
    for _, f_passes in face_pass_groups:
        all_passes.extend(f_passes)
    return all_passes


def _nearest_face_normal(point_vec, targets, auto_out=True, invert_n=False):
    """Find the closest point & outward unit normal on any target face to point_vec."""
    best_d = 1e18
    best_n = (0.0, 0.0, 1.0)
    vtx = Part.Vertex(point_vec)
    for parent_obj, _, face in targets:
        try:
            d, pts, _ = face.distToShape(vtx)
            if d < best_d and pts:
                best_d = d
                p_on_face = pts[0][0]
                u, v = face.Surface.parameter(p_on_face)
                n = App.Vector(face.normalAt(u, v))
                if n.Length > 1e-6:
                    n.normalize()
                    out_s = cam_common.auto_outward_sign(parent_obj, face, p_mid=p_on_face, n_unit=n) if auto_out else 1.0
                    sign = -1.0 if (invert_n ^ (out_s < 0.0)) else 1.0
                    n = n * sign
                    best_n = (n.x, n.y, n.z)
        except Exception:
            continue
    return best_n




def compute_slice_frame(pts_xyz, slice_axis="Auto"):
    """Return (n_slice_unit, flow_dir_unit) for plane slicing across stitched faces.

    - 'X', 'Y', 'Z': steps along world X, Y, or Z with flow orthogonal to the slice normal.
    - 'Auto': runs PCA (SVD) on sampled surface points; uses the 2nd principal axis (vh[1])
      as the slice-stepping normal so passes run along the longest spread direction (vh[0]).
    """
    ax = str(slice_axis or "Auto").upper()
    if ax == "X":
        return (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)
    if ax == "Y":
        return (0.0, 1.0, 0.0), (1.0, 0.0, 0.0)
    if ax == "Z":
        return (0.0, 0.0, 1.0), (1.0, 0.0, 0.0)

    arr = np.asarray(pts_xyz, dtype=np.float64)
    if arr.ndim == 2 and arr.shape[0] >= 3:
        centered = arr - arr.mean(axis=0)
        try:
            _, svals, vh = np.linalg.svd(centered, full_matrices=False)
            if vh.shape[0] >= 2 and float(svals[1]) > 1e-4:
                flow = vh[0]
                ns = vh[1]
                # Deterministic sign: dominant component positive
                if flow[int(np.argmax(np.abs(flow)))] < 0.0:
                    flow = -flow
                if ns[int(np.argmax(np.abs(ns)))] < 0.0:
                    ns = -ns
                return (
                    kinematics._v_norm((float(ns[0]), float(ns[1]), float(ns[2])), fallback=(0.0, 1.0, 0.0)),
                    kinematics._v_norm((float(flow[0]), float(flow[1]), float(flow[2])), fallback=(1.0, 0.0, 0.0)),
                )
        except Exception:
            pass
    return (0.0, 1.0, 0.0), (1.0, 0.0, 0.0)


def stitch_slice_polylines(polylines, seam_tol=0.25):
    """Chain separate 3D polylines on a slice plane whose endpoints meet within seam_tol."""
    remaining = [list(pl) for pl in polylines if len(pl) >= 2]
    if len(remaining) <= 1:
        return remaining

    tol = max(1e-4, float(seam_tol))
    stitched = []

    def _dist(a, b):
        return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)

    while remaining:
        chain = remaining.pop(0)
        grew = True
        while grew:
            grew = False
            best_idx = -1
            best_mode = None
            best_d = tol
            head = chain[0]
            tail = chain[-1]
            for idx, cand in enumerate(remaining):
                c0, c1 = cand[0], cand[-1]
                for mode_k, d_val in (
                    ("tail_head", _dist(tail, c0)),
                    ("tail_tail", _dist(tail, c1)),
                    ("head_tail", _dist(head, c1)),
                    ("head_head", _dist(head, c0)),
                ):
                    if d_val <= best_d:
                        best_d = d_val
                        best_idx = idx
                        best_mode = mode_k
            if best_idx >= 0:
                cand = remaining.pop(best_idx)
                if best_mode == "tail_head":
                    chain.extend(cand[1:] if _dist(tail, cand[0]) < 1e-2 else cand)
                elif best_mode == "tail_tail":
                    cand.reverse()
                    chain.extend(cand[1:] if _dist(tail, cand[0]) < 1e-2 else cand)
                elif best_mode == "head_tail":
                    prefix = cand[:-1] if _dist(cand[-1], head) < 1e-2 else cand
                    chain = prefix + chain
                elif best_mode == "head_head":
                    cand.reverse()
                    prefix = cand[:-1] if _dist(cand[-1], head) < 1e-2 else cand
                    chain = prefix + chain
                grew = True
        stitched.append(chain)

    return stitched


def split_polyline_at_creases(pts_with_normals, crease_break_deg=25.0):
    """Split a [(c_xyz, n_xyz), ...] pass wherever adjacent surface normals jump > crease_break_deg."""
    if len(pts_with_normals) < 2:
        return []

    cos_lim = math.cos(math.radians(max(1.0, min(179.0, float(crease_break_deg)))))
    segs = []
    cur = [pts_with_normals[0]]
    for pt in pts_with_normals[1:]:
        prev_n = cur[-1][1]
        cur_n = pt[1]
        if kinematics._v_dot(prev_n, cur_n) < cos_lim:
            if len(cur) >= 2:
                segs.append(cur)
            cur = [pt]
        else:
            cur.append(pt)
    if len(cur) >= 2:
        segs.append(cur)
    return segs


def _eval_face_normal_fast(p_xyz, face_cache, last_idx=-1):
    """Evaluate exact outward unit normal on the closest target face (with AABB & cache fast-path)."""
    px, py, pz = float(p_xyz[0]), float(p_xyz[1]), float(p_xyz[2])
    p_vec = App.Vector(px, py, pz)

    def _try_face(idx):
        _, face, n_sign, bb = face_cache[idx]
        if (
            px < bb[0] - 0.15 or px > bb[1] + 0.15
            or py < bb[2] - 0.15 or py > bb[3] + 0.15
            or pz < bb[4] - 0.15 or pz > bb[5] + 0.15
        ):
            return None
        try:
            u, v = face.Surface.parameter(p_vec)
            p_s = face.valueAt(u, v)
            if p_s.sub(p_vec).Length <= 0.08 and face.isInside(p_s, 0.05, True):
                n = App.Vector(face.normalAt(u, v)) * n_sign
                if n.Length > 1e-6:
                    n.normalize()
                    return (float(n.x), float(n.y), float(n.z))
        except Exception:
            pass
        return None

    if 0 <= last_idx < len(face_cache):
        n_hit = _try_face(last_idx)
        if n_hit is not None:
            return n_hit, last_idx

    for idx in range(len(face_cache)):
        if idx == last_idx:
            continue
        n_hit = _try_face(idx)
        if n_hit is not None:
            return n_hit, idx

    # Fallback: exact distToShape across all target faces
    best_d = 1e18
    best_n = (0.0, 0.0, 1.0)
    best_idx = last_idx
    vtx = Part.Vertex(p_vec)
    for idx, (_, face, n_sign, _) in enumerate(face_cache):
        try:
            d, pts, _ = face.distToShape(vtx)
            if d < best_d and pts:
                best_d = d
                p_on = pts[0][0]
                u, v = face.Surface.parameter(p_on)
                n = App.Vector(face.normalAt(u, v)) * n_sign
                if n.Length > 1e-6:
                    n.normalize()
                    best_n = (float(n.x), float(n.y), float(n.z))
                    best_idx = idx
        except Exception:
            continue
    return best_n, best_idx


def _bboxes_overlap(face_a, face_b, tol=1e-3):
    """Fast AABB pre-filter to skip distant face pairs before exact topological/B-Rep checks."""
    try:
        ba = face_a.BoundBox
        bb = face_b.BoundBox
        return not (
            ba.XMax < bb.XMin - tol
            or bb.XMax < ba.XMin - tol
            or ba.YMax < bb.YMin - tol
            or bb.YMax < ba.YMin - tol
            or ba.ZMax < bb.ZMin - tol
            or bb.ZMax < ba.ZMin - tol
        )
    except Exception:
        return True


def _same_parent_object(parent_a, parent_b):
    if parent_a is None or parent_b is None:
        return False
    if parent_a is parent_b or id(parent_a) == id(parent_b):
        return True
    na = getattr(parent_a, "Name", None)
    nb = getattr(parent_b, "Name", None)
    return bool(na and nb and na == nb)


def faces_touch_or_intersect(parent_a, face_a, parent_b, face_b):
    """Return True only if face_a and face_b share a topological seam edge or truly intersect.

    - Same parent solid: checks exact shared B-Rep edges via edge_a.isSame(edge_b).
      Close faces (e.g. 0.01 mm apart on opposite sides of a thin blade) never produce false positives.
    - Separate parent solids: checks exact B-Rep surface-surface intersection via face_a.section(face_b).
    """
    if face_a is None or face_b is None:
        return False
    if not _bboxes_overlap(face_a, face_b, tol=1e-3):
        return False

    if _same_parent_object(parent_a, parent_b):
        edges_a = getattr(face_a, "Edges", None) or []
        edges_b = getattr(face_b, "Edges", None) or []
        for ea in edges_a:
            for eb in edges_b:
                if ea is eb:
                    return True
                is_same = getattr(ea, "isSame", None)
                if callable(is_same):
                    try:
                        if is_same(eb):
                            return True
                    except Exception:
                        pass
        return False

    # Separate bodies: exact B-Rep intersection
    sec_fn = getattr(face_a, "section", None)
    if callable(sec_fn):
        try:
            sec = sec_fn(face_b)
            if sec is not None and len(getattr(sec, "Edges", None) or []) > 0:
                return True
        except Exception:
            pass
    return False


def group_connected_face_islands(targets):
    """Partition targets [(parent_obj, sub_name, face), ...] into topologically connected islands.

    Preserves selection order within each island and across islands.
    """
    n = len(targets)
    if n <= 1:
        return [list(targets)] if n == 1 else []

    adj = [[] for _ in range(n)]
    for i in range(n):
        pa, _, fa = targets[i]
        for j in range(i + 1, n):
            pb, _, fb = targets[j]
            if faces_touch_or_intersect(pa, fa, pb, fb):
                adj[i].append(j)
                adj[j].append(i)

    visited = [False] * n
    islands = []
    for start in range(n):
        if visited[start]:
            continue
        comp_idx = []
        queue = [start]
        visited[start] = True
        while queue:
            u = queue.pop(0)
            comp_idx.append(u)
            for v in adj[u]:
                if not visited[v]:
                    visited[v] = True
                    queue.append(v)
        comp_idx.sort()
        islands.append([targets[k] for k in comp_idx])
    return islands


def has_touching_or_intersecting_faces(targets):
    """Return True if any two target faces share a topological seam edge or truly intersect."""
    if len(targets) < 2:
        return False
    return any(len(isl) >= 2 for isl in group_connected_face_islands(targets))


def _slice_single_island(
    island_targets,
    stepover_mm,
    sample_mm,
    slice_axis,
    crease_deg,
    zig_zag,
    top_down,
    auto_out,
    invert_n,
    eff_r,
):
    """Slice one connected island of faces with parallel B-Rep planes and stitch seams."""
    face_cache = []
    sample_cloud = []
    faces_only = []
    for parent_obj, _, face in island_targets:
        out_sign = cam_common.auto_outward_sign(parent_obj, face) if auto_out else 1.0
        n_sign = -1.0 if (invert_n ^ (out_sign < 0.0)) else 1.0
        bb = face.BoundBox
        bb_t = (float(bb.XMin), float(bb.XMax), float(bb.YMin), float(bb.YMax), float(bb.ZMin), float(bb.ZMax))
        face_cache.append((parent_obj, face, n_sign, bb_t))
        faces_only.append(face)
        try:
            verts, _ = face.tessellate(0.5)
            if verts:
                sample_cloud.extend((float(v.x), float(v.y), float(v.z)) for v in verts)
        except Exception:
            for v in getattr(face, "Vertexes", []):
                sample_cloud.append((float(v.Point.x), float(v.Point.y), float(v.Point.z)))

    if len(sample_cloud) < 3:
        return [], (0.0, 1.0, 0.0)

    pts_np = np.asarray(sample_cloud, dtype=np.float64)
    n_slice, flow_dir = compute_slice_frame(pts_np, slice_axis=slice_axis)
    n_np = np.array(n_slice, dtype=np.float64)
    projs = pts_np @ n_np
    d_min = float(np.min(projs))
    d_max = float(np.max(projs))
    span = d_max - d_min
    if span < 1e-4:
        return [], n_slice

    eps = min(0.05, 0.1 * stepover_mm, 0.05 * span)
    n_slices = max(2, min(1000, int(math.ceil(span / stepover_mm)) + 1))
    d_vals = np.linspace(d_min + eps, d_max - eps, n_slices, dtype=np.float64)

    comp = Part.makeCompound(faces_only)
    slice_vec = App.Vector(n_slice[0], n_slice[1], n_slice[2])
    seam_tol = max(0.20, min(1.0, sample_mm * 0.5))

    island_passes = []
    reverse = False
    last_face_idx = 0

    for d_val in d_vals:
        try:
            wires = comp.slice(slice_vec, float(d_val))
        except Exception:
            continue
        if not wires:
            continue

        raw_polylines = []
        for w in wires:
            w_len = float(getattr(w, "Length", 0.0))
            if w_len < 0.05:
                continue
            pts_w = None
            try:
                pts_w = w.discretize(Distance=sample_mm)
            except Exception:
                try:
                    n_pts = max(2, int(math.ceil(w_len / sample_mm)) + 1)
                    pts_w = w.discretize(Number=n_pts)
                except Exception:
                    pts_w = None
            if pts_w and len(pts_w) >= 2:
                raw_polylines.append([(float(p.x), float(p.y), float(p.z)) for p in pts_w])

        if not raw_polylines:
            continue

        stitched_pls = stitch_slice_polylines(raw_polylines, seam_tol=seam_tol)

        # Orient each polyline consistently (CCW signed area for closed loops, flow_dir for open curves)
        oriented_pls = []
        close_tol = max(0.5, sample_mm * 1.5)
        for pl in stitched_pls:
            if len(pl) < 2:
                continue
            p_start, p_end = pl[0], pl[-1]
            dp = kinematics._v_sub(p_end, p_start)
            if len(pl) >= 3 and kinematics._v_len(dp) <= close_tol:
                cx = sum(p[0] for p in pl) / float(len(pl))
                cy = sum(p[1] for p in pl) / float(len(pl))
                cz = sum(p[2] for p in pl) / float(len(pl))
                signed_area = 0.0
                for k_pt in range(len(pl) - 1):
                    r0 = (pl[k_pt][0] - cx, pl[k_pt][1] - cy, pl[k_pt][2] - cz)
                    r1 = (pl[k_pt + 1][0] - cx, pl[k_pt + 1][1] - cy, pl[k_pt + 1][2] - cz)
                    signed_area += kinematics._v_dot(kinematics._v_cross(r0, r1), n_slice)
                if signed_area < 0.0:
                    pl = list(reversed(pl))
                mid_proj = kinematics._v_dot((cx, cy, cz), flow_dir)
            else:
                if kinematics._v_dot(dp, flow_dir) < 0.0:
                    pl = list(reversed(pl))
                mid_proj = 0.5 * (
                    kinematics._v_dot(pl[0], flow_dir) + kinematics._v_dot(pl[-1], flow_dir)
                )
            oriented_pls.append((mid_proj, pl))

        oriented_pls.sort(key=lambda item: item[0])

        row_segments = []
        for _, pl in oriented_pls:
            pts_with_n = []
            prev_p = None
            for p_xyz in pl:
                if prev_p is not None and kinematics._v_len(kinematics._v_sub(p_xyz, prev_p)) < 1e-4:
                    continue
                n_xyz, last_face_idx = _eval_face_normal_fast(p_xyz, face_cache, last_idx=last_face_idx)
                c_xyz = (
                    p_xyz[0] + n_xyz[0] * eff_r,
                    p_xyz[1] + n_xyz[1] * eff_r,
                    p_xyz[2] + n_xyz[2] * eff_r,
                )
                pts_with_n.append((c_xyz, n_xyz))
                prev_p = p_xyz

            if len(pts_with_n) >= 2:
                row_segments.extend(split_polyline_at_creases(pts_with_n, crease_break_deg=crease_deg))

        if row_segments:
            is_rev = bool(reverse and zig_zag)
            if is_rev:
                row_segments.reverse()
                for seg in row_segments:
                    seg.reverse()
            for seg in row_segments:
                island_passes.append((seg, is_rev))
            reverse = not reverse

    if top_down and island_passes:
        island_passes = enforce_top_down_pass_order(island_passes, zig_zag=zig_zag)

    return island_passes, n_slice


def _generate_stitched_plane_slice_passes(targets, obj, tool_rad, stock_allowance):
    """Slice connected face islands independently with parallel B-Rep planes to bridge seams & trimmed holes.

    - Partitions selected faces into topologically connected islands so separate blades + fillets
      each get their own optimal Auto PCA slice direction and finish completely before moving on.
    - Breaks passes cleanly wherever the surface normal jumps past CreaseBreakAngle.
    """
    if not targets:
        return []

    stepover_mm = max(0.05, float(getattr(obj, "Stepover", 1.0)))
    sample_mm = max(0.05, float(getattr(obj, "SampleInterval", 1.0)))
    slice_axis = str(getattr(obj, "SliceAxis", "Auto"))
    crease_deg = max(1.0, float(getattr(obj, "CreaseBreakAngle", 25.0)))
    zig_zag = bool(getattr(obj, "ZigZag", True))
    top_down = bool(getattr(obj, "TopDownOrder", True))
    auto_out = bool(getattr(obj, "AutoOutwardNormal", True))
    invert_n = bool(getattr(obj, "InvertNormal", False))
    eff_r = float(tool_rad) + float(stock_allowance)

    islands = group_connected_face_islands(targets)
    island_groups = []
    last_n_slice = (0.0, 1.0, 0.0)

    for isl in islands:
        isl_passes, n_sl = _slice_single_island(
            isl,
            stepover_mm=stepover_mm,
            sample_mm=sample_mm,
            slice_axis=slice_axis,
            crease_deg=crease_deg,
            zig_zag=zig_zag,
            top_down=top_down,
            auto_out=auto_out,
            invert_n=invert_n,
            eff_r=eff_r,
        )
        last_n_slice = n_sl
        if isl_passes:
            max_z_isl = max(p[0][2] for pts, _ in isl_passes for p in pts)
            island_groups.append((max_z_isl, isl_passes))

    if top_down and len(island_groups) > 1:
        island_groups.sort(key=lambda item: item[0], reverse=True)

    all_passes = []
    for _, isl_passes in island_groups:
        all_passes.extend(isl_passes)

    isl_txt = f" in {len(islands)} island(s)" if len(islands) > 1 else ""
    App.Console.PrintMessage(
        f"[My5AxisCAM] StitchedPlaneSlice ({slice_axis}, n=({last_n_slice[0]:.2f},{last_n_slice[1]:.2f},{last_n_slice[2]:.2f})): "
        f"{len(targets)} face(s){isl_txt} -> {len(all_passes)} stitched pass(es) (CreaseBreak={crease_deg:.0f} deg).\n"
    )
    return all_passes

def _capture_viewport_spindle_axis():
    """Return unit world (vx, vy, vz) pointing from the part toward the active 3D viewport camera."""
    if not (App is not None and App.GuiUp and Gui is not None):
        return (0.0, 0.0, 1.0)
    try:
        view = Gui.ActiveDocument.ActiveView if Gui.ActiveDocument else None
        if view is None:
            return (0.0, 0.0, 1.0)
        if hasattr(view, "getViewDirection"):
            vdir = view.getViewDirection()
            vx, vy, vz = -float(vdir.x), -float(vdir.y), -float(vdir.z)
            l = math.sqrt(vx * vx + vy * vy + vz * vz)
            if l > 1e-6:
                return (vx / l, vy / l, vz / l)
        if hasattr(view, "getCameraNode"):
            cam = view.getCameraNode()
            q = cam.orientation.getValue().getValue()
            rot = App.Rotation(q[0], q[1], q[2], q[3])
            z_cam = rot.multVec(App.Vector(0.0, 0.0, 1.0))
            return kinematics._v_norm((float(z_cam.x), float(z_cam.y), float(z_cam.z)))
    except Exception:
        pass
    return (0.0, 0.0, 1.0)


def compute_camera_blended_axis(
    surf_normal,
    v_base,
    cam_axis,
    blend=1.0,
    min_normal_dot=0.20,
    machine_mode="5Axis_AC",
):
    """Blend nominal surface tool axis toward a captured camera axis with a cutting-hemisphere guard.

    - blend = 1.0: holds cam_axis as a calm fixed start angle (auto-avoidance tilts only where needed).
    - 0.0 < blend < 1.0: slerps smoothly from v_base (LeadTilt) toward cam_axis.
    - Guardrail: if the surface wraps past ~78 deg from the blended axis (v . n < min_normal_dot),
      smoothly slerps back toward surf_normal so the cutter shank never dives into the cut surface.
    """
    n_u = kinematics._v_norm(kinematics._to_xyz(surf_normal), fallback=(0.0, 0.0, 1.0))
    v_cam = kinematics.project_axis_to_machine_mode(cam_axis, machine_mode=machine_mode)
    w = max(0.0, min(1.0, float(blend)))

    if w >= 0.999:
        v = v_cam
    elif w <= 1e-4:
        v = kinematics.project_axis_to_machine_mode(v_base, machine_mode=machine_mode)
    else:
        v_b = kinematics.project_axis_to_machine_mode(v_base, machine_mode=machine_mode)
        v = kinematics.project_axis_to_machine_mode(
            kinematics.slerp_unit_vec(v_b, v_cam, w), machine_mode=machine_mode
        )

    min_dot = float(min_normal_dot)
    if kinematics._v_dot(v, n_u) < min_dot:
        n_target = kinematics.project_axis_to_machine_mode(n_u, machine_mode=machine_mode)
        if kinematics._v_dot(n_target, n_u) >= min_dot:
            lo, hi = 0.0, 1.0
            for _ in range(10):
                mid = 0.5 * (lo + hi)
                cand = kinematics.project_axis_to_machine_mode(
                    kinematics.slerp_unit_vec(v, n_target, mid), machine_mode=machine_mode
                )
                if kinematics._v_dot(cand, n_u) >= min_dot:
                    hi = mid
                else:
                    lo = mid
            v = kinematics.project_axis_to_machine_mode(
                kinematics.slerp_unit_vec(v, n_target, hi), machine_mode=machine_mode
            )
        else:
            v = n_target

    return v


def compute_camera_ik_seed(cam_axis, start_c=0.0, machine_mode="5Axis_AC", a_min=-140.0, a_max=140.0):
    """Return initial (seed_a, seed_b, seed_c) from cam_axis so IK starts on the viewed trunnion side."""
    vx, vy, vz = kinematics.project_axis_to_machine_mode(cam_axis, machine_mode=machine_mode)
    if machine_mode == "4Axis_A_X":
        a_deg, _ = kinematics.solve_4axis_angle(vx, vy, vz, rotary_axis="X", prev_angle=0.0)
        return a_deg, 0.0, 0.0
    if machine_mode == "4Axis_B_Y":
        b_deg, _ = kinematics.solve_4axis_angle(vx, vy, vz, rotary_axis="Y", prev_angle=0.0)
        return 0.0, b_deg, 0.0
    a_deg, c_deg, _ = kinematics.solve_ac_angles(
        vx, vy, vz, prev_a=0.0, prev_c=float(start_c), a_min=a_min, a_max=a_max
    )
    return a_deg, 0.0, c_deg


def _generate_ocl_dropcutter_passes(targets, obj, tool_rad, stock_allowance):
    """Pre-index selected faces to average normal +Z, run OCL BallCutter DropCutter, map back."""
    try:
        import ocl
    except ImportError:
        try:
            import opencamlib as ocl
        except ImportError:
            App.Console.PrintWarning(
                "[My5AxisCAM] OCL (OpenCamLib) not found in this FreeCAD build; "
                "falling back to DirectUVFlowline mode.\n"
            )
            return None

    auto_out = bool(getattr(obj, "AutoOutwardNormal", True))
    invert_n = bool(getattr(obj, "InvertNormal", False))
    stepover = max(0.1, float(getattr(obj, "Stepover", 1.0)))
    sample_interval = max(0.1, float(getattr(obj, "SampleInterval", 1.0)))
    zig_zag = bool(getattr(obj, "ZigZag", True))
    eff_r = float(tool_rad) + float(stock_allowance)

    avg_n = App.Vector(0.0, 0.0, 0.0)
    if str(getattr(obj, "TiltMode", "LeadTilt")) == "CameraView" and hasattr(obj, "CameraAxis"):
        ca = getattr(obj, "CameraAxis", None)
        if ca is not None:
            cam_v = App.Vector(float(ca.x), float(ca.y), float(ca.z))
            if cam_v.Length > 1e-6:
                cam_v.normalize()
                avg_n = cam_v

    if avg_n.Length < 1e-6:
        for parent_obj, _, face in targets:
            u0, u1, v0, v1 = face.ParameterRange
            n = App.Vector(face.normalAt(0.5 * (u0 + u1), 0.5 * (v0 + v1)))
            if n.Length > 1e-6:
                n.normalize()
                out_s = cam_common.auto_outward_sign(parent_obj, face) if auto_out else 1.0
                sign = -1.0 if (invert_n ^ (out_s < 0.0)) else 1.0
                avg_n += (n * (sign * max(face.Area, 1.0)))

    if avg_n.Length < 1e-6:
        avg_n = App.Vector(0.0, 0.0, 1.0)
    avg_n.normalize()

    a_align, c_align, _ = kinematics.solve_ac_angles(avg_n.x, avg_n.y, avg_n.z, 0.0, 0.0, a_min=-180.0, a_max=180.0)
    rot_fwd = App.Rotation(App.Vector(1, 0, 0), a_align).multiply(
        App.Rotation(App.Vector(0, 0, 1), c_align)
    )
    rot_inv = rot_fwd.inverted()
    mat_fwd = rot_fwd.toMatrix()

    surf = ocl.STLSurf()
    xmin = ymin = zmin = 1e9
    xmax = ymax = zmax = -1e9
    tri_count = 0

    for _, _, face in targets:
        f_rot = face.copy()
        f_rot.transformShape(mat_fwd)
        verts, tris = f_rot.tessellate(0.05)
        for v in verts:
            if v.x < xmin: xmin = v.x
            if v.x > xmax: xmax = v.x
            if v.y < ymin: ymin = v.y
            if v.y > ymax: ymax = v.y
            if v.z < zmin: zmin = v.z
            if v.z > zmax: zmax = v.z
        for i0, i1, i2 in tris:
            v0, v1, v2 = verts[i0], verts[i1], verts[i2]
            surf.addTriangle(
                ocl.Triangle(
                    ocl.Point(v0.x, v0.y, v0.z),
                    ocl.Point(v1.x, v1.y, v1.z),
                    ocl.Point(v2.x, v2.y, v2.z),
                )
            )
            tri_count += 1

    if tri_count == 0:
        return None

    cutter = ocl.BallCutter(eff_r * 2.0, max(50.0, (zmax - zmin) + 20.0))
    bdc = ocl.BatchDropCutter()
    bdc.setSTL(surf)
    bdc.setCutter(cutter)

    n_rows = max(2, int(math.ceil((ymax - ymin) / stepover)) + 1)
    n_cols = max(2, int(math.ceil((xmax - xmin) / sample_interval)) + 1)
    z_floor = zmin - eff_r - 2.0

    ys = [ymin + (ymax - ymin) * (r / float(n_rows - 1)) for r in range(n_rows)]
    xs = [xmin + (xmax - xmin) * (c / float(n_cols - 1)) for c in range(n_cols)]

    for y in ys:
        for x in xs:
            bdc.appendPoint(ocl.CLPoint(x, y, z_floor))

    bdc.run()
    cl_pts = bdc.getCLPoints()

    all_passes = []
    reverse = False
    idx = 0
    for _ in range(n_rows):
        row_segs = []
        cur_seg = []
        for _ in range(n_cols):
            pt = cl_pts[idx]
            idx += 1
            if pt.z <= z_floor + 0.5:
                if len(cur_seg) >= 2:
                    row_segs.append(cur_seg)
                cur_seg = []
                continue
            c_aligned = App.Vector(pt.x, pt.y, pt.z + eff_r)
            c_part = rot_inv.multVec(c_aligned)
            n_part = _nearest_face_normal(c_part, targets, auto_out=auto_out, invert_n=invert_n)
            cur_seg.append(((c_part.x, c_part.y, c_part.z), n_part))

        if len(cur_seg) >= 2:
            row_segs.append(cur_seg)

        if row_segs:
            is_rev = bool(reverse and zig_zag)
            if is_rev:
                row_segs.reverse()
                for seg in row_segs:
                    seg.reverse()
            for seg in row_segs:
                all_passes.append((seg, is_rev))
            reverse = not reverse

    if bool(getattr(obj, "TopDownOrder", True)) and all_passes:
        all_passes = enforce_top_down_pass_order(all_passes, zig_zag=zig_zag)

    App.Console.PrintMessage(
        f"[My5AxisCAM] OCLDropCutter pre-indexed at A={a_align:.1f}, C={c_align:.1f} deg "
        f"({tri_count} tris, {len(all_passes)} scanline pass(es)).\n"
    )
    return all_passes


def _generate_wrapped_3d_surface_passes(targets, obj, tool_rad):
    """Wrap an existing native FreeCAD 3D Surface op: recover ball centers & look up B-Rep normals."""
    src_op = getattr(obj, "SourceOp", None)
    if src_op is None or not hasattr(src_op, "Path") or not src_op.Path.Commands:
        App.Console.PrintWarning(
            "[My5AxisCAM] Wrap3DSurfaceOp requires a valid SourceOp (3D Surface) with generated Path; "
            "falling back to DirectUVFlowline.\n"
        )
        return None

    auto_out = bool(getattr(obj, "AutoOutwardNormal", True))
    invert_n = bool(getattr(obj, "InvertNormal", False))

    cur = {"X": 0.0, "Y": 0.0, "Z": 50.0}
    passes = []
    cur_seg = []

    for cmd in src_op.Path.Commands:
        cname = cmd.Name.upper()
        params = cmd.Parameters
        for ax in ("X", "Y", "Z"):
            if ax in params:
                cur[ax] = float(params[ax])

        if cname in ("G0", "G00"):
            if len(cur_seg) >= 2:
                passes.append((cur_seg, False))
            cur_seg = []
        elif cname in ("G1", "G01") and any(k in params for k in ("X", "Y", "Z")):
            c_part = App.Vector(cur["X"], cur["Y"], cur["Z"] + float(tool_rad))
            n_part = _nearest_face_normal(c_part, targets, auto_out=auto_out, invert_n=invert_n)
            cur_seg.append(((c_part.x, c_part.y, c_part.z), n_part))

    if len(cur_seg) >= 2:
        passes.append((cur_seg, False))

    App.Console.PrintMessage(
        f"[My5AxisCAM] Wrapped 3D Surface op '{src_op.Label}' into {len(passes)} 5-axis pass(es).\n"
    )
    return passes


# =============================================================================
# 3. FREECAD FEATUREPYTHON PROXY, VIEWPROVIDER & SETTINGS DIALOG
# =============================================================================

class Surface5XProxy:
    def __init__(self, obj):
        obj.Proxy = self
        self._last_porcupine_samples = []
        self._last_stats = {}
        self.init_props(obj, is_restore=False)

    def init_props(self, obj, is_restore=False):
        props = [
            ("App::PropertyBool", "Active", "Path", "Enable or disable this operation", True),
            ("App::PropertyFloat", "PivotLength", "Kinematics", "Tool-tip to rotary pivot length (mm)", 0.0),
            ("App::PropertyFloat", "StartC", "Kinematics", "Starting C-axis angle (deg)", 0.0),
            ("App::PropertyFloat", "AMin", "Kinematics", "Minimum A-axis travel limit (deg)", -140.0),
            ("App::PropertyFloat", "AMax", "Kinematics", "Maximum A-axis travel limit (deg)", 140.0),
            ("App::PropertyFloat", "ClearanceHeight", "Heights", "Safe rapid clearance Z height (mm)", 50.0),
            ("App::PropertyFloat", "SafeHeight", "Heights", "Approach Z height above cut (mm)", 20.0),
            ("App::PropertyFloat", "FeedRate", "Kinematics", "Fallback cutting feedrate (mm/min)", 400.0),
            ("App::PropertyBool", "UseInverseTime", "Kinematics", "Use G93 Inverse Time Feedrate", True),
            ("App::PropertyBool", "ReturnRotaryToZero", "Kinematics", "Return rotary axes to 0 deg at ClearanceHeight after the operation finishes", True),
            ("App::PropertyBool", "PolarPattern", "Pattern", "Repeat toolpath around the active rotary axis (C in 5-axis, A/B in 4-axis)", False),
            ("App::PropertyInteger", "PolarCount", "Pattern", "Number of polar pattern copies", 6),
            ("App::PropertyFloat", "PolarSpan", "Pattern", "Total angular span for polar pattern (deg; 360 = full circle)", 360.0),
            ("App::PropertyBool", "LinearizeNonTCP", "Kinematics", "Recursively subdivide moves for non-TCP accuracy", True),
            ("App::PropertyFloat", "LinearizeTol", "Kinematics", "Max non-TCP part-space midpoint error (mm)", 0.01),
            ("App::PropertyFloat", "LeadAngle", "Orientation", "Lead angle along cut tangent (deg; keeps ball off dead center)", 12.0),
            ("App::PropertyFloat", "TiltAngle", "Orientation", "Cross-cut sideways tilt angle (deg)", 0.0),
            ("App::PropertyFloat", "RadialWeight", "Orientation", "Blend weight for RadialFromAxis hub tilt (0..0.85)", 0.35),
            ("App::PropertyFloat", "CameraBlend", "Orientation", "Blend weight toward CameraAxis in CameraView mode (0..1; 1.0 = fixed camera start angle)", 1.0),
            ("App::PropertyFloat", "PoleAvoidDeg", "Orientation", "Minimum tilt from vertical Z to avoid A=0 C-axis whip (deg)", 3.0),
            ("App::PropertyInteger", "SmoothAxisPasses", "Orientation", "Tool-axis smoothing passes per flowline", 2),
            ("App::PropertyInteger", "USteps", "Sampling", "U grid steps (DirectUVFlowline)", 40),
            ("App::PropertyInteger", "VSteps", "Sampling", "V grid steps (DirectUVFlowline)", 20),
            ("App::PropertyFloat", "Stepover", "Sampling", "Distance between adjacent passes (mm)", 1.0),
            ("App::PropertyFloat", "SampleInterval", "Sampling", "Point spacing along each pass (mm)", 1.0),
            ("App::PropertyFloat", "StockAllowance", "Sampling", "Extra normal stock offset (mm)", 0.0),
            ("App::PropertyBool", "MultiPassRoughing", "Roughing", "Step outward along each station's verified tool axis for multi-pass 3D roughing", False),
            ("App::PropertyFloat", "RoughingStock", "Roughing", "Total roughing stock height along the tool axis above the finish pass (mm)", 3.0),
            ("App::PropertyFloat", "LayerStep", "Roughing", "Maximum depth removed per tool-axis roughing layer (mm)", 1.0),
            ("App::PropertyBool", "ClipRoughingToStock", "Roughing", "Skip outer roughing sample points outside Job.Stock bounding box to avoid air-cutting", True),
            ("App::PropertyBool", "SwapUV", "Sampling", "Swap U/V pass direction (DirectUVFlowline)", False),
            ("App::PropertyBool", "ZigZag", "Sampling", "Alternate pass directions to reduce retracts", True),
            ("App::PropertyBool", "LockZigZagOrientation", "Orientation", "Push-Pull ZigZag: keep same tool lean on return passes instead of flipping 180 deg", True),
            ("App::PropertyBool", "StayDownStepover", "Sampling", "Link adjacent ZigZag passes with a smooth G1 stepover instead of retracting to ClearanceHeight", True),
            ("App::PropertyBool", "TopDownOrder", "Sampling", "Always start passes from the highest +Z side and work downward to avoid deep plunges", True),
            ("App::PropertyFloat", "LeadInLength", "Sampling", "Soft tangential + axial lead-in ramp length on non-stay-down pass entries (mm; 0 = vertical plunge)", 1.5),
            ("App::PropertyBool", "AutoOutwardNormal", "Sampling", "Auto-orient face normals outside parent solid", True),
            ("App::PropertyBool", "InvertNormal", "Sampling", "Flip surface normal direction", False),
            ("App::PropertyBool", "AvoidAdjacentBallGouge", "Safety", "Trim pass points where the ball hemisphere would dig into joined/adjacent faces", True),
            ("App::PropertyBool", "CheckShankCollision", "Safety", "Check tilted cutter shank against non-selected part faces", True),
            ("App::PropertyBool", "AutoTiltAvoidance", "Safety", "Automatically nudge tool tilt away from detected shank collisions", True),
            ("App::PropertyFloat", "FluteLength", "Safety", "Cutter axial length checked for shank collisions (mm)", 25.0),
            ("App::PropertyFloat", "ShankClearance", "Safety", "Radial clearance margin around shank (mm)", 0.25),
            ("App::PropertyLink", "ToolController", "CAM", "Ball-nose Tool Controller", None),
            ("App::PropertyLink", "SourceOp", "CAM", "Optional native 3D Surface op (for Wrap3DSurfaceOp mode)", None),
            ("App::PropertyLinkSubList", "BaseFaces", "CAM", "Target compound-curved faces", []),
        ]
        for ptype, pname, pgroup, pdoc, pval in props:
            if not hasattr(obj, pname):
                obj.addProperty(ptype, pname, pgroup, pdoc)
                setattr(obj, pname, pval)

        if not hasattr(obj, "CreaseBreakAngle"):
            obj.addProperty(
                "App::PropertyFloat",
                "CreaseBreakAngle",
                "Sampling",
                "Break stitched slice passes where surface normal jumps more than this angle (deg)",
            )
            obj.CreaseBreakAngle = 25.0

        _surface_modes = ["DirectUVFlowline", "StitchedPlaneSlice", "OCLDropCutter", "Wrap3DSurfaceOp"]
        if not hasattr(obj, "SurfaceMode"):
            obj.addProperty("App::PropertyEnumeration", "SurfaceMode", "Sampling", "Point generation backend")
            obj.SurfaceMode = _surface_modes
            obj.SurfaceMode = "DirectUVFlowline"
        else:
            try:
                cur_m = str(obj.SurfaceMode)
                if "StitchedPlaneSlice" not in obj.getEnumerationsOfProperty("SurfaceMode"):
                    obj.SurfaceMode = _surface_modes
                    obj.SurfaceMode = cur_m if cur_m in _surface_modes else "DirectUVFlowline"
            except Exception:
                pass

        if not hasattr(obj, "SliceAxis"):
            obj.addProperty(
                "App::PropertyEnumeration",
                "SliceAxis",
                "Sampling",
                "Slicing plane stepping direction for StitchedPlaneSlice (Auto PCA, X, Y, or Z)",
            )
            obj.SliceAxis = ["Auto", "X", "Y", "Z"]
            obj.SliceAxis = "Auto"

        if not hasattr(obj, "SpacingMode"):
            obj.addProperty(
                "App::PropertyEnumeration",
                "SpacingMode",
                "Sampling",
                "StepoverMM (true 3D millimeter arc-length spacing) or FixedUVCount (legacy UV grid counts)",
            )
            obj.SpacingMode = ["StepoverMM", "FixedUVCount"]
            obj.SpacingMode = "FixedUVCount" if is_restore else "StepoverMM"

        if not hasattr(obj, "CameraAxis"):
            obj.addProperty(
                "App::PropertyVector",
                "CameraAxis",
                "Orientation",
                "Captured 3D viewport spindle start direction for CameraView tilt mode",
            )
            obj.CameraAxis = App.Vector(0.0, 0.0, 1.0) if App is not None else (0.0, 0.0, 1.0)

        _tilt_modes = ["LeadTilt", "RadialFromAxis", "FixedWorldTilt", "CameraView"]
        if not hasattr(obj, "TiltMode"):
            obj.addProperty("App::PropertyEnumeration", "TiltMode", "Orientation", "5-axis tool tilt strategy")
            obj.TiltMode = _tilt_modes
            obj.TiltMode = "LeadTilt"
        else:
            try:
                cur_tm = str(obj.TiltMode)
                if "CameraView" not in obj.getEnumerationsOfProperty("TiltMode"):
                    obj.TiltMode = _tilt_modes
                    obj.TiltMode = cur_tm if cur_tm in _tilt_modes else "LeadTilt"
            except Exception:
                pass

        if not hasattr(obj, "MachineMode"):
            obj.addProperty(
                "App::PropertyEnumeration",
                "MachineMode",
                "Kinematics",
                "Machine rotary mode: 5Axis_AC (A+C), 4Axis_A_X (A around X), or 4Axis_B_Y (B around Y)",
            )
            obj.MachineMode = ["5Axis_AC", "4Axis_A_X", "4Axis_B_Y"]
            obj.MachineMode = "5Axis_AC"

    def onDocumentRestored(self, obj):
        self._last_porcupine_samples = []
        self._last_stats = {}
        self.init_props(obj, is_restore=True)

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

        targets = cam_common.collect_target_faces(obj)
        if not targets:
            obj.Path = Path.Path([])
            return

        tool_rad, is_ball, tool_lbl = _get_tool_info(obj)
        if not is_ball:
            App.Console.PrintWarning(
                f"[My5AxisCAM] 5X Surf (Exp): Active tool '{tool_lbl}' does not appear to be a Ball-Nose "
                f"endmill! Tilted point-milling math assumes a hemispherical ball tip (R={tool_rad:.2f} mm).\n"
            )

        feed_mm_min = cam_common.get_feedrate_mm_min(obj, default=400.0)
        f_norm_internal = round(feed_mm_min / 60.0, 4)
        pivot_len = float(obj.PivotLength)
        a_min, a_max = float(obj.AMin), float(obj.AMax)
        start_c = float(obj.StartC)
        machine_mode = str(getattr(obj, "MachineMode", "5Axis_AC"))
        lead_deg = float(obj.LeadAngle)
        tilt_deg = float(obj.TiltAngle)
        tilt_mode = str(getattr(obj, "TiltMode", "LeadTilt"))
        radial_w = float(getattr(obj, "RadialWeight", 0.35))
        cam_blend = max(0.0, min(1.0, float(getattr(obj, "CameraBlend", 1.0))))
        cam_axis_prop = getattr(obj, "CameraAxis", None)
        cam_axis_xyz = (
            kinematics._v_norm(kinematics._to_xyz(cam_axis_prop), fallback=(0.0, 0.0, 1.0))
            if cam_axis_prop is not None
            else (0.0, 0.0, 1.0)
        )
        pole_avoid = float(getattr(obj, "PoleAvoidDeg", 3.0))
        smooth_passes = int(getattr(obj, "SmoothAxisPasses", 2))
        lin_nontcp = bool(getattr(obj, "LinearizeNonTCP", True))
        lin_tol = max(0.001, float(getattr(obj, "LinearizeTol", 0.01)))
        use_g93 = bool(getattr(obj, "UseInverseTime", True))
        stock_allow = float(getattr(obj, "StockAllowance", 0.0))
        lock_zz_ori = bool(getattr(obj, "LockZigZagOrientation", True))
        stay_down = bool(getattr(obj, "StayDownStepover", True))
        lead_in_mm = max(0.0, float(getattr(obj, "LeadInLength", 1.5)))
        avoid_ball_gouge = bool(getattr(obj, "AvoidAdjacentBallGouge", True))
        check_col = bool(getattr(obj, "CheckShankCollision", True))
        auto_avoid = bool(getattr(obj, "AutoTiltAvoidance", True))
        flute_len = float(getattr(obj, "FluteLength", 25.0))
        shank_clr = float(getattr(obj, "ShankClearance", 0.25))

        mode = str(getattr(obj, "SurfaceMode", "DirectUVFlowline"))
        multi_rough = bool(getattr(obj, "MultiPassRoughing", False))
        rough_stock = max(0.0, float(getattr(obj, "RoughingStock", 3.0)))
        layer_step = max(0.05, float(getattr(obj, "LayerStep", 1.0)))
        clip_to_stock = bool(getattr(obj, "ClipRoughingToStock", True))
        # Outer-to-inner axial offsets along each station's verified tool axis (ending at 0.0)
        layer_offsets = build_surface_layer_allowances(
            0.0, multi_pass=multi_rough, roughing_stock=rough_stock, layer_step=layer_step
        )

        parent_job = cam_common.find_parent_job(obj)
        stock_cyl = cam_common.get_stock_cylinder_info(parent_job) if (multi_rough and clip_to_stock) else None
        stock_bbox = cam_common.get_stock_bbox_tuple(parent_job) if (multi_rough and clip_to_stock and stock_cyl is None) else None
        obstacle_tris = (
            cam_common.build_obstacle_triangles(targets, job=parent_job, deflection=0.2, include_normals=True)
            if avoid_ball_gouge
            else None
        )
        obstacle_pts = (
            cam_common.build_obstacle_point_cloud(targets, job=parent_job)
            if check_col
            else np.empty((0, 3), dtype=np.float32)
        )

        # Step A: Generate final-surface passes ONCE at StockAllowance and protect against adjacent faces
        raw_passes = None
        if mode == "StitchedPlaneSlice":
            raw_passes = _generate_stitched_plane_slice_passes(targets, obj, tool_rad, stock_allow)
        elif mode == "OCLDropCutter":
            raw_passes = _generate_ocl_dropcutter_passes(targets, obj, tool_rad, stock_allow)
        elif mode == "Wrap3DSurfaceOp":
            raw_passes = _generate_wrapped_3d_surface_passes(targets, obj, tool_rad)
        if raw_passes is None:
            raw_passes = _generate_uv_flowline_passes(targets, obj, tool_rad, stock_allow)

        total_gouge_trimmed = 0
        total_fillet_rolled = 0
        if raw_passes and avoid_ball_gouge and obstacle_tris is not None:
            eff_ball_r = float(tool_rad) + float(stock_allow)
            raw_passes, total_gouge_trimmed, total_fillet_rolled = trim_passes_against_obstacles(
                raw_passes, obstacle_tris, eff_ball_r, edge_tol=0.05
            )

        # Step B: Solve & verify collision-free tool axes ONCE on the base passes
        base_passes = []
        total_col_hits = 0
        total_col_resolved = 0

        for pass_pts, is_rev in (raw_passes or []):
            if len(pass_pts) < 2:
                continue

            nom_axes = []
            n_pts = len(pass_pts)
            ref_win_mm = min(18.0, max(6.0, 6.0 * smooth_passes)) if smooth_passes > 0 else 0.0
            ref_normals = smooth_axis_reference_normals(pass_pts, window_mm=ref_win_mm)
            for i in range(n_pts):
                c_xyz, n_exact = pass_pts[i]
                n_ref = ref_normals[i]
                if i == 0:
                    tang = kinematics._v_sub(pass_pts[1][0], c_xyz)
                elif i == n_pts - 1:
                    tang = kinematics._v_sub(c_xyz, pass_pts[i - 1][0])
                else:
                    tang = kinematics._v_sub(pass_pts[i + 1][0], pass_pts[i - 1][0])

                if is_rev and lock_zz_ori:
                    tang = (-tang[0], -tang[1], -tang[2])

                if tilt_mode == "CameraView":
                    v_base = (
                        kinematics.compute_tilted_tool_axis(
                            n_ref,
                            tangent=tang,
                            lead_deg=lead_deg,
                            tilt_deg=tilt_deg,
                            tilt_mode="LeadTilt",
                            point_xyz=c_xyz,
                            radial_weight=0.0,
                            pole_avoid_deg=pole_avoid,
                            machine_mode=machine_mode,
                        )
                        if cam_blend < 0.999
                        else cam_axis_xyz
                    )
                    v_ax = compute_camera_blended_axis(
                        n_exact,
                        v_base,
                        cam_axis_xyz,
                        blend=cam_blend,
                        min_normal_dot=0.20,
                        machine_mode=machine_mode,
                    )
                else:
                    v_ax = kinematics.compute_tilted_tool_axis(
                        n_ref,
                        tangent=tang,
                        lead_deg=lead_deg,
                        tilt_deg=tilt_deg,
                        tilt_mode=tilt_mode,
                        point_xyz=c_xyz,
                        radial_weight=radial_w,
                        pole_avoid_deg=pole_avoid,
                        machine_mode=machine_mode,
                    )
                nom_axes.append(v_ax)

            axes = smooth_axis_sequence(nom_axes, passes=smooth_passes)
            if machine_mode != "5Axis_AC":
                axes = [kinematics.project_axis_to_machine_mode(ax, machine_mode=machine_mode) for ax in axes]

            col_flags = [0] * n_pts  # 0=clean, 1=auto-avoided nudge, 2=unresolved collision
            if check_col and obstacle_pts.shape[0] > 0:
                safe_axes = []
                any_nudged = False
                for i in range(n_pts):
                    c_xyz, n_xyz = pass_pts[i]
                    v_ax = axes[i]
                    c_flag = 0
                    if auto_avoid:
                        v_ax, hit, resolved = resolve_shank_collision_tilt(
                            c_xyz, v_ax, n_xyz, obstacle_pts, tool_rad,
                            flute_len=flute_len, clearance=shank_clr,
                            prev_axis=(safe_axes[-1] if safe_axes else None),
                            machine_mode=machine_mode,
                            a_min=a_min,
                            a_max=a_max,
                        )
                        if hit:
                            total_col_hits += 1
                            if resolved:
                                total_col_resolved += 1
                                c_flag = 1
                                any_nudged = True
                            else:
                                c_flag = 2
                    else:
                        hit, _, _ = check_shank_collision_np(
                            c_xyz, v_ax, obstacle_pts, tool_rad,
                            flute_len=flute_len, clearance=shank_clr,
                        )
                        if hit:
                            total_col_hits += 1
                            c_flag = 2
                    safe_axes.append(v_ax)
                    col_flags[i] = c_flag

                if any_nudged:
                    ramped_axes = ramp_axis_transitions(
                        pass_pts,
                        safe_axes,
                        col_flags,
                        obstacle_pts,
                        tool_rad,
                        flute_len=flute_len,
                        clearance=shank_clr,
                        max_rate_deg_per_mm=2.5,
                        machine_mode=machine_mode,
                    )
                    if smooth_passes > 0:
                        cand_axes = smooth_axis_sequence(ramped_axes, passes=1)
                        if machine_mode != "5Axis_AC":
                            cand_axes = [
                                kinematics.project_axis_to_machine_mode(ax, machine_mode=machine_mode)
                                for ax in cand_axes
                            ]
                        verified_axes = []
                        for i in range(n_pts):
                            c_xyz, n_xyz = pass_pts[i]
                            if col_flags[i] == 2 or kinematics._v_dot(cand_axes[i], kinematics._v_norm(n_xyz)) < 0.15:
                                verified_axes.append(ramped_axes[i])
                                continue
                            s_hit, _, _ = check_shank_collision_np(
                                c_xyz, cand_axes[i], obstacle_pts, tool_rad,
                                flute_len=flute_len, clearance=shank_clr,
                            )
                            verified_axes.append(ramped_axes[i] if s_hit else cand_axes[i])
                        axes = verified_axes
                    else:
                        axes = ramped_axes
                else:
                    axes = safe_axes
            elif smooth_passes > 0:
                axes = ramp_axis_transitions(
                    pass_pts,
                    axes,
                    col_flags,
                    None,
                    tool_rad,
                    flute_len=flute_len,
                    clearance=shank_clr,
                    max_rate_deg_per_mm=3.5,
                    machine_mode=machine_mode,
                )

            base_passes.append((pass_pts, axes, col_flags))

        # Step C: Offset outer-to-inner along each station's verified tool axis (d -> 0.0) and solve IK
        solved_passes = []
        porcupine_samples = []
        max_pose_z = -1e9
        total_clamped = 0
        total_lin_added = 0
        total_air_clipped = 0
        cos_jump_thresh = math.cos(math.radians(20.0))

        for layer_idx, axial_off in enumerate(layer_offsets):
            is_final_layer = (layer_idx == len(layer_offsets) - 1)
            layer_passes, n_air = offset_and_clip_tool_axis_passes(
                base_passes,
                axial_off,
                stock_bbox=(stock_bbox if clip_to_stock else None),
                tool_rad=tool_rad,
                margin=0.5,
                stock_cyl=(stock_cyl if clip_to_stock else None),
            )
            total_air_clipped += n_air
            if not layer_passes:
                continue

            # Track previous pass start & end rotary states per layer (reset at ClearanceHeight between layers)
            if tilt_mode == "CameraView":
                init_seed_abc = compute_camera_ik_seed(
                    cam_axis_xyz,
                    start_c=start_c,
                    machine_mode=machine_mode,
                    a_min=a_min,
                    a_max=a_max,
                )
            else:
                init_seed_abc = (0.0, 0.0, start_c)
            prev_pass_start_abc = init_seed_abc
            prev_pass_end_abc = init_seed_abc
            prev_pass_start_cxyz = None
            prev_pass_end_cxyz = None

            for pass_pts, axes, col_flags in layer_passes:
                if len(pass_pts) < 2:
                    continue

                c_first = pass_pts[0][0]
                if prev_pass_start_cxyz is not None and prev_pass_end_cxyz is not None:
                    d_to_end = kinematics._v_len(kinematics._v_sub(c_first, prev_pass_end_cxyz))
                    d_to_start = kinematics._v_len(kinematics._v_sub(c_first, prev_pass_start_cxyz))
                    seed_a, seed_b, seed_c = prev_pass_end_abc if d_to_end <= d_to_start else prev_pass_start_abc
                else:
                    seed_a, seed_b, seed_c = init_seed_abc

                cur_a, cur_b, cur_c = seed_a, seed_b, seed_c
                pass_poses = []
                prev_c_xyz = None
                prev_v_ax = None

                for (c_xyz, _), v_ax, c_flag in zip(pass_pts, axes, col_flags):
                    mx, my, mz, ma, mb, mc, p_tip, clamped = kinematics.calculate_ball_pose(
                        c_xyz, v_ax,
                        prev_a=cur_a, prev_b=cur_b, prev_c=cur_c,
                        pivot_len=pivot_len, tool_rad=tool_rad,
                        a_min=a_min, a_max=a_max, machine_mode=machine_mode,
                    )
                    if clamped:
                        total_clamped += 1
                    pose = (mx, my, mz, ma, mb, mc, p_tip)

                    # Record porcupine diagnostic sample (all warnings/errors across layers + normal on final layer)
                    st = 2 if (clamped or c_flag == 2) else c_flag
                    if st == 0 and prev_v_ax is not None and kinematics._v_dot(v_ax, prev_v_ax) < cos_jump_thresh:
                        st = 1
                    if is_final_layer or st > 0:
                        porcupine_samples.append((kinematics._to_xyz(p_tip), v_ax, st))

                    if lin_nontcp and pass_poses and prev_c_xyz is not None:
                        sub_poses = kinematics.subdivide_5axis_segment(
                            prev_c_xyz,
                            prev_v_ax,
                            pass_poses[-1],
                            c_xyz,
                            v_ax,
                            pose,
                            pivot_len=pivot_len,
                            tool_rad=tool_rad,
                            is_ball=True,
                            lin_tol_mm=lin_tol,
                            a_min=a_min,
                            a_max=a_max,
                            machine_mode=machine_mode,
                        )
                        total_lin_added += max(0, len(sub_poses) - 1)
                        for sp in sub_poses:
                            if sp[2] > max_pose_z:
                                max_pose_z = sp[2]
                            pass_poses.append(sp)
                        last_sp = sub_poses[-1]
                        cur_a, cur_b, cur_c = last_sp[3], last_sp[4], last_sp[5]
                    else:
                        if mz > max_pose_z:
                            max_pose_z = mz
                        cur_a, cur_b, cur_c = ma, mb, mc
                        pass_poses.append(pose)

                    prev_c_xyz = c_xyz
                    prev_v_ax = v_ax

                if len(pass_poses) >= 2:
                    solved_passes.append(
                        {
                            "poses": pass_poses,
                            "c_start": pass_pts[0][0],
                            "c_next": pass_pts[1][0],
                            "c_end": pass_pts[-1][0],
                            "v_start": axes[0],
                            "v_end": axes[-1],
                            "layer_idx": layer_idx,
                        }
                    )
                    prev_pass_start_abc = (pass_poses[0][3], pass_poses[0][4], pass_poses[0][5])
                    prev_pass_end_abc = (pass_poses[-1][3], pass_poses[-1][4], pass_poses[-1][5])
                    prev_pass_start_cxyz = pass_pts[0][0]
                    prev_pass_end_cxyz = pass_pts[-1][0]

        if total_fillet_rolled > 0 or total_gouge_trimmed > 0:
            App.Console.PrintMessage(
                f"[My5AxisCAM] 5X Surf (Exp) Adjacent-Face Guard: rolled {total_fillet_rolled} point(s) "
                f"onto root fillet, trimmed {total_gouge_trimmed} unreachable point(s).\n"
            )
        if total_air_clipped > 0:
            App.Console.PrintMessage(
                f"[My5AxisCAM] 5X Surf (Exp) Roughing Air-Cut Trim: skipped {total_air_clipped} point(s) outside Job.Stock.\n"
            )

        self._last_porcupine_samples = porcupine_samples
        self._last_stats = {
            "layers": len(layer_offsets),
            "passes": len(solved_passes),
            "clamped": total_clamped,
            "col_hits": total_col_hits,
            "col_unresolved": total_col_hits - total_col_resolved,
            "clipped": total_air_clipped,
        }

        if not solved_passes:
            App.Console.PrintWarning(
                "[My5AxisCAM] 5X Surf (Exp): no valid passes generated (check tool radius / stock bounds).\n"
            )
            obj.Path = Path.Path([])
            return

        if total_clamped > 0:
            App.Console.PrintWarning(
                f"[My5AxisCAM] 5X Surf (Exp): {total_clamped} step(s) clamped to A [{a_min:.1f}, {a_max:.1f}] deg.\n"
            )
        if total_col_hits > 0:
            unresolved = total_col_hits - total_col_resolved
            msg = (
                f"[My5AxisCAM] 5X Surf (Exp) Shank Check: {total_col_hits} collision(s) detected, "
                f"{total_col_resolved} auto-avoided, {unresolved} remaining — verify in 5X Sim!\n"
            )
            if unresolved > 0:
                App.Console.PrintWarning(msg)
            else:
                App.Console.PrintMessage(msg)

        stock_corners = cam_common.get_stock_corners(parent_job)
        stock_swing_z = cam_common.compute_stock_swing_clearance(stock_corners, pivot_len=pivot_len, margin=5.0)
        clearance_z = round(max(float(obj.ClearanceHeight), max_pose_z + 5.0, stock_swing_z), 4)
        safe_z = round(float(obj.SafeHeight), 4)
        max_stay_dist = max(6.0, float(tool_rad) * 3.0)

        header_cmds = [
            Path.Command("G17"),
            Path.Command("G90"),
            Path.Command("G21"),
            Path.Command("G94"),
            Path.Command("G0", {"Z": clearance_z}),
        ]
        cmds = []

        in_g93 = False
        stay_down_links = 0
        prev_pass_info = None

        def _rot_dict(a_val, b_val, c_val):
            if machine_mode == "4Axis_A_X":
                return {"A": round(a_val, 4)}
            if machine_mode == "4Axis_B_Y":
                return {"B": round(b_val, 4)}
            return {"A": round(a_val, 4), "C": round(c_val, 4)}

        def _emit_cut_move(mx, my, mz, ma, mb, mc, p_tip, prev_tip, prev_a, prev_b, prev_c):
            if use_g93:
                d_part = p_tip.sub(prev_tip).Length if hasattr(p_tip, "sub") else kinematics._v_len(
                    kinematics._v_sub(p_tip, prev_tip)
                )
                d_rot = max(abs(ma - prev_a), abs(mb - prev_b), abs(mc - prev_c))
                f_inv = kinematics.compute_inverse_time_feed(
                    d_part, feed_mm_min, delta_rot_deg=d_rot
                )
                f_val = round(f_inv / 60.0, 5)
            else:
                f_val = f_norm_internal
            params = {"X": round(mx, 4), "Y": round(my, 4), "Z": round(mz, 4)}
            params.update(_rot_dict(ma, mb, mc))
            params["F"] = f_val
            cmds.append(Path.Command("G1", params))

        for p_idx, pinfo in enumerate(solved_passes):
            poses = pinfo["poses"]
            x0, y0, z0, a0, b0, c0, p_tip0 = poses[0]

            can_stay_down = False
            if (
                p_idx > 0
                and stay_down
                and prev_pass_info is not None
                and pinfo.get("layer_idx", 0) == prev_pass_info.get("layer_idx", 0)
            ):
                prev_end_pose = prev_pass_info["poses"][-1]
                d_step = kinematics._v_len(kinematics._v_sub(pinfo["c_start"], prev_pass_info["c_end"]))
                da_step = abs(a0 - prev_end_pose[3])
                db_step = abs(b0 - prev_end_pose[4])
                dc_step = abs(c0 - prev_end_pose[5])
                if d_step <= max_stay_dist and da_step <= 15.0 and db_step <= 15.0 and dc_step <= 25.0:
                    can_stay_down = True

            if can_stay_down:
                stay_down_links += 1
                prev_end_pose = prev_pass_info["poses"][-1]
                if use_g93 and not in_g93:
                    cmds.append(Path.Command("G93"))
                    in_g93 = True

                if lin_nontcp:
                    link_poses = kinematics.subdivide_5axis_segment(
                        prev_pass_info["c_end"],
                        prev_pass_info["v_end"],
                        prev_end_pose,
                        pinfo["c_start"],
                        pinfo["v_start"],
                        poses[0],
                        pivot_len=pivot_len,
                        tool_rad=tool_rad,
                        is_ball=True,
                        lin_tol_mm=lin_tol,
                        a_min=a_min,
                        a_max=a_max,
                        machine_mode=machine_mode,
                    )
                else:
                    link_poses = [poses[0]]

                prev_tip = prev_end_pose[6]
                prev_a, prev_b, prev_c = prev_end_pose[3], prev_end_pose[4], prev_end_pose[5]
                for lx, ly, lz, la, lb, lc, l_tip in link_poses:
                    _emit_cut_move(lx, ly, lz, la, lb, lc, l_tip, prev_tip, prev_a, prev_b, prev_c)
                    prev_tip, prev_a, prev_b, prev_c = l_tip, la, lb, lc
            else:
                if in_g93:
                    cmds.append(Path.Command("G94"))
                    in_g93 = False
                if p_idx > 0:
                    cmds.append(Path.Command("G0", {"Z": clearance_z}))
                cmds.append(Path.Command("G0", _rot_dict(a0, b0, c0)))
                lead_pose = compute_safe_lead_in_pose(
                    pinfo["c_start"],
                    pinfo["c_next"],
                    pinfo["v_start"],
                    a0,
                    b0,
                    c0,
                    pivot_len=pivot_len,
                    tool_rad=tool_rad,
                    machine_mode=machine_mode,
                    lead_in_mm=lead_in_mm,
                    obstacle_tris=obstacle_tris,
                )
                rot_stock_zmax = cam_common.compute_tilted_stock_zmax(
                    stock_corners, a0, b0, c0, pivot_len=pivot_len, machine_mode=machine_mode
                )
                if lead_pose is not None:
                    lx, ly, lz = lead_pose
                    cmds.append(Path.Command("G0", {"X": round(lx, 4), "Y": round(ly, 4)}))
                    approach_z = max(
                        safe_z,
                        (rot_stock_zmax + 3.0) if rot_stock_zmax is not None else safe_z,
                        max(z0, lz) + 3.0,
                    )
                    if approach_z > max(z0, lz) + 0.5 and approach_z < clearance_z - 0.5:
                        cmds.append(Path.Command("G0", {"Z": round(approach_z, 4)}))
                    cmds.append(
                        Path.Command(
                            "G1",
                            {"X": round(lx, 4), "Y": round(ly, 4), "Z": round(lz, 4), "F": f_norm_internal},
                        )
                    )
                    cmds.append(
                        Path.Command(
                            "G1",
                            {"X": round(x0, 4), "Y": round(y0, 4), "Z": round(z0, 4), "F": f_norm_internal},
                        )
                    )
                else:
                    cmds.append(Path.Command("G0", {"X": round(x0, 4), "Y": round(y0, 4)}))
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
                if use_g93:
                    cmds.append(Path.Command("G93"))
                    in_g93 = True
                prev_tip = p_tip0
                prev_a, prev_b, prev_c = a0, b0, c0

            for mx, my, mz, ma, mb, mc, p_tip in poses[1:]:
                _emit_cut_move(mx, my, mz, ma, mb, mc, p_tip, prev_tip, prev_a, prev_b, prev_c)
                prev_tip = p_tip
                prev_a, prev_b, prev_c = ma, mb, mc

            prev_pass_info = pinfo

        if in_g93:
            cmds.append(Path.Command("G94"))
        if bool(getattr(obj, "PolarPattern", False)) and int(getattr(obj, "PolarCount", 1)) >= 2:
            cmds = kinematics.apply_polar_pattern_to_commands(
                cmds,
                machine_mode=machine_mode,
                count=int(getattr(obj, "PolarCount", 6)),
                span_deg=float(getattr(obj, "PolarSpan", 360.0)),
                clearance_z=clearance_z,
                path_mod=Path,
            )
        final_cmds = header_cmds + cmds
        final_cmds.append(Path.Command("G0", {"Z": clearance_z}))
        if bool(getattr(obj, "ReturnRotaryToZero", True)):
            final_cmds.append(Path.Command("G0", _rot_dict(0.0, 0.0, 0.0)))
        obj.Path = Path.Path(final_cmds)

        layer_str = f"{len(layer_offsets)} tool-axis layer(s), " if len(layer_offsets) > 1 else ""
        App.Console.PrintMessage(
            f"[My5AxisCAM] 5X Surf (Exp) [{mode} / {tilt_mode}]: {layer_str}{len(solved_passes)} pass(es), "
            f"{stay_down_links} stay-down stepover(s), +{total_lin_added} non-TCP linearized pts, "
            f"Lead={lead_deg:.1f} deg, Tilt={tilt_deg:.1f} deg.\n"
        )


class Surface5XViewProvider:
    def __init__(self, vobj):
        vobj.Proxy = self

    def setEdit(self, vobj, mode):
        open_surface_dialog(vobj.Object)
        return False

    def getIcon(self):
        return cam_common.icon_path("icon_surface_exp.svg")

    def dumps(self):
        return None

    def loads(self, state):
        return None

    def __getstate__(self):
        return None

    def __setstate__(self, state):
        return None


_SURFACE_SNAPSHOT_PROPS = (
    "ToolController",
    "BaseFaces",
    "SurfaceMode",
    "SliceAxis",
    "CreaseBreakAngle",
    "SpacingMode",
    "USteps",
    "VSteps",
    "Stepover",
    "SampleInterval",
    "StockAllowance",
    "MultiPassRoughing",
    "RoughingStock",
    "LayerStep",
    "ClipRoughingToStock",
    "SwapUV",
    "ZigZag",
    "LockZigZagOrientation",
    "StayDownStepover",
    "TopDownOrder",
    "LeadInLength",
    "InvertNormal",
    "TiltMode",
    "CameraAxis",
    "CameraBlend",
    "LeadAngle",
    "TiltAngle",
    "RadialWeight",
    "SmoothAxisPasses",
    "LinearizeTol",
    "FluteLength",
    "ClearanceHeight",
    "AvoidAdjacentBallGouge",
    "CheckShankCollision",
    "AutoTiltAvoidance",
    "LinearizeNonTCP",
    "UseInverseTime",
    "ReturnRotaryToZero",
    "PolarPattern",
    "PolarCount",
    "PolarSpan",
    "MachineMode",
    "PivotLength",
    "AMin",
    "AMax",
    "FeedRate",
)


class Surface5XDialog(QtWidgets.QDialog if QtWidgets else object):
    _ENGINES = [
        ("DirectUVFlowline", "Surface Flowlines (Built-In)"),
        ("StitchedPlaneSlice", "Stitched Plane Slices (Multi-Face / Trimmed)"),
        ("OCLDropCutter", "Drop-Cutter Scanlines (OpenCamLib)"),
    ]
    _SLICE_AXES = [
        ("Auto", "Auto (Follow Longest Span)"),
        ("X", "Step Along X (YZ Slice Planes)"),
        ("Y", "Step Along Y (XZ Slice Planes)"),
        ("Z", "Step Along Z (XY Waterlines)"),
    ]
    _TILT_MODES = [
        ("LeadTilt", "Lead & Side Tilt (General 3D Surfaces)"),
        ("RadialFromAxis", "Tilt Outward from Hub Axis (Blades / Impellers)"),
        ("FixedWorldTilt", "Fixed World Tilt (Consistent Lean)"),
        ("CameraView", "Camera View (Start Angle + Auto-Avoid)"),
    ]

    def __init__(self, obj):
        super().__init__(Gui.getMainWindow())
        self.obj = obj
        self._snapshot = ui_helpers.snapshot_obj_props(obj, _SURFACE_SNAPSHOT_PROPS)
        self._applied = False
        self._committed = False
        self._porcupine = _PorcupineAxisOverlay()
        _ca_init = getattr(obj, "CameraAxis", None)
        self._cam_axis = (
            kinematics._v_norm(kinematics._to_xyz(_ca_init), fallback=(0.0, 0.0, 1.0))
            if _ca_init is not None
            else (0.0, 0.0, 1.0)
        )

        self.setMinimumWidth(470)
        layout = QtWidgets.QVBoxLayout(self)

        banner = QtWidgets.QLabel(
            "<b>3D Ball Surfacing (Beta)</b> — Point-mills curved surfaces with a <b>Ball-Nose</b> endmill. "
            "Use <b>Apply</b> to inspect live in the 3D view and verify in <b>5X Sim</b>."
        )
        banner.setStyleSheet(
            "QLabel { background: #1e293b; color: #cbd5e1; border: 1px solid #475569; "
            "padding: 6px; border-radius: 4px; }"
        )
        banner.setWordWrap(True)
        layout.addWidget(banner)

        tabs = QtWidgets.QTabWidget()
        layout.addWidget(tabs)

        # =====================================================================
        # TAB 1: CUTTING (Tool + Everyday Settings)
        # =====================================================================
        tab_cut = QtWidgets.QWidget()
        cut_layout = QtWidgets.QVBoxLayout(tab_cut)

        self.cut_form = QtWidgets.QFormLayout()
        self.cut_form.setVerticalSpacing(4)

        def _make_pair_row(w1, lbl2_text, w2):
            row = QtWidgets.QWidget()
            hl = QtWidgets.QHBoxLayout(row)
            hl.setContentsMargins(0, 0, 0, 0)
            hl.setSpacing(6)
            hl.addWidget(w1, 1)
            l2 = QtWidgets.QLabel(lbl2_text)
            hl.addWidget(l2)
            hl.addWidget(w2, 1)
            return row, l2

        self.tc_cb = QtWidgets.QComboBox()
        ui_helpers.populate_tool_controller_combo(self.tc_cb, obj)
        self.tc_cb.setToolTip("Ball-Nose Tool Controller supplying cutter radius and feedrate.")
        self.cut_form.addRow("Tool Controller:", self.tc_cb)

        self.ball_warn_lbl = QtWidgets.QLabel(
            "Selected tool is not detected as a Ball-Nose endmill (tilted point-milling expects a ball tip)."
        )
        self.ball_warn_lbl.setWordWrap(True)
        self.ball_warn_lbl.setStyleSheet(
            "QLabel { background: #451a03; color: #fde68a; border: 1px solid #f59e0b; "
            "padding: 5px; border-radius: 4px; font-size: 11px; }"
        )
        self.ball_warn_lbl.setVisible(False)
        self.cut_form.addRow("", self.ball_warn_lbl)

        self.mode_cb = QtWidgets.QComboBox()
        for val, label in self._ENGINES:
            self.mode_cb.addItem(label, val)
        self.mode_cb.setToolTip(
            "Surface Flowlines: follows the natural UV shape of single faces (ideal for twisted blades).\n"
            "Stitched Plane Slices: slices all selected faces jointly with parallel planes, bridging seams and trimmed holes.\n"
            "Drop-Cutter Scanlines: scans across a projected grid using OpenCamLib (falls back to Flowlines if unavailable)."
        )
        cur_mode = str(getattr(obj, "SurfaceMode", "DirectUVFlowline"))
        idx_m = self.mode_cb.findData(cur_mode)
        self.mode_cb.setCurrentIndex(idx_m if idx_m >= 0 else 0)
        self.cut_form.addRow("Path Generator:", self.mode_cb)

        self.slice_axis_cb = QtWidgets.QComboBox()
        for val, label in self._SLICE_AXES:
            self.slice_axis_cb.addItem(label, val)
        cur_sa = str(getattr(obj, "SliceAxis", "Auto"))
        idx_sa = self.slice_axis_cb.findData(cur_sa)
        self.slice_axis_cb.setCurrentIndex(idx_sa if idx_sa >= 0 else 0)
        self.slice_axis_cb.setToolTip(
            "Direction that parallel slicing planes step across the selected faces."
        )
        self.cut_form.addRow("Slice Direction:", self.slice_axis_cb)

        self.crease_spin = QtWidgets.QDoubleSpinBox()
        self.crease_spin.setRange(5.0, 120.0)
        self.crease_spin.setDecimals(1)
        self.crease_spin.setSingleStep(5.0)
        self.crease_spin.setSuffix(" deg")
        self.crease_spin.setValue(float(getattr(obj, "CreaseBreakAngle", 25.0)))
        self.crease_spin.setToolTip(
            "Splits a stitched pass cleanly if the surface normal jumps more than this angle "
            "(keeps tangent fillets stitched while preventing sudden snaps at sharp corners)."
        )
        self.cut_form.addRow("Crease Break Angle:", self.crease_spin)

        self.stepover_spin = QtWidgets.QDoubleSpinBox()
        self.stepover_spin.setRange(0.05, 50.0)
        self.stepover_spin.setDecimals(2)
        self.stepover_spin.setSingleStep(0.10)
        self.stepover_spin.setSuffix(" mm")
        self.stepover_spin.setValue(float(getattr(obj, "Stepover", 1.0)))
        self.stepover_spin.setToolTip("Maximum 3D distance between adjacent passes (measured at widest part of face).")

        self.sample_spin = QtWidgets.QDoubleSpinBox()
        self.sample_spin.setRange(0.05, 50.0)
        self.sample_spin.setDecimals(2)
        self.sample_spin.setSingleStep(0.10)
        self.sample_spin.setSuffix(" mm")
        self.sample_spin.setValue(float(getattr(obj, "SampleInterval", 1.0)))
        self.sample_spin.setToolTip("3D point spacing along each pass (0.50-1.00 mm is typical for smooth curves).")
        self.mm_spacing_row, _ = _make_pair_row(self.stepover_spin, "Point Spacing:", self.sample_spin)
        self.cut_form.addRow("Stepover:", self.mm_spacing_row)

        self.swap_cb = QtWidgets.QCheckBox("Swap Flow Direction (Run Passes Across the Other Axis)")
        self.swap_cb.setChecked(bool(getattr(obj, "SwapUV", False)))
        self.cut_form.addRow("", self.swap_cb)

        self.allow_spin = QtWidgets.QDoubleSpinBox()
        self.allow_spin.setRange(-2.0, 50.0)
        self.allow_spin.setDecimals(2)
        self.allow_spin.setSuffix(" mm")
        self.allow_spin.setValue(float(getattr(obj, "StockAllowance", 0.0)))
        self.allow_spin.setToolTip("Leaves extra material on the surface for a later finish pass (0 = final size).")

        self.lead_in_spin = QtWidgets.QDoubleSpinBox()
        self.lead_in_spin.setRange(0.0, 20.0)
        self.lead_in_spin.setDecimals(2)
        self.lead_in_spin.setSingleStep(0.50)
        self.lead_in_spin.setSuffix(" mm")
        self.lead_in_spin.setValue(float(getattr(obj, "LeadInLength", 1.5)))
        self.lead_in_spin.setToolTip(
            "Soft tangential + axial ramp length before non-stay-down pass entries (0 = vertical plunge). "
            "Automatically checks adjacent obstacles so lead-ins never gouge neighboring fins."
        )
        self.stock_lead_row, _ = _make_pair_row(self.allow_spin, "Lead-In Ramp:", self.lead_in_spin)
        self.cut_form.addRow("Stock to Leave:", self.stock_lead_row)

        self.multi_rough_cb = QtWidgets.QCheckBox("Multi-Pass 3D Roughing (Step Out Along Tool Axis)")
        self.multi_rough_cb.setChecked(bool(getattr(obj, "MultiPassRoughing", False)))
        self.multi_rough_cb.setToolTip(
            "Steps outward along each station's verified collision-free tool axis from Roughing Stock "
            "down to Stock to Leave, keeping neighboring fins clear in tight channels."
        )
        self.cut_form.addRow("", self.multi_rough_cb)

        self.rough_stock_spin = QtWidgets.QDoubleSpinBox()
        self.rough_stock_spin.setRange(0.10, 100.0)
        self.rough_stock_spin.setDecimals(2)
        self.rough_stock_spin.setSingleStep(0.50)
        self.rough_stock_spin.setSuffix(" mm")
        self.rough_stock_spin.setValue(float(getattr(obj, "RoughingStock", 3.0)))
        self.rough_stock_spin.setToolTip("Total material height along the tool axis above the finish pass to rough away.")

        self.layer_step_spin = QtWidgets.QDoubleSpinBox()
        self.layer_step_spin.setRange(0.05, 50.0)
        self.layer_step_spin.setDecimals(2)
        self.layer_step_spin.setSingleStep(0.25)
        self.layer_step_spin.setSuffix(" mm")
        self.layer_step_spin.setValue(float(getattr(obj, "LayerStep", 1.0)))
        self.layer_step_spin.setToolTip("Maximum depth removed per tool-axis roughing layer.")
        self.rough_params_row, _ = _make_pair_row(self.rough_stock_spin, "Stepdown:", self.layer_step_spin)
        self.cut_form.addRow("Roughing Stock:", self.rough_params_row)

        self.clip_stock_cb = QtWidgets.QCheckBox("Trim Roughing Air-Cuts to Job Stock")
        self.clip_stock_cb.setChecked(bool(getattr(obj, "ClipRoughingToStock", True)))
        self.clip_stock_cb.setToolTip("Skips outer roughing sample points outside Job.Stock (box or cylinder).")
        self.cut_form.addRow("", self.clip_stock_cb)

        self.rough_info_lbl = QtWidgets.QLabel("")
        self.rough_info_lbl.setStyleSheet("QLabel { color: #38bdf8; font-size: 11px; }")
        self.cut_form.addRow("", self.rough_info_lbl)

        self.zz_cb = QtWidgets.QCheckBox("Zig-Zag Passes (Alternate Cut Direction)")
        self.zz_cb.setChecked(bool(getattr(obj, "ZigZag", True)))
        self.cut_form.addRow("", self.zz_cb)

        self.stay_down_cb = QtWidgets.QCheckBox("Stay-Down Stepover Between Adjacent Passes")
        self.stay_down_cb.setChecked(bool(getattr(obj, "StayDownStepover", True)))
        self.stay_down_cb.setToolTip(
            "Links adjacent Zig-Zag rows directly on the surface instead of retracting to Clearance Height."
        )
        self.cut_form.addRow("", self.stay_down_cb)

        self.tilt_mode_cb = QtWidgets.QComboBox()
        for val, label in self._TILT_MODES:
            self.tilt_mode_cb.addItem(label, val)
        cur_tm = str(getattr(obj, "TiltMode", "LeadTilt"))
        idx_t = self.tilt_mode_cb.findData(cur_tm)
        self.tilt_mode_cb.setCurrentIndex(idx_t if idx_t >= 0 else 0)
        self.cut_form.addRow("Tool Tilt Mode:", self.tilt_mode_cb)

        self.cam_tilt_row = QtWidgets.QWidget()
        cam_tl = QtWidgets.QHBoxLayout(self.cam_tilt_row)
        cam_tl.setContentsMargins(0, 0, 0, 0)
        cam_tl.setSpacing(6)
        self.btn_capture_cam = QtWidgets.QPushButton("Capture View")
        self.btn_capture_cam.setToolTip(
            "Orbit the 3D viewport to look down your desired spindle approach, then click Capture View "
            "(also seeds initial A/C branch automatically)."
        )
        self.cam_blend_spin = QtWidgets.QSpinBox()
        self.cam_blend_spin.setRange(0, 100)
        self.cam_blend_spin.setSingleStep(10)
        self.cam_blend_spin.setSuffix("%")
        self.cam_blend_spin.setValue(int(round(max(0.0, min(1.0, float(getattr(obj, "CameraBlend", 1.0)))) * 100.0)))
        self.cam_blend_spin.setToolTip(
            "100% = hold captured camera angle (only tilting where shank auto-avoidance is needed).\n"
            "Lower values blend between the local surface normal (Lead/Side Tilt) and the camera angle."
        )
        cam_tl.addWidget(self.btn_capture_cam, 1)
        cam_tl.addWidget(QtWidgets.QLabel("Blend:"))
        cam_tl.addWidget(self.cam_blend_spin)
        self.cut_form.addRow("Camera Angle:", self.cam_tilt_row)

        self.cam_angle_lbl = QtWidgets.QLabel("")
        self.cam_angle_lbl.setStyleSheet("QLabel { color: #38bdf8; font-size: 11px; }")
        self.cut_form.addRow("", self.cam_angle_lbl)

        self.lead_spin = QtWidgets.QDoubleSpinBox()
        self.lead_spin.setRange(-60.0, 60.0)
        self.lead_spin.setDecimals(1)
        self.lead_spin.setSuffix(" deg")
        self.lead_spin.setValue(float(getattr(obj, "LeadAngle", 12.0)))
        self.lead_spin.setToolTip("Tilts the ball cutter off its zero-RPM dead center (10-15 deg is typical).")

        self.tilt_spin = QtWidgets.QDoubleSpinBox()
        self.tilt_spin.setRange(-60.0, 60.0)
        self.tilt_spin.setDecimals(1)
        self.tilt_spin.setSuffix(" deg")
        self.tilt_spin.setValue(float(getattr(obj, "TiltAngle", 0.0)))
        self.tilt_spin.setToolTip("Sideways lean perpendicular to the cut direction.")
        self.lead_tilt_row, self.tilt_inline_lbl = _make_pair_row(self.lead_spin, "Side Tilt:", self.tilt_spin)
        self.cut_form.addRow("Lead Angle:", self.lead_tilt_row)

        self.rad_w_spin = QtWidgets.QDoubleSpinBox()
        self.rad_w_spin.setRange(0.0, 0.85)
        self.rad_w_spin.setDecimals(2)
        self.rad_w_spin.setSingleStep(0.05)
        self.rad_w_spin.setValue(float(getattr(obj, "RadialWeight", 0.35)))
        self.rad_w_spin.setToolTip("How strongly the cutter tilts outward away from the central hub axis.")
        self.cut_form.addRow("Hub Outward Blend:", self.rad_w_spin)

        self.clear_spin = QtWidgets.QDoubleSpinBox()
        self.clear_spin.setRange(-500.0, 1000.0)
        self.clear_spin.setSuffix(" mm")
        self.clear_spin.setValue(float(getattr(obj, "ClearanceHeight", 50.0)))
        self.clear_spin.setToolTip("Safe Z height for rapid moves and rotary indexing.")
        self.cut_form.addRow("Clearance Height:", self.clear_spin)

        self.polar_cb = QtWidgets.QCheckBox("Polar Pattern (Around Rotary Axis)")
        self.polar_cb.setChecked(bool(getattr(obj, "PolarPattern", False)))
        self.polar_cb.setToolTip(
            "Repeat this toolpath around the machine's rotary axis (C in 5-axis, A/B in 4-axis) "
            "with safe Clearance Height retracts between copies."
        )
        self.cut_form.addRow("", self.polar_cb)

        self.polar_count_spin = QtWidgets.QSpinBox()
        self.polar_count_spin.setRange(2, 360)
        self.polar_count_spin.setValue(max(2, int(getattr(obj, "PolarCount", 6))))

        self.polar_span_spin = QtWidgets.QDoubleSpinBox()
        self.polar_span_spin.setRange(-3600.0, 3600.0)
        self.polar_span_spin.setDecimals(1)
        self.polar_span_spin.setSuffix(" deg")
        self.polar_span_spin.setValue(float(getattr(obj, "PolarSpan", 360.0)))
        self.polar_span_spin.setToolTip("360 deg = evenly spaced full circle; other values = inclusive arc span.")
        self.polar_params_row, _ = _make_pair_row(self.polar_count_spin, "Total Span:", self.polar_span_spin)
        self.cut_form.addRow("Pattern Copies:", self.polar_params_row)

        self.polar_info_lbl = QtWidgets.QLabel("")
        self.polar_info_lbl.setStyleSheet("QLabel { color: #38bdf8; font-size: 11px; }")
        self.cut_form.addRow("", self.polar_info_lbl)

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
        # TAB 3: MACHINE & SAFETY
        # =====================================================================
        tab_adv = QtWidgets.QWidget()
        adv_layout = QtWidgets.QVBoxLayout(tab_adv)

        adv_layout.addWidget(QtWidgets.QLabel("<b>Collision &amp; Orientation Safety</b>"))

        self.gouge_cb = QtWidgets.QCheckBox("Protect Joined/Adjacent Faces from Ball Gouging")
        self.gouge_cb.setChecked(bool(getattr(obj, "AvoidAdjacentBallGouge", True)))
        self.gouge_cb.setToolTip(
            "Automatically stops passes cleanly at the ball-radius fillet where a selected face meets "
            "a joined hub, floor, or neighboring wall so the ball does not dig into adjacent surfaces."
        )
        adv_layout.addWidget(self.gouge_cb)

        self.col_cb = QtWidgets.QCheckBox("Check Tool Shank Against Adjacent Part Faces")
        self.col_cb.setChecked(bool(getattr(obj, "CheckShankCollision", True)))
        self.col_cb.setToolTip("Checks whether the tilted cutter body touches non-selected faces of the part.")
        adv_layout.addWidget(self.col_cb)

        self.avoid_cb = QtWidgets.QCheckBox("Auto-Tilt Away from Detected Shank Collisions")
        self.avoid_cb.setChecked(bool(getattr(obj, "AutoTiltAvoidance", True)))
        self.avoid_cb.setToolTip("Automatically leans the cutter away from obstacles while keeping the ball on the surface.")
        adv_layout.addWidget(self.avoid_cb)

        self.inv_cb = QtWidgets.QCheckBox("Flip Surface Side (Invert Surface Normal)")
        self.inv_cb.setChecked(bool(getattr(obj, "InvertNormal", False)))
        self.inv_cb.setToolTip("Use if the toolpath generates on the underside of the selected face.")
        adv_layout.addWidget(self.inv_cb)

        self.lock_zz_cb = QtWidgets.QCheckBox("Keep Constant Tool Lean on Return Passes (Push-Pull)")
        self.lock_zz_cb.setChecked(bool(getattr(obj, "LockZigZagOrientation", True)))
        self.lock_zz_cb.setToolTip(
            "Prevents the head from flipping 180 deg between Zig-Zag passes and avoids unnecessary rotary spins."
        )
        adv_layout.addWidget(self.lock_zz_cb)

        self.top_down_cb = QtWidgets.QCheckBox("Start Top-Down (+Z to -Z, Avoid Deep Plunges)")
        self.top_down_cb.setChecked(bool(getattr(obj, "TopDownOrder", True)))
        self.top_down_cb.setToolTip(
            "Automatically orders passes and initial entry from the highest +Z side downward "
            "so the cutter never plunges into the buried root of a blade or pocket."
        )
        adv_layout.addWidget(self.top_down_cb)

        self.adv_form = QtWidgets.QFormLayout()
        self.adv_form.setVerticalSpacing(4)

        self.flute_spin = QtWidgets.QDoubleSpinBox()
        self.flute_spin.setRange(2.0, 150.0)
        self.flute_spin.setSuffix(" mm")
        self.flute_spin.setValue(float(getattr(obj, "FluteLength", 25.0)))
        self.flute_spin.setToolTip("Cutter length above the ball center checked for shank collisions.")
        self.adv_form.addRow("Shank Check Length:", self.flute_spin)

        self.smooth_spin = QtWidgets.QSpinBox()
        self.smooth_spin.setRange(0, 10)
        self.smooth_spin.setValue(int(getattr(obj, "SmoothAxisPasses", 2)))
        self.smooth_spin.setToolTip("Smooths rotary motion along each pass (0 = off, 2 = balanced).")
        self.adv_form.addRow("Tool-Axis Smoothing:", self.smooth_spin)

        self.lin_cb = QtWidgets.QCheckBox("Subdivide Curved Rotary Moves (Non-TCP Accuracy)")
        self.lin_cb.setChecked(bool(getattr(obj, "LinearizeNonTCP", True)))
        self.lin_cb.setToolTip(
            "Splits simultaneous rotary moves so the ball stays within tolerance on non-TCP machines."
        )
        self.adv_form.addRow("", self.lin_cb)

        self.lin_tol_spin = QtWidgets.QDoubleSpinBox()
        self.lin_tol_spin.setRange(0.001, 1.0)
        self.lin_tol_spin.setDecimals(3)
        self.lin_tol_spin.setSuffix(" mm")
        self.lin_tol_spin.setValue(float(getattr(obj, "LinearizeTol", 0.01)))
        self.adv_form.addRow("Curved-Move Accuracy:", self.lin_tol_spin)

        self.g93_cb = QtWidgets.QCheckBox("Use Inverse Time Feedrate (G93)")
        self.g93_cb.setChecked(bool(getattr(obj, "UseInverseTime", True)))
        self.g93_cb.setToolTip("Keeps surface cutting speed constant during simultaneous 5-axis motion.")
        self.adv_form.addRow("", self.g93_cb)

        self.ret_zero_cb = QtWidgets.QCheckBox("Return Rotary Axes to 0 deg After Operation")
        self.ret_zero_cb.setChecked(bool(getattr(obj, "ReturnRotaryToZero", True)))
        self.ret_zero_cb.setToolTip(
            "Commands rotary axes back to 0 deg at Clearance Height once the entire operation finishes "
            "(never between passes or faces) so subsequent 3-axis ops and tool changes start level."
        )
        self.adv_form.addRow("", self.ret_zero_cb)

        self.machine_mode_cb = QtWidgets.QComboBox()
        for val, label in kinematics.MACHINE_MODES:
            self.machine_mode_cb.addItem(label, val)
        self.machine_mode_cb.setToolTip(
            "5-Axis: uses A (around X) + C (around Z).\n"
            "4-Axis Around X: projects tool axis into YZ plane, emits only A (continuous 360 deg).\n"
            "4-Axis Around Y: projects tool axis into XZ plane, emits only B (continuous 360 deg)."
        )
        cur_mm = str(getattr(obj, "MachineMode", "5Axis_AC"))
        idx_mm = self.machine_mode_cb.findData(cur_mm)
        self.machine_mode_cb.setCurrentIndex(idx_mm if idx_mm >= 0 else 0)
        self.adv_form.addRow("Machine Mode:", self.machine_mode_cb)

        self.p_in = QtWidgets.QDoubleSpinBox()
        self.p_in.setRange(-2000.0, 2000.0)
        self.p_in.setDecimals(3)
        self.p_in.setSuffix(" mm")
        self.p_in.setValue(float(getattr(obj, "PivotLength", 0.0)))
        self.adv_form.addRow("Pivot Length:", self.p_in)

        self.a_min = QtWidgets.QDoubleSpinBox()
        self.a_min.setRange(-180.0, 0.0)
        self.a_min.setSuffix(" deg")
        self.a_min.setValue(float(getattr(obj, "AMin", -140.0)))

        self.a_max = QtWidgets.QDoubleSpinBox()
        self.a_max.setRange(0.0, 180.0)
        self.a_max.setSuffix(" deg")
        self.a_max.setValue(float(getattr(obj, "AMax", 140.0)))
        self.a_limits_row, _ = _make_pair_row(self.a_min, "Max:", self.a_max)
        self.adv_form.addRow("A-Axis Limits (Min):", self.a_limits_row)

        self.feed_in = QtWidgets.QDoubleSpinBox()
        self.feed_in.setRange(1.0, 20000.0)
        self.feed_in.setSuffix(" mm/min")
        self.feed_in.setValue(float(getattr(obj, "FeedRate", 400.0)))
        self.feed_in.setToolTip("Used only if the assigned Tool Controller has no horizontal feedrate.")
        self.adv_form.addRow("Fallback Feedrate:", self.feed_in)

        adv_layout.addLayout(self.adv_form)
        adv_layout.addStretch(1)
        tabs.addTab(tab_adv, "Machine & Safety")

        self.porcupine_cb = QtWidgets.QCheckBox(
            "Preview Tool Axes (Porcupine: Cyan=OK, Orange=Jump/Nudge, Red=Limit/Collision)"
        )
        self.porcupine_cb.setChecked(False)
        self.porcupine_cb.setToolTip(
            "Draws auto-decimated 9 mm tool-axis needles directly in the 3D viewport (auto-clears on close)."
        )
        layout.addWidget(self.porcupine_cb)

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

        self.tc_cb.currentIndexChanged.connect(self._sync_widgets)
        self.mode_cb.currentIndexChanged.connect(self._sync_widgets)
        self.tilt_mode_cb.currentIndexChanged.connect(self._on_tilt_mode_changed)
        self.btn_capture_cam.clicked.connect(self._capture_camera_view)
        self.cam_blend_spin.valueChanged.connect(self._sync_widgets)
        self.zz_cb.toggled.connect(self._sync_widgets)
        self.col_cb.toggled.connect(self._sync_widgets)
        self.lin_cb.toggled.connect(self._sync_widgets)
        self.machine_mode_cb.currentIndexChanged.connect(self._sync_widgets)
        self.polar_cb.toggled.connect(self._sync_widgets)
        self.polar_count_spin.valueChanged.connect(self._sync_widgets)
        self.polar_span_spin.valueChanged.connect(self._sync_widgets)
        self.allow_spin.valueChanged.connect(self._sync_widgets)
        self.multi_rough_cb.toggled.connect(self._sync_widgets)
        self.rough_stock_spin.valueChanged.connect(self._sync_widgets)
        self.layer_step_spin.valueChanged.connect(self._sync_widgets)
        self.porcupine_cb.toggled.connect(self._refresh_porcupine_overlay)
        if self.face_picker.facesChanged is not None:
            self.face_picker.facesChanged.connect(self._update_title)
        self._update_title(self.face_picker.face_count())
        self._sync_widgets()
        self.adjustSize()

    def _update_title(self, face_cnt):
        lbl = getattr(self.obj, "Label", "Surface5Axis_Exp") if ui_helpers.is_obj_alive(self.obj) else "Surface5Axis_Exp"
        self.setWindowTitle(
            f"My 5-Axis CAM — 3D Ball Surface: {lbl} ({face_cnt} face{'s' if face_cnt != 1 else ''})"
        )

    def _on_tilt_mode_changed(self):
        if (self.tilt_mode_cb.currentData() or "LeadTilt") == "CameraView":
            # Auto-capture current view if CameraAxis is still default +Z
            if abs(self._cam_axis[0]) < 1e-4 and abs(self._cam_axis[1]) < 1e-4 and self._cam_axis[2] > 0.999:
                self._cam_axis = _capture_viewport_spindle_axis()
        self._sync_widgets()

    def _capture_camera_view(self):
        self._cam_axis = _capture_viewport_spindle_axis()
        self._sync_widgets()

    def _update_camera_readout(self, m_mode):
        a_s, b_s, c_s = compute_camera_ik_seed(
            self._cam_axis,
            start_c=float(getattr(self.obj, "StartC", 0.0)) if ui_helpers.is_obj_alive(self.obj) else 0.0,
            machine_mode=m_mode,
            a_min=self.a_min.value(),
            a_max=self.a_max.value(),
        )
        if m_mode == "4Axis_A_X":
            ang_txt = f"A={a_s:.1f} deg"
        elif m_mode == "4Axis_B_Y":
            ang_txt = f"B={b_s:.1f} deg"
        else:
            ang_txt = f"A={a_s:.1f} deg, C={c_s:.1f} deg"
        self.cam_angle_lbl.setText(
            f"Captured start axis: {ang_txt}  (vec {self._cam_axis[0]:+.2f}, {self._cam_axis[1]:+.2f}, {self._cam_axis[2]:+.2f})"
        )

    def _sync_widgets(self):
        tc = self.tc_cb.currentData()
        _, is_ball = ui_helpers.describe_tool_controller(tc)
        ui_helpers.set_form_row_visible(self.cut_form, self.ball_warn_lbl, (tc is not None) and (not is_ball))

        m = self.mode_cb.currentData() or "DirectUVFlowline"
        is_uv = (m == "DirectUVFlowline")
        is_slice = (m == "StitchedPlaneSlice")
        ui_helpers.set_form_row_visible(self.cut_form, self.slice_axis_cb, is_slice)
        ui_helpers.set_form_row_visible(self.cut_form, self.crease_spin, is_slice)
        ui_helpers.set_form_row_visible(self.cut_form, self.swap_cb, is_uv)

        zz_on = self.zz_cb.isChecked()
        self.lock_zz_cb.setVisible(zz_on)
        ui_helpers.set_form_row_visible(self.cut_form, self.stay_down_cb, zz_on)

        tm = self.tilt_mode_cb.currentData() or "LeadTilt"
        is_cam_tm = (tm == "CameraView")
        cam_blend_pct = self.cam_blend_spin.value()
        show_lead_row = (not is_cam_tm) or (cam_blend_pct < 100)
        ui_helpers.set_form_row_visible(self.cut_form, self.cam_tilt_row, is_cam_tm)
        ui_helpers.set_form_row_visible(self.cut_form, self.cam_angle_lbl, is_cam_tm)
        ui_helpers.set_form_row_visible(self.cut_form, self.lead_tilt_row, show_lead_row)
        show_tilt = (tm != "FixedWorldTilt") and show_lead_row
        self.tilt_inline_lbl.setVisible(show_tilt)
        self.tilt_spin.setVisible(show_tilt)
        ui_helpers.set_form_row_visible(self.cut_form, self.rad_w_spin, tm == "RadialFromAxis")

        col_on = self.col_cb.isChecked()
        self.avoid_cb.setVisible(col_on)
        ui_helpers.set_form_row_visible(self.adv_form, self.flute_spin, col_on)
        ui_helpers.set_form_row_visible(self.adv_form, self.lin_tol_spin, self.lin_cb.isChecked())
        m_mode = self.machine_mode_cb.currentData() or "5Axis_AC"
        is_5ax = (m_mode == "5Axis_AC")
        ui_helpers.set_form_row_visible(self.adv_form, self.a_limits_row, is_5ax)
        if is_cam_tm:
            self._update_camera_readout(m_mode)

        p_on = self.polar_cb.isChecked()
        ui_helpers.set_form_row_visible(self.cut_form, self.polar_params_row, p_on)
        ui_helpers.set_form_row_visible(self.cut_form, self.polar_info_lbl, p_on)
        if p_on:
            self.polar_info_lbl.setText(
                kinematics.format_polar_pattern_summary(
                    self.polar_count_spin.value(), self.polar_span_spin.value(), machine_mode=m_mode
                )
            )

        r_on = self.multi_rough_cb.isChecked()
        ui_helpers.set_form_row_visible(self.cut_form, self.multi_rough_cb, True)
        ui_helpers.set_form_row_visible(self.cut_form, self.rough_params_row, r_on)
        ui_helpers.set_form_row_visible(self.cut_form, self.clip_stock_cb, r_on)
        ui_helpers.set_form_row_visible(self.cut_form, self.rough_info_lbl, r_on)
        if r_on:
            offs = build_surface_layer_allowances(
                0.0,
                multi_pass=True,
                roughing_stock=self.rough_stock_spin.value(),
                layer_step=self.layer_step_spin.value(),
            )
            step_eff = self.rough_stock_spin.value() / float(max(1, len(offs)))
            if len(offs) <= 5:
                chain_txt = " -> ".join(f"+{v:.2f}" if v > 1e-4 else "0.00" for v in offs)
            else:
                chain_txt = f"+{offs[0]:.2f} -> ... -> 0.00"
            self.rough_info_lbl.setText(
                f"{len(offs)} layer(s) along tool axis: {chain_txt} mm ({step_eff:.2f} mm/layer)"
            )

    def _refresh_porcupine_overlay(self):
        if not self.porcupine_cb.isChecked():
            self._porcupine.detach()
            return
        if not ui_helpers.is_obj_alive(self.obj):
            self._porcupine.detach()
            return
        proxy = getattr(self.obj, "Proxy", None)
        samples = getattr(proxy, "_last_porcupine_samples", None) if proxy is not None else None
        if not samples:
            self.apply_changes()
            samples = getattr(proxy, "_last_porcupine_samples", None) if proxy is not None else None
        if samples:
            self._porcupine.show(samples, needle_len=9.0, max_normal=140, max_warn=80)
        else:
            self._porcupine.detach()

    def apply_changes(self):
        if not ui_helpers.is_obj_alive(self.obj):
            self.close()
            return False
        tc = self.tc_cb.currentData()
        if tc is not None and hasattr(self.obj, "ToolController"):
            self.obj.ToolController = tc
        self.obj.BaseFaces = self.face_picker.get_link_sub_list()
        self.obj.SurfaceMode = self.mode_cb.currentData() or "DirectUVFlowline"
        self.obj.SliceAxis = self.slice_axis_cb.currentData() or "Auto"
        self.obj.CreaseBreakAngle = self.crease_spin.value()
        self.obj.SpacingMode = "StepoverMM"
        self.obj.Stepover = self.stepover_spin.value()
        self.obj.SampleInterval = self.sample_spin.value()
        self.obj.StockAllowance = self.allow_spin.value()
        self.obj.MultiPassRoughing = self.multi_rough_cb.isChecked()
        self.obj.RoughingStock = self.rough_stock_spin.value()
        self.obj.LayerStep = self.layer_step_spin.value()
        self.obj.ClipRoughingToStock = self.clip_stock_cb.isChecked()
        self.obj.SwapUV = self.swap_cb.isChecked()
        self.obj.ZigZag = self.zz_cb.isChecked()
        self.obj.LockZigZagOrientation = self.lock_zz_cb.isChecked()
        self.obj.StayDownStepover = self.stay_down_cb.isChecked()
        self.obj.TopDownOrder = self.top_down_cb.isChecked()
        self.obj.LeadInLength = self.lead_in_spin.value()
        self.obj.InvertNormal = self.inv_cb.isChecked()
        self.obj.TiltMode = self.tilt_mode_cb.currentData() or "LeadTilt"
        if hasattr(self.obj, "CameraAxis"):
            self.obj.CameraAxis = App.Vector(self._cam_axis[0], self._cam_axis[1], self._cam_axis[2])
        if hasattr(self.obj, "CameraBlend"):
            self.obj.CameraBlend = self.cam_blend_spin.value() / 100.0
        self.obj.LeadAngle = self.lead_spin.value()
        self.obj.TiltAngle = self.tilt_spin.value()
        self.obj.RadialWeight = self.rad_w_spin.value()
        self.obj.SmoothAxisPasses = self.smooth_spin.value()
        self.obj.LinearizeTol = self.lin_tol_spin.value()
        self.obj.FluteLength = self.flute_spin.value()
        self.obj.ClearanceHeight = self.clear_spin.value()
        self.obj.AvoidAdjacentBallGouge = self.gouge_cb.isChecked()
        self.obj.CheckShankCollision = self.col_cb.isChecked()
        self.obj.AutoTiltAvoidance = self.avoid_cb.isChecked()
        self.obj.LinearizeNonTCP = self.lin_cb.isChecked()
        self.obj.UseInverseTime = self.g93_cb.isChecked()
        self.obj.ReturnRotaryToZero = self.ret_zero_cb.isChecked()
        self.obj.PolarPattern = self.polar_cb.isChecked()
        self.obj.PolarCount = self.polar_count_spin.value()
        self.obj.PolarSpan = self.polar_span_spin.value()
        self.obj.MachineMode = self.machine_mode_cb.currentData() or "5Axis_AC"
        self.obj.PivotLength = self.p_in.value()
        self.obj.AMin = self.a_min.value()
        self.obj.AMax = self.a_max.value()
        self.obj.FeedRate = self.feed_in.value()
        self.obj.Proxy.execute(self.obj)
        self.obj.Document.recompute()
        self._applied = True
        n_cmds = len(self.obj.Path.Commands) if getattr(self.obj, "Path", None) else 0
        st = getattr(getattr(self.obj, "Proxy", None), "_last_stats", {}) or {}
        l_cnt = int(st.get("layers", 1))
        clamped = int(st.get("clamped", 0))
        unres = int(st.get("col_unresolved", 0))
        layer_txt = f", {l_cnt} layer(s)" if l_cnt > 1 else ""
        self.status_lbl.setText(
            f"Applied: {self.face_picker.face_count()} face(s){layer_txt}, {n_cmds} cmds | "
            f"Clamped: {clamped} | Unresolved Shank Hits: {unres}"
        )
        self.status_lbl.setVisible(True)
        if self.porcupine_cb.isChecked():
            samples = getattr(getattr(self.obj, "Proxy", None), "_last_porcupine_samples", None)
            if samples:
                self._porcupine.show(samples, needle_len=9.0, max_normal=140, max_warn=80)
        return True

    def save(self):
        if self.apply_changes():
            self._committed = True
            self._porcupine.detach()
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
        self._porcupine.detach()
        self._rollback_if_needed()
        super().reject()

    def closeEvent(self, event):
        self._porcupine.detach()
        self._rollback_if_needed()
        super().closeEvent(event)


def open_surface_dialog(obj):
    return ui_helpers.open_non_modal_dialog("surface", obj, Surface5XDialog)


def run_surface_milling(sel, job):
    doc = App.ActiveDocument
    face_links = []
    for s in sel:
        subs = [name for name in s.SubElementNames if name.startswith("Face")]
        if not subs and s.SubElementNames:
            subs = list(s.SubElementNames)
        if subs:
            face_links.append((s.Object, subs))

    if not face_links:
        App.Console.PrintError("[My5AxisCAM] Please select one or more target faces for 5X Ball Surfacing.\n")
        return None

    obj = doc.addObject("Path::FeaturePython", "Surface5Axis_Exp")
    Surface5XProxy(obj)
    if App.GuiUp:
        Surface5XViewProvider(obj.ViewObject)

    obj.BaseFaces = face_links
    init_targets = cam_common.collect_target_faces(obj)
    if has_touching_or_intersecting_faces(init_targets):
        obj.SurfaceMode = "StitchedPlaneSlice"
        n_isl = len(group_connected_face_islands(init_targets))
        App.Console.PrintMessage(
            f"[My5AxisCAM] Auto-selected StitchedPlaneSlice (detected touching/intersecting faces across {n_isl} island(s)).\n"
        )

    if job and hasattr(job, "Operations"):
        job.Operations.addObject(obj)
        if hasattr(job, "Tools") and job.Tools.Group:
            chosen_tc = job.Tools.Group[0]
            for tc in job.Tools.Group:
                t = getattr(tc, "Tool", None)
                if t is not None:
                    sname = str(getattr(t, "ShapeName", "")).lower()
                    lbl = str(getattr(t, "Label", "")).lower()
                    if "ball" in sname or "ball" in lbl:
                        chosen_tc = tc
                        break
            obj.ToolController = chosen_tc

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
        open_surface_dialog(obj)
    total_faces = sum(len(subs) for _, subs in face_links)
    App.Console.PrintMessage(f"[My5AxisCAM] Experimental 5X Ball Surface op created ({total_faces} face(s)).\n")
    return obj
