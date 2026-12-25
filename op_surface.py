# -*- coding: utf-8 -*-
"""My5AxisCAM v2.6.2_Universal [EXPERIMENTAL] Continuous 4/5-Axis Ball-Nose Surfacer for Compound Curves & Fan Blades.

Supports three point-generation engines feeding one unified 5-axis ball-center -> tilted-tip pipeline:
 1. DirectUVFlowline — Zero-dependency B-Rep UV flowlines (handles twisted/cupped/undercut blades).
 2. StitchedPlaneSlice — Parallel B-Rep plane slices bridging multi-face seams & fillets.
 3. OCLDropCutter — Pre-indexes selected faces to average/camera normal +Z, runs OpenCamLib
    BallCutter DropCutter for gouge-free ball centers, projects normals, tilts & converts.
    (Automatically falls back to DirectUVFlowline if OCL is not installed.)
 (Legacy Wrap3DSurfaceOp remains supported for existing saved projects.)

Read-Only Shank Diagnostics:
 - Checks tilted cutter shank against non-selected Job.Model obstacles without silently
   twisting tool axes into tip/flute gouges; flags hits via Report View warnings and
   Red Porcupine tool-axis needles.
"""

import math
import time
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
    from PySide6 import QtWidgets
except ImportError:
    try:
        from PySide import QtWidgets
    except ImportError:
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
    return cam_common.inspect_tool_controller(getattr(obj, "ToolController", None), default_rad=3.0)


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
    """Shift solved base passes outward along each station's tool axis and optionally clip to Job.Stock.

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
    """Lightweight Coin3D tool-axis needle overlay (Cyan=OK, Orange=Jump, Red=Limit/Shank Hit)."""

    def __init__(self):
        self.sg = None
        self.root = None
        self.active = False

    def show(self, samples, needle_len=9.0, max_normal=140, max_warn=80, focal_pt=None):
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
                1: (1.00, 0.60, 0.10),  # Orange: rapid orientation jump (>20 deg)
                2: (1.00, 0.15, 0.15),  # Red: A-limit clamp or shank collision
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

            # Optional bright yellow 3D crosshair at the Camera Focal Point (Through-Point / From-Point)
            if focal_pt is not None:
                fx, fy, fz = float(focal_pt[0]), float(focal_pt[1]), float(focal_pt[2])
                arm = max(3.0, n_len * 0.45)
                f_col = (1.00, 0.90, 0.15)
                for dx, dy, dz in ((arm, 0.0, 0.0), (0.0, arm, 0.0), (0.0, 0.0, arm)):
                    pts.append((fx - dx, fy - dy, fz - dz))
                    pts.append((fx + dx, fy + dy, fz + dz))
                    cols.append(f_col)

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
# 1. ADJACENT-FACE ROOT-FILLET GUARD, READ-ONLY SHANK CHECK & AXIS SMOOTHING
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


_build_tri_spatial_grid = cam_common.build_tri_spatial_grid


def _build_shank_cloud_from_tris(tri_data, tool_rad=2.0):
    """Derive a clean, voxel-deduplicated shank-collision point cloud directly from obstacle_tris.

    Eliminates a redundant second OCCT solid tessellation while subdividing large flat triangles
    in pure NumPy so wide base plates/decks are covered evenly.
    """
    if tri_data is None or tri_data["a"].shape[0] == 0:
        return np.empty((0, 3), dtype=np.float32)

    ta = tri_data["a"]
    tb = tri_data["b"]
    tc = tri_data["c"]
    step_cap = max(1.0, float(tool_rad) * 0.85)
    cap2 = step_cap * step_cap

    # Subdivide only oversized triangles (up to 3 vectorized 1->4 midpoint rounds, capped for speed)
    cur_a, cur_b, cur_c = ta, tb, tc
    extra_pts = [ta, tb, tc, (ta + tb + tc) * (1.0 / 3.0)]
    for _ in range(3):
        if cur_a.shape[0] == 0 or cur_a.shape[0] > 35000:
            break
        e1 = np.sum((cur_b - cur_a) ** 2, axis=1)
        e2 = np.sum((cur_c - cur_b) ** 2, axis=1)
        e3 = np.sum((cur_a - cur_c) ** 2, axis=1)
        big = np.maximum(np.maximum(e1, e2), e3) > cap2
        if not np.any(big):
            break
        ba, bb, bc = cur_a[big], cur_b[big], cur_c[big]
        m_ab = 0.5 * (ba + bb)
        m_bc = 0.5 * (bb + bc)
        m_ca = 0.5 * (bc + ba)
        extra_pts.extend((m_ab, m_bc, m_ca))
        if ba.shape[0] * 4 > 60000:
            break
        cur_a = np.vstack((ba, m_ab, m_ca, m_ab))
        cur_b = np.vstack((m_ab, bb, m_bc, m_bc))
        cur_c = np.vstack((m_ca, m_bc, bc, m_ca))

    pts = np.vstack(extra_pts).astype(np.float32, copy=False)
    return _voxel_dedup_points(pts, voxel_mm=max(0.25, min(0.50, float(tool_rad) * 0.25)))


def _voxel_dedup_points(pts, voxel_mm=0.30):
    """Fast pure-NumPy 3D voxel deduplication (removes redundant sub-0.3 mm tessellation clusters)."""
    if pts is None or pts.shape[0] <= 2048:
        return np.ascontiguousarray(pts, dtype=np.float32) if pts is not None else np.empty((0, 3), dtype=np.float32)
    vox = max(0.10, float(voxel_mm))
    q = np.floor(pts * (1.0 / vox)).astype(np.int64)
    q -= q.min(axis=0)
    span = q.max(axis=0) + 1
    sy = int(span[1])
    sz = int(span[2])
    if int(span[0]) * sy * sz > (1 << 60):
        return np.ascontiguousarray(pts, dtype=np.float32)
    keys = (q[:, 0] * sy + q[:, 1]) * sz + q[:, 2]
    _, uniq_idx = np.unique(keys, return_index=True)
    return np.ascontiguousarray(pts[uniq_idx], dtype=np.float32)


def _closest_obstacle_tri(pt_xyz, tri_data, search_r):
    """Return (min_dist, closest_pt_np, outward_normal_np) within search_r, or (1e6, None, None)."""
    if tri_data is None:
        return 1e6, None, None
    px, py, pz = float(pt_xyz[0]), float(pt_xyz[1]), float(pt_xyz[2])
    r = float(search_r)

    grid = tri_data.get("_grid")
    if grid is not None and r <= float(tri_data.get("_grid_pad", 0.0)) + 1e-4:
        inv_c = float(tri_data["_grid_inv"])
        key = (int(math.floor(px * inv_c)), int(math.floor(py * inv_c)), int(math.floor(pz * inv_c)))
        g_idx = grid.get(key)
        large = tri_data["_large"]
        if g_idx is None:
            if large.size == 0:
                return 1e6, None, None
            cands = large
        elif large.size == 0:
            cands = g_idx
        else:
            cands = np.concatenate((g_idx, large))
        bmin = tri_data["bmin"][cands]
        bmax = tri_data["bmax"][cands]
        mask = (
            (bmax[:, 0] >= px - r) & (bmin[:, 0] <= px + r)
            & (bmax[:, 1] >= py - r) & (bmin[:, 1] <= py + r)
            & (bmax[:, 2] >= pz - r) & (bmin[:, 2] <= pz + r)
        )
        if not np.any(mask):
            return 1e6, None, None
        hit_idxs = cands[mask]
        d2, closest = _point_to_triangles_dist2_np(
            (px, py, pz), tri_data["a"][hit_idxs], tri_data["b"][hit_idxs], tri_data["c"][hit_idxs]
        )
        idx = int(np.argmin(d2))
        tn_arr = tri_data.get("n")
        n_obs = tn_arr[hit_idxs[idx]] if tn_arr is not None else None
        return float(np.sqrt(d2[idx])), closest[idx], n_obs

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
    search_r = float(eff_r) + 1.0
    # Crop obstacle triangles to toolpath AABB and index into a fast 3D spatial grid once
    if tri_data.get("_grid") is None:
        all_c = [c_xyz for pass_pts, _ in raw_passes for c_xyz, _ in pass_pts]
        if not all_c:
            return raw_passes, 0, 0
        c_arr = np.asarray(all_c, dtype=np.float32)
        pad_box = search_r + float(eff_r) * 2.5
        tri_data = _build_tri_spatial_grid(
            tri_data,
            pad_r=search_r,
            crop_min=c_arr.min(axis=0) - pad_box,
            crop_max=c_arr.max(axis=0) + pad_box,
        )
        if tri_data is None:
            return raw_passes, 0, 0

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
    """Read-only check whether tilted cutter shank (above ball hemisphere) hits obstacle_pts.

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


def check_pass_shank_collisions_batch(
    pass_pts,
    axes,
    obstacle_pts,
    tool_rad,
    flute_len=25.0,
    clearance=0.25,
):
    """Vectorized BLAS shank-collision checker for an entire pass (20x-60x faster than per-point loops).

    Shifts coordinates relative to each chunk centroid before float32 GEMM to prevent
    catastrophic cancellation on large-coordinate parts. Returns (col_flags_list, n_hits).
    """
    n_pts = len(pass_pts)
    if n_pts == 0 or obstacle_pts is None or obstacle_pts.shape[0] == 0:
        return [0] * n_pts, 0

    r_lim = float(tool_rad) + max(0.0, float(clearance))
    r_lim2 = r_lim * r_lim
    t_min = max(1.25 * float(tool_rad), 2.0)
    t_max = max(float(flute_len), t_min + 1.0)

    C = np.asarray([p[0] for p in pass_pts], dtype=np.float32)
    V = np.asarray(axes, dtype=np.float32)
    v_n = np.linalg.norm(V, axis=1, keepdims=True)
    V = np.where(v_n > 1e-7, V / np.maximum(v_n, 1e-7), np.array([[0.0, 0.0, 1.0]], dtype=np.float32))

    # Filter obstacle_pts once to this pass's swept shank AABB
    p1_all = C + V * t_min
    p2_all = C + V * t_max
    q0 = np.minimum(p1_all.min(axis=0), p2_all.min(axis=0)) - r_lim
    q1 = np.maximum(p1_all.max(axis=0), p2_all.max(axis=0)) + r_lim
    m_pass = (
        (obstacle_pts[:, 0] >= q0[0]) & (obstacle_pts[:, 0] <= q1[0])
        & (obstacle_pts[:, 1] >= q0[1]) & (obstacle_pts[:, 1] <= q1[1])
        & (obstacle_pts[:, 2] >= q0[2]) & (obstacle_pts[:, 2] <= q1[2])
    )
    P_pass = obstacle_pts[m_pass]
    if P_pass.shape[0] == 0:
        return [0] * n_pts, 0

    hits = np.zeros(n_pts, dtype=bool)
    B = 128
    K_blk = 2048
    for s0 in range(0, n_pts, B):
        C_blk = C[s0 : s0 + B]
        V_blk = V[s0 : s0 + B]
        p1_b = p1_all[s0 : s0 + B]
        p2_b = p2_all[s0 : s0 + B]
        bq0 = np.minimum(p1_b.min(axis=0), p2_b.min(axis=0)) - r_lim
        bq1 = np.maximum(p1_b.max(axis=0), p2_b.max(axis=0)) + r_lim
        mb = (
            (P_pass[:, 0] >= bq0[0]) & (P_pass[:, 0] <= bq1[0])
            & (P_pass[:, 1] >= bq0[1]) & (P_pass[:, 1] <= bq1[1])
            & (P_pass[:, 2] >= bq0[2]) & (P_pass[:, 2] <= bq1[2])
        )
        P_sub = P_pass[mb]
        if P_sub.shape[0] == 0:
            continue

        # Re-center around chunk mean so float32 GEMM has full precision at any world offset
        origin = C_blk.mean(axis=0)
        C_loc = np.ascontiguousarray(C_blk - origin, dtype=np.float32)
        P_loc = np.ascontiguousarray(P_sub - origin, dtype=np.float32)
        c2_loc = np.sum(C_loc * C_loc, axis=1)
        cv_loc = np.sum(C_loc * V_blk, axis=1)
        VT = np.ascontiguousarray(V_blk.T)
        CT = np.ascontiguousarray(C_loc.T)

        blk_hits = np.zeros(C_loc.shape[0], dtype=bool)
        for k0 in range(0, P_loc.shape[0], K_blk):
            Pk = P_loc[k0 : k0 + K_blk]
            t_mat = Pk @ VT - cv_loc[None, :]
            in_ax = (t_mat >= t_min) & (t_mat <= t_max)
            if not np.any(in_ax):
                continue
            p2k = np.sum(Pk * Pk, axis=1)
            dist2 = p2k[:, None] + c2_loc[None, :] - 2.0 * (Pk @ CT)
            perp2 = dist2 - t_mat * t_mat
            blk_hits |= np.any(in_ax & (perp2 < r_lim2), axis=0)
            if np.all(blk_hits):
                break
        hits[s0 : s0 + B] = blk_hits

    n_hits = int(np.count_nonzero(hits))
    return [2 if h else 0 for h in hits], n_hits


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

    c_arr = np.asarray([p[0] for p in pass_pts], dtype=np.float64)
    n_arr = np.asarray([p[1] for p in pass_pts], dtype=np.float64)
    n_len = np.linalg.norm(n_arr, axis=1, keepdims=True)
    n_arr = np.where(n_len > 1e-9, n_arr / np.maximum(n_len, 1e-9), np.array([[0.0, 0.0, 1.0]]))

    diffs = c_arr[1:] - c_arr[:-1]
    s_arc = np.concatenate(([0.0], np.cumsum(np.sqrt(np.sum(diffs * diffs, axis=1)))))

    lo_idx = np.searchsorted(s_arc, s_arc - win, side="left")
    hi_idx = np.searchsorted(s_arc, s_arc + win, side="right")

    sm_arr = np.empty_like(n_arr)
    for i in range(n_pts):
        a, b = int(lo_idx[i]), int(hi_idx[i])
        ds = s_arc[a:b] - s_arc[i]
        w = np.exp(-(ds * ds) * inv_2s2)
        sm_arr[i] = w @ n_arr[a:b]

    sm_len = np.linalg.norm(sm_arr, axis=1, keepdims=True)
    sm_u = np.where(sm_len > 1e-9, sm_arr / np.maximum(sm_len, 1e-9), n_arr)
    dots = np.sum(sm_u * n_arr, axis=1)

    out = [None] * n_pts
    for i in range(n_pts):
        n_sm = (float(sm_u[i, 0]), float(sm_u[i, 1]), float(sm_u[i, 2]))
        if float(dots[i]) < 0.25:
            n_exact = (float(n_arr[i, 0]), float(n_arr[i, 1]), float(n_arr[i, 2]))
            for frac in (0.25, 0.5, 0.75, 1.0):
                cand = kinematics.slerp_unit_vec(n_sm, n_exact, frac)
                if kinematics._v_dot(cand, n_exact) >= 0.25:
                    n_sm = cand
                    break
        out[i] = n_sm
    return out


# =============================================================================
# 2. POINT GENERATORS: UV FLOWLINE / STITCHED SLICE / OCL DROPCUTTER / WRAPPER
# Each returns list of (pass_pts, is_reversed) tuples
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
    fwd_dz_sum = 0.0
    for pts, is_rev in ordered:
        dz = pts[0][0][2] - pts[-1][0][2]
        fwd_dz_sum += (-dz if (zig_zag and is_rev) else dz)
    if fwd_dz_sum < -0.05:
        ordered = [(list(reversed(pts)), is_rev if zig_zag else False) for pts, is_rev in ordered]

    # 3. Normalize row #0 to is_rev=False by reversing BOTH pts AND is_rev together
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
    use_rtcp=False,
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
    return kinematics.forward_machine_transform(
        a0, b0, c_ang0, p_tip[0], p_tip[1], p_tip[2],
        pivot_len=pivot_len, machine_mode=machine_mode, use_rtcp=use_rtcp,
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
            best_len = -1.0
            best_p_dense = None
            best_cum = None
            for frac in (0.0, 0.25, 0.5, 0.75, 1.0):
                in_val = inner_min + (inner_max - inner_min) * frac
                p_dense, cum = _measure_curve_arclength_table(
                    lambda ov, iv=in_val: _eval_face_pt(ov, iv),
                    outer_min,
                    outer_max,
                    n_probe=33,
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

        # Detect untrimmed 4-edge faces once so we can skip thousands of redundant OCCT isInside() calls
        need_inside = True
        try:
            wires_f = getattr(face, "Wires", None)
            if wires_f is not None and len(wires_f) == 1 and hasattr(face, "isInside"):
                all_in = True
                for f_p in (0.0, 0.33, 0.67, 1.0):
                    u_p = u_min + (u_max - u_min) * f_p
                    v_p = v_min + (v_max - v_min) * f_p
                    if not (
                        face.isInside(face.valueAt(u_p, v_min), 0.02, True)
                        and face.isInside(face.valueAt(u_p, v_max), 0.02, True)
                        and face.isInside(face.valueAt(u_min, v_p), 0.02, True)
                        and face.isInside(face.valueAt(u_max, v_p), 0.02, True)
                    ):
                        all_in = False
                        break
                if all_in:
                    need_inside = False
        except Exception:
            need_inside = True

        inner_n_fixed = v_steps if swap_uv else u_steps
        reverse = False

        for o_val in outer_params:
            o_f = float(o_val)
            if spacing_mode == "StepoverMM":
                ip_dense, icum = _measure_curve_arclength_table(
                    lambda iv, ov=o_f: _eval_face_pt(ov, iv),
                    inner_min,
                    inner_max,
                    n_probe=25,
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
                    if need_inside and not face.isInside(p, 0.01, True):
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


def _discretize_slice_wire_adaptive(wire, sample_mm):
    """Discretize a B-Rep slice wire using curvature-adaptive deflection + max chord spacing.

    Uses curvature-adaptive deflection (<= 0.015 mm) so tight smooth fillets (e.g. R=1.5-2.0 mm) get ~8-12
    smooth chords (~10 deg normal steps) and never falsely trip CreaseBreakAngle, while
    subdividing long straight chords to <= sample_mm for smooth 5-axis focal/tilt motion.
    """
    w_len = float(getattr(wire, "Length", 0.0))
    if w_len < 0.05:
        return []

    step = max(0.05, float(sample_mm))
    defl = min(0.015, max(0.004, step * 0.015))
    raw_pts = None
    try:
        raw_pts = wire.discretize(Deflection=defl)
    except Exception:
        try:
            raw_pts = wire.discretize(QuasiDeflection=defl)
        except Exception:
            try:
                raw_pts = wire.discretize(Distance=step)
            except Exception:
                try:
                    n_pts = max(2, int(math.ceil(w_len / step)) + 1)
                    raw_pts = wire.discretize(Number=n_pts)
                except Exception:
                    raw_pts = None

    if not raw_pts or len(raw_pts) < 2:
        return []

    pts = [(float(p.x), float(p.y), float(p.z)) for p in raw_pts]
    out = [pts[0]]
    max_chord = step * 1.05
    min_chord = min(0.12, step * 0.15)
    n_raw = len(pts)
    for k_i, p_cur in enumerate(pts[1:], 1):
        p_prev = out[-1]
        dx = p_cur[0] - p_prev[0]
        dy = p_cur[1] - p_prev[1]
        dz = p_cur[2] - p_prev[2]
        d = math.sqrt(dx * dx + dy * dy + dz * dz)
        if d < 1e-4:
            continue
        # Merge sub-0.12 mm micro-segments on interior BSpline knots while always keeping endpoint
        if d < min_chord and k_i < n_raw - 1:
            continue
        if d > max_chord:
            n_sub = int(math.ceil(d / step))
            for k in range(1, n_sub + 1):
                f = k / float(n_sub)
                out.append((p_prev[0] + dx * f, p_prev[1] + dy * f, p_prev[2] + dz * f))
        else:
            out.append(p_cur)
    return out if len(out) >= 2 else []


def _stitch_slice_polylines_with_normals(polylines, seam_tol=0.25):
    """Chain separate [(p_xyz, n_xyz), ...] polylines on a slice plane whose endpoints meet within seam_tol."""
    remaining = [list(pl) for pl in polylines if len(pl) >= 2]
    if len(remaining) <= 1:
        return remaining

    tol = max(1e-4, float(seam_tol))
    cos_same_n = math.cos(math.radians(5.0))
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
            head_p = chain[0][0]
            tail_p = chain[-1][0]
            for idx, cand in enumerate(remaining):
                c0_p, c1_p = cand[0][0], cand[-1][0]
                for mode_k, d_val in (
                    ("tail_head", _dist(tail_p, c0_p)),
                    ("tail_tail", _dist(tail_p, c1_p)),
                    ("head_tail", _dist(head_p, c1_p)),
                    ("head_head", _dist(head_p, c0_p)),
                ):
                    if d_val <= best_d:
                        best_d = d_val
                        best_idx = idx
                        best_mode = mode_k
            if best_idx >= 0:
                cand = remaining.pop(best_idx)
                if best_mode == "tail_head":
                    drop = (_dist(tail_p, cand[0][0]) < 1e-2) and (kinematics._v_dot(chain[-1][1], cand[0][1]) >= cos_same_n)
                    chain.extend(cand[1:] if drop else cand)
                elif best_mode == "tail_tail":
                    cand.reverse()
                    drop = (_dist(tail_p, cand[0][0]) < 1e-2) and (kinematics._v_dot(chain[-1][1], cand[0][1]) >= cos_same_n)
                    chain.extend(cand[1:] if drop else cand)
                elif best_mode == "head_tail":
                    drop = (_dist(cand[-1][0], head_p) < 1e-2) and (kinematics._v_dot(cand[-1][1], chain[0][1]) >= cos_same_n)
                    chain = (cand[:-1] if drop else cand) + chain
                elif best_mode == "head_head":
                    cand.reverse()
                    drop = (_dist(cand[-1][0], head_p) < 1e-2) and (kinematics._v_dot(cand[-1][1], chain[0][1]) >= cos_same_n)
                    chain = (cand[:-1] if drop else cand) + chain
                grew = True
        stitched.append(chain)

    return stitched


def split_polyline_at_creases(pts_with_normals, crease_break_deg=25.0, is_closed=False):
    """Split a [(c_xyz, n_xyz), ...] pass wherever adjacent surface normals jump > crease_break_deg.

    Returns list of (seg_pts, seg_is_closed).
    When is_closed is True and there are no creases, preserves the intact closed ring; if there
    is at least one genuine sharp crease, rotates the ring to break at the first crease so
    continuous walls are never split arbitrarily across the OCCT wire start seam.
    """
    if len(pts_with_normals) < 2:
        return []

    cos_lim = math.cos(math.radians(max(1.0, min(179.0, float(crease_break_deg)))))

    if is_closed and len(pts_with_normals) >= 4:
        has_dup = kinematics._v_len(
            kinematics._v_sub(pts_with_normals[-1][0], pts_with_normals[0][0])
        ) < 0.25
        ring = list(pts_with_normals[:-1]) if has_dup else list(pts_with_normals)
        m = len(ring)
        if m >= 3:
            crease_edges = [
                k for k in range(m)
                if kinematics._v_dot(ring[k][1], ring[(k + 1) % m][1]) < cos_lim
            ]
            if not crease_edges:
                closed_ring = list(ring) + [ring[0]]
                return [(closed_ring, True)]
            start_k = (crease_edges[0] + 1) % m
            pts_work = ring[start_k:] + ring[:start_k]
            segs = []
            cur = [pts_work[0]]
            for pt in pts_work[1:]:
                if kinematics._v_dot(cur[-1][1], pt[1]) < cos_lim:
                    if len(cur) >= 2:
                        segs.append((cur, False))
                    cur = [pt]
                else:
                    cur.append(pt)
            if len(cur) >= 2:
                segs.append((cur, False))
            return segs

    segs = []
    cur = [pts_with_normals[0]]
    for pt in pts_with_normals[1:]:
        prev_n = cur[-1][1]
        cur_n = pt[1]
        if kinematics._v_dot(prev_n, cur_n) < cos_lim:
            if len(cur) >= 2:
                segs.append((cur, False))
            cur = [pt]
        else:
            cur.append(pt)
    if len(cur) >= 2:
        segs.append((cur, False))
    return segs


def _rotate_closed_ring_to_flat_midpoint(pts_with_n):
    """Rotate a closed [(c_xyz, n_xyz), ...] ring so index 0 sits at the midpoint of its longest flat run."""
    if len(pts_with_n) < 4:
        return pts_with_n
    has_dup = kinematics._v_len(kinematics._v_sub(pts_with_n[-1][0], pts_with_n[0][0])) < 0.25
    ring = list(pts_with_n[:-1]) if has_dup else list(pts_with_n)
    m = len(ring)
    if m < 3:
        return pts_with_n

    cos_flat = math.cos(math.radians(2.0))
    edge_len = [kinematics._v_len(kinematics._v_sub(ring[(k + 1) % m][0], ring[k][0])) for k in range(m)]
    edge_flat = [
        (edge_len[k] > 1e-4) and (kinematics._v_dot(ring[k][1], ring[(k + 1) % m][1]) >= cos_flat)
        for k in range(m)
    ]

    best_idx = 0
    if any(edge_flat):
        start_scan = 0
        for k in range(m):
            if not edge_flat[k]:
                start_scan = (k + 1) % m
                break
        best_run_len = -1.0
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
                        best_idx = ek
                        break
                    acc += edge_len[ek]
    rotated = ring[best_idx:] + ring[:best_idx]
    rotated.append(rotated[0])
    return rotated


def align_closed_ring_start(pts_with_n, ref_xyz):
    """Rotate a closed [(c_xyz, n_xyz), ...] ring so its start/end vertex is closest to ref_xyz."""
    if len(pts_with_n) < 4 or ref_xyz is None:
        return pts_with_n
    has_dup = kinematics._v_len(kinematics._v_sub(pts_with_n[-1][0], pts_with_n[0][0])) < 0.25
    ring = list(pts_with_n[:-1]) if has_dup else list(pts_with_n)
    m = len(ring)
    if m < 3:
        return pts_with_n
    rx, ry, rz = float(ref_xyz[0]), float(ref_xyz[1]), float(ref_xyz[2])
    best_idx = 0
    best_d2 = 1e30
    for k, (c_xyz, _) in enumerate(ring):
        dx = c_xyz[0] - rx
        dy = c_xyz[1] - ry
        dz = c_xyz[2] - rz
        d2 = dx * dx + dy * dy + dz * dz
        if d2 < best_d2:
            best_d2 = d2
            best_idx = k
    rotated = ring[best_idx:] + ring[:best_idx]
    rotated.append(rotated[0])
    return rotated


def chain_slice_rows_into_strips(slice_rows, stepover_mm, zig_zag=True, top_down=True):
    """Group multi-segment plane slices into contiguous strips and align closed-loop seams.

    - Closed waterline loops stay in 1 continuous top-to-bottom strip with each ring's seam
      aligned directly beneath the previous ring's end (zero mid-cut retracts, and alternating
      CW/CCW under ZigZag eliminates C-axis windup).
    - Multi-segment slices (e.g., sharp-corner walls, trimmed holes, or pockets with islands)
      finish each contiguous wall strip top-to-bottom before retracting once to the next strip.

    slice_rows: list of lists of (pts_with_n, is_closed) per slice level.
    Returns list of (pts_with_n, is_rev) passes ready for tool-axis calculation.
    """
    if not slice_rows:
        return []

    def _seg_stats(pts):
        n = len(pts)
        cx = sum(p[0][0] for p in pts) / float(n)
        cy = sum(p[0][1] for p in pts) / float(n)
        cz = sum(p[0][2] for p in pts) / float(n)
        nx = sum(p[1][0] for p in pts)
        ny = sum(p[1][1] for p in pts)
        nz = sum(p[1][2] for p in pts)
        n_avg = kinematics._v_norm((nx, ny, nz), fallback=pts[0][1])
        arc_l = sum(kinematics._v_len(kinematics._v_sub(pts[k + 1][0], pts[k][0])) for k in range(n - 1))
        return (cx, cy, cz), n_avg, arc_l

    match_tol = max(float(stepover_mm) * 4.5, 6.0)
    active_strips = []
    finished_strips = []

    for s_idx, row_segs in enumerate(slice_rows):
        if not row_segs:
            finished_strips.extend(active_strips)
            active_strips = []
            continue

        seg_infos = []
        for pts, is_cl in row_segs:
            if len(pts) < 2:
                continue
            mid, n_avg, arc_l = _seg_stats(pts)
            seg_infos.append({"pts": pts, "is_closed": bool(is_cl), "mid": mid, "n_avg": n_avg, "len": arc_l})

        pairs = []
        for st_i, strip in enumerate(active_strips):
            last_seg = strip["rows"][-1]
            for seg_i, seg in enumerate(seg_infos):
                if strip["is_closed"] != seg["is_closed"]:
                    continue
                if seg["is_closed"]:
                    d_c = kinematics._v_len(kinematics._v_sub(seg["mid"], last_seg["mid"]))
                    len_ratio = seg["len"] / max(last_seg["len"], 1e-4)
                    if d_c <= match_tol and 0.45 <= len_ratio <= 2.25:
                        pairs.append((d_c, st_i, seg_i))
                else:
                    if kinematics._v_dot(last_seg["n_avg"], seg["n_avg"]) < 0.50:
                        continue
                    d_same = 0.5 * (
                        kinematics._v_len(kinematics._v_sub(last_seg["pts"][0][0], seg["pts"][0][0]))
                        + kinematics._v_len(kinematics._v_sub(last_seg["pts"][-1][0], seg["pts"][-1][0]))
                    )
                    d_flip = 0.5 * (
                        kinematics._v_len(kinematics._v_sub(last_seg["pts"][0][0], seg["pts"][-1][0]))
                        + kinematics._v_len(kinematics._v_sub(last_seg["pts"][-1][0], seg["pts"][0][0]))
                    )
                    d_end = min(d_same, d_flip)
                    d_mid = kinematics._v_len(kinematics._v_sub(seg["mid"], last_seg["mid"]))
                    cost = min(d_end, d_mid)
                    if cost <= match_tol:
                        pairs.append((cost, st_i, seg_i))

        pairs.sort(key=lambda item: item[0])
        matched_strips = set()
        matched_segs = set()
        next_active = []

        for _, st_i, seg_i in pairs:
            if st_i in matched_strips or seg_i in matched_segs:
                continue
            matched_strips.add(st_i)
            matched_segs.add(seg_i)
            active_strips[st_i]["rows"].append(seg_infos[seg_i])
            next_active.append(active_strips[st_i])

        for st_i, strip in enumerate(active_strips):
            if st_i not in matched_strips:
                finished_strips.append(strip)

        for seg_i, seg in enumerate(seg_infos):
            if seg_i not in matched_segs:
                next_active.append({"is_closed": seg["is_closed"], "rows": [seg]})

        active_strips = next_active

    finished_strips.extend(active_strips)

    built_strips = []
    for strip in finished_strips:
        rows = strip["rows"]
        if not rows:
            continue
        if top_down and len(rows) >= 2:
            half = max(1, len(rows) // 2)
            z_first = sum(r["mid"][2] for r in rows[:half]) / float(half)
            z_last = sum(r["mid"][2] for r in rows[len(rows) - half:]) / float(half)
            if z_first < z_last - 0.05:
                rows = list(reversed(rows))

        strip_passes = []
        if strip["is_closed"]:
            prev_end_xyz = None
            for k, r in enumerate(rows):
                pts = list(r["pts"])
                if k == 0:
                    pts = _rotate_closed_ring_to_flat_midpoint(pts)
                else:
                    pts = align_closed_ring_start(pts, prev_end_xyz)
                is_rev = bool(zig_zag and (k % 2 == 1))
                if is_rev:
                    pts = list(reversed(pts))
                prev_end_xyz = pts[-1][0]
                strip_passes.append((pts, is_rev))
        else:
            for k, r in enumerate(rows):
                pts = list(r["pts"])
                if k == 0:
                    if top_down and pts[0][0][2] < pts[-1][0][2] - 0.05:
                        pts = list(reversed(pts))
                    is_rev = False
                else:
                    prev_pts = strip_passes[-1][0]
                    if zig_zag:
                        ref_pt = prev_pts[-1][0]
                        if (
                            kinematics._v_len(kinematics._v_sub(pts[-1][0], ref_pt))
                            < kinematics._v_len(kinematics._v_sub(pts[0][0], ref_pt))
                        ):
                            pts = list(reversed(pts))
                        is_rev = (k % 2 == 1)
                    else:
                        ref_pt = prev_pts[0][0]
                        if (
                            kinematics._v_len(kinematics._v_sub(pts[-1][0], ref_pt))
                            < kinematics._v_len(kinematics._v_sub(pts[0][0], ref_pt))
                        ):
                            pts = list(reversed(pts))
                        is_rev = False
                strip_passes.append((pts, is_rev))

        if strip_passes:
            max_z = max(p[0][2] for seg_pts, _ in strip_passes for p in seg_pts)
            built_strips.append({"passes": strip_passes, "max_z": max_z})

    if not built_strips:
        return []

    ordered_strips = []
    remaining = list(built_strips)
    if top_down:
        best_i = max(range(len(remaining)), key=lambda idx: remaining[idx]["max_z"])
        ordered_strips.append(remaining.pop(best_i))
    else:
        ordered_strips.append(remaining.pop(0))

    while remaining:
        last_end = ordered_strips[-1]["passes"][-1][0][-1][0]
        best_i = min(
            range(len(remaining)),
            key=lambda idx: kinematics._v_len(
                kinematics._v_sub(remaining[idx]["passes"][0][0][0][0], last_end)
            ),
        )
        ordered_strips.append(remaining.pop(best_i))

    out_passes = []
    for st in ordered_strips:
        out_passes.extend(st["passes"])
    return out_passes


def _is_stay_down_link_clear(
    c_from,
    c_to,
    v_from,
    v_to,
    obstacle_tris,
    obstacle_pts,
    tool_rad,
    flute_len=25.0,
    shank_clr=0.25,
    check_col=True,
):
    """Verify a direct stay-down stepover link between two passes clears all obstacles & shanks."""
    min_clear = max(0.05, float(tool_rad) - 0.05)
    search_r = float(tool_rad) + 0.5

    if obstacle_tris is not None:
        for frac in (0.25, 0.50, 0.75):
            cm = (
                c_from[0] + (c_to[0] - c_from[0]) * frac,
                c_from[1] + (c_to[1] - c_from[1]) * frac,
                c_from[2] + (c_to[2] - c_from[2]) * frac,
            )
            if min_dist_to_obstacle_tris(cm, obstacle_tris, search_r) < min_clear:
                return False

    if check_col and obstacle_pts is not None and obstacle_pts.shape[0] > 0:
        cm = (
            0.5 * (c_from[0] + c_to[0]),
            0.5 * (c_from[1] + c_to[1]),
            0.5 * (c_from[2] + c_to[2]),
        )
        vm = kinematics.slerp_unit_vec(v_from, v_to, 0.5)
        hit, _, _ = check_shank_collision_np(
            cm, vm, obstacle_pts, tool_rad, flute_len=flute_len, clearance=shank_clr
        )
        if hit:
            return False

    return True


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
    face_entries = []
    sample_cloud = []
    plane_cls = getattr(Part, "Plane", None) if Part is not None else None
    for parent_obj, _, face in island_targets:
        out_sign = cam_common.auto_outward_sign(parent_obj, face) if auto_out else 1.0
        n_sign = -1.0 if (invert_n ^ (out_sign < 0.0)) else 1.0
        bb = face.BoundBox
        bb_t = (float(bb.XMin), float(bb.XMax), float(bb.YMin), float(bb.YMax), float(bb.ZMin), float(bb.ZMax))

        # Precompute constant normal for flat Plane faces (0 OCCT normal calls per slice point!)
        const_n = None
        fallback_n = (0.0, 0.0, 1.0)
        try:
            u0, u1, v0, v1 = face.ParameterRange
            nm = App.Vector(face.normalAt(0.5 * (u0 + u1), 0.5 * (v0 + v1))) * n_sign
            if nm.Length > 1e-6:
                nm.normalize()
                fallback_n = (float(nm.x), float(nm.y), float(nm.z))
            surf = getattr(face, "Surface", None)
            if (plane_cls is not None and isinstance(surf, plane_cls)) or type(surf).__name__ == "Plane":
                const_n = fallback_n
        except Exception:
            pass

        face_entries.append((face, n_sign, bb_t, const_n, fallback_n))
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

    # Precompute each face's [d_lo, d_hi] range along n_slice to skip out-of-range faces on every Z level
    face_slice_info = []
    nx_s, ny_s, nz_s = n_slice
    for face, n_sign, bb_t, const_n, fallback_n in face_entries:
        x0, x1, y0, y1, z0, z1 = bb_t
        d_lo = (x0 if nx_s >= 0.0 else x1) * nx_s + (y0 if ny_s >= 0.0 else y1) * ny_s + (z0 if nz_s >= 0.0 else z1) * nz_s
        d_hi = (x1 if nx_s >= 0.0 else x0) * nx_s + (y1 if ny_s >= 0.0 else y0) * ny_s + (z1 if nz_s >= 0.0 else z0) * nz_s
        face_slice_info.append((face, n_sign, d_lo - 0.05, d_hi + 0.05, const_n, fallback_n))

    eps = min(0.05, 0.1 * stepover_mm, 0.05 * span)
    n_slices = max(2, min(1000, int(math.ceil(span / stepover_mm)) + 1))
    d_vals = np.linspace(d_min + eps, d_max - eps, n_slices, dtype=np.float64)
    if top_down and n_slice[2] > 0.1:
        d_vals = d_vals[::-1]

    slice_vec = App.Vector(n_slice[0], n_slice[1], n_slice[2])
    seam_tol = max(0.20, min(1.0, sample_mm * 0.5))
    slice_rows = []

    for d_val in d_vals:
        df = float(d_val)
        raw_polylines_n = []
        # Slice each active face directly so every point knows its exact face & normal
        # (eliminates 100% of cross-face isInside() and distToShape() OCCT overhead!)
        for face, n_sign, f_dlo, f_dhi, const_n, fallback_n in face_slice_info:
            if df < f_dlo or df > f_dhi:
                continue
            try:
                wires = face.slice(slice_vec, df)
            except Exception:
                continue
            if not wires:
                continue
            surf = face.Surface if const_n is None else None
            for w in wires:
                pl_w = _discretize_slice_wire_adaptive(w, sample_mm)
                if len(pl_w) < 2:
                    continue
                if const_n is not None:
                    raw_polylines_n.append([(p_xyz, const_n) for p_xyz in pl_w])
                else:
                    pl_with_n = []
                    prev_n = fallback_n
                    for p_xyz in pl_w:
                        n_xyz = prev_n
                        try:
                            u_p, v_p = surf.parameter(App.Vector(p_xyz[0], p_xyz[1], p_xyz[2]))
                            nv = App.Vector(face.normalAt(u_p, v_p)) * n_sign
                            if nv.Length > 1e-6:
                                nv.normalize()
                                n_xyz = (float(nv.x), float(nv.y), float(nv.z))
                                prev_n = n_xyz
                        except Exception:
                            pass
                        pl_with_n.append((p_xyz, n_xyz))
                    raw_polylines_n.append(pl_with_n)

        if not raw_polylines_n:
            continue

        stitched_pls = _stitch_slice_polylines_with_normals(raw_polylines_n, seam_tol=seam_tol)

        oriented_pls = []
        close_tol = max(0.5, sample_mm * 1.5)
        for pl in stitched_pls:
            if len(pl) < 2:
                continue
            p_start, p_end = pl[0][0], pl[-1][0]
            dp = kinematics._v_sub(p_end, p_start)
            pl_is_closed = (len(pl) >= 3 and kinematics._v_len(dp) <= close_tol)
            if pl_is_closed:
                cx = sum(pt[0][0] for pt in pl) / float(len(pl))
                cy = sum(pt[0][1] for pt in pl) / float(len(pl))
                cz = sum(pt[0][2] for pt in pl) / float(len(pl))
                signed_area = 0.0
                for k_pt in range(len(pl) - 1):
                    r0 = (pl[k_pt][0][0] - cx, pl[k_pt][0][1] - cy, pl[k_pt][0][2] - cz)
                    r1 = (pl[k_pt + 1][0][0] - cx, pl[k_pt + 1][0][1] - cy, pl[k_pt + 1][0][2] - cz)
                    signed_area += kinematics._v_dot(kinematics._v_cross(r0, r1), n_slice)
                if signed_area < 0.0:
                    pl = list(reversed(pl))
                mid_proj = kinematics._v_dot((cx, cy, cz), flow_dir)
            else:
                if kinematics._v_dot(dp, flow_dir) < 0.0:
                    pl = list(reversed(pl))
                mid_proj = 0.5 * (
                    kinematics._v_dot(pl[0][0], flow_dir) + kinematics._v_dot(pl[-1][0], flow_dir)
                )
            oriented_pls.append((mid_proj, pl, pl_is_closed))

        oriented_pls.sort(key=lambda item: item[0])

        row_segments = []
        for _, pl, pl_is_closed in oriented_pls:
            pts_with_n = []
            prev_p = None
            prev_n_chk = None
            for p_xyz, n_xyz in pl:
                if (
                    prev_p is not None
                    and kinematics._v_len(kinematics._v_sub(p_xyz, prev_p)) < 1e-4
                    and prev_n_chk is not None
                    and kinematics._v_dot(n_xyz, prev_n_chk) > 0.996
                ):
                    continue
                c_xyz = (
                    p_xyz[0] + n_xyz[0] * eff_r,
                    p_xyz[1] + n_xyz[1] * eff_r,
                    p_xyz[2] + n_xyz[2] * eff_r,
                )
                pts_with_n.append((c_xyz, n_xyz))
                prev_p = p_xyz
                prev_n_chk = n_xyz

            if len(pts_with_n) >= 2:
                row_segments.extend(
                    split_polyline_at_creases(
                        pts_with_n, crease_break_deg=crease_deg, is_closed=pl_is_closed
                    )
                )

        if row_segments:
            slice_rows.append(row_segments)

    island_passes = chain_slice_rows_into_strips(
        slice_rows, stepover_mm=stepover_mm, zig_zag=zig_zag, top_down=top_down
    )
    return island_passes, n_slice


def _generate_stitched_plane_slice_passes(targets, obj, tool_rad, stock_allowance):
    """Slice connected face islands independently with parallel B-Rep planes to bridge seams & trimmed holes."""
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
    return cam_common.get_camera_spindle_axis(as_vector=False)


def compute_camera_focal_point(raw_passes, cam_axis, focal_dist=0.0):
    """Compute a 3D focal point centered on the toolpath along cam_axis, or None if parallel.

    - focal_dist == 0.0: returns None (parallel / orthographic Camera View).
    - focal_dist > 0.0 (Aim Inward / Through Point): places focal point focal_dist mm past the
      top/mouth of the toolpath along +cam_axis, so the spindle shank converges through the
      middle of the hole/pocket opening away from surrounding walls and overhangs.
    - focal_dist < 0.0 (Fan Outward / From Point): places focal point |focal_dist| mm behind the
      bottom of the toolpath along -cam_axis, so the spindle fans outward around external bosses.
    """
    d = float(focal_dist)
    if abs(d) < 1e-3 or not raw_passes:
        return None

    v_cam = kinematics._v_norm(kinematics._to_xyz(cam_axis), fallback=(0.0, 0.0, 1.0))
    xs, ys, zs = [], [], []
    for pass_pts, _ in raw_passes:
        for c_xyz, _ in pass_pts:
            xs.append(float(c_xyz[0]))
            ys.append(float(c_xyz[1]))
            zs.append(float(c_xyz[2]))
    if not xs:
        return None

    mid = (
        0.5 * (min(xs) + max(xs)),
        0.5 * (min(ys) + max(ys)),
        0.5 * (min(zs) + max(zs)),
    )

    s_vals = [
        (x - mid[0]) * v_cam[0] + (y - mid[1]) * v_cam[1] + (z - mid[2]) * v_cam[2]
        for x, y, z in zip(xs, ys, zs)
    ]
    s_anchor = max(s_vals) if d > 0.0 else min(s_vals)
    s_focal = s_anchor + d
    return (
        mid[0] + v_cam[0] * s_focal,
        mid[1] + v_cam[1] * s_focal,
        mid[2] + v_cam[2] * s_focal,
    )


def compute_camera_focal_axis(point_xyz, cam_axis, focal_pt=None, focal_dist=0.0):
    """Return unit spindle axis at point_xyz aimed through (or outward from) focal_pt.

    Falls back to cam_axis when focal_pt is None or focal_dist == 0 (parallel mode).
    """
    v_cam = kinematics._v_norm(kinematics._to_xyz(cam_axis), fallback=(0.0, 0.0, 1.0))
    d = float(focal_dist)
    if focal_pt is None or abs(d) < 1e-3:
        return v_cam
    px, py, pz = kinematics._to_xyz(point_xyz)
    fx, fy, fz = float(focal_pt[0]), float(focal_pt[1]), float(focal_pt[2])
    if d > 0.0:
        vec = (fx - px, fy - py, fz - pz)
    else:
        vec = (px - fx, py - fy, pz - fz)
    if kinematics._v_len(vec) < 1e-6:
        return v_cam
    return kinematics._v_norm(vec, fallback=v_cam)


def compute_camera_blended_axis(
    surf_normal,
    v_base,
    cam_axis,
    blend=1.0,
    min_normal_dot=0.20,
    machine_mode="5Axis_AC",
):
    """Blend nominal surface tool axis toward a captured camera axis with a cutting-hemisphere guard.

    - blend = 1.0: holds cam_axis as a calm fixed orientation.
    - 0.0 < blend < 1.0: slerps smoothly from v_base (LeadTilt) toward cam_axis.
    - Guardrail: if the surface wraps past ~78 deg from the blended axis (v . n < min_normal_dot),
      smoothly slerps back toward surf_normal so the cutter shank does not dive into the cut surface.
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
    a_deg, b_deg, c_deg, _, _ = kinematics.solve_rotary_angles(
        vx, vy, vz,
        prev_a=0.0, prev_b=0.0, prev_c=float(start_c),
        a_min=a_min, a_max=a_max, machine_mode=machine_mode,
    )
    return a_deg, b_deg, c_deg


def _generate_ocl_dropcutter_passes(targets, obj, tool_rad, stock_allowance):
    """Pre-index selected faces to average/camera normal +Z, run OCL BallCutter DropCutter, map back."""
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
        self._last_focal_pt = None
        self._last_stats = {}
        self._obs_cache_key = None
        self._obs_cache_tris = None
        self._obs_cache_pts = None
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
            ("App::PropertyFloat", "CameraBlend", "Orientation", "Blend weight toward CameraAxis / Focal Point in CameraView mode (0..1; 1.0 = full camera/focal aim)", 1.0),
            ("App::PropertyFloat", "CameraFocalDistance", "Orientation", "Focal point distance along CameraAxis from path top/bottom (0 = parallel; +mm = aim inward through hole/pocket mouth; -mm = fan outward from boss)", 0.0),
            ("App::PropertyFloat", "PoleAvoidDeg", "Orientation", "Minimum tilt from vertical Z to avoid A=0 C-axis whip (deg)", 3.0),
            ("App::PropertyInteger", "SmoothAxisPasses", "Orientation", "Tool-axis smoothing passes per flowline", 2),
            ("App::PropertyInteger", "USteps", "Sampling", "U grid steps (DirectUVFlowline)", 40),
            ("App::PropertyInteger", "VSteps", "Sampling", "V grid steps (DirectUVFlowline)", 20),
            ("App::PropertyFloat", "Stepover", "Sampling", "Distance between adjacent passes (mm)", 1.0),
            ("App::PropertyFloat", "SampleInterval", "Sampling", "Point spacing along each pass (mm)", 1.0),
            ("App::PropertyFloat", "StockAllowance", "Sampling", "Extra normal stock offset (mm)", 0.0),
            ("App::PropertyBool", "MultiPassRoughing", "Roughing", "Step outward along each station's tool axis for multi-pass 3D roughing", False),
            ("App::PropertyFloat", "RoughingStock", "Roughing", "Total roughing stock height along the tool axis above the finish pass (mm)", 3.0),
            ("App::PropertyFloat", "LayerStep", "Roughing", "Maximum depth removed per tool-axis roughing layer (mm)", 1.0),
            ("App::PropertyBool", "ClipRoughingToStock", "Roughing", "Skip outer roughing sample points outside Job.Stock to avoid air-cutting", True),
            ("App::PropertyBool", "SwapUV", "Sampling", "Swap U/V pass direction (DirectUVFlowline)", False),
            ("App::PropertyBool", "ZigZag", "Sampling", "Alternate pass directions to reduce retracts", True),
            ("App::PropertyBool", "LockZigZagOrientation", "Orientation", "Push-Pull ZigZag: keep same tool lean on return passes instead of flipping 180 deg", True),
            ("App::PropertyBool", "StayDownStepover", "Sampling", "Link adjacent ZigZag passes with a smooth G1 stepover instead of retracting to ClearanceHeight", True),
            ("App::PropertyBool", "TopDownOrder", "Sampling", "Always start passes from the highest +Z side and work downward to avoid deep plunges", True),
            ("App::PropertyFloat", "LeadInLength", "Sampling", "Soft tangential + axial lead-in ramp length on non-stay-down pass entries (mm; 0 = vertical plunge)", 1.5),
            ("App::PropertyBool", "AutoOutwardNormal", "Sampling", "Auto-orient face normals outside parent solid", True),
            ("App::PropertyBool", "InvertNormal", "Sampling", "Flip surface normal direction", False),
            ("App::PropertyBool", "AvoidAdjacentBallGouge", "Safety", "Roll onto root fillets / trim pass points where the ball hemisphere would dig into joined/adjacent faces", True),
            ("App::PropertyBool", "CheckShankCollision", "Safety", "Read-only check of tilted cutter shank against non-selected Job.Model faces (warns & draws Red Porcupine needles)", True),
            ("App::PropertyFloat", "FluteLength", "Safety", "Cutter axial length checked for shank collisions (mm)", 25.0),
            ("App::PropertyFloat", "ShankClearance", "Safety", "Radial clearance margin around shank (mm)", 0.25),
            ("App::PropertyLink", "ToolController", "CAM", "Ball-nose Tool Controller", None),
            ("App::PropertyLink", "SourceOp", "CAM", "Optional native 3D Surface op (for legacy Wrap3DSurfaceOp mode)", None),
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
                "Captured 3D viewport spindle direction for CameraView tilt mode",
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

        if not hasattr(obj, "UseRTCP"):
            obj.addProperty(
                "App::PropertyBool",
                "UseRTCP",
                "Kinematics",
                "Emit part-space X/Y/Z with G43.4/G49 for controllers with RTCP/TCPC (skips non-TCP linearization)",
            )
            obj.UseRTCP = False

        if not hasattr(obj, "MachineMode"):
            obj.addProperty(
                "App::PropertyEnumeration",
                "MachineMode",
                "Kinematics",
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
        self._last_porcupine_samples = []
        self._last_focal_pt = None
        self._last_stats = {}
        self._obs_cache_key = None
        self._obs_cache_tris = None
        self._obs_cache_pts = None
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
        use_rtcp = bool(getattr(obj, "UseRTCP", False))
        pivot_len = 0.0 if use_rtcp else float(obj.PivotLength)
        a_min, a_max = float(obj.AMin), float(obj.AMax)
        start_c = float(obj.StartC)
        machine_mode = str(getattr(obj, "MachineMode", "5Axis_AC"))
        prof = kinematics.get_machine_profile(machine_mode)
        need_axis_retract = use_rtcp or (prof["kin"] != "table_table")
        lead_deg = float(obj.LeadAngle)
        tilt_deg = float(obj.TiltAngle)
        tilt_mode = str(getattr(obj, "TiltMode", "LeadTilt"))
        radial_w = float(getattr(obj, "RadialWeight", 0.35))
        cam_blend = max(0.0, min(1.0, float(getattr(obj, "CameraBlend", 1.0))))
        cam_focal_dist = float(getattr(obj, "CameraFocalDistance", 0.0))
        cam_axis_prop = getattr(obj, "CameraAxis", None)
        cam_axis_xyz = (
            kinematics._v_norm(kinematics._to_xyz(cam_axis_prop), fallback=(0.0, 0.0, 1.0))
            if cam_axis_prop is not None
            else (0.0, 0.0, 1.0)
        )
        pole_avoid = float(getattr(obj, "PoleAvoidDeg", 3.0))
        smooth_passes = int(getattr(obj, "SmoothAxisPasses", 2))
        lin_nontcp = False if use_rtcp else bool(getattr(obj, "LinearizeNonTCP", True))
        lin_tol = max(0.001, float(getattr(obj, "LinearizeTol", 0.01)))
        use_g93 = bool(getattr(obj, "UseInverseTime", True))
        stock_allow = float(getattr(obj, "StockAllowance", 0.0))
        lock_zz_ori = bool(getattr(obj, "LockZigZagOrientation", True))
        stay_down = bool(getattr(obj, "StayDownStepover", True))
        lead_in_mm = max(0.0, float(getattr(obj, "LeadInLength", 1.5)))
        avoid_ball_gouge = bool(getattr(obj, "AvoidAdjacentBallGouge", True))
        check_col = bool(getattr(obj, "CheckShankCollision", True))
        flute_len = float(getattr(obj, "FluteLength", 25.0))
        shank_clr = float(getattr(obj, "ShankClearance", 0.25))

        mode = str(getattr(obj, "SurfaceMode", "DirectUVFlowline"))
        multi_rough = bool(getattr(obj, "MultiPassRoughing", False))
        rough_stock = max(0.0, float(getattr(obj, "RoughingStock", 3.0)))
        layer_step = max(0.05, float(getattr(obj, "LayerStep", 1.0)))
        clip_to_stock = bool(getattr(obj, "ClipRoughingToStock", True))
        layer_offsets = build_surface_layer_allowances(
            0.0, multi_pass=multi_rough, roughing_stock=rough_stock, layer_step=layer_step
        )

        t_start = time.perf_counter()
        parent_job = cam_common.find_parent_job(obj)
        stock_cyl = cam_common.get_stock_cylinder_info(parent_job) if (multi_rough and clip_to_stock) else None
        stock_bbox = cam_common.get_stock_bbox_tuple(parent_job) if (multi_rough and clip_to_stock and stock_cyl is None) else None

        # Cache obstacle geometry across dialog Apply clicks when BaseFaces & Job.Model are unchanged
        need_obs = avoid_ball_gouge or check_col
        obs_key = (
            cam_common.build_obstacle_cache_signature(targets, parent_job, extra_key=round(float(tool_rad), 3))
            if need_obs
            else None
        )
        if need_obs and obs_key == getattr(self, "_obs_cache_key", None) and getattr(self, "_obs_cache_tris", None) is not None:
            obstacle_tris = self._obs_cache_tris if avoid_ball_gouge else None
            obstacle_pts = self._obs_cache_pts if check_col else np.empty((0, 3), dtype=np.float32)
        else:
            raw_tris = (
                cam_common.build_obstacle_triangles(targets, job=parent_job, deflection=0.2, include_normals=True)
                if need_obs
                else None
            )
            if raw_tris is not None:
                raw_pts = _build_shank_cloud_from_tris(raw_tris, tool_rad=tool_rad) if check_col else np.empty((0, 3), dtype=np.float32)
                self._obs_cache_key = obs_key
                self._obs_cache_tris = raw_tris
                self._obs_cache_pts = raw_pts
            else:
                raw_pts = np.empty((0, 3), dtype=np.float32)
            obstacle_tris = raw_tris if avoid_ball_gouge else None
            obstacle_pts = raw_pts if check_col else np.empty((0, 3), dtype=np.float32)
        t_obs = time.perf_counter()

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
        t_gen = time.perf_counter()

        # Crop obstacle_tris once to the active toolpath's AABB and build a fast 3D spatial grid
        active_obs_tris = obstacle_tris
        if raw_passes and obstacle_tris is not None:
            all_c_tmp = [c_xyz for pp, _ in raw_passes for c_xyz, _ in pp]
            if all_c_tmp:
                c_np_tmp = np.asarray(all_c_tmp, dtype=np.float32)
                eff_r_pad = float(tool_rad) + float(stock_allow)
                sr_grid = eff_r_pad + 1.0
                box_pad = sr_grid + eff_r_pad * 2.5 + float(lead_in_mm)
                active_obs_tris = _build_tri_spatial_grid(
                    obstacle_tris,
                    pad_r=sr_grid,
                    crop_min=c_np_tmp.min(axis=0) - box_pad,
                    crop_max=c_np_tmp.max(axis=0) + box_pad,
                )

        total_gouge_trimmed = 0
        total_fillet_rolled = 0
        if raw_passes and avoid_ball_gouge and active_obs_tris is not None:
            eff_ball_r = float(tool_rad) + float(stock_allow)
            raw_passes, total_gouge_trimmed, total_fillet_rolled = trim_passes_against_obstacles(
                raw_passes, active_obs_tris, eff_ball_r, edge_tol=0.05
            )
        t_gouge = time.perf_counter()

        # Crop obstacle_pts once to the active toolpath's shank reach AABB
        active_obs_pts = obstacle_pts
        if raw_passes and check_col and obstacle_pts.shape[0] > 0:
            all_c_tmp = [c_xyz for pp, _ in raw_passes for c_xyz, _ in pp]
            if all_c_tmp:
                c_np_tmp = np.asarray(all_c_tmp, dtype=np.float32)
                reach = float(flute_len) + float(tool_rad) + float(shank_clr) + 2.0
                p0_r = c_np_tmp.min(axis=0) - reach
                p1_r = c_np_tmp.max(axis=0) + reach
                m_r = (
                    (obstacle_pts[:, 0] >= p0_r[0]) & (obstacle_pts[:, 0] <= p1_r[0])
                    & (obstacle_pts[:, 1] >= p0_r[1]) & (obstacle_pts[:, 1] <= p1_r[1])
                    & (obstacle_pts[:, 2] >= p0_r[2]) & (obstacle_pts[:, 2] <= p1_r[2])
                )
                active_obs_pts = np.ascontiguousarray(obstacle_pts[m_r], dtype=np.float32)

        # Step B: Compute smooth nominal tool axes and run read-only shank diagnostics
        focal_pt = (
            compute_camera_focal_point(raw_passes, cam_axis_xyz, focal_dist=cam_focal_dist)
            if (tilt_mode == "CameraView" and abs(cam_focal_dist) >= 1e-3)
            else None
        )
        self._last_focal_pt = focal_pt
        base_passes = []
        total_col_hits = 0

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
                    v_cam_target = compute_camera_focal_axis(
                        c_xyz, cam_axis_xyz, focal_pt=focal_pt, focal_dist=cam_focal_dist
                    )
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
                        else v_cam_target
                    )
                    v_ax = compute_camera_blended_axis(
                        n_exact,
                        v_base,
                        v_cam_target,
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
            if not kinematics.is_5axis_mode(machine_mode):
                axes = [kinematics.project_axis_to_machine_mode(ax, machine_mode=machine_mode) for ax in axes]

            # Read-only vectorized BLAS shank collision diagnostic (never modifies tool axis)
            if check_col and active_obs_pts.shape[0] > 0:
                col_flags, pass_hits = check_pass_shank_collisions_batch(
                    pass_pts,
                    axes,
                    active_obs_pts,
                    tool_rad,
                    flute_len=flute_len,
                    clearance=shank_clr,
                )
                total_col_hits += pass_hits
            else:
                col_flags = [0] * n_pts

            base_passes.append((pass_pts, axes, col_flags))

        t_axes = time.perf_counter()
        # Step C: Offset outer-to-inner along each station's tool axis (d -> 0.0) and solve IK
        solved_passes = []
        porcupine_samples = []
        max_pose_z = -1e9
        total_clamped = 0
        total_lin_added = 0
        total_air_clipped = 0
        cos_jump_thresh = math.cos(math.radians(20.0))

        if tilt_mode == "CameraView":
            current_machine_abc = compute_camera_ik_seed(
                cam_axis_xyz,
                start_c=start_c,
                machine_mode=machine_mode,
                a_min=a_min,
                a_max=a_max,
            )
        else:
            current_machine_abc = (0.0, 0.0, start_c)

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

            for pass_pts, axes, col_flags in layer_passes:
                if len(pass_pts) < 2:
                    continue

                # Always seed from the machine's actual rotary position at the end of the previous pass
                # so C-axis picks the nearest equivalent angle (<= 180 deg) and never unwinds 360 deg on retracts.
                cur_a, cur_b, cur_c = current_machine_abc
                pass_poses = []
                prev_c_xyz = None
                prev_v_ax = None

                for (c_xyz, _), v_ax, c_flag in zip(pass_pts, axes, col_flags):
                    mx, my, mz, ma, mb, mc, p_tip, clamped = kinematics.calculate_ball_pose(
                        c_xyz, v_ax,
                        prev_a=cur_a, prev_b=cur_b, prev_c=cur_c,
                        pivot_len=pivot_len, tool_rad=tool_rad,
                        a_min=a_min, a_max=a_max, machine_mode=machine_mode,
                        use_rtcp=use_rtcp,
                    )
                    if clamped:
                        total_clamped += 1
                    pose = (mx, my, mz, ma, mb, mc, p_tip)

                    # Record porcupine diagnostic sample (all warnings/errors across layers + normal on final layer)
                    st = 2 if (clamped or c_flag == 2) else 0
                    if st == 0 and prev_v_ax is not None and kinematics._v_dot(v_ax, prev_v_ax) < cos_jump_thresh:
                        st = 1
                    if is_final_layer or st > 0:
                        porcupine_samples.append((kinematics._to_xyz(p_tip), v_ax, st))

                    need_subdiv = False
                    if lin_nontcp and pass_poses and prev_c_xyz is not None:
                        p_prev_pose = pass_poses[-1]
                        d_rot_deg = max(
                            abs(ma - p_prev_pose[3]),
                            abs(mb - p_prev_pose[4]),
                            abs(mc - p_prev_pose[5]),
                        )
                        if d_rot_deg >= 0.05:
                            arm_r = math.sqrt(
                                c_xyz[0] * c_xyz[0]
                                + c_xyz[1] * c_xyz[1]
                                + (c_xyz[2] + pivot_len) * (c_xyz[2] + pivot_len)
                            ) + tool_rad
                            d_rad = math.radians(d_rot_deg)
                            if (0.25 * arm_r * d_rad * d_rad) >= lin_tol:
                                need_subdiv = True

                    if need_subdiv:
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
                    current_machine_abc = (pass_poses[-1][3], pass_poses[-1][4], pass_poses[-1][5])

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
            App.Console.PrintWarning(
                f"[My5AxisCAM] 5X Surf (Exp) Shank Check: {total_col_hits} shank collision(s) detected "
                f"(shown as Red Porcupine needles) — adjust Lead/Tilt, Camera angle, or tool and verify in 5X Sim!\n"
            )

        stock_corners = cam_common.get_stock_corners(parent_job)
        if use_rtcp:
            stock_z_top = max((c[2] for c in stock_corners), default=-1e9) + 10.0 if stock_corners else -1e9
            clearance_z = round(max(float(obj.ClearanceHeight), max_pose_z + 5.0, stock_z_top), 4)
        else:
            stock_swing_z = cam_common.compute_stock_swing_clearance(stock_corners, pivot_len=pivot_len, margin=5.0)
            clearance_z = round(max(float(obj.ClearanceHeight), max_pose_z + 5.0, stock_swing_z), 4)
        safe_z = round(float(obj.SafeHeight), 4)
        max_stay_dist = max(6.0, float(tool_rad) * 3.0, float(getattr(obj, "Stepover", 1.0)) * 2.5)

        header_cmds = [
            Path.Command("G17"),
            Path.Command("G90"),
            Path.Command("G21"),
            Path.Command("G94"),
            Path.Command("G0", {"Z": clearance_z}),
        ]
        if use_rtcp:
            header_cmds.append(Path.Command("G43.4"))
        cmds = []

        in_g93 = False
        stay_down_links = 0
        prev_pass_info = None

        def _rot_dict(a_val, b_val, c_val):
            return kinematics.format_rotary_words(a_val, b_val, c_val, machine_mode=machine_mode, decimals=4)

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
                if d_step <= max_stay_dist and da_step <= 20.0 and db_step <= 20.0 and dc_step <= 35.0:
                    if _is_stay_down_link_clear(
                        prev_pass_info["c_end"],
                        pinfo["c_start"],
                        prev_pass_info["v_end"],
                        pinfo["v_start"],
                        obstacle_tris=active_obs_tris,
                        obstacle_pts=active_obs_pts,
                        tool_rad=tool_rad,
                        flute_len=flute_len,
                        shank_clr=shank_clr,
                        check_col=check_col,
                    ):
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
                    if need_axis_retract and prev_pass_info is not None:
                        pe = prev_pass_info["poses"][-1]
                        ve = prev_pass_info["v_end"]
                        pull_r = cam_common.compute_along_axis_clear_distance(
                            pe[6], ve, stock_corners, margin=3.0, min_pull=5.0
                        )
                        pe_xyz = kinematics._to_xyz(pe[6])
                        pr_part = kinematics._v_add(pe_xyz, kinematics._v_scale(ve, pull_r))
                        rx, ry, rz = kinematics.forward_machine_transform(
                            pe[3], pe[4], pe[5], pr_part[0], pr_part[1], pr_part[2],
                            pivot_len=pivot_len, machine_mode=machine_mode, use_rtcp=use_rtcp,
                        )
                        cmds.append(Path.Command("G0", {"X": round(rx, 4), "Y": round(ry, 4), "Z": round(rz, 4)}))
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
                    obstacle_tris=active_obs_tris,
                    use_rtcp=use_rtcp,
                )
                if need_axis_retract:
                    vs0 = pinfo["v_start"]
                    p0_xyz = kinematics._to_xyz(p_tip0)
                    pull_a = cam_common.compute_along_axis_clear_distance(
                        p0_xyz, vs0, stock_corners, margin=3.0, min_pull=5.0
                    )
                    pa_part = kinematics._v_add(p0_xyz, kinematics._v_scale(vs0, pull_a))
                    ax, ay, az = kinematics.forward_machine_transform(
                        a0, b0, c0, pa_part[0], pa_part[1], pa_part[2],
                        pivot_len=pivot_len, machine_mode=machine_mode, use_rtcp=use_rtcp,
                    )
                    cmds.append(Path.Command("G0", {"X": round(ax, 4), "Y": round(ay, 4)}))
                    cmds.append(Path.Command("G0", {"Z": round(az, 4)}))
                    if lead_pose is not None:
                        lx, ly, lz = lead_pose
                        cmds.append(Path.Command("G1", {"X": round(lx, 4), "Y": round(ly, 4), "Z": round(lz, 4), "F": f_norm_internal}))
                    cmds.append(Path.Command("G1", {"X": round(x0, 4), "Y": round(y0, 4), "Z": round(z0, 4), "F": f_norm_internal}))
                else:
                    rot_stock_zmax = cam_common.compute_tilted_stock_zmax(
                        stock_corners, a0, b0, c0, pivot_len=pivot_len, machine_mode=machine_mode, use_rtcp=use_rtcp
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
        if need_axis_retract and prev_pass_info is not None:
            pe = prev_pass_info["poses"][-1]
            ve = prev_pass_info["v_end"]
            pull_r = cam_common.compute_along_axis_clear_distance(
                pe[6], ve, stock_corners, margin=3.0, min_pull=5.0
            )
            pe_xyz = kinematics._to_xyz(pe[6])
            pr_part = kinematics._v_add(pe_xyz, kinematics._v_scale(ve, pull_r))
            rx, ry, rz = kinematics.forward_machine_transform(
                pe[3], pe[4], pe[5], pr_part[0], pr_part[1], pr_part[2],
                pivot_len=pivot_len, machine_mode=machine_mode, use_rtcp=use_rtcp,
            )
            cmds.append(Path.Command("G0", {"X": round(rx, 4), "Y": round(ry, 4), "Z": round(rz, 4)}))
        if bool(getattr(obj, "PolarPattern", False)) and int(getattr(obj, "PolarCount", 1)) >= 2:
            cmds = kinematics.apply_polar_pattern_to_commands(
                cmds,
                machine_mode=machine_mode,
                count=int(getattr(obj, "PolarCount", 6)),
                span_deg=float(getattr(obj, "PolarSpan", 360.0)),
                clearance_z=clearance_z,
                path_mod=Path,
                use_rtcp=use_rtcp,
            )
        final_cmds = header_cmds + cmds
        final_cmds.append(Path.Command("G0", {"Z": clearance_z}))
        if bool(getattr(obj, "ReturnRotaryToZero", True)):
            final_cmds.append(Path.Command("G0", kinematics.get_zero_rotary_words(machine_mode)))
        if use_rtcp:
            final_cmds.append(Path.Command("G49"))
        obj.Path = Path.Path(final_cmds)

        t_end = time.perf_counter()
        layer_str = f"{len(layer_offsets)} tool-axis layer(s), " if len(layer_offsets) > 1 else ""
        App.Console.PrintMessage(
            f"[My5AxisCAM] 5X Surf (Exp) [{mode} / {tilt_mode}]: {layer_str}{len(solved_passes)} pass(es), "
            f"{stay_down_links} stay-down stepover(s), +{total_lin_added} non-TCP linearized pts, "
            f"Lead={lead_deg:.1f} deg, Tilt={tilt_deg:.1f} deg | "
            f"Time {t_end - t_start:.2f}s (obs={t_obs - t_start:.2f}s, gen={t_gen - t_obs:.2f}s, "
            f"gouge={t_gouge - t_gen:.2f}s, axes+shank={t_axes - t_gouge:.2f}s, ik+gcode={t_end - t_axes:.2f}s).\n"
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
    "Stepover",
    "SampleInterval",
    "StockAllowance",
    "MultiPassRoughing",
    "RoughingStock",
    "LayerStep",
    "SwapUV",
    "ZigZag",
    "LeadInLength",
    "InvertNormal",
    "TiltMode",
    "CameraAxis",
    "CameraBlend",
    "CameraFocalDistance",
    "LeadAngle",
    "TiltAngle",
    "RadialWeight",
    "LinearizeTol",
    "FluteLength",
    "ClearanceHeight",
    "AvoidAdjacentBallGouge",
    "CheckShankCollision",
    "UseInverseTime",
    "ReturnRotaryToZero",
    "PolarPattern",
    "PolarCount",
    "PolarSpan",
    "MachineMode",
    "UseRTCP",
    "PivotLength",
    "AMin",
    "AMax",
)


class Surface5XDialog(QtWidgets.QDialog if QtWidgets else object):
    _ENGINES = [
        ("DirectUVFlowline", "Surface Flowlines (Built-In)"),
        ("StitchedPlaneSlice", "Stitched Plane Slices (Multi-Face / Trimmed)"),
        ("OCLDropCutter", "Drop-Cutter Scanlines (OpenCamLib)"),
    ]
    _SLICE_AXES = [
        ("Auto", "Auto (Longest Span)"),
        ("X", "Along X (YZ Planes)"),
        ("Y", "Along Y (XZ Planes)"),
        ("Z", "Along Z (Waterlines)"),
    ]
    _TILT_MODES = [
        ("LeadTilt", "Lead & Side Tilt (General 3D Surfaces)"),
        ("RadialFromAxis", "Tilt Outward from Hub Axis (Blades / Impellers)"),
        ("FixedWorldTilt", "Fixed World Tilt (Consistent Lean)"),
        ("CameraView", "Camera View / Focal Point (Pockets & Holes)"),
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

        self.setMinimumWidth(460)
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
        self.slice_axis_cb.setToolTip("Direction that parallel slicing planes step across the selected faces.")

        self.crease_spin = QtWidgets.QDoubleSpinBox()
        self.crease_spin.setRange(5.0, 120.0)
        self.crease_spin.setDecimals(1)
        self.crease_spin.setSingleStep(5.0)
        self.crease_spin.setSuffix(" deg")
        self.crease_spin.setValue(float(getattr(obj, "CreaseBreakAngle", 25.0)))
        self.crease_spin.setToolTip(
            "Splits a stitched pass cleanly if the surface normal jumps more than this angle."
        )
        self.slice_row, _ = ui_helpers.make_pair_row(self.slice_axis_cb, "Crease:", self.crease_spin)
        self.cut_form.addRow("Slice Direction:", self.slice_row)

        self.swap_cb = QtWidgets.QCheckBox("Swap Flow Direction (Run Passes Across the Other Axis)")
        self.swap_cb.setChecked(bool(getattr(obj, "SwapUV", False)))
        self.cut_form.addRow("", self.swap_cb)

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
        self.mm_spacing_row, _ = ui_helpers.make_pair_row(self.stepover_spin, "Point Spacing:", self.sample_spin)
        self.cut_form.addRow("Stepover:", self.mm_spacing_row)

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
            "Soft tangential + axial ramp length before non-stay-down pass entries (0 = vertical plunge)."
        )
        self.stock_lead_row, _ = ui_helpers.make_pair_row(self.allow_spin, "Lead-In Ramp:", self.lead_in_spin)
        self.cut_form.addRow("Stock to Leave:", self.stock_lead_row)

        self.multi_rough_cb = QtWidgets.QCheckBox("Multi-Pass 3D Roughing (Step Out Along Tool Axis)")
        self.multi_rough_cb.setChecked(bool(getattr(obj, "MultiPassRoughing", False)))
        self.multi_rough_cb.setToolTip(
            "Steps outward along each station's tool axis from Roughing Stock down to Stock to Leave, "
            "automatically trimming air-cuts outside Job.Stock."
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
        self.rough_params_row, _ = ui_helpers.make_pair_row(self.rough_stock_spin, "Stepdown:", self.layer_step_spin)
        self.cut_form.addRow("Roughing Stock:", self.rough_params_row)

        self.rough_info_lbl = QtWidgets.QLabel("")
        self.rough_info_lbl.setStyleSheet("QLabel { color: #38bdf8; font-size: 11px; }")
        self.cut_form.addRow("", self.rough_info_lbl)

        self.zz_cb = QtWidgets.QCheckBox("Zig-Zag Passes (Alternate Cut Direction)")
        self.zz_cb.setChecked(bool(getattr(obj, "ZigZag", True)))
        self.cut_form.addRow("", self.zz_cb)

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
            "100% = hold captured camera angle (clamped only if surface wraps past ~78 deg).\n"
            "Lower values blend between the local surface normal (Lead/Side Tilt) and the camera angle."
        )
        cam_tl.addWidget(self.btn_capture_cam, 1)
        cam_tl.addWidget(QtWidgets.QLabel("Blend:"))
        cam_tl.addWidget(self.cam_blend_spin)
        self.cut_form.addRow("Camera Angle:", self.cam_tilt_row)

        self.cam_focal_spin = QtWidgets.QDoubleSpinBox()
        self.cam_focal_spin.setRange(-500.0, 500.0)
        self.cam_focal_spin.setDecimals(1)
        self.cam_focal_spin.setSingleStep(5.0)
        self.cam_focal_spin.setSuffix(" mm")
        self.cam_focal_spin.setValue(float(getattr(obj, "CameraFocalDistance", 0.0)))
        self.cam_focal_spin.setToolTip(
            "0 mm = Parallel (fixed camera direction).\n"
            "+mm (e.g. 10-50 mm) = Aim Inward through a focal point above the middle of the path "
            "(great for holes, pockets & deep overhangs).\n"
            "-mm (e.g. -10 to -50 mm) = Fan Outward from a point below/inside the part (external bosses)."
        )
        self.cut_form.addRow("Focus Distance:", self.cam_focal_spin)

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
        self.lead_tilt_row, self.tilt_inline_lbl = ui_helpers.make_pair_row(self.lead_spin, "Side Tilt:", self.tilt_spin)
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
        self.polar_params_row, _ = ui_helpers.make_pair_row(self.polar_count_spin, "Total Span:", self.polar_span_spin)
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
        # TAB 3: MACHINE & SAFETY (Slimmed)
        # =====================================================================
        tab_adv = QtWidgets.QWidget()
        adv_layout = QtWidgets.QVBoxLayout(tab_adv)

        self.gouge_cb = QtWidgets.QCheckBox("Protect Joined/Adjacent Faces from Ball Gouging")
        self.gouge_cb.setChecked(bool(getattr(obj, "AvoidAdjacentBallGouge", True)))
        self.gouge_cb.setToolTip(
            "Rolls ball centers onto the exact ball-radius root fillet where a selected face meets "
            "a joined hub, floor, or wall (trims narrow channels where the ball cannot fit)."
        )
        adv_layout.addWidget(self.gouge_cb)

        self.col_cb = QtWidgets.QCheckBox("Check Shank Collisions (Read-Only Warning & Red Needles)")
        self.col_cb.setChecked(bool(getattr(obj, "CheckShankCollision", True)))
        self.col_cb.setToolTip(
            "Checks whether the tilted cutter shank touches non-selected Job.Model faces and reports hits "
            "via Report View warnings and Red Porcupine needles without altering tool axes."
        )
        adv_layout.addWidget(self.col_cb)

        self.inv_cb = QtWidgets.QCheckBox("Flip Surface Side (Invert Surface Normal)")
        self.inv_cb.setChecked(bool(getattr(obj, "InvertNormal", False)))
        self.inv_cb.setToolTip("Use if the toolpath generates on the underside of the selected face.")
        adv_layout.addWidget(self.inv_cb)

        self.g93_cb = QtWidgets.QCheckBox("Use Inverse Time Feedrate (G93)")
        self.g93_cb.setChecked(bool(getattr(obj, "UseInverseTime", True)))
        self.g93_cb.setToolTip("Keeps surface cutting speed constant during simultaneous 5-axis motion.")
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

        self.flute_spin = QtWidgets.QDoubleSpinBox()
        self.flute_spin.setRange(2.0, 150.0)
        self.flute_spin.setSuffix(" mm")
        self.flute_spin.setValue(float(getattr(obj, "FluteLength", 25.0)))
        self.flute_spin.setToolTip("Cutter length above the ball center checked for shank collisions.")
        self.adv_form.addRow("Shank Check Length:", self.flute_spin)

        self.lin_tol_spin = QtWidgets.QDoubleSpinBox()
        self.lin_tol_spin.setRange(0.001, 1.0)
        self.lin_tol_spin.setDecimals(3)
        self.lin_tol_spin.setSuffix(" mm")
        self.lin_tol_spin.setValue(float(getattr(obj, "LinearizeTol", 0.01)))
        self.lin_tol_spin.setToolTip("Max part-space midpoint error for non-TCP curved-move subdivision.")
        self.adv_form.addRow("Curved-Move Accuracy:", self.lin_tol_spin)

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
        self.a_limits_row, _ = ui_helpers.make_pair_row(self.a_min, "Max:", self.a_max)
        self.tilt_limits_lbl = QtWidgets.QLabel("A-Axis Limits (Min):")
        self.adv_form.addRow(self.tilt_limits_lbl, self.a_limits_row)

        adv_layout.addLayout(self.adv_form)
        adv_layout.addStretch(1)
        tabs.addTab(tab_adv, "Machine & Safety")

        self.porcupine_cb = QtWidgets.QCheckBox(
            "Preview Tool Axes (Porcupine: Cyan=OK, Orange=Jump, Red=Limit/Shank Hit)"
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
        self.cam_focal_spin.valueChanged.connect(self._sync_widgets)
        self.col_cb.toggled.connect(self._sync_widgets)
        self.machine_mode_cb.currentIndexChanged.connect(self._sync_widgets)
        self.rtcp_cb.toggled.connect(self._sync_widgets)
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
        ang_txt = kinematics.format_angle_readable(a_s, b_s, c_s, machine_mode=m_mode)
        f_dist = self.cam_focal_spin.value()
        if f_dist > 1e-3:
            f_txt = f"Focus +{f_dist:.1f} mm (Inward)"
        elif f_dist < -1e-3:
            f_txt = f"Focus {f_dist:.1f} mm (Outward)"
        else:
            f_txt = "Parallel"
        self.cam_angle_lbl.setText(
            f"Axis: {ang_txt} | {f_txt} (vec {self._cam_axis[0]:+.2f}, {self._cam_axis[1]:+.2f}, {self._cam_axis[2]:+.2f})"
        )

    def _sync_widgets(self):
        tc = self.tc_cb.currentData()
        _, is_ball = ui_helpers.describe_tool_controller(tc)
        ui_helpers.set_form_row_visible(self.cut_form, self.ball_warn_lbl, (tc is not None) and (not is_ball))

        m = self.mode_cb.currentData() or "DirectUVFlowline"
        is_uv = (m == "DirectUVFlowline")
        is_slice = (m == "StitchedPlaneSlice")
        ui_helpers.set_form_row_visible(self.cut_form, self.slice_row, is_slice)
        ui_helpers.set_form_row_visible(self.cut_form, self.swap_cb, is_uv)

        tm = self.tilt_mode_cb.currentData() or "LeadTilt"
        is_cam_tm = (tm == "CameraView")
        cam_blend_pct = self.cam_blend_spin.value()
        show_lead_row = (not is_cam_tm) or (cam_blend_pct < 100)
        ui_helpers.set_form_row_visible(self.cut_form, self.cam_tilt_row, is_cam_tm)
        ui_helpers.set_form_row_visible(self.cut_form, self.cam_focal_spin, is_cam_tm)
        ui_helpers.set_form_row_visible(self.cut_form, self.cam_angle_lbl, is_cam_tm)
        ui_helpers.set_form_row_visible(self.cut_form, self.lead_tilt_row, show_lead_row)
        show_tilt = (tm != "FixedWorldTilt") and show_lead_row
        self.tilt_inline_lbl.setVisible(show_tilt)
        self.tilt_spin.setVisible(show_tilt)
        ui_helpers.set_form_row_visible(self.cut_form, self.rad_w_spin, tm == "RadialFromAxis")

        ui_helpers.set_form_row_visible(self.adv_form, self.flute_spin, self.col_cb.isChecked())
        m_mode = self.machine_mode_cb.currentData() or "5Axis_AC"
        is_5ax = kinematics.is_5axis_mode(m_mode)
        ui_helpers.set_form_row_visible(self.adv_form, self.a_limits_row, is_5ax)
        self.tilt_limits_lbl.setText(f"{kinematics.get_tilt_limit_label(m_mode)} Limits (Min):")
        rtcp_on = self.rtcp_cb.isChecked()
        self.p_in.setEnabled(not rtcp_on)
        self.lin_tol_spin.setEnabled(not rtcp_on)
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
        ui_helpers.set_form_row_visible(self.cut_form, self.rough_params_row, r_on)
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
        focal_pt = getattr(proxy, "_last_focal_pt", None) if proxy is not None else None
        if samples:
            self._porcupine.show(samples, needle_len=9.0, max_normal=140, max_warn=80, focal_pt=focal_pt)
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
        self.obj.SwapUV = self.swap_cb.isChecked()
        self.obj.ZigZag = self.zz_cb.isChecked()
        self.obj.LeadInLength = self.lead_in_spin.value()
        self.obj.InvertNormal = self.inv_cb.isChecked()
        self.obj.TiltMode = self.tilt_mode_cb.currentData() or "LeadTilt"
        if hasattr(self.obj, "CameraAxis"):
            self.obj.CameraAxis = App.Vector(self._cam_axis[0], self._cam_axis[1], self._cam_axis[2])
        if hasattr(self.obj, "CameraBlend"):
            self.obj.CameraBlend = self.cam_blend_spin.value() / 100.0
        if hasattr(self.obj, "CameraFocalDistance"):
            self.obj.CameraFocalDistance = self.cam_focal_spin.value()
        self.obj.LeadAngle = self.lead_spin.value()
        self.obj.TiltAngle = self.tilt_spin.value()
        self.obj.RadialWeight = self.rad_w_spin.value()
        self.obj.LinearizeTol = self.lin_tol_spin.value()
        self.obj.FluteLength = self.flute_spin.value()
        self.obj.ClearanceHeight = self.clear_spin.value()
        self.obj.AvoidAdjacentBallGouge = self.gouge_cb.isChecked()
        self.obj.CheckShankCollision = self.col_cb.isChecked()
        self.obj.UseInverseTime = self.g93_cb.isChecked()
        self.obj.ReturnRotaryToZero = self.ret_zero_cb.isChecked()
        self.obj.PolarPattern = self.polar_cb.isChecked()
        self.obj.PolarCount = self.polar_count_spin.value()
        self.obj.PolarSpan = self.polar_span_spin.value()
        self.obj.MachineMode = self.machine_mode_cb.currentData() or "5Axis_AC"
        self.obj.UseRTCP = self.rtcp_cb.isChecked()
        self.obj.PivotLength = self.p_in.value()
        self.obj.AMin = self.a_min.value()
        self.obj.AMax = self.a_max.value()
        self.obj.Proxy.execute(self.obj)
        self.obj.Document.recompute()
        self._applied = True
        n_cmds = len(self.obj.Path.Commands) if getattr(self.obj, "Path", None) else 0
        st = getattr(getattr(self.obj, "Proxy", None), "_last_stats", {}) or {}
        l_cnt = int(st.get("layers", 1))
        clamped = int(st.get("clamped", 0))
        hits = int(st.get("col_hits", 0))
        layer_txt = f", {l_cnt} layer(s)" if l_cnt > 1 else ""
        self.status_lbl.setText(
            f"Applied: {self.face_picker.face_count()} face(s){layer_txt}, {n_cmds} cmds | "
            f"Clamped: {clamped} | Shank Hits: {hits}"
        )
        if hits > 0 or clamped > 0:
            self.status_lbl.setStyleSheet("QLabel { color: #f87171; font-size: 11px; }")
        else:
            self.status_lbl.setStyleSheet("QLabel { color: #38bdf8; font-size: 11px; }")
        self.status_lbl.setVisible(True)
        if self.porcupine_cb.isChecked():
            proxy = getattr(self.obj, "Proxy", None)
            samples = getattr(proxy, "_last_porcupine_samples", None) if proxy is not None else None
            focal_pt = getattr(proxy, "_last_focal_pt", None) if proxy is not None else None
            if samples:
                self._porcupine.show(samples, needle_len=9.0, max_normal=140, max_warn=80, focal_pt=focal_pt)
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
        open_surface_dialog(obj)
    total_faces = sum(len(subs) for _, subs in face_links)
    App.Console.PrintMessage(f"[My5AxisCAM] Experimental 5X Ball Surface op created ({total_faces} face(s)).\n")
    return obj
