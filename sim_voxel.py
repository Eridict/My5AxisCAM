# -*- coding: utf-8 -*-
"""My5AxisCAM v2.6.1 Real-Time 4/5-Axis SDF + Surface Nets Simulator (Per-Chunk Coin3D, CAD Gouge/Stock Heatmap, Live Color/Transparency, Ball/Flat, G0 Crash & .nc Loader)."""

import math
import os
import re
import time
import numpy as np

import FreeCAD as App
import FreeCADGui as Gui
import Mesh
import Part

try:
    from PySide6 import QtCore, QtGui, QtWidgets
except ImportError:
    from PySide import QtCore, QtGui, QtWidgets


try:
    from pivy import coin
except ImportError:
    coin = None

import cam_common
from kinematics import inverse_machine_pose


def _detect_is_ball_tool(tc, op_name=""):
    if tc is not None and hasattr(tc, "Tool") and tc.Tool is not None:
        t = tc.Tool
        sname = str(getattr(t, "ShapeName", "")).lower()
        lbl = str(getattr(t, "Label", getattr(t, "Name", ""))).lower()
        ttype = str(getattr(t, "ToolType", "")).lower()
        if "ball" in sname or "ball" in lbl or "ball" in ttype:
            return True
    if "surface" in str(op_name).lower():
        return True
    return False


# =============================================================================
# 2. G-CODE / PATH PARSER & MOTION INTERPOLATOR
# =============================================================================

_WORD_RE = re.compile(r"([A-Za-z])\s*([+-]?(?:\d+\.?\d*|\.\d+))")


def _linearize_arc_xy(x0, y0, z0, x1, y1, z1, i_off, j_off, cw=True, step_mm=0.5):
    """Linearize a G2/G3 helical/planar XY arc into intermediate (x, y, z) points."""
    cx = x0 + i_off
    cy = y0 + j_off
    r0 = math.hypot(x0 - cx, y0 - cy)
    if r0 < 1e-5:
        return [(x1, y1, z1)]

    ang0 = math.atan2(y0 - cy, x0 - cx)
    ang1 = math.atan2(y1 - cy, x1 - cx)

    if cw:
        sweep = ang0 - ang1
        if sweep <= 1e-6:
            sweep += 2.0 * math.pi
        sign = -1.0
    else:
        sweep = ang1 - ang0
        if sweep <= 1e-6:
            sweep += 2.0 * math.pi
        sign = 1.0

    arc_len = sweep * r0
    n_seg = max(2, int(math.ceil(arc_len / max(step_mm, 0.2))))
    pts = []
    for k in range(1, n_seg + 1):
        t = k / float(n_seg)
        ang = ang0 + sign * sweep * t
        pts.append((cx + r0 * math.cos(ang), cy + r0 * math.sin(ang), z0 + (z1 - z0) * t))
    return pts


def _emit_canned_drill_moves(
    moves,
    cur,
    target_x,
    target_y,
    drill_z,
    r_plane,
    cycle_g,
    peck_q,
    return_mode,
    init_z,
    tool_rad,
    is_ball,
    op_label,
    line_no,
):
    """Expand G81 / G82 / G83 / G73 canned drilling cycles into explicit rapid & plunge moves."""
    a, b, c = cur["A"], cur["B"], cur["C"]
    z_cur = cur["Z"]
    r_z = float(r_plane)
    d_z = float(drill_z)
    ret_z = max(float(init_z), r_z) if int(return_mode) == 98 else r_z

    def _add_seg(is_rapid, x0, y0, z0, x1, y1, z1):
        if abs(x1 - x0) < 1e-6 and abs(y1 - y0) < 1e-6 and abs(z1 - z0) < 1e-6:
            return
        moves.append(
            {
                "is_rapid": bool(is_rapid),
                "x0": x0,
                "y0": y0,
                "z0": z0,
                "a0": a,
                "b0": b,
                "c0": c,
                "x1": x1,
                "y1": y1,
                "z1": z1,
                "a1": a,
                "b1": b,
                "c1": c,
                "tool_rad": tool_rad,
                "is_ball": bool(is_ball),
                "op_label": op_label,
                "line_no": line_no,
            }
        )

    # 1. Rapid XY to hole position at safe height (at least R plane)
    if z_cur < r_z - 1e-4:
        _add_seg(True, cur["X"], cur["Y"], z_cur, cur["X"], cur["Y"], r_z)
        z_cur = r_z
    _add_seg(True, cur["X"], cur["Y"], z_cur, target_x, target_y, z_cur)

    # 2. Rapid Z down to R plane
    if abs(z_cur - r_z) > 1e-4:
        _add_seg(True, target_x, target_y, z_cur, target_x, target_y, r_z)
        z_cur = r_z

    # 3. Feed plunge (with pecks for G83 / G73 when Q > 0)
    q = float(peck_q) if peck_q is not None else 0.0
    if cycle_g in (73, 83) and q > 1e-4 and r_z > d_z + q + 1e-4:
        cur_depth = r_z
        while cur_depth > d_z + 1e-4:
            nxt_depth = max(d_z, cur_depth - q)
            _add_seg(False, target_x, target_y, z_cur, target_x, target_y, nxt_depth)
            z_cur = nxt_depth
            if nxt_depth > d_z + 1e-4:
                if cycle_g == 83:
                    _add_seg(True, target_x, target_y, z_cur, target_x, target_y, r_z)
                    re_enter = min(r_z, nxt_depth + 0.5)
                    _add_seg(True, target_x, target_y, r_z, target_x, target_y, re_enter)
                    z_cur = re_enter
                else:
                    chip_ret = min(r_z, nxt_depth + 1.0)
                    _add_seg(True, target_x, target_y, z_cur, target_x, target_y, chip_ret)
                    z_cur = chip_ret
            cur_depth = nxt_depth
    else:
        _add_seg(False, target_x, target_y, z_cur, target_x, target_y, d_z)
        z_cur = d_z

    # 4. Rapid retract to G98 initial Z or G99 R plane
    _add_seg(True, target_x, target_y, z_cur, target_x, target_y, ret_z)
    cur["X"] = target_x
    cur["Y"] = target_y
    cur["Z"] = ret_z


def parse_nc_file(filepath, default_tool_rad=2.5, default_is_ball=False, step_mm=0.5):
    """Parse a posted .nc / .gcode file into move segments (including G81/G82/G83/G73 drilling).

    Returns list of dicts:
        {is_rapid, x0, y0, z0, a0, b0, c0, x1, y1, z1, a1, b1, c1, tool_rad, is_ball, op_label, line_no}
    """
    moves = []
    cur = {"X": 0.0, "Y": 0.0, "Z": 50.0, "A": 0.0, "B": 0.0, "C": 0.0}
    modal_g = 0
    abs_mode = True
    return_mode = 98
    canned_init_z = 50.0
    canned_r = 5.0
    canned_z = 0.0
    canned_q = 0.0
    op_label = os.path.basename(filepath)

    with open(filepath, "r", encoding="utf-8", errors="ignore") as f:
        for line_no, raw_line in enumerate(f, start=1):
            line = raw_line.strip()
            if not line:
                continue

            # Capture operation comment labels if present
            if line.startswith("(") and "Begin operation:" in line:
                op_label = line.strip("() ").replace("Begin operation:", "").strip()

            # Strip inline (...) and ;... comments
            clean = re.sub(r"\([^)]*\)", "", line)
            clean = clean.split(";", 1)[0].strip()
            if not clean:
                continue

            words = _WORD_RE.findall(clean)
            if not words:
                continue

            g_codes = []
            coords = {}
            ijk = {}
            extra = {}
            for letter, val_str in words:
                lt = letter.upper()
                val = float(val_str)
                if lt == "G":
                    g_codes.append(int(round(val)))
                elif lt in ("X", "Y", "Z", "A", "B", "C"):
                    coords[lt] = val
                elif lt in ("I", "J", "K"):
                    ijk[lt] = val
                elif lt in ("R", "Q"):
                    extra[lt] = val

            prev_modal = modal_g
            for g in g_codes:
                if g in (0, 1, 2, 3):
                    modal_g = g
                elif g in (73, 81, 82, 83):
                    if prev_modal not in (73, 81, 82, 83):
                        canned_init_z = cur["Z"]
                    modal_g = g
                elif g == 80:
                    modal_g = 0
                elif g == 90:
                    abs_mode = True
                elif g == 91:
                    abs_mode = False
                elif g in (98, 99):
                    return_mode = g

            if modal_g in (73, 81, 82, 83):
                if "R" in extra:
                    canned_r = extra["R"] if abs_mode else (cur["Z"] + extra["R"])
                if "Q" in extra:
                    canned_q = abs(extra["Q"])
                if "Z" in coords:
                    canned_z = coords["Z"] if abs_mode else (cur["Z"] + coords["Z"])
                if any(k in coords for k in ("X", "Y", "Z")) or any(g in (73, 81, 82, 83) for g in g_codes):
                    tx = (coords["X"] if abs_mode else (cur["X"] + coords["X"])) if "X" in coords else cur["X"]
                    ty = (coords["Y"] if abs_mode else (cur["Y"] + coords["Y"])) if "Y" in coords else cur["Y"]
                    _emit_canned_drill_moves(
                        moves,
                        cur,
                        tx,
                        ty,
                        canned_z,
                        canned_r,
                        modal_g,
                        canned_q,
                        return_mode,
                        canned_init_z,
                        default_tool_rad,
                        default_is_ball,
                        op_label,
                        line_no,
                    )
                continue

            if not coords and not ijk:
                continue

            nxt = dict(cur)
            for axis, val in coords.items():
                nxt[axis] = val if abs_mode else (cur[axis] + val)

            if modal_g in (2, 3) and ("I" in ijk or "J" in ijk):
                arc_pts = _linearize_arc_xy(
                    cur["X"],
                    cur["Y"],
                    cur["Z"],
                    nxt["X"],
                    nxt["Y"],
                    nxt["Z"],
                    ijk.get("I", 0.0),
                    ijk.get("J", 0.0),
                    cw=(modal_g == 2),
                    step_mm=step_mm,
                )
                px0, py0, pz0 = cur["X"], cur["Y"], cur["Z"]
                for px1, py1, pz1 in arc_pts:
                    moves.append(
                        {
                            "is_rapid": False,
                            "x0": px0,
                            "y0": py0,
                            "z0": pz0,
                            "a0": cur["A"],
                            "b0": cur["B"],
                            "c0": cur["C"],
                            "x1": px1,
                            "y1": py1,
                            "z1": pz1,
                            "a1": nxt["A"],
                            "b1": nxt["B"],
                            "c1": nxt["C"],
                            "tool_rad": default_tool_rad,
                            "is_ball": bool(default_is_ball),
                            "op_label": op_label,
                            "line_no": line_no,
                        }
                    )
                    px0, py0, pz0 = px1, py1, pz1
            else:
                moves.append(
                    {
                        "is_rapid": (modal_g == 0),
                        "x0": cur["X"],
                        "y0": cur["Y"],
                        "z0": cur["Z"],
                        "a0": cur["A"],
                        "b0": cur["B"],
                        "c0": cur["C"],
                        "x1": nxt["X"],
                        "y1": nxt["Y"],
                        "z1": nxt["Z"],
                        "a1": nxt["A"],
                        "b1": nxt["B"],
                        "c1": nxt["C"],
                        "tool_rad": default_tool_rad,
                        "is_ball": bool(default_is_ball),
                        "op_label": op_label,
                        "line_no": line_no,
                    }
                )
            cur = nxt

    return moves


def extract_job_moves(job, step_mm=0.5, force_ball=False):
    """Extract move segments from all active operations in a FreeCAD CAM Job."""
    moves = []
    if not job or not hasattr(job, "Operations"):
        return moves

    cur = {"X": 0.0, "Y": 0.0, "Z": 50.0, "A": 0.0, "B": 0.0, "C": 0.0}
    default_rad = 2.5
    if hasattr(job, "Tools") and job.Tools.Group:
        tc0 = job.Tools.Group[0]
        if hasattr(tc0, "Tool") and tc0.Tool and hasattr(tc0.Tool, "Diameter"):
            try:
                default_rad = float(tc0.Tool.Diameter.Value) / 2.0
            except AttributeError:
                default_rad = float(tc0.Tool.Diameter) / 2.0

    for op in job.Operations.Group:
        if not getattr(op, "Active", True):
            continue
        path_obj = getattr(op, "Path", None)
        if not path_obj or not hasattr(path_obj, "Commands"):
            continue

        tool_rad = default_rad
        tc = getattr(op, "ToolController", None)
        if tc and hasattr(tc, "Tool") and tc.Tool and hasattr(tc.Tool, "Diameter"):
            try:
                tool_rad = float(tc.Tool.Diameter.Value) / 2.0
            except AttributeError:
                tool_rad = float(tc.Tool.Diameter) / 2.0

        op_label = getattr(op, "Label", op.Name)
        is_ball = bool(force_ball) or _detect_is_ball_tool(tc, op_name=op_label)
        modal_g = 0
        return_mode = 98
        canned_init_z = cur["Z"]
        canned_r = cur["Z"]
        canned_z = cur["Z"]
        canned_q = 0.0
        for cmd_idx, cmd in enumerate(path_obj.Commands, start=1):
            cname = cmd.Name.upper()
            params = cmd.Parameters
            if cname in ("G98",):
                return_mode = 98
                continue
            if cname in ("G99",):
                return_mode = 99
                continue
            if cname in ("G80",):
                modal_g = 0
                continue
            if cname in ("G73", "G81", "G82", "G83"):
                cyc = int(cname[1:])
                if modal_g not in (73, 81, 82, 83):
                    canned_init_z = cur["Z"]
                modal_g = cyc
                if "R" in params:
                    canned_r = float(params["R"])
                if "Z" in params:
                    canned_z = float(params["Z"])
                if "Q" in params:
                    canned_q = abs(float(params["Q"]))
                tx = float(params["X"]) if "X" in params else cur["X"]
                ty = float(params["Y"]) if "Y" in params else cur["Y"]
                _emit_canned_drill_moves(
                    moves,
                    cur,
                    tx,
                    ty,
                    canned_z,
                    canned_r,
                    modal_g,
                    canned_q,
                    return_mode,
                    canned_init_z,
                    tool_rad,
                    is_ball,
                    op_label,
                    cmd_idx,
                )
                continue
            if cname in ("G0", "G00"):
                modal_g = 0
            elif cname in ("G1", "G01"):
                modal_g = 1
            elif cname in ("G2", "G02"):
                modal_g = 2
            elif cname in ("G3", "G03"):
                modal_g = 3
            else:
                continue

            if not any(k in params for k in ("X", "Y", "Z", "A", "B", "C", "I", "J")):
                continue

            nxt = dict(cur)
            for axis in ("X", "Y", "Z", "A", "B", "C"):
                if axis in params:
                    nxt[axis] = float(params[axis])

            if modal_g in (2, 3) and ("I" in params or "J" in params):
                arc_pts = _linearize_arc_xy(
                    cur["X"],
                    cur["Y"],
                    cur["Z"],
                    nxt["X"],
                    nxt["Y"],
                    nxt["Z"],
                    float(params.get("I", 0.0)),
                    float(params.get("J", 0.0)),
                    cw=(modal_g == 2),
                    step_mm=step_mm,
                )
                px0, py0, pz0 = cur["X"], cur["Y"], cur["Z"]
                for px1, py1, pz1 in arc_pts:
                    moves.append(
                        {
                            "is_rapid": False,
                            "x0": px0,
                            "y0": py0,
                            "z0": pz0,
                            "a0": cur["A"],
                            "b0": cur["B"],
                            "c0": cur["C"],
                            "x1": px1,
                            "y1": py1,
                            "z1": pz1,
                            "a1": nxt["A"],
                            "b1": nxt["B"],
                            "c1": nxt["C"],
                            "tool_rad": tool_rad,
                            "is_ball": is_ball,
                            "op_label": op_label,
                            "line_no": cmd_idx,
                        }
                    )
                    px0, py0, pz0 = px1, py1, pz1
            else:
                moves.append(
                    {
                        "is_rapid": (modal_g == 0),
                        "x0": cur["X"],
                        "y0": cur["Y"],
                        "z0": cur["Z"],
                        "a0": cur["A"],
                        "b0": cur["B"],
                        "c0": cur["C"],
                        "x1": nxt["X"],
                        "y1": nxt["Y"],
                        "z1": nxt["Z"],
                        "a1": nxt["A"],
                        "b1": nxt["B"],
                        "c1": nxt["C"],
                        "tool_rad": tool_rad,
                        "is_ball": is_ball,
                        "op_label": op_label,
                        "line_no": cmd_idx,
                    }
                )
            cur = nxt

    return moves


def build_sim_frames(moves, pivot_len=0.0, step_mm=0.5, step_deg=2.5):
    """Interpolate move segments into dense animation frames with precomputed part-space poses."""
    frames = []
    for m in moves:
        dx = m["x1"] - m["x0"]
        dy = m["y1"] - m["y0"]
        dz = m["z1"] - m["z0"]
        a0 = m.get("a0", 0.0)
        b0 = m.get("b0", 0.0)
        c0 = m.get("c0", 0.0)
        da = m.get("a1", 0.0) - a0
        db = m.get("b1", 0.0) - b0
        dc = m.get("c1", 0.0) - c0
        lin_dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        rot_dist = max(abs(da), abs(db), abs(dc))

        if lin_dist < 1e-6 and rot_dist < 1e-6:
            continue

        s_mm = (step_mm * 2.0) if m["is_rapid"] else step_mm
        n_sub = max(
            1,
            int(math.ceil(max(lin_dist / max(s_mm, 0.2), rot_dist / max(step_deg, 0.5)))),
        )
        for k in range(1, n_sub + 1):
            t = k / float(n_sub)
            mx = m["x0"] + dx * t
            my = m["y0"] + dy * t
            mz = m["z0"] + dz * t
            a = a0 + da * t
            b = b0 + db * t
            c = c0 + dc * t
            (px, py, pz), (vx, vy, vz) = inverse_machine_pose(a, b, c, mx, my, mz, pivot_len=pivot_len)
            frames.append(
                (
                    m["is_rapid"],
                    mx,
                    my,
                    mz,
                    a,
                    b,
                    c,
                    px,
                    py,
                    pz,
                    vx,
                    vy,
                    vz,
                    m["tool_rad"],
                    m["op_label"],
                    m["line_no"],
                    m.get("is_ball", False),
                )
            )
    return frames


def build_op_frame_ranges(frames):
    """Return ordered list of (op_label, start_idx, end_idx) for all operations in frames."""
    ranges = []
    if not frames:
        return ranges
    cur_label = frames[0][14]
    cur_start = 0
    for idx in range(1, len(frames)):
        lbl = frames[idx][14]
        if lbl != cur_label:
            ranges.append((cur_label, cur_start, idx - 1))
            cur_label = lbl
            cur_start = idx
    ranges.append((cur_label, cur_start, len(frames) - 1))
    return ranges


# =============================================================================
# 3. CHUNKED SDF + SURFACE NETS STOCK ENGINE
# =============================================================================

# 12 edges of a unit cube with corner indices 0..7 where idx = dx*4 + dy*2 + dz
_CUBE_CORNERS = np.array(
    [
        [0, 0, 0],
        [0, 0, 1],
        [0, 1, 0],
        [0, 1, 1],
        [1, 0, 0],
        [1, 0, 1],
        [1, 1, 0],
        [1, 1, 1],
    ],
    dtype=np.float32,
)

_CUBE_EDGES = (
    (0, 4), (1, 5), (2, 6), (3, 7),
    (0, 2), (1, 3), (4, 6), (5, 7),
    (0, 1), (2, 3), (4, 5), (6, 7),
)


class SDFSurfaceNetStock:
    """Chunked Signed Distance Field (SDF) stock with vectorized Surface Nets meshing.

    Stores exact signed distance (sdf < 0 inside stock, sdf > 0 air, sdf == 0 surface)
    for smooth sub-voxel angled walls and impeller blades, exact millimeter G0 rapid
    collision checks, and fast dirty-chunk incremental re-meshing during live playback.
    """

    CHUNK_SIZE = 16
    MAX_NODES = 16_000_000

    def __init__(self, xmin, xmax, ymin, ymax, zmin, zmax, res=0.20, cyl_info=None):
        self.requested_res = float(max(res, 0.10))
        self.res = self.requested_res
        self.cyl_info = cyl_info
        self.box_xmin = float(xmin)
        self.box_xmax = float(xmax)
        self.box_ymin = float(ymin)
        self.box_ymax = float(ymax)
        self.box_zmin = float(zmin)
        self.box_zmax = float(zmax)

        def _dims(r):
            nx = max(6, int(math.ceil((self.box_xmax - self.box_xmin) / r)) + 5)
            ny = max(6, int(math.ceil((self.box_ymax - self.box_ymin) / r)) + 5)
            nz = max(6, int(math.ceil((self.box_zmax - self.box_zmin) / r)) + 5)
            return nx, ny, nz

        nx, ny, nz = _dims(self.res)
        total = nx * ny * nz
        if total > self.MAX_NODES:
            self.res *= (total / float(self.MAX_NODES)) ** (1.0 / 3.0)
            nx, ny, nz = _dims(self.res)

        self.nx, self.ny, self.nz = nx, ny, nz
        self.ox = self.box_xmin - 2.0 * self.res
        self.oy = self.box_ymin - 2.0 * self.res
        self.oz = self.box_zmin - 2.0 * self.res

        self.cnx = self.nx - 1
        self.cny = self.ny - 1
        self.cnz = self.nz - 1
        cs = self.CHUNK_SIZE
        self.ncx = (self.cnx + cs - 1) // cs
        self.ncy = (self.cny + cs - 1) // cs
        self.ncz = (self.cnz + cs - 1) // cs

        self.sdf = np.empty((self.nx, self.ny, self.nz), dtype=np.float32)
        self._chunk_tris = {}
        self._dirty_chunks = set()
        self.dirty = True
        self.reset()

    def reset(self):
        res = self.res
        xs = self.ox + np.arange(self.nx, dtype=np.float32) * res
        ys = self.oy + np.arange(self.ny, dtype=np.float32) * res
        zs = self.oz + np.arange(self.nz, dtype=np.float32) * res

        if self.cyl_info is not None:
            scx, scy, scz = (np.float32(v) for v in self.cyl_info["center"])
            sax, say, saz = (np.float32(v) for v in self.cyl_info["axis"])
            rad = np.float32(self.cyl_info["radius"])
            hl = np.float32(self.cyl_info["half_len"])

            dx = (xs - scx)[:, None, None]
            dy = (ys - scy)[None, :, None]
            dz = (zs - scz)[None, None, :]
            s = dx * sax + dy * say + dz * saz
            r2 = np.maximum(
                np.float32(0.0),
                (dx - s * sax) ** 2 + (dy - s * say) ** 2 + (dz - s * saz) ** 2,
            )
            d_r = np.sqrt(r2) - rad
            d_a = np.abs(s) - hl
            outside = np.sqrt(np.maximum(d_r, 0.0) ** 2 + np.maximum(d_a, 0.0) ** 2)
            inside = np.minimum(np.maximum(d_r, d_a), 0.0)
            self.sdf = (outside + inside).astype(np.float32)
        else:
            cx = 0.5 * (self.box_xmin + self.box_xmax)
            cy = 0.5 * (self.box_ymin + self.box_ymax)
            cz = 0.5 * (self.box_zmin + self.box_zmax)
            hx = 0.5 * (self.box_xmax - self.box_xmin)
            hy = 0.5 * (self.box_ymax - self.box_ymin)
            hz = 0.5 * (self.box_zmax - self.box_zmin)

            qx = np.abs(xs - cx) - hx
            qy = np.abs(ys - cy) - hy
            qz = np.abs(zs - cz) - hz

            mx = np.maximum(qx, 0.0)[:, None, None]
            my = np.maximum(qy, 0.0)[None, :, None]
            mz = np.maximum(qz, 0.0)[None, None, :]
            outside = np.sqrt(mx * mx + my * my + mz * mz)
            inside = np.minimum(
                np.maximum(np.maximum(qx[:, None, None], qy[None, :, None]), qz[None, None, :]),
                0.0,
            )
            self.sdf = (outside + inside).astype(np.float32)

        self._chunk_tris.clear()
        self._dirty_chunks = {
            (bx, by, bz)
            for bx in range(self.ncx)
            for by in range(self.ncy)
            for bz in range(self.ncz)
        }
        self.dirty = True

    def apply_cutter(
        self,
        p_tip,
        v_axis,
        tool_rad,
        flute_len,
        is_rapid=False,
        is_ball=False,
        g0_tip_margin=0.15,
    ):
        """Subtract exact cutter SDF (G1) or test millimeter penetration crash (G0)."""
        px, py, pz = float(p_tip[0]), float(p_tip[1]), float(p_tip[2])
        vx, vy, vz = float(v_axis[0]), float(v_axis[1]), float(v_axis[2])
        r = float(tool_rad)
        h = float(flute_len)
        res = self.res

        if is_rapid:
            margin = max(0.0, float(g0_tip_margin))
            if margin > 1e-6:
                t_min = margin
                eff_r = max(r - min(margin, 0.45 * r), 0.1)
                sdf_thresh = -0.05
            else:
                t_min = 0.0
                eff_r = r
                sdf_thresh = -0.02
            if t_min >= h:
                return False
            pad = eff_r + res
        else:
            t_min = 0.0
            eff_r = r
            sdf_thresh = 0.0
            pad = eff_r + 2.0 * res

        p1x = px + vx * t_min
        p1y = py + vy * t_min
        p1z = pz + vz * t_min
        p2x = px + vx * h
        p2y = py + vy * h
        p2z = pz + vz * h

        ix0 = max(1, int(math.floor((min(p1x, p2x) - pad - self.ox) / res)))
        ix1 = min(self.nx - 1, int(math.ceil((max(p1x, p2x) + pad - self.ox) / res)) + 1)
        iy0 = max(1, int(math.floor((min(p1y, p2y) - pad - self.oy) / res)))
        iy1 = min(self.ny - 1, int(math.ceil((max(p1y, p2y) + pad - self.oy) / res)) + 1)
        iz0 = max(1, int(math.floor((min(p1z, p2z) - pad - self.oz) / res)))
        iz1 = min(self.nz - 1, int(math.ceil((max(p1z, p2z) + pad - self.oz) / res)) + 1)

        if ix0 >= ix1 or iy0 >= iy1 or iz0 >= iz1:
            return False

        sub = self.sdf[ix0:ix1, iy0:iy1, iz0:iz1]
        if is_rapid:
            if not np.any(sub < sdf_thresh):
                return False
        else:
            if np.all(sub >= 2.0 * res):
                return False

        xs = (self.ox + np.arange(ix0, ix1, dtype=np.float32) * res) - px
        ys = (self.oy + np.arange(iy0, iy1, dtype=np.float32) * res) - py
        zs = (self.oz + np.arange(iz0, iz1, dtype=np.float32) * res) - pz

        dx = xs[:, None, None]
        dy = ys[None, :, None]
        dz = zs[None, None, :]

        t = dx * vx + dy * vy + dz * vz
        r2 = np.maximum(0.0, (dx - t * vx) ** 2 + (dy - t * vy) ** 2 + (dz - t * vz) ** 2)
        rho = np.sqrt(r2)
        d_r = rho - eff_r

        if is_ball and h > (t_min + eff_r):
            t_ball = t_min + eff_r
            d_sph = np.sqrt(r2 + (t - t_ball) ** 2) - eff_r
            d_cyl_a = np.maximum(t_ball - t, t - h)
            d_cyl = np.sqrt(np.maximum(d_r, 0.0) ** 2 + np.maximum(d_cyl_a, 0.0) ** 2) + np.minimum(
                np.maximum(d_r, d_cyl_a), 0.0
            )
            cutter_sdf = np.minimum(d_sph, d_cyl)
        else:
            d_a = np.maximum(t_min - t, t - h)
            cutter_sdf = np.sqrt(np.maximum(d_r, 0.0) ** 2 + np.maximum(d_a, 0.0) ** 2) + np.minimum(
                np.maximum(d_r, d_a), 0.0
            )

        if is_rapid:
            return bool(np.any((sub < sdf_thresh) & (cutter_sdf < 0.0)))

        neg_c = -cutter_sdf
        changed = neg_c > sub
        if not np.any(changed):
            return False

        sub[changed] = neg_c[changed]
        # Tight bounding box of actually modified nodes to minimize dirty chunks
        cx_idx = np.flatnonzero(np.any(changed, axis=(1, 2)))
        cy_idx = np.flatnonzero(np.any(changed, axis=(0, 2)))
        cz_idx = np.flatnonzero(np.any(changed, axis=(0, 1)))
        gx0 = ix0 + int(cx_idx[0])
        gx1 = ix0 + int(cx_idx[-1])
        gy0 = iy0 + int(cy_idx[0])
        gy1 = iy0 + int(cy_idx[-1])
        gz0 = iz0 + int(cz_idx[0])
        gz1 = iz0 + int(cz_idx[-1])

        cs = self.CHUNK_SIZE
        bx0 = max(0, (gx0 - 1) // cs)
        bx1 = min(self.ncx - 1, (gx1 + 1) // cs)
        by0 = max(0, (gy0 - 1) // cs)
        by1 = min(self.ncy - 1, (gy1 + 1) // cs)
        bz0 = max(0, (gz0 - 1) // cs)
        bz1 = min(self.ncz - 1, (gz1 + 1) // cs)
        for bx in range(bx0, bx1 + 1):
            for by in range(by0, by1 + 1):
                for bz in range(bz0, bz1 + 1):
                    self._dirty_chunks.add((bx, by, bz))
        self.dirty = True
        return True

    def _mesh_chunk(self, bx, by, bz):
        cs = self.CHUNK_SIZE
        x0 = bx * cs
        x1 = min((bx + 1) * cs, self.cnx)
        y0 = by * cs
        y1 = min((by + 1) * cs, self.cny)
        z0 = bz * cs
        z1 = min((bz + 1) * cs, self.cnz)

        hx0 = max(0, x0 - 1)
        hy0 = max(0, y0 - 1)
        hz0 = max(0, z0 - 1)

        s = self.sdf[hx0 : x1 + 1, hy0 : y1 + 1, hz0 : z1 + 1]
        is_neg = s < 0.0
        if (not np.any(is_neg)) or np.all(is_neg):
            return np.empty((0, 3, 3), dtype=np.float32)

        n0 = is_neg[:-1, :-1, :-1]
        n1 = is_neg[:-1, :-1, 1:]
        n2 = is_neg[:-1, 1:, :-1]
        n3 = is_neg[:-1, 1:, 1:]
        n4 = is_neg[1:, :-1, :-1]
        n5 = is_neg[1:, :-1, 1:]
        n6 = is_neg[1:, 1:, :-1]
        n7 = is_neg[1:, 1:, 1:]

        active = (n0 | n1 | n2 | n3 | n4 | n5 | n6 | n7) & (~(n0 & n1 & n2 & n3 & n4 & n5 & n6 & n7))
        if not np.any(active):
            return np.empty((0, 3, 3), dtype=np.float32)

        ai, aj, ak = np.nonzero(active)
        m = ai.shape[0]
        vals = np.empty((8, m), dtype=np.float32)
        vals[0] = s[ai, aj, ak]
        vals[1] = s[ai, aj, ak + 1]
        vals[2] = s[ai, aj + 1, ak]
        vals[3] = s[ai, aj + 1, ak + 1]
        vals[4] = s[ai + 1, aj, ak]
        vals[5] = s[ai + 1, aj, ak + 1]
        vals[6] = s[ai + 1, aj + 1, ak]
        vals[7] = s[ai + 1, aj + 1, ak + 1]
        vneg = vals < 0.0

        sum_pos = np.zeros((m, 3), dtype=np.float32)
        cnt = np.zeros(m, dtype=np.float32)
        for e0, e1 in _CUBE_EDGES:
            cross = vneg[e0] != vneg[e1]
            if not np.any(cross):
                continue
            v0 = vals[e0, cross]
            v1 = vals[e1, cross]
            denom = v0 - v1
            t = np.where(np.abs(denom) > 1e-12, v0 / denom, 0.5)
            t = np.clip(t, 0.0, 1.0)
            p0 = _CUBE_CORNERS[e0]
            p1 = _CUBE_CORNERS[e1]
            sum_pos[cross] += p0 + t[:, None] * (p1 - p0)
            cnt[cross] += 1.0

        local_pos = sum_pos * (1.0 / np.maximum(cnt, 1.0))[:, None]

        lcx, lcy, lcz = active.shape
        verts = np.empty((lcx, lcy, lcz, 3), dtype=np.float32)
        res = np.float32(self.res)
        verts[ai, aj, ak, 0] = np.float32(self.ox) + (hx0 + ai + local_pos[:, 0]) * res
        verts[ai, aj, ak, 1] = np.float32(self.oy) + (hy0 + aj + local_pos[:, 1]) * res
        verts[ai, aj, ak, 2] = np.float32(self.oz) + (hz0 + ak + local_pos[:, 2]) * res

        ox_l = x0 - hx0
        oy_l = y0 - hy0
        oz_l = z0 - hz0
        ex_l = x1 - hx0
        ey_l = y1 - hy0
        ez_l = z1 - hz0

        ix0_l = ox_l + (1 if x0 == 0 else 0)
        jy0 = oy_l + (1 if y0 == 0 else 0)
        kz0 = oz_l + (1 if z0 == 0 else 0)

        tris_list = []

        # X-edges
        if ex_l > ox_l and ey_l > jy0 and ez_l > kz0:
            s0 = is_neg[ox_l:ex_l, jy0:ey_l, kz0:ez_l]
            s1 = is_neg[ox_l + 1 : ex_l + 1, jy0:ey_l, kz0:ez_l]
            pos_m = s0 & (~s1)
            if np.any(pos_m):
                ii, jj, kk = np.nonzero(pos_m)
                ii += ox_l; jj += jy0; kk += kz0
                c0 = verts[ii, jj - 1, kk - 1]
                c1 = verts[ii, jj, kk - 1]
                c2 = verts[ii, jj, kk]
                c3 = verts[ii, jj - 1, kk]
                tris_list.append(np.stack((c0, c1, c2), axis=1))
                tris_list.append(np.stack((c0, c2, c3), axis=1))
            neg_m = (~s0) & s1
            if np.any(neg_m):
                ii, jj, kk = np.nonzero(neg_m)
                ii += ox_l; jj += jy0; kk += kz0
                c0 = verts[ii, jj - 1, kk - 1]
                c1 = verts[ii, jj, kk - 1]
                c2 = verts[ii, jj, kk]
                c3 = verts[ii, jj - 1, kk]
                tris_list.append(np.stack((c0, c3, c2), axis=1))
                tris_list.append(np.stack((c0, c2, c1), axis=1))

        # Y-edges
        if ex_l > ix0_l and ey_l > oy_l and ez_l > kz0:
            s0 = is_neg[ix0_l:ex_l, oy_l:ey_l, kz0:ez_l]
            s1 = is_neg[ix0_l:ex_l, oy_l + 1 : ey_l + 1, kz0:ez_l]
            pos_m = s0 & (~s1)
            if np.any(pos_m):
                ii, jj, kk = np.nonzero(pos_m)
                ii += ix0_l; jj += oy_l; kk += kz0
                c0 = verts[ii - 1, jj, kk - 1]
                c1 = verts[ii - 1, jj, kk]
                c2 = verts[ii, jj, kk]
                c3 = verts[ii, jj, kk - 1]
                tris_list.append(np.stack((c0, c1, c2), axis=1))
                tris_list.append(np.stack((c0, c2, c3), axis=1))
            neg_m = (~s0) & s1
            if np.any(neg_m):
                ii, jj, kk = np.nonzero(neg_m)
                ii += ix0_l; jj += oy_l; kk += kz0
                c0 = verts[ii - 1, jj, kk - 1]
                c1 = verts[ii - 1, jj, kk]
                c2 = verts[ii, jj, kk]
                c3 = verts[ii, jj, kk - 1]
                tris_list.append(np.stack((c0, c3, c2), axis=1))
                tris_list.append(np.stack((c0, c2, c1), axis=1))

        # Z-edges
        if ex_l > ix0_l and ey_l > jy0 and ez_l > oz_l:
            s0 = is_neg[ix0_l:ex_l, jy0:ey_l, oz_l:ez_l]
            s1 = is_neg[ix0_l:ex_l, jy0:ey_l, oz_l + 1 : ez_l + 1]
            pos_m = s0 & (~s1)
            if np.any(pos_m):
                ii, jj, kk = np.nonzero(pos_m)
                ii += ix0_l; jj += jy0; kk += oz_l
                c0 = verts[ii - 1, jj - 1, kk]
                c1 = verts[ii, jj - 1, kk]
                c2 = verts[ii, jj, kk]
                c3 = verts[ii - 1, jj, kk]
                tris_list.append(np.stack((c0, c1, c2), axis=1))
                tris_list.append(np.stack((c0, c2, c3), axis=1))
            neg_m = (~s0) & s1
            if np.any(neg_m):
                ii, jj, kk = np.nonzero(neg_m)
                ii += ix0_l; jj += jy0; kk += oz_l
                c0 = verts[ii - 1, jj - 1, kk]
                c1 = verts[ii, jj - 1, kk]
                c2 = verts[ii, jj, kk]
                c3 = verts[ii - 1, jj, kk]
                tris_list.append(np.stack((c0, c3, c2), axis=1))
                tris_list.append(np.stack((c0, c2, c1), axis=1))

        if not tris_list:
            return np.empty((0, 3, 3), dtype=np.float32)
        return np.concatenate(tris_list, axis=0)

    def pop_dirty_chunk_meshes(self):
        """Re-mesh only dirty chunks and return {chunk_key: (N, 3, 3) float32 tris}."""
        updates = {}
        if self._dirty_chunks:
            for key in self._dirty_chunks:
                t = self._mesh_chunk(*key)
                if t.shape[0] > 0:
                    self._chunk_tris[key] = t
                else:
                    self._chunk_tris.pop(key, None)
                updates[key] = t
            self._dirty_chunks.clear()
        self.dirty = False
        return updates

    def sample_sdf(self, pts_xyz):
        """Vectorized trilinear interpolation of the SDF at (N, 3) world points.

        Returns float32 array of signed distances (mm):
          > 0 : air (gouge depth if evaluated on CAD model surface)
          < 0 : inside remaining stock (stock-left thickness = -d)
          = 0 : exact machined surface
        """
        pts = np.asarray(pts_xyz, dtype=np.float32)
        if pts.size == 0:
            return np.empty((0,), dtype=np.float32)

        inv_res = np.float32(1.0 / self.res)
        gx = (pts[:, 0] - np.float32(self.ox)) * inv_res
        gy = (pts[:, 1] - np.float32(self.oy)) * inv_res
        gz = (pts[:, 2] - np.float32(self.oz)) * inv_res

        in_bounds = (
            (gx >= 0.0) & (gx <= float(self.nx - 1))
            & (gy >= 0.0) & (gy <= float(self.ny - 1))
            & (gz >= 0.0) & (gz <= float(self.nz - 1))
        )

        gx_c = np.clip(gx, 0.0, float(self.nx - 1) - 1e-4)
        gy_c = np.clip(gy, 0.0, float(self.ny - 1) - 1e-4)
        gz_c = np.clip(gz, 0.0, float(self.nz - 1) - 1e-4)

        ix = np.floor(gx_c).astype(np.int32)
        iy = np.floor(gy_c).astype(np.int32)
        iz = np.floor(gz_c).astype(np.int32)
        fx = gx_c - ix
        fy = gy_c - iy
        fz = gz_c - iz

        s = self.sdf
        c000 = s[ix, iy, iz]
        c001 = s[ix, iy, iz + 1]
        c010 = s[ix, iy + 1, iz]
        c011 = s[ix, iy + 1, iz + 1]
        c100 = s[ix + 1, iy, iz]
        c101 = s[ix + 1, iy, iz + 1]
        c110 = s[ix + 1, iy + 1, iz]
        c111 = s[ix + 1, iy + 1, iz + 1]

        c00 = c000 * (1.0 - fz) + c001 * fz
        c01 = c010 * (1.0 - fz) + c011 * fz
        c10 = c100 * (1.0 - fz) + c101 * fz
        c11 = c110 * (1.0 - fz) + c111 * fz

        c0 = c00 * (1.0 - fy) + c01 * fy
        c1 = c10 * (1.0 - fy) + c11 * fy
        out = (c0 * (1.0 - fx) + c1 * fx).astype(np.float32)

        if not np.all(in_bounds):
            oob = ~in_bounds
            p_oob = pts[oob]
            if self.cyl_info is not None:
                scx, scy, scz = (np.float32(v) for v in self.cyl_info["center"])
                sax, say, saz = (np.float32(v) for v in self.cyl_info["axis"])
                rad = np.float32(self.cyl_info["radius"])
                hl = np.float32(self.cyl_info["half_len"])
                dx = p_oob[:, 0] - scx
                dy = p_oob[:, 1] - scy
                dz = p_oob[:, 2] - scz
                s = dx * sax + dy * say + dz * saz
                r2 = np.maximum(
                    np.float32(0.0),
                    (dx - s * sax) ** 2 + (dy - s * say) ** 2 + (dz - s * saz) ** 2,
                )
                d_r = np.maximum(np.sqrt(r2) - rad, 0.0)
                d_a = np.maximum(np.abs(s) - hl, 0.0)
                out[oob] = np.sqrt(d_r * d_r + d_a * d_a).astype(np.float32)
            else:
                cx = 0.5 * (self.box_xmin + self.box_xmax)
                cy = 0.5 * (self.box_ymin + self.box_ymax)
                cz = 0.5 * (self.box_zmin + self.box_zmax)
                hx = 0.5 * (self.box_xmax - self.box_xmin)
                hy = 0.5 * (self.box_ymax - self.box_ymin)
                hz = 0.5 * (self.box_zmax - self.box_zmin)
                qx = np.maximum(np.abs(p_oob[:, 0] - cx) - hx, 0.0)
                qy = np.maximum(np.abs(p_oob[:, 1] - cy) - hy, 0.0)
                qz = np.maximum(np.abs(p_oob[:, 2] - cz) - hz, 0.0)
                out[oob] = np.sqrt(qx * qx + qy * qy + qz * qz).astype(np.float32)

        return out

    def extract_exposed_tris(self):
        """Re-mesh dirty chunks and return full concatenated (N, 3, 3) float32 triangle array."""
        self.pop_dirty_chunk_meshes()
        if not self._chunk_tris:
            return np.empty((0, 3, 3), dtype=np.float32)
        return np.concatenate(list(self._chunk_tris.values()), axis=0)


class _ChunkedCoinStockRenderer:
    """Per-chunk Coin3D (pivy.coin) live stock renderer for O(dirty chunks) viewport updates."""

    def __init__(self, color=(0.60, 0.75, 0.90), transparency=0.12):
        self.sg = None
        self.root = None
        self.switch = None
        self.mat = None
        self.chunks_group = None
        self.visible = True
        self.color = tuple(float(c) for c in color)
        self.transparency = float(max(0.0, min(0.95, transparency)))
        self._chunk_nodes = {}  # key -> (SoSeparator, SoCoordinate3, SoFaceSet)

    def attach(self):
        if coin is None:
            return False
        if self.root is not None:
            return True
        try:
            view = Gui.ActiveDocument.ActiveView
            sg = view.getSceneGraph()
            if sg is None:
                return False

            root = coin.SoSeparator()
            hints = coin.SoShapeHints()
            hints.vertexOrdering = coin.SoShapeHints.COUNTERCLOCKWISE
            hints.shapeType = coin.SoShapeHints.UNKNOWN_SHAPE_TYPE
            hints.creaseAngle = 0.7
            root.addChild(hints)

            mat = coin.SoMaterial()
            mat.diffuseColor.setValue(self.color[0], self.color[1], self.color[2])
            mat.specularColor.setValue(0.35, 0.35, 0.35)
            mat.shininess = 0.35
            mat.transparency = self.transparency
            root.addChild(mat)

            sw = coin.SoSwitch()
            sw.whichChild = coin.SO_SWITCH_ALL if self.visible else coin.SO_SWITCH_NONE
            chunks_group = coin.SoSeparator()
            sw.addChild(chunks_group)
            root.addChild(sw)
            sg.addChild(root)

            self.sg = sg
            self.root = root
            self.switch = sw
            self.mat = mat
            self.chunks_group = chunks_group
            return True
        except Exception:
            self.detach()
            return False

    def clear_chunks(self):
        if self.chunks_group is not None:
            try:
                self.chunks_group.removeAllChildren()
            except Exception:
                pass
        self._chunk_nodes.clear()

    def update_chunks(self, chunk_updates):
        if not chunk_updates:
            return
        if self.chunks_group is None and not self.attach():
            return
        for key, tris in chunk_updates.items():
            n_tris = int(tris.shape[0]) if (tris is not None and tris.size > 0) else 0
            existing = self._chunk_nodes.get(key)
            if n_tris == 0:
                if existing is not None:
                    try:
                        self.chunks_group.removeChild(existing[0])
                    except Exception:
                        pass
                    self._chunk_nodes.pop(key, None)
                continue

            if existing is None:
                sep = coin.SoSeparator()
                coords = coin.SoCoordinate3()
                faces = coin.SoFaceSet()
                sep.addChild(coords)
                sep.addChild(faces)
                self.chunks_group.addChild(sep)
                self._chunk_nodes[key] = (sep, coords, faces)
            else:
                _, coords, faces = existing

            pts = tris.reshape(-1, 3).tolist()
            coords.point.deleteValues(0)
            coords.point.setValues(0, len(pts), pts)
            faces.numVertices.deleteValues(0)
            faces.numVertices.setValues(0, n_tris, [3] * n_tris)

    def detach(self):
        self.clear_chunks()
        if self.sg is not None and self.root is not None:
            try:
                self.sg.removeChild(self.root)
            except Exception:
                pass
        self.sg = None
        self.root = None
        self.switch = None
        self.mat = None
        self.chunks_group = None

    def set_visible(self, visible):
        self.visible = bool(visible)
        if self.switch is not None and coin is not None:
            try:
                self.switch.whichChild = coin.SO_SWITCH_ALL if self.visible else coin.SO_SWITCH_NONE
            except Exception:
                pass

    def set_appearance(self, color=None, transparency=None):
        """Update stock material color and transparency live without re-meshing."""
        if color is not None:
            self.color = tuple(float(max(0.0, min(1.0, c))) for c in color)
        if transparency is not None:
            self.transparency = float(max(0.0, min(0.95, transparency)))
        if self.mat is not None:
            try:
                self.mat.diffuseColor.setValue(self.color[0], self.color[1], self.color[2])
                self.mat.transparency = self.transparency
            except Exception:
                pass


def _subdivide_triangles_np(tri_pts, max_edge_mm=1.0, max_iters=4, max_tris=80000):
    """Uniformly subdivide large CAD triangles so flat floors & walls have dense SDF coverage."""
    if tri_pts is None or tri_pts.shape[0] == 0:
        return np.empty((0, 3, 3), dtype=np.float32)

    tris = np.asarray(tri_pts, dtype=np.float32)
    lim2 = float(max(max_edge_mm, 0.25)) ** 2
    for _ in range(int(max_iters)):
        if tris.shape[0] >= max_tris:
            break
        v0 = tris[:, 0, :]
        v1 = tris[:, 1, :]
        v2 = tris[:, 2, :]
        e01 = np.sum((v1 - v0) ** 2, axis=1)
        e12 = np.sum((v2 - v1) ** 2, axis=1)
        e20 = np.sum((v0 - v2) ** 2, axis=1)
        need = np.maximum(np.maximum(e01, e12), e20) > lim2
        if not np.any(need):
            break

        keep = tris[~need]
        sp = tris[need]
        if keep.shape[0] + sp.shape[0] * 4 > max_tris:
            break
        a = sp[:, 0, :]
        b = sp[:, 1, :]
        c = sp[:, 2, :]
        mab = 0.5 * (a + b)
        mbc = 0.5 * (b + c)
        mca = 0.5 * (c + a)
        t1 = np.stack((a, mab, mca), axis=1)
        t2 = np.stack((mab, b, mbc), axis=1)
        t3 = np.stack((mca, mbc, c), axis=1)
        t4 = np.stack((mab, mbc, mca), axis=1)
        tris = np.concatenate((keep, t1, t2, t3, t4), axis=0)
    return tris


def _collect_job_model_triangles(job, doc, max_edge_mm=1.0, deflection=0.05):
    """Tessellate Job.Model solids (or fallback document solids) into a dense (T, 3, 3) float32 array."""
    shapes = []
    if job is not None and hasattr(job, "Model") and getattr(job.Model, "Group", None):
        for obj in job.Model.Group:
            shp = getattr(obj, "Shape", None)
            if shp is not None and not shp.isNull() and getattr(shp, "Faces", None):
                shapes.append(shp)

    if not shapes and doc is not None:
        for obj in getattr(doc, "Objects", []):
            name = getattr(obj, "Name", "")
            if name.startswith("Sim5Axis_") or name.startswith("TempGeo") or "Stock" in name:
                continue
            if getattr(obj, "ViewObject", None) and not getattr(obj.ViewObject, "Visibility", True):
                continue
            shp = getattr(obj, "Shape", None)
            if shp is not None and not shp.isNull() and getattr(shp, "Solids", None):
                shapes.append(shp)

    tri_chunks = []
    for shp in shapes:
        try:
            verts, tris = shp.tessellate(float(deflection))
            if not verts or not tris:
                continue
            v_arr = np.array([(v.x, v.y, v.z) for v in verts], dtype=np.float32)
            t_idx = np.array(tris, dtype=np.int32)
            tri_chunks.append(v_arr[t_idx])
        except Exception:
            continue

    if not tri_chunks:
        return np.empty((0, 3, 3), dtype=np.float32)
    raw_tris = np.concatenate(tri_chunks, axis=0)
    return _subdivide_triangles_np(raw_tris, max_edge_mm=max_edge_mm)


def evaluate_sdf_gouge_and_stock(sdf_stock, tri_pts, tol_mm=0.10):
    """Evaluate SDF signed distances across CAD triangles and compute gouge/stock stats & RGB heatmap.

    Returns dict:
      {
        "max_gouge_mm": float,
        "max_stock_mm": float,
        "pct_gouged": float,
        "pct_onspec": float,
        "pct_stock": float,
        "vertex_colors": (T, 3, 3) float32 RGB in [0, 1],
        "biased_tris": (T, 3, 3) float32 slightly offset outward along face normals to prevent z-fighting,
      }
    """
    tris = np.asarray(tri_pts, dtype=np.float32)
    n_tris = int(tris.shape[0])
    if n_tris == 0:
        return None

    tol = max(0.01, float(tol_mm))
    flat_pts = tris.reshape(-1, 3)
    d_verts = sdf_stock.sample_sdf(flat_pts).reshape(n_tris, 3)

    # Triangle centroids & areas for accurate surface-area-weighted stats
    v0 = tris[:, 0, :]
    v1 = tris[:, 1, :]
    v2 = tris[:, 2, :]
    cross = np.cross(v1 - v0, v2 - v0)
    cross_len = np.linalg.norm(cross, axis=1)
    areas = 0.5 * cross_len
    total_area = float(np.sum(areas))

    centroids = (v0 + v1 + v2) / np.float32(3.0)
    d_cent = sdf_stock.sample_sdf(centroids)
    d_all = np.concatenate((d_verts.ravel(), d_cent))

    max_gouge = float(max(0.0, float(np.max(d_all))))
    max_stock = float(max(0.0, float(-np.min(d_all))))

    if total_area > 1e-9:
        pct_gouged = 100.0 * float(np.sum(areas[d_cent > tol])) / total_area
        pct_stock = 100.0 * float(np.sum(areas[d_cent < -tol])) / total_area
        pct_onspec = max(0.0, 100.0 - pct_gouged - pct_stock)
    else:
        pct_gouged = pct_onspec = pct_stock = 0.0

    # Per-vertex RGB heatmap:
    #   Red/Orange : Gouge (d > +tol)
    #   Green      : On-Spec (|d| <= tol)
    #   Cyan/Blue  : Remaining Stock (d < -tol)
    d_flat = d_verts.ravel()
    colors = np.empty((d_flat.shape[0], 3), dtype=np.float32)
    # Default: Emerald Green (on-spec)
    colors[:, 0] = 0.15
    colors[:, 1] = 0.80
    colors[:, 2] = 0.35

    m_gouge = d_flat > tol
    if np.any(m_gouge):
        t_g = np.clip((d_flat[m_gouge] - tol) / 0.50, 0.0, 1.0)
        colors[m_gouge, 0] = 1.0
        colors[m_gouge, 1] = 0.38 * (1.0 - t_g)
        colors[m_gouge, 2] = 0.05 + 0.15 * t_g

    m_stock = d_flat < -tol
    if np.any(m_stock):
        t_s = np.clip((-d_flat[m_stock] - tol) / 2.00, 0.0, 1.0)
        colors[m_stock, 0] = 0.22 * (1.0 - t_s) + 0.10 * t_s
        colors[m_stock, 1] = 0.72 * (1.0 - t_s) + 0.26 * t_s
        colors[m_stock, 2] = 0.95 * (1.0 - t_s) + 0.82 * t_s

    # Tiny outward normal offset (0.015 mm) so heatmap sits cleanly over CAD faces without z-fighting
    safe_len = np.where(cross_len > 1e-8, cross_len, 1.0)
    normals = (cross / safe_len[:, None]).astype(np.float32)
    biased_tris = tris + normals[:, None, :] * np.float32(0.015)

    return {
        "max_gouge_mm": max_gouge,
        "max_stock_mm": max_stock,
        "pct_gouged": pct_gouged,
        "pct_onspec": pct_onspec,
        "pct_stock": pct_stock,
        "vertex_colors": colors.reshape(n_tris, 3, 3),
        "biased_tris": biased_tris,
    }


class _GougeHeatmapOverlay:
    """Coin3D per-vertex colored CAD overlay showing gouges (Red), on-spec (Green), and stock left (Blue)."""

    def __init__(self):
        self.sg = None
        self.root = None
        self.active = False

    def show(self, tri_pts, vertex_colors):
        self.detach()
        if coin is None or tri_pts is None or tri_pts.size == 0:
            return False
        try:
            view = Gui.ActiveDocument.ActiveView
            sg = view.getSceneGraph()
            if sg is None:
                return False

            n_tris = int(tri_pts.shape[0])
            pts_list = tri_pts.reshape(-1, 3).tolist()
            col_list = vertex_colors.reshape(-1, 3).tolist()

            root = coin.SoSeparator()
            hints = coin.SoShapeHints()
            hints.vertexOrdering = coin.SoShapeHints.COUNTERCLOCKWISE
            hints.shapeType = coin.SoShapeHints.UNKNOWN_SHAPE_TYPE
            hints.creaseAngle = 0.6
            root.addChild(hints)

            mb = coin.SoMaterialBinding()
            mb.value = coin.SoMaterialBinding.PER_VERTEX
            root.addChild(mb)

            mat = coin.SoMaterial()
            mat.diffuseColor.setValues(0, len(col_list), col_list)
            mat.specularColor.setValue(0.18, 0.18, 0.18)
            mat.shininess = 0.20
            root.addChild(mat)

            coords = coin.SoCoordinate3()
            coords.point.setValues(0, len(pts_list), pts_list)
            root.addChild(coords)

            faces = coin.SoFaceSet()
            faces.numVertices.setValues(0, n_tris, [3] * n_tris)
            root.addChild(faces)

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
# 4. REAL-TIME SIMULATOR DIALOG + SPINDLE-LOCKED TRUNNION CAMERA
# =============================================================================

def _detect_job_pivot_length(job):
    """Inspect active operations in job and return (pivot_len, has_mismatch)."""
    if not job or not hasattr(job, "Operations"):
        return 0.0, False
    found = []
    for op in getattr(job.Operations, "Group", []):
        if not getattr(op, "Active", True):
            continue
        if hasattr(op, "PivotLength"):
            try:
                found.append(round(float(op.PivotLength), 4))
            except Exception:
                pass
    if not found:
        return 0.0, False
    unique = sorted(set(found))
    mismatch = len(unique) > 1
    non_zero = [v for v in found if abs(v) > 1e-6]
    return (non_zero[0] if non_zero else found[0]), mismatch


def _get_stock_bounds(job, frames=None):
    """Get (xmin, xmax, ymin, ymax, zmin, zmax) from Job.Stock, or infer from frames."""
    if job and hasattr(job, "Stock") and job.Stock and hasattr(job.Stock, "Shape"):
        bb = job.Stock.Shape.BoundBox
        if bb.XLength > 0.1 and bb.YLength > 0.1 and bb.ZLength > 0.1:
            return (bb.XMin, bb.XMax, bb.YMin, bb.YMax, bb.ZMin, bb.ZMax)
    if frames:
        cut_pts = [(f[7], f[8], f[9]) for f in frames if not f[0]]
        if not cut_pts:
            cut_pts = [(f[7], f[8], f[9]) for f in frames]
        xs = [p[0] for p in cut_pts]
        ys = [p[1] for p in cut_pts]
        zs = [p[2] for p in cut_pts]
        pad = 10.0
        return (min(xs) - pad, max(xs) + pad, min(ys) - pad, max(ys) + pad, min(zs) - 5.0, max(zs) + pad)
    return (-50.0, 50.0, -30.0, 30.0, 0.0, 30.0)


def _make_cutter_shape(tool_rad=2.5, flute_len=25.0, shank_len=35.0, is_ball=False):
    """Build a visual cutter compound (ball or flat flute + holder collar) with tip at (0,0,0), axis +Z."""
    if is_ball and flute_len > tool_rad:
        tip_ball = Part.makeSphere(tool_rad, App.Vector(0, 0, tool_rad))
        flute = Part.makeCylinder(
            tool_rad, flute_len - tool_rad, App.Vector(0, 0, tool_rad), App.Vector(0, 0, 1)
        )
        collar = Part.makeCylinder(
            max(tool_rad * 1.4, tool_rad + 1.5),
            shank_len,
            App.Vector(0, 0, flute_len),
            App.Vector(0, 0, 1),
        )
        return Part.makeCompound([tip_ball, flute, collar])
    flute = Part.makeCylinder(tool_rad, flute_len, App.Vector(0, 0, 0), App.Vector(0, 0, 1))
    collar = Part.makeCylinder(
        max(tool_rad * 1.4, tool_rad + 1.5),
        shank_len,
        App.Vector(0, 0, flute_len),
        App.Vector(0, 0, 1),
    )
    return Part.makeCompound([flute, collar])



def _make_lookat_rotation(cam_pos, target, up_vec):
    """Build Coin3D camera App.Rotation looking from cam_pos -> target with up_vec vertical on screen."""
    z_cam = cam_pos - target
    if z_cam.Length < 1e-6:
        return App.Rotation()
    z_cam.normalize()

    up = App.Vector(up_vec)
    if up.Length < 1e-6:
        up = App.Vector(0.0, 0.0, 1.0)
    else:
        up.normalize()

    x_cam = up.cross(z_cam)
    if x_cam.Length < 1e-5:
        alt = App.Vector(1.0, 0.0, 0.0) if abs(z_cam.x) < 0.9 else App.Vector(0.0, 1.0, 0.0)
        x_cam = alt.cross(z_cam)
    x_cam.normalize()

    y_cam = z_cam.cross(x_cam)
    y_cam.normalize()

    mat = App.Matrix(
        x_cam.x, y_cam.x, z_cam.x, 0.0,
        x_cam.y, y_cam.y, z_cam.y, 0.0,
        x_cam.z, y_cam.z, z_cam.z, 0.0,
        0.0, 0.0, 0.0, 1.0,
    )
    return App.Rotation(mat)


_CAMERA_MODES = [
    ("iso_fr", "Machine View — Front-Right (Spindle Vertical)"),
    ("iso_fl", "Machine View — Front-Left (Spindle Vertical)"),
    ("side_front", "Machine View — Low Front/Side (Spindle Vertical)"),
    ("follow_tip", "Follow Cutter Tip (Spindle Vertical)"),
    ("custom_lock", "Custom Locked Angle (Set Current View)"),
    ("free", "Free Camera (Part Fixed)"),
]

_STOCK_COLOR_PRESETS = [
    ("Steel Blue", (0.60, 0.75, 0.90)),
    ("Brushed Aluminum", (0.78, 0.80, 0.84)),
    ("Brass / Bronze", (0.82, 0.68, 0.34)),
    ("Dark Steel", (0.36, 0.40, 0.46)),
    ("Machinable Wax", (0.20, 0.56, 0.72)),
    ("High-Contrast Orange", (0.88, 0.45, 0.20)),
]

class FiveAxisSimDialog(QtWidgets.QDialog):
    """Non-modal real-time 5-axis voxel simulator panel."""

    def __init__(self, job=None):
        super().__init__(Gui.getMainWindow())
        self.setWindowTitle("My 5-Axis CAM v2.6.1 — Real-Time SDF Simulator")
        self.setWindowFlags(self.windowFlags() | QtCore.Qt.WindowStaysOnTopHint)
        self.setMinimumWidth(420)

        self.doc = App.ActiveDocument
        self.job = job or cam_common.find_active_job(self.doc)
        self.nc_filepath = None

        self.all_moves = []
        self.moves = []
        self.frames = []
        self.op_ranges = []
        self.frame_idx = 0
        self.carved_count = 0
        self.crash_count = 0
        self.last_crash_line = None

        self.voxel = None
        self.mesh_obj = None
        self.stock_color = (0.60, 0.75, 0.90)
        self.stock_transparency = 12  # 0..90%
        self.coin_renderer = _ChunkedCoinStockRenderer(
            color=self.stock_color, transparency=self.stock_transparency / 100.0
        )
        self.heatmap_overlay = _GougeHeatmapOverlay()
        self._cached_model_tris = None
        self.use_coin_live = False
        self.cutter_obj = None
        self.cur_cutter_sig = None

        # Camera state for Spindle-Locked Trunnion Camera cheat
        self.orig_cam_pos = None
        self.orig_cam_ori = None
        self.orig_cam_focal = None
        self.orig_cam_height = None
        self.trunnion_base_pos = None
        self.trunnion_base_ori = None
        self.cur_a = 0.0
        self.cur_b = 0.0
        self.cur_c = 0.0
        self.stock_center = App.Vector(0.0, 0.0, 0.0)
        self.stock_diag = 100.0

        self.is_playing = False
        self.last_mesh_refresh = 0.0
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._on_tick)

        self._build_ui()
        self._save_original_camera()
        self._load_from_job()

    def _build_ui(self):
        layout = QtWidgets.QVBoxLayout(self)

        # --- Source Row ---
        src_row = QtWidgets.QHBoxLayout()
        self.src_label = QtWidgets.QLabel("<b>Source:</b> Active CAM Job")
        src_row.addWidget(self.src_label, 1)
        self.btn_job = QtWidgets.QPushButton("Reload Job")
        self.btn_nc = QtWidgets.QPushButton("Load .nc File...")
        src_row.addWidget(self.btn_job)
        src_row.addWidget(self.btn_nc)
        layout.addLayout(src_row)

        # --- Settings Form ---
        self.settings_form = QtWidgets.QFormLayout()
        form = self.settings_form

        self.res_combo = QtWidgets.QComboBox()
        self.res_combo.addItems(
            [
                "0.75 mm (Fast Live)",
                "0.50 mm (Balanced)",
                "0.35 mm (Fine)",
                "0.25 mm (Ultra)",
                "0.20 mm (Inspect)",
            ]
        )
        self.res_combo.setCurrentIndex(4)
        self.res_combo.setToolTip(
            "SDF + Surface Nets uses per-chunk Coin3D updates for smooth live playback even at 0.20-0.35 mm."
        )
        form.addRow("Grid Resolution:", self.res_combo)

        self.flute_spin = QtWidgets.QDoubleSpinBox()
        self.flute_spin.setRange(2.0, 200.0)
        self.flute_spin.setValue(25.0)
        self.flute_spin.setSuffix(" mm")
        form.addRow("Flute Length:", self.flute_spin)

        self.nc_dia_spin = QtWidgets.QDoubleSpinBox()
        self.nc_dia_spin.setRange(0.5, 100.0)
        self.nc_dia_spin.setValue(5.0)
        self.nc_dia_spin.setSuffix(" mm")
        form.addRow("G-Code Tool Diameter:", self.nc_dia_spin)

        self.pivot_spin = QtWidgets.QDoubleSpinBox()
        self.pivot_spin.setRange(-2000.0, 2000.0)
        self.pivot_spin.setDecimals(3)
        self.pivot_spin.setValue(0.0)
        self.pivot_spin.setSuffix(" mm")
        form.addRow("Pivot Length:", self.pivot_spin)

        color_row = QtWidgets.QHBoxLayout()
        self.btn_stock_color = QtWidgets.QPushButton("")
        self.btn_stock_color.setFixedWidth(44)
        self.btn_stock_color.setToolTip("Pick a custom color for the simulated stock mesh.")
        self.color_preset_cb = QtWidgets.QComboBox()
        for cname, rgb in _STOCK_COLOR_PRESETS:
            self.color_preset_cb.addItem(cname, rgb)
        self.color_preset_cb.addItem("Custom...", None)
        self.color_preset_cb.setCurrentIndex(0)
        self.color_preset_cb.setToolTip("Choose a stock material color preset or pick a custom color.")
        color_row.addWidget(self.btn_stock_color)
        color_row.addWidget(self.color_preset_cb, 1)
        form.addRow("Stock Color:", color_row)

        transp_row = QtWidgets.QHBoxLayout()
        self.transp_slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.transp_slider.setRange(0, 90)
        self.transp_slider.setValue(self.stock_transparency)
        self.transp_slider.setToolTip("Adjust stock transparency live (0% = opaque, 90% = ghosted).")
        self.transp_lbl = QtWidgets.QLabel(f"{self.stock_transparency}%")
        self.transp_lbl.setMinimumWidth(34)
        transp_row.addWidget(self.transp_slider, 1)
        transp_row.addWidget(self.transp_lbl)
        form.addRow("Stock Transparency:", transp_row)

        layout.addLayout(form)

        self.ball_override_cb = QtWidgets.QCheckBox("Use Ball-Nose Cutter Shape (for .nc files)")
        self.ball_override_cb.setChecked(False)
        layout.addWidget(self.ball_override_cb)

        # --- Camera & Safety Toggles ---
        cam_row = QtWidgets.QHBoxLayout()
        cam_row.addWidget(QtWidgets.QLabel("Camera:"))
        self.cam_mode_cb = QtWidgets.QComboBox()
        for key, label in _CAMERA_MODES:
            self.cam_mode_cb.addItem(label, key)
        self.cam_mode_cb.setCurrentIndex(0)
        self.cam_mode_cb.setToolTip(
            "Machine View modes keep the spindle strictly vertical on screen at a clean viewing angle.\n"
            "Follow Cutter Tip keeps the active cutting point centered in the viewport.\n"
            "Use Free Camera to orbit manually around a stationary part."
        )
        cam_row.addWidget(self.cam_mode_cb, 1)
        self.btn_capture_cam = QtWidgets.QPushButton("Set Current View")
        self.btn_capture_cam.setToolTip("Lock the current viewport angle as the custom spindle-locked view.")
        cam_row.addWidget(self.btn_capture_cam)
        layout.addLayout(cam_row)

        self.pause_crash_cb = QtWidgets.QCheckBox("Pause on Rapid Crash")
        self.pause_crash_cb.setChecked(True)
        layout.addWidget(self.pause_crash_cb)

        self.keep_mesh_cb = QtWidgets.QCheckBox("Keep Carved Stock After Closing")
        self.keep_mesh_cb.setChecked(False)
        layout.addWidget(self.keep_mesh_cb)

        # --- Per-Operation Navigation & Isolation ---
        op_row = QtWidgets.QHBoxLayout()
        op_row.addWidget(QtWidgets.QLabel("Operation:"))
        self.op_combo = QtWidgets.QComboBox()
        self.op_combo.addItem("(All Operations)", None)
        self.op_combo.setToolTip("Select an operation to jump to its start/end or isolate it against fresh stock.")
        self.btn_op_start = QtWidgets.QPushButton("Jump Start")
        self.btn_op_start.setToolTip("Fast-carve all prior ops and pause at the start of the selected operation.")
        self.btn_op_end = QtWidgets.QPushButton("Run Op")
        self.btn_op_end.setToolTip("Fast-carve through the end of the selected operation.")
        self.isolate_op_cb = QtWidgets.QCheckBox("Isolate")
        self.isolate_op_cb.setToolTip("Simulate only the selected operation against fresh uncut stock.")
        op_row.addWidget(self.op_combo, 1)
        op_row.addWidget(self.btn_op_start)
        op_row.addWidget(self.btn_op_end)
        op_row.addWidget(self.isolate_op_cb)
        layout.addLayout(op_row)

        # --- Playback Controls ---
        pb_row = QtWidgets.QHBoxLayout()
        self.btn_play = QtWidgets.QPushButton("Play")
        self.btn_step = QtWidgets.QPushButton("Step")
        self.btn_reset = QtWidgets.QPushButton("Reset")
        self.btn_fast_end = QtWidgets.QPushButton("Run to End")
        pb_row.addWidget(self.btn_play)
        pb_row.addWidget(self.btn_step)
        pb_row.addWidget(self.btn_reset)
        pb_row.addWidget(self.btn_fast_end)
        layout.addLayout(pb_row)

        # --- Speed Slider ---
        spd_row = QtWidgets.QHBoxLayout()
        spd_row.addWidget(QtWidgets.QLabel("Speed:"))
        self.speed_slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.speed_slider.setRange(1, 50)
        self.speed_slider.setValue(6)
        self.speed_lbl = QtWidgets.QLabel("6x")
        spd_row.addWidget(self.speed_slider, 1)
        spd_row.addWidget(self.speed_lbl)
        layout.addLayout(spd_row)

        # --- Timeline Scrubber ---
        self.timeline = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.timeline.setRange(0, 0)
        layout.addWidget(self.timeline)

        # --- Live DRO & Crash Readout ---
        self.dro_label = QtWidgets.QLabel("Ready.")
        self.dro_label.setStyleSheet(
            "QLabel { font-family: monospace; background: #0f172a; color: #e2e8f0; "
            "padding: 8px; border-radius: 4px; }"
        )
        layout.addWidget(self.dro_label)

        self.status_label = QtWidgets.QLabel("G0 Crashes: 0")
        self.status_label.setStyleSheet("QLabel { font-weight: bold; color: #16a34a; }")
        layout.addWidget(self.status_label)

        # --- CAD Gouge & Stock-Left Inspection (SDF) ---
        insp_row = QtWidgets.QHBoxLayout()
        insp_row.addWidget(QtWidgets.QLabel("Inspect Tol:"))
        self.inspect_tol_spin = QtWidgets.QDoubleSpinBox()
        self.inspect_tol_spin.setRange(0.02, 2.00)
        self.inspect_tol_spin.setDecimals(2)
        self.inspect_tol_spin.setSingleStep(0.05)
        self.inspect_tol_spin.setValue(0.10)
        self.inspect_tol_spin.setSuffix(" mm")
        self.inspect_tol_spin.setToolTip(
            "Tolerance band (+/- mm) for Green (On-Spec) vs. Red (Gouge) and Blue (Stock Left)."
        )
        self.btn_inspect = QtWidgets.QPushButton("Inspect Gouge / Stock")
        self.btn_inspect.setToolTip(
            "Compare the carved SDF against Job.Model: Red = Gouge, Green = On-Spec, Blue = Stock Left."
        )
        self.btn_clear_inspect = QtWidgets.QPushButton("Clear")
        self.btn_clear_inspect.setVisible(False)
        insp_row.addWidget(self.inspect_tol_spin)
        insp_row.addWidget(self.btn_inspect, 1)
        insp_row.addWidget(self.btn_clear_inspect)
        layout.addLayout(insp_row)

        self.inspect_label = QtWidgets.QLabel("")
        self.inspect_label.setWordWrap(True)
        self.inspect_label.setVisible(False)
        self.inspect_label.setStyleSheet(
            "QLabel { font-family: monospace; background: #0f172a; color: #e2e8f0; "
            "border: 1px solid #334155; padding: 7px; border-radius: 4px; }"
        )
        layout.addWidget(self.inspect_label)

        # --- Close Button ---
        close_btn = QtWidgets.QPushButton("Close Simulator")
        layout.addWidget(close_btn)

        # Signals
        self.btn_job.clicked.connect(self._load_from_job)
        self.btn_nc.clicked.connect(self._load_from_nc)
        self.btn_play.clicked.connect(self._toggle_play)
        self.btn_step.clicked.connect(self._step_once)
        self.btn_reset.clicked.connect(self._reset_sim)
        self.btn_fast_end.clicked.connect(self._run_to_end)
        self.op_combo.currentIndexChanged.connect(self._on_op_selection_changed)
        self.btn_op_start.clicked.connect(self._jump_to_op_start)
        self.btn_op_end.clicked.connect(self._run_to_op_end)
        self.isolate_op_cb.toggled.connect(self._on_isolate_toggled)
        self.btn_capture_cam.clicked.connect(self._capture_trunnion_camera)
        self.cam_mode_cb.currentIndexChanged.connect(self._on_cam_mode_changed)
        self.speed_slider.valueChanged.connect(lambda v: self.speed_lbl.setText(f"{v}x"))
        self.res_combo.currentIndexChanged.connect(self._rebuild_sim_from_current_source)
        self.pivot_spin.valueChanged.connect(self._rebuild_sim_from_current_source)
        self.nc_dia_spin.valueChanged.connect(self._on_nc_dia_changed)
        self.flute_spin.valueChanged.connect(self._on_flute_changed)
        self.ball_override_cb.toggled.connect(self._rebuild_sim_from_current_source)
        self.btn_stock_color.clicked.connect(self._pick_stock_color)
        self.color_preset_cb.currentIndexChanged.connect(self._on_color_preset_changed)
        self.transp_slider.valueChanged.connect(self._on_transparency_changed)
        self.btn_inspect.clicked.connect(self._run_gouge_inspection)
        self.btn_clear_inspect.clicked.connect(self._clear_gouge_inspection)
        self.inspect_tol_spin.valueChanged.connect(self._on_inspect_tol_changed)
        self.timeline.sliderMoved.connect(self._scrub_to)
        close_btn.clicked.connect(self.close)
        self.btn_capture_cam.setVisible(False)
        self._update_color_swatch()

    def _sync_source_widgets(self):
        is_nc = bool(self.nc_filepath)
        self.nc_dia_spin.setVisible(is_nc)
        lbl = self.settings_form.labelForField(self.nc_dia_spin)
        if lbl is not None:
            lbl.setVisible(is_nc)
        self.ball_override_cb.setVisible(is_nc)

    def _update_color_swatch(self):
        r, g, b = [int(round(c * 255.0)) for c in self.stock_color]
        self.btn_stock_color.setStyleSheet(
            f"QPushButton {{ background-color: rgb({r}, {g}, {b}); "
            f"border: 1px solid #64748b; border-radius: 3px; min-height: 20px; }}"
        )

    def _apply_stock_appearance(self):
        self._update_color_swatch()
        self.coin_renderer.set_appearance(
            color=self.stock_color, transparency=self.stock_transparency / 100.0
        )
        if App.GuiUp and self.mesh_obj is not None and getattr(self.mesh_obj, "ViewObject", None):
            try:
                self.mesh_obj.ViewObject.ShapeColor = self.stock_color
                self.mesh_obj.ViewObject.Transparency = int(self.stock_transparency)
            except Exception:
                pass

    def _on_color_preset_changed(self):
        rgb = self.color_preset_cb.currentData()
        if rgb is None:
            self._pick_stock_color()
            return
        self.stock_color = tuple(float(c) for c in rgb)
        self._apply_stock_appearance()

    def _pick_stock_color(self):
        r, g, b = [int(round(c * 255.0)) for c in self.stock_color]
        init_col = QtGui.QColor(r, g, b)
        chosen = QtWidgets.QColorDialog.getColor(init_col, self, "Select Simulated Stock Color")
        if chosen.isValid():
            self.stock_color = (
                chosen.red() / 255.0,
                chosen.green() / 255.0,
                chosen.blue() / 255.0,
            )
            self.color_preset_cb.blockSignals(True)
            self.color_preset_cb.setCurrentIndex(self.color_preset_cb.count() - 1)
            self.color_preset_cb.blockSignals(False)
            self._apply_stock_appearance()

    def _on_transparency_changed(self, val):
        self.stock_transparency = int(val)
        self.transp_lbl.setText(f"{self.stock_transparency}%")
        self._apply_stock_appearance()

    def _selected_res(self):
        idx = self.res_combo.currentIndex()
        vals = (0.75, 0.50, 0.35, 0.25, 0.20)
        return vals[idx] if 0 <= idx < len(vals) else 0.20

    def _save_original_camera(self):
        try:
            view = Gui.ActiveDocument.ActiveView
            cam = view.getCameraNode()
            p = cam.position.getValue().getValue()
            q = cam.orientation.getValue().getValue()
            self.orig_cam_pos = App.Vector(p[0], p[1], p[2])
            self.orig_cam_ori = App.Rotation(q[0], q[1], q[2], q[3])
            if hasattr(cam, "focalDistance"):
                try:
                    self.orig_cam_focal = float(cam.focalDistance.getValue())
                except Exception:
                    self.orig_cam_focal = None
            if hasattr(cam, "height"):
                try:
                    self.orig_cam_height = float(cam.height.getValue())
                except Exception:
                    self.orig_cam_height = None
            self.trunnion_base_pos = App.Vector(p[0], p[1], p[2])
            self.trunnion_base_ori = App.Rotation(q[0], q[1], q[2], q[3])
        except Exception:
            pass

    def _on_cam_mode_changed(self):
        mode = self.cam_mode_cb.currentData() or "iso_fr"
        self.btn_capture_cam.setVisible(mode == "custom_lock")
        if mode == "free":
            self._restore_original_camera()
            return
        if mode == "custom_lock":
            self._capture_trunnion_camera()
        elif self.frames:
            idx = min(max(0, self.frame_idx), len(self.frames) - 1)
            f = self.frames[idx]
            self._update_trunnion_camera(
                f[4], f[5], f[6], p_tip=(f[7], f[8], f[9]), v_axis=(f[10], f[11], f[12])
            )

    def _capture_trunnion_camera(self):
        """Capture current viewport angle relative to (cur_a, cur_b, cur_c) around (0,0,0)."""
        try:
            view = Gui.ActiveDocument.ActiveView
            cam = view.getCameraNode()
            p = cam.position.getValue().getValue()
            q = cam.orientation.getValue().getValue()
            cur_pos = App.Vector(p[0], p[1], p[2])
            cur_ori = App.Rotation(q[0], q[1], q[2], q[3])

            r_inv = App.Rotation(App.Vector(0, 0, 1), -self.cur_c).multiply(
                App.Rotation(App.Vector(0, 1, 0), -self.cur_b)
            ).multiply(App.Rotation(App.Vector(1, 0, 0), -self.cur_a))
            r_fwd = r_inv.inverted()
            self.trunnion_base_pos = r_fwd.multVec(cur_pos)
            self.trunnion_base_ori = r_fwd.multiply(cur_ori)
            App.Console.PrintMessage("[My5AxisCAM] Captured custom spindle-locked camera angle.\n")
        except Exception:
            pass

    def _update_trunnion_camera(self, a_deg, b_deg, c_deg, p_tip=None, v_axis=None):
        """Position Coin3D camera with spindle strictly vertical on screen (preserving user zoom)."""
        mode = self.cam_mode_cb.currentData() or "iso_fr"
        if mode == "free":
            return
        try:
            view = Gui.ActiveDocument.ActiveView
            cam = view.getCameraNode()
            r_inv = App.Rotation(App.Vector(0, 0, 1), -c_deg).multiply(
                App.Rotation(App.Vector(0, 1, 0), -b_deg)
            ).multiply(App.Rotation(App.Vector(1, 0, 0), -a_deg))

            if mode == "custom_lock":
                if self.trunnion_base_pos is None or self.trunnion_base_ori is None:
                    return
                new_pos = r_inv.multVec(self.trunnion_base_pos)
                new_ori = r_inv.multiply(self.trunnion_base_ori)
                cam.orientation.setValue(*new_ori.Q)
                cam.position.setValue(new_pos.x, new_pos.y, new_pos.z)
                return

            # Deterministic machine-frame viewing direction (azimuth from -Y, elevation above XY)
            presets = {
                "iso_fr": (38.0, 28.0),
                "iso_fl": (-38.0, 28.0),
                "side_front": (16.0, 16.0),
                "follow_tip": (35.0, 30.0),
            }
            az_deg, el_deg = presets.get(mode, (38.0, 28.0))
            az = math.radians(az_deg)
            el = math.radians(el_deg)

            # Machine-space unit vector from target -> camera (spindle is +Z_machine)
            dir_mach = App.Vector(
                math.sin(az) * math.cos(el),
                -math.cos(az) * math.cos(el),
                math.sin(el),
            )
            dir_part = r_inv.multVec(dir_mach)
            dir_part.normalize()

            if v_axis is not None:
                up_part = App.Vector(v_axis[0], v_axis[1], v_axis[2])
            else:
                up_part = r_inv.multVec(App.Vector(0.0, 0.0, 1.0))
            if up_part.Length < 1e-6:
                up_part = App.Vector(0.0, 0.0, 1.0)
            else:
                up_part.normalize()

            if mode == "follow_tip" and p_tip is not None:
                flute_off = min(max(self.flute_spin.value() * 0.25, 3.0), 12.0)
                target = App.Vector(p_tip[0], p_tip[1], p_tip[2]) + (up_part * flute_off)
            else:
                target = App.Vector(self.stock_center)

            # Preserve user's scroll-wheel zoom distance (only enforce safe minimum)
            default_dist = max(120.0, self.stock_diag * 2.2)
            try:
                cur_focal = float(cam.focalDistance.getValue())
                dist = cur_focal if (25.0 <= cur_focal <= 5000.0) else default_dist
            except Exception:
                dist = default_dist

            new_pos = target + (dir_part * dist)
            new_ori = _make_lookat_rotation(new_pos, target, up_part)
            cam.orientation.setValue(*new_ori.Q)
            cam.position.setValue(new_pos.x, new_pos.y, new_pos.z)
            try:
                cam.focalDistance.setValue(dist)
            except Exception:
                pass
        except Exception:
            pass

    def _restore_original_camera(self):
        if self.orig_cam_pos is None or self.orig_cam_ori is None:
            return
        try:
            view = Gui.ActiveDocument.ActiveView
            cam = view.getCameraNode()
            cam.orientation.setValue(*self.orig_cam_ori.Q)
            cam.position.setValue(self.orig_cam_pos.x, self.orig_cam_pos.y, self.orig_cam_pos.z)
            if self.orig_cam_focal is not None and hasattr(cam, "focalDistance"):
                try:
                    cam.focalDistance.setValue(self.orig_cam_focal)
                except Exception:
                    pass
            if self.orig_cam_height is not None and hasattr(cam, "height"):
                try:
                    cam.height.setValue(self.orig_cam_height)
                except Exception:
                    pass
        except Exception:
            pass

    def _ensure_scene_objects(self, init_tool_rad=2.5, init_is_ball=False):
        if not self.doc:
            return
        self.use_coin_live = bool(App.GuiUp and coin is not None and self.coin_renderer.attach())

        if self.use_coin_live:
            # Remove any legacy Mesh::Feature so we don't render two overlapping stock meshes
            if self.mesh_obj is not None and self.doc.getObject(self.mesh_obj.Name) is not None:
                try:
                    self.doc.removeObject(self.mesh_obj.Name)
                except Exception:
                    pass
                self.mesh_obj = None
        else:
            self.coin_renderer.detach()
            if self.mesh_obj is None or self.doc.getObject(self.mesh_obj.Name) is None:
                self.mesh_obj = self.doc.addObject("Mesh::Feature", "Sim5Axis_Stock")
                self.mesh_obj.Label = "Sim5Axis_Stock"
                if App.GuiUp and self.mesh_obj.ViewObject:
                    self.mesh_obj.ViewObject.ShapeColor = self.stock_color
                    self.mesh_obj.ViewObject.Transparency = int(self.stock_transparency)
            if App.GuiUp and self.mesh_obj and self.mesh_obj.ViewObject:
                self.mesh_obj.ViewObject.DisplayMode = "Shaded"

        if self.cutter_obj is None or self.doc.getObject(self.cutter_obj.Name) is None:
            self.cutter_obj = self.doc.addObject("Part::Feature", "Sim5Axis_Cutter")
            self.cutter_obj.Label = "Sim5Axis_Cutter"
            if App.GuiUp and self.cutter_obj.ViewObject:
                self.cutter_obj.ViewObject.ShapeColor = (0.95, 0.65, 0.10)
                self.cutter_obj.ViewObject.Transparency = 0

        self._update_cutter_geometry(init_tool_rad, init_is_ball)

    def _on_nc_dia_changed(self):
        if self.nc_filepath:
            self._rebuild_sim_from_current_source()

    def _on_flute_changed(self):
        if self.cur_cutter_sig is not None:
            self._update_cutter_geometry(self.cur_cutter_sig[0], is_ball=self.cur_cutter_sig[2])

    def _update_cutter_geometry(self, tool_rad, is_ball=False):
        if self.cutter_obj is None:
            return
        flute_len = float(self.flute_spin.value())
        sig = (round(float(tool_rad), 3), round(flute_len, 3), bool(is_ball))
        if self.cur_cutter_sig != sig:
            self.cutter_obj.Shape = _make_cutter_shape(
                tool_rad=tool_rad, flute_len=flute_len, is_ball=bool(is_ball)
            )
            self.cur_cutter_sig = sig

    def _set_cutter_color(self, is_rapid, is_crash):
        if not (App.GuiUp and self.cutter_obj and self.cutter_obj.ViewObject):
            return
        if is_crash:
            self.cutter_obj.ViewObject.ShapeColor = (1.0, 0.1, 0.1)
        elif is_rapid:
            self.cutter_obj.ViewObject.ShapeColor = (0.2, 0.75, 1.0)
        else:
            self.cutter_obj.ViewObject.ShapeColor = (0.95, 0.65, 0.10)

    def _update_cutter_placement(self, px, py, pz, a_deg, b_deg, c_deg):
        if self.cutter_obj is None:
            return
        rot = App.Rotation(App.Vector(0, 0, 1), -c_deg).multiply(
            App.Rotation(App.Vector(0, 1, 0), -b_deg)
        ).multiply(App.Rotation(App.Vector(1, 0, 0), -a_deg))
        self.cutter_obj.Placement = App.Placement(App.Vector(px, py, pz), rot)

    def _refresh_mesh(self, force=False):
        if self.voxel is None:
            return
        if not force and not self.voxel.dirty:
            return
        if self.use_coin_live and hasattr(self.voxel, "pop_dirty_chunk_meshes"):
            updates = self.voxel.pop_dirty_chunk_meshes()
            self.coin_renderer.update_chunks(updates)
            self.last_mesh_refresh = time.perf_counter()
            return
        if self.mesh_obj is None:
            return
        tris = self.voxel.extract_exposed_tris()
        if tris.size == 0:
            self.mesh_obj.Mesh = Mesh.Mesh()
        else:
            self.mesh_obj.Mesh = Mesh.Mesh(tris.tolist())
        self.voxel.dirty = False
        self.last_mesh_refresh = time.perf_counter()

    def _load_from_job(self):
        self._stop_play()
        self.nc_filepath = None
        self.doc = App.ActiveDocument
        self.job = cam_common.find_active_job(self.doc)
        self._sync_source_widgets()
        if not self.job:
            self.src_label.setText("<b>Source:</b> No active CAM Job (load a .nc file)")
            self.moves = []
            self.frames = []
            return
        self.src_label.setText(f"<b>Source:</b> CAM Job ({self.job.Label})")
        job_piv, piv_mismatch = _detect_job_pivot_length(self.job)
        if abs(job_piv - self.pivot_spin.value()) > 1e-4:
            self.pivot_spin.blockSignals(True)
            self.pivot_spin.setValue(job_piv)
            self.pivot_spin.blockSignals(False)
            App.Console.PrintMessage(
                f"[My5AxisCAM Sim] Auto-synced PivotLength = {job_piv:.3f} mm from active Job operations.\n"
            )
        if piv_mismatch:
            App.Console.PrintWarning(
                "[My5AxisCAM Sim] Active operations in this Job have differing PivotLength values — "
                "verify PivotLength matches across all operations!\n"
            )
        self._rebuild_sim_from_current_source()

    def _load_from_nc(self):
        self._stop_play()
        fpath, _ = QtWidgets.QFileDialog.getOpenFileName(
            self,
            "Open Posted 5-Axis G-Code (.nc)",
            "",
            "G-Code Files (*.nc *.gcode *.ngc *.tap *.txt);;All Files (*)",
        )
        if not fpath:
            return
        self.nc_filepath = fpath
        self.src_label.setText(f"<b>Source:</b> {os.path.basename(fpath)}")
        self._sync_source_widgets()
        self._rebuild_sim_from_current_source()

    def _rebuild_sim_from_current_source(self):
        self._stop_play()
        self._clear_gouge_inspection()
        self._cached_model_tris = None
        res = self._selected_res()
        step_mm = max(res * 0.90, 0.18)

        force_ball = self.ball_override_cb.isChecked()
        if self.nc_filepath:
            self.all_moves = parse_nc_file(
                self.nc_filepath,
                default_tool_rad=self.nc_dia_spin.value() / 2.0,
                default_is_ball=force_ball,
                step_mm=step_mm,
            )
        elif self.job:
            self.all_moves = extract_job_moves(self.job, step_mm=step_mm, force_ball=force_ball)
        else:
            self.all_moves = []

        # Populate operation selector preserving current choice if still present
        prev_op_sel = self.op_combo.currentData() if hasattr(self, "op_combo") else None
        unique_ops = []
        seen_ops = set()
        for m in self.all_moves:
            lbl = m["op_label"]
            if lbl not in seen_ops:
                seen_ops.add(lbl)
                unique_ops.append(lbl)

        self.op_combo.blockSignals(True)
        self.op_combo.clear()
        self.op_combo.addItem("(All Operations)", None)
        sel_idx = 0
        for idx_o, lbl in enumerate(unique_ops, start=1):
            self.op_combo.addItem(lbl, lbl)
            if prev_op_sel == lbl:
                sel_idx = idx_o
        self.op_combo.setCurrentIndex(sel_idx)
        self.op_combo.blockSignals(False)

        sel_op = self.op_combo.currentData()
        if self.isolate_op_cb.isChecked() and sel_op is not None:
            self.moves = [m for m in self.all_moves if m["op_label"] == sel_op]
        else:
            self.moves = list(self.all_moves)

        self.frames = build_sim_frames(
            self.moves,
            pivot_len=self.pivot_spin.value(),
            step_mm=step_mm,
            step_deg=2.5,
        )
        self.op_ranges = build_op_frame_ranges(self.frames)
        self._sync_op_buttons()

        bounds = _get_stock_bounds(self.job, self.frames)
        self.stock_center = App.Vector(
            0.5 * (bounds[0] + bounds[1]),
            0.5 * (bounds[2] + bounds[3]),
            0.5 * (bounds[4] + bounds[5]),
        )
        self.stock_diag = max(
            20.0,
            math.sqrt(
                (bounds[1] - bounds[0]) ** 2
                + (bounds[3] - bounds[2]) ** 2
                + (bounds[5] - bounds[4]) ** 2
            ),
        )
        stock_cyl = cam_common.get_stock_cylinder_info(self.job)
        self.voxel = SDFSurfaceNetStock(*bounds, res=res, cyl_info=stock_cyl)
        if stock_cyl is not None:
            App.Console.PrintMessage(
                f"[My5AxisCAM Sim] Detected cylindrical Job.Stock "
                f"(R={stock_cyl['radius']:.2f} mm, H={2.0 * stock_cyl['half_len']:.2f} mm).\n"
            )
        if self.voxel.res > res + 1e-4:
            App.Console.PrintMessage(
                f"[My5AxisCAM Sim] Stock auto-scaled grid to {self.voxel.res:.3f} mm "
                f"(requested {res:.2f} mm, {SDFSurfaceNetStock.MAX_NODES:,} node cap).\n"
            )
        init_rad = self.frames[0][13] if self.frames else (self.nc_dia_spin.value() / 2.0)
        init_ball = self.frames[0][16] if self.frames else force_ball
        self._ensure_scene_objects(init_rad, init_ball)

        self.timeline.setRange(0, max(0, len(self.frames) - 1))
        self._reset_sim()

    def _reset_sim(self):
        self._stop_play()
        self._clear_gouge_inspection()
        self.frame_idx = 0
        self.carved_count = 0
        self.crash_count = 0
        self.last_crash_line = None
        self.cur_a = 0.0
        self.cur_b = 0.0
        self.cur_c = 0.0
        if self.use_coin_live:
            self.coin_renderer.clear_chunks()
        if self.voxel is not None:
            self.voxel.reset()
            self._refresh_mesh(force=True)
        self.timeline.setValue(0)
        self.status_label.setText("G0 Crashes: 0")
        self.status_label.setStyleSheet("QLabel { font-weight: bold; color: #16a34a; }")
        if self.frames:
            self._display_frame(0, apply_voxel=False)
        else:
            self.dro_label.setText("No toolpath frames loaded.")

    def _toggle_play(self):
        if self.is_playing:
            self._stop_play()
        else:
            if not self.frames:
                return
            if self.frame_idx >= len(self.frames) - 1:
                self._reset_sim()
            if (self.cam_mode_cb.currentData() or "iso_fr") == "custom_lock":
                self._capture_trunnion_camera()
            self._clear_gouge_inspection()
            self.is_playing = True
            self.btn_play.setText("Pause")
            self.timer.start(30)

    def _stop_play(self):
        self.is_playing = False
        self.timer.stop()
        self.btn_play.setText("Play")

    def _display_frame(self, idx, apply_voxel=True):
        f = self.frames[idx]
        is_rapid, mx, my, mz, a, b, c, px, py, pz, vx, vy, vz, tool_rad, op_label, line_no, is_ball = f
        self.cur_a = a
        self.cur_b = b
        self.cur_c = c

        self._update_cutter_geometry(tool_rad, is_ball=is_ball)
        self._update_cutter_placement(px, py, pz, a, b, c)
        self._update_trunnion_camera(a, b, c, p_tip=(px, py, pz), v_axis=(vx, vy, vz))

        crashed = False
        is_new_crash = False
        if apply_voxel and self.voxel is not None:
            if idx + 1 > self.carved_count:
                self.carved_count = idx + 1
            hit = self.voxel.apply_cutter(
                (px, py, pz),
                (vx, vy, vz),
                tool_rad,
                self.flute_spin.value(),
                is_rapid=is_rapid,
                is_ball=is_ball,
                g0_tip_margin=0.15,
            )
            if is_rapid and hit:
                crashed = True
                if self.last_crash_line != (op_label, line_no):
                    is_new_crash = True
                    self.crash_count += 1
                    self.last_crash_line = (op_label, line_no)
                    if abs(b) > 1e-4 and abs(a) < 1e-4 and abs(c) < 1e-4:
                        rot_log = f"B{b:.1f}"
                    elif abs(c) < 1e-4 and abs(b) < 1e-4 and abs(a) > 1e-4:
                        rot_log = f"A{a:.1f}"
                    else:
                        rot_log = f"A{a:.1f} C{c:.1f}"
                    App.Console.PrintError(
                        f"[My5AxisCAM Sim] G0 RAPID CRASH #{self.crash_count} in '{op_label}' "
                        f"(cmd #{line_no}): X{mx:.2f} Y{my:.2f} Z{mz:.2f} {rot_log}\n"
                    )
                pause_hint = " — Paused (click Play to continue)" if (is_new_crash and self.pause_crash_cb.isChecked()) else ""
                self.status_label.setText(
                    f"G0 CRASHES: {self.crash_count} ({op_label} #{line_no}){pause_hint}"
                )
                self.status_label.setStyleSheet("QLabel { font-weight: bold; color: #dc2626; }")

        self._set_cutter_color(is_rapid, crashed)
        mode_str = "G0 RAPID" if is_rapid else ("G1 BALL " if is_ball else "G1 FLAT ")
        if abs(b) > 1e-4 and abs(a) < 1e-4 and abs(c) < 1e-4:
            rot_str = f"B:{b:6.2f}"
        elif abs(c) < 1e-4 and abs(b) < 1e-4 and abs(a) > 1e-4:
            rot_str = f"A:{a:6.2f}"
        else:
            rot_str = f"A:{a:6.2f}  C:{c:7.2f}"
        self.dro_label.setText(
            f"{mode_str} | Op: {op_label} (#{line_no}) | Frame {idx + 1}/{len(self.frames)}\n"
            f"X:{mx:8.3f}  Y:{my:8.3f}  Z:{mz:8.3f}  {rot_str}"
        )
        return is_new_crash

    def _on_tick(self):
        if not self.frames:
            self._stop_play()
            return

        steps_per_tick = max(1, self.speed_slider.value())
        crashed = False
        for _ in range(steps_per_tick):
            if self.frame_idx >= len(self.frames):
                self._stop_play()
                self._refresh_mesh(force=True)
                return
            crashed = self._display_frame(self.frame_idx, apply_voxel=True)
            self.frame_idx += 1
            if crashed and self.pause_crash_cb.isChecked():
                self._stop_play()
                self._refresh_mesh(force=True)
                self.timeline.setValue(max(0, self.frame_idx - 1))
                return

        self.timeline.setValue(min(self.frame_idx, len(self.frames) - 1))
        if (time.perf_counter() - self.last_mesh_refresh) >= 0.16:
            self._refresh_mesh(force=False)

    def _step_once(self):
        self._stop_play()
        self._clear_gouge_inspection()
        if not self.frames or self.frame_idx >= len(self.frames):
            return
        self._display_frame(self.frame_idx, apply_voxel=True)
        self.frame_idx += 1
        self.timeline.setValue(min(self.frame_idx, len(self.frames) - 1))
        self._refresh_mesh(force=False)

    def _scrub_to(self, target_idx):
        self._stop_play()
        self._clear_gouge_inspection()
        if not self.frames or self.voxel is None:
            return
        target_idx = max(0, min(int(target_idx), len(self.frames) - 1))
        need_count = target_idx + 1
        if need_count < self.carved_count:
            if self.use_coin_live:
                self.coin_renderer.clear_chunks()
            self.voxel.reset()
            self.carved_count = 0
            self.crash_count = 0
            self.last_crash_line = None

        if need_count > self.carved_count:
            flute_len = self.flute_spin.value()
            for i in range(self.carved_count, need_count):
                f = self.frames[i]
                is_rapid = f[0]
                hit = self.voxel.apply_cutter(
                    (f[7], f[8], f[9]),
                    (f[10], f[11], f[12]),
                    f[13],
                    flute_len,
                    is_rapid=is_rapid,
                    is_ball=f[16],
                    g0_tip_margin=0.15,
                )
                if is_rapid and hit and self.last_crash_line != (f[14], f[15]):
                    self.crash_count += 1
                    self.last_crash_line = (f[14], f[15])
            self.carved_count = need_count
            self._refresh_mesh(force=True)

        self.frame_idx = need_count
        self._display_frame(target_idx, apply_voxel=False)
        if self.crash_count > 0:
            self.status_label.setText(f"G0 CRASHES: {self.crash_count}")
            self.status_label.setStyleSheet("QLabel { font-weight: bold; color: #dc2626; }")
        else:
            self.status_label.setText("G0 Crashes: 0")
            self.status_label.setStyleSheet("QLabel { font-weight: bold; color: #16a34a; }")

    def _sync_op_buttons(self):
        has_sel = (self.op_combo.currentData() is not None)
        self.btn_op_start.setEnabled(has_sel and bool(self.frames))
        self.btn_op_end.setEnabled(has_sel and bool(self.frames))
        self.isolate_op_cb.setEnabled(has_sel)
        if not has_sel and self.isolate_op_cb.isChecked():
            self.isolate_op_cb.blockSignals(True)
            self.isolate_op_cb.setChecked(False)
            self.isolate_op_cb.blockSignals(False)

    def _on_op_selection_changed(self):
        self._sync_op_buttons()
        if self.isolate_op_cb.isChecked():
            self._rebuild_sim_from_current_source()

    def _on_isolate_toggled(self):
        self._rebuild_sim_from_current_source()

    def _get_selected_op_range(self):
        sel_op = self.op_combo.currentData()
        if sel_op is None:
            return None
        matches = [(s, e) for lbl, s, e in self.op_ranges if lbl == sel_op]
        if not matches:
            return None
        return matches[0][0], matches[-1][1]

    def _jump_to_op_start(self):
        rng = self._get_selected_op_range()
        if rng is None or not self.frames:
            return
        start_idx, _ = rng
        if start_idx <= 0:
            self._reset_sim()
            return
        # Fast-carve all prior operations so starting stock is exact, then pause at start_idx
        self._scrub_to(start_idx - 1)
        self.frame_idx = start_idx
        self._display_frame(start_idx, apply_voxel=False)
        self.timeline.setValue(start_idx)

    def _run_to_op_end(self):
        rng = self._get_selected_op_range()
        if rng is None or not self.frames:
            return
        _, end_idx = rng
        self._scrub_to(end_idx)
        self.timeline.setValue(end_idx)

    def _run_to_end(self):
        if not self.frames:
            return
        self._scrub_to(len(self.frames) - 1)
        self.timeline.setValue(len(self.frames) - 1)

    def _clear_gouge_inspection(self):
        was_active = self.heatmap_overlay.active
        self.heatmap_overlay.detach()
        if was_active:
            self.coin_renderer.set_visible(True)
            if App.GuiUp and self.mesh_obj is not None and getattr(self.mesh_obj, "ViewObject", None):
                try:
                    self.mesh_obj.ViewObject.Visibility = True
                except Exception:
                    pass
        self.btn_clear_inspect.setVisible(False)
        self.inspect_label.setVisible(False)

    def _on_inspect_tol_changed(self):
        if self.heatmap_overlay.active:
            self._run_gouge_inspection()

    def _run_gouge_inspection(self):
        self._stop_play()
        if self.voxel is None:
            return

        if self._cached_model_tris is None or self._cached_model_tris.size == 0:
            self._cached_model_tris = _collect_job_model_triangles(
                self.job, self.doc, max_edge_mm=max(0.6, self.voxel.res * 3.0), deflection=0.05
            )

        if self._cached_model_tris is None or self._cached_model_tris.size == 0:
            self.inspect_label.setText(
                "No Job.Model solid found to compare against (ensure your CAM Job has a Model solid)."
            )
            self.inspect_label.setStyleSheet(
                "QLabel { background: #451a03; color: #fde68a; border: 1px solid #f59e0b; "
                "padding: 7px; border-radius: 4px; }"
            )
            self.inspect_label.setVisible(True)
            return

        tol = float(self.inspect_tol_spin.value())
        res = evaluate_sdf_gouge_and_stock(self.voxel, self._cached_model_tris, tol_mm=tol)
        if res is None:
            return

        shown = self.heatmap_overlay.show(res["biased_tris"], res["vertex_colors"])
        if shown:
            self.coin_renderer.set_visible(False)
            if App.GuiUp and self.mesh_obj is not None and getattr(self.mesh_obj, "ViewObject", None):
                try:
                    self.mesh_obj.ViewObject.Visibility = False
                except Exception:
                    pass
            self.btn_clear_inspect.setVisible(True)

        has_gouge = res["max_gouge_mm"] > tol
        border_col = "#dc2626" if has_gouge else "#16a34a"
        gouge_tag = "GOUGE DETECTED" if has_gouge else "NO GOUGES"
        self.inspect_label.setText(
            f"{gouge_tag} (+/-{tol:.2f} mm) | Max Gouge: {res['max_gouge_mm']:.2f} mm | "
            f"Max Stock Left: {res['max_stock_mm']:.2f} mm\n"
            f"Area: {res['pct_gouged']:.1f}% Gouged (Red) | "
            f"{res['pct_onspec']:.1f}% On-Spec (Green) | "
            f"{res['pct_stock']:.1f}% Stock Left (Blue)"
        )
        self.inspect_label.setStyleSheet(
            f"QLabel {{ font-family: monospace; background: #0f172a; color: #e2e8f0; "
            f"border: 1px solid {border_col}; padding: 7px; border-radius: 4px; }}"
        )
        self.inspect_label.setVisible(True)
        App.Console.PrintMessage(
            f"[My5AxisCAM Sim] CAD Inspection (+/-{tol:.2f} mm): "
            f"Max Gouge={res['max_gouge_mm']:.3f} mm, Max Stock Left={res['max_stock_mm']:.3f} mm "
            f"(Gouged={res['pct_gouged']:.1f}%, On-Spec={res['pct_onspec']:.1f}%, Stock={res['pct_stock']:.1f}%).\n"
        )

    def closeEvent(self, event):
        self._stop_play()
        self._restore_original_camera()
        self.heatmap_overlay.detach()
        self.coin_renderer.detach()
        if self.doc:
            if self.cutter_obj and self.doc.getObject(self.cutter_obj.Name):
                self.doc.removeObject(self.cutter_obj.Name)
            if self.keep_mesh_cb.isChecked():
                if self.use_coin_live and self.voxel is not None:
                    tris = self.voxel.extract_exposed_tris()
                    baked = self.doc.addObject("Mesh::Feature", "Sim5Axis_Stock")
                    baked.Label = "Sim5Axis_Stock"
                    baked.Mesh = Mesh.Mesh(tris.tolist()) if tris.size > 0 else Mesh.Mesh()
                    if App.GuiUp and baked.ViewObject:
                        baked.ViewObject.ShapeColor = self.stock_color
                        baked.ViewObject.Transparency = int(self.stock_transparency)
                        baked.ViewObject.DisplayMode = "Shaded"
            else:
                if self.mesh_obj and self.doc.getObject(self.mesh_obj.Name):
                    self.doc.removeObject(self.mesh_obj.Name)
            self.doc.recompute()
        super().closeEvent(event)


_sim_dialog_ref = None


def open_simulator():
    """Open the non-modal real-time 5-axis voxel simulator."""
    global _sim_dialog_ref
    if not App.ActiveDocument:
        QtWidgets.QMessageBox.warning(
            Gui.getMainWindow(),
            "Document Required",
            "Please open a document (with a CAM Job or STEP part) before launching the 5-Axis Simulator.",
        )
        return
    if _sim_dialog_ref is not None:
        try:
            _sim_dialog_ref.close()
        except Exception:
            pass
    _sim_dialog_ref = FiveAxisSimDialog()
    _sim_dialog_ref.show()
