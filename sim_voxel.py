# -*- coding: utf-8 -*-
"""My5AxisCAM Real-Time 4/5-Axis SDF + Surface Nets Simulator (Universal Kinematics, RTCP, Indexed Coin3D Stock, Coin3D Cutter, 0.10 mm Micro Resolution, Exact Hybrid CAD Gouge/Stock Heatmap, Live Color/Transparency, Ball/Flat, G0 Crash & .nc Loader)."""

import atexit
from concurrent.futures import ThreadPoolExecutor
import math
import os
import re
import time
from typing import NamedTuple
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
import kinematics
from kinematics import inverse_machine_pose

try:
    import ui_helpers
except ImportError:
    ui_helpers = None


_GUI_ERRORS = (AttributeError, RuntimeError, TypeError, ValueError)
_F32_ZERO = np.float32(0.0)
_F32_ONE = np.float32(1.0)
_F32_HALF = np.float32(0.5)
_F32_TWO = np.float32(2.0)


class SimFrame(NamedTuple):
    """Interpolated simulator frame storing machine coords, part-space tip/axis, and op metadata."""

    is_rapid: bool
    mx: float
    my: float
    mz: float
    a: float
    b: float
    c: float
    px: float
    py: float
    pz: float
    vx: float
    vy: float
    vz: float
    tool_rad: float
    op_label: str
    line_no: int
    is_ball: bool
    machine_mode: str
    rtcp: bool


def _detect_is_ball_tool(tc, op_name=""):
    _, is_ball, _ = cam_common.inspect_tool_controller(tc, default_rad=2.5)
    if is_ball:
        return True
    return "surface" in str(op_name).lower()


def _normalize_axis(v_axis):
    """Return unit (vx, vy, vz) float tuple, falling back to +Z for degenerate vectors."""
    vx, vy, vz = float(v_axis[0]), float(v_axis[1]), float(v_axis[2])
    v_len = math.sqrt(vx * vx + vy * vy + vz * vz)
    if v_len < 1e-9:
        return 0.0, 0.0, 1.0
    if abs(v_len - 1.0) > 1e-5:
        inv_vl = 1.0 / v_len
        return vx * inv_vl, vy * inv_vl, vz * inv_vl
    return vx, vy, vz


def _cyl_sdf_from_ra(d_r, d_a):
    """Compute exact Euclidean cylinder SDF from radial (d_r) and axial (d_a) signed distances."""
    or_ = np.maximum(d_r, _F32_ZERO)
    oa_ = np.maximum(d_a, _F32_ZERO)
    or_ *= or_
    oa_ *= oa_
    or_ += oa_
    np.sqrt(or_, out=or_)
    or_ += np.minimum(np.maximum(d_r, d_a), _F32_ZERO)
    return or_


def _cutter_penetration_from_tr(r2, t_u, f_r, f_h, use_ball, t_min=0.0):
    """Exact analytical penetration depth (> 0 inside cutter) from radial^2 and axial coordinate."""
    f_t_min = np.float32(t_min)
    if use_ball:
        t_b = f_t_min + f_r
        return np.where(
            t_u < t_b,
            f_r - np.sqrt(r2 + (t_u - t_b) ** 2),
            np.minimum(f_r - np.sqrt(r2), f_h - t_u),
        )
    return np.minimum(f_r - np.sqrt(r2), np.minimum(t_u - f_t_min, f_h - t_u))


def _find_collinear_run(
    frames,
    start_idx,
    end_lim,
    line_tol_mm=0.015,
    max_step_mm=1.25,
    include_rot_mid=False,
):
    """Group contiguous collinear constant-axis G1 frames starting at start_idx.

    Returns (sx, sy, sz, ex, ey, ez, vx, vy, vz, end_idx, prev_rot_mid).
    """
    f = frames[start_idx]
    vx, vy, vz = _normalize_axis((f.vx, f.vy, f.vz))
    tool_rad = f.tool_rad
    op_label = f.op_label
    is_ball = bool(f.is_ball)
    max_step2 = max_step_mm * max_step_mm
    tol2 = line_tol_mm * line_tol_mm

    # Continuous tip start from previous frame when same op, contiguous, and matching tool axis
    prev_rot_mid = None
    sx, sy, sz = float(f.px), float(f.py), float(f.pz)
    if start_idx > 0:
        fp = frames[start_idx - 1]
        dd_p = (sx - float(fp.px)) ** 2 + (sy - float(fp.py)) ** 2 + (sz - float(fp.pz)) ** 2
        if fp.op_label == op_label and dd_p <= max_step2:
            if (fp.vx * vx + fp.vy * vy + fp.vz * vz) >= 0.999999:
                sx, sy, sz = float(fp.px), float(fp.py), float(fp.pz)
            elif (
                include_rot_mid
                and (not fp.is_rapid)
                and fp.tool_rad == tool_rad
                and bool(fp.is_ball) == is_ball
                and dd_p > (0.20 * 0.20)
            ):
                mvx, mvy, mvz = _normalize_axis((fp.vx + vx, fp.vy + vy, fp.vz + vz))
                prev_rot_mid = (
                    0.5 * (float(fp.px) + sx),
                    0.5 * (float(fp.py) + sy),
                    0.5 * (float(fp.pz) + sz),
                    mvx,
                    mvy,
                    mvz,
                )

    ex, ey, ez = float(f.px), float(f.py), float(f.pz)
    dx0, dy0, dz0 = ex - sx, ey - sy, ez - sz
    len0 = math.sqrt(dx0 * dx0 + dy0 * dy0 + dz0 * dz0)
    if len0 > 1e-6:
        inv_l0 = 1.0 / len0
        dir_x, dir_y, dir_z = dx0 * inv_l0, dy0 * inv_l0, dz0 * inv_l0
        has_dir = True
    else:
        dir_x = dir_y = dir_z = 0.0
        has_dir = False

    j = start_idx
    while j < end_lim:
        fn = frames[j + 1]
        if fn.is_rapid or fn.tool_rad != tool_rad or bool(fn.is_ball) != is_ball or fn.op_label != op_label:
            break
        # Require constant tool axis (< ~0.08 deg) so simultaneous 5-axis tilting uses exact per-frame poses
        if (fn.vx * vx + fn.vy * vy + fn.vz * vz) < 0.999999:
            break
        nx_p, ny_p, nz_p = float(fn.px), float(fn.py), float(fn.pz)
        step_dx, step_dy, step_dz = nx_p - ex, ny_p - ey, nz_p - ez
        step_l = math.sqrt(step_dx * step_dx + step_dy * step_dy + step_dz * step_dz)
        if step_l > max_step_mm:
            break
        if step_l <= 1e-6:
            j += 1
            continue
        if not has_dir:
            inv_sl = 1.0 / step_l
            dir_x, dir_y, dir_z = step_dx * inv_sl, step_dy * inv_sl, step_dz * inv_sl
            has_dir = True
            ex, ey, ez = nx_p, ny_p, nz_p
            j += 1
            continue
        if (step_dx * dir_x + step_dy * dir_y + step_dz * dir_z) < 0.0:
            break
        rx, ry, rz = nx_p - sx, ny_p - sy, nz_p - sz
        cx = ry * dir_z - rz * dir_y
        cy = rz * dir_x - rx * dir_z
        cz = rx * dir_y - ry * dir_x
        if (cx * cx + cy * cy + cz * cz) > tol2:
            break
        ex, ey, ez = nx_p, ny_p, nz_p
        j += 1

    return sx, sy, sz, ex, ey, ez, vx, vy, vz, j, prev_rot_mid


# =============================================================================
# 2. G-CODE / PATH PARSER & MOTION INTERPOLATOR
# =============================================================================

_WORD_RE = re.compile(r"([A-Za-z])\s*([+-]?(?:\d+\.?\d*|\.\d+))")
_CMD_G_MAP = {
    "G0": 0, "G00": 0, "G1": 1, "G01": 1, "G2": 2, "G02": 2, "G3": 3, "G03": 3,
    "G73": 73, "G80": 80, "G81": 81, "G82": 82, "G83": 83,
    "G43.4": 43.4, "G49": 49,
    "G90": 90, "G91": 91, "G98": 98, "G99": 99,
}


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
    n_seg = max(2, int(math.ceil(arc_len / max(step_mm, 0.12))))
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
    rtcp=False,
    machine_mode="5Axis_AC",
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
                "x0": x0, "y0": y0, "z0": z0,
                "a0": a, "b0": b, "c0": c,
                "x1": x1, "y1": y1, "z1": z1,
                "a1": a, "b1": b, "c1": c,
                "tool_rad": tool_rad,
                "is_ball": bool(is_ball),
                "op_label": op_label,
                "line_no": line_no,
                "rtcp": bool(rtcp),
                "machine_mode": machine_mode,
            }
        )

    if z_cur < r_z - 1e-4:
        _add_seg(True, cur["X"], cur["Y"], z_cur, cur["X"], cur["Y"], r_z)
        z_cur = r_z
    _add_seg(True, cur["X"], cur["Y"], z_cur, target_x, target_y, z_cur)

    if abs(z_cur - r_z) > 1e-4:
        _add_seg(True, target_x, target_y, z_cur, target_x, target_y, r_z)
        z_cur = r_z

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

    _add_seg(True, target_x, target_y, z_cur, target_x, target_y, ret_z)
    cur["X"] = target_x
    cur["Y"] = target_y
    cur["Z"] = ret_z


class _GCodeMotionDecoder:
    """Shared modal G-code & FreeCAD Path.Command decoder (G0/G1/G2/G3 + G73/G81/G82/G83 + G43.4/G49)."""

    def __init__(self, step_mm=0.5):
        self.step_mm = float(step_mm)
        self.moves = []
        self.cur = {"X": 0.0, "Y": 0.0, "Z": 50.0, "A": 0.0, "B": 0.0, "C": 0.0}
        self.modal_g = 0
        self.abs_mode = True
        self.return_mode = 98
        self.canned_init_z = 50.0
        self.canned_r = 5.0
        self.canned_z = 0.0
        self.canned_q = 0.0
        self.rtcp_active = False

    def reset_op_modal(self):
        """Reset per-operation modal cycle state while retaining machine axis position."""
        self.modal_g = 0
        self.abs_mode = True
        self.return_mode = 98
        self.canned_init_z = self.cur["Z"]
        self.canned_r = self.cur["Z"]
        self.canned_z = self.cur["Z"]
        self.canned_q = 0.0
        self.rtcp_active = False

    def process_block(self, g_codes, coords, ijk, extra, tool_rad, is_ball, op_label, line_no, machine_mode="5Axis_AC"):
        prev_modal = self.modal_g
        for g in g_codes:
            if isinstance(g, float) and abs(g - 43.4) < 0.05:
                self.rtcp_active = True
                continue
            gi = int(round(g))
            if gi in (0, 1, 2, 3):
                self.modal_g = gi
            elif gi == 49:
                self.rtcp_active = False
            elif gi in (73, 81, 82, 83):
                if prev_modal not in (73, 81, 82, 83):
                    self.canned_init_z = self.cur["Z"]
                self.modal_g = gi
            elif gi == 80:
                self.modal_g = 0
            elif gi == 90:
                self.abs_mode = True
            elif gi == 91:
                self.abs_mode = False
            elif gi in (98, 99):
                self.return_mode = gi

        if self.modal_g in (73, 81, 82, 83):
            if "R" in extra:
                self.canned_r = extra["R"] if self.abs_mode else (self.cur["Z"] + extra["R"])
            if "Q" in extra:
                self.canned_q = abs(extra["Q"])
            if "Z" in coords:
                self.canned_z = coords["Z"] if self.abs_mode else (self.cur["Z"] + coords["Z"])
            if any(k in coords for k in ("X", "Y", "Z")) or any(g in (73, 81, 82, 83) for g in g_codes):
                tx = (coords["X"] if self.abs_mode else (self.cur["X"] + coords["X"])) if "X" in coords else self.cur["X"]
                ty = (coords["Y"] if self.abs_mode else (self.cur["Y"] + coords["Y"])) if "Y" in coords else self.cur["Y"]
                _emit_canned_drill_moves(
                    self.moves, self.cur, tx, ty, self.canned_z, self.canned_r,
                    self.modal_g, self.canned_q, self.return_mode, self.canned_init_z,
                    tool_rad, is_ball, op_label, line_no,
                    rtcp=self.rtcp_active, machine_mode=machine_mode,
                )
            return

        if not coords and not ijk:
            return

        nxt = dict(self.cur)
        for axis, val in coords.items():
            nxt[axis] = val if self.abs_mode else (self.cur[axis] + val)

        if self.modal_g in (2, 3) and ("I" in ijk or "J" in ijk):
            arc_pts = _linearize_arc_xy(
                self.cur["X"], self.cur["Y"], self.cur["Z"],
                nxt["X"], nxt["Y"], nxt["Z"],
                ijk.get("I", 0.0), ijk.get("J", 0.0),
                cw=(self.modal_g == 2), step_mm=self.step_mm,
            )
            px0, py0, pz0 = self.cur["X"], self.cur["Y"], self.cur["Z"]
            for px1, py1, pz1 in arc_pts:
                self.moves.append(
                    {
                        "is_rapid": False,
                        "x0": px0, "y0": py0, "z0": pz0,
                        "a0": self.cur["A"], "b0": self.cur["B"], "c0": self.cur["C"],
                        "x1": px1, "y1": py1, "z1": pz1,
                        "a1": nxt["A"], "b1": nxt["B"], "c1": nxt["C"],
                        "tool_rad": tool_rad, "is_ball": bool(is_ball),
                        "op_label": op_label, "line_no": line_no,
                        "rtcp": bool(self.rtcp_active), "machine_mode": machine_mode,
                    }
                )
                px0, py0, pz0 = px1, py1, pz1
        else:
            self.moves.append(
                {
                    "is_rapid": (self.modal_g == 0),
                    "x0": self.cur["X"], "y0": self.cur["Y"], "z0": self.cur["Z"],
                    "a0": self.cur["A"], "b0": self.cur["B"], "c0": self.cur["C"],
                    "x1": nxt["X"], "y1": nxt["Y"], "z1": nxt["Z"],
                    "a1": nxt["A"], "b1": nxt["B"], "c1": nxt["C"],
                    "tool_rad": tool_rad, "is_ball": bool(is_ball),
                    "op_label": op_label, "line_no": line_no,
                    "rtcp": bool(self.rtcp_active), "machine_mode": machine_mode,
                }
            )
        self.cur = nxt


def parse_nc_file(filepath, default_tool_rad=2.5, default_is_ball=False, step_mm=0.5, machine_mode="5Axis_AC"):
    """Parse a posted .nc / .gcode file into move segments (including G81/G82/G83/G73 drilling & G43.4 RTCP)."""
    decoder = _GCodeMotionDecoder(step_mm=step_mm)
    op_label = os.path.basename(filepath)

    with open(filepath, "r", encoding="utf-8", errors="ignore") as f:
        for line_no, raw_line in enumerate(f, start=1):
            line = raw_line.strip()
            if not line:
                continue

            if line.startswith("(") and "Begin operation:" in line:
                op_label = line.strip("() ").replace("Begin operation:", "").strip()

            clean = re.sub(r"\([^)]*\)", "", line).split(";", 1)[0].strip()
            if not clean:
                continue

            words = _WORD_RE.findall(clean)
            if not words:
                continue

            g_codes, coords, ijk, extra = [], {}, {}, {}
            for letter, val_str in words:
                lt = letter.upper()
                val = float(val_str)
                if lt == "G":
                    g_codes.append(val if abs(val - round(val)) > 0.05 else int(round(val)))
                elif lt in ("X", "Y", "Z", "A", "B", "C"):
                    coords[lt] = val
                elif lt in ("I", "J", "K"):
                    ijk[lt] = val
                elif lt in ("R", "Q"):
                    extra[lt] = val

            decoder.process_block(
                g_codes, coords, ijk, extra, default_tool_rad,
                default_is_ball, op_label, line_no, machine_mode=machine_mode,
            )

    return decoder.moves


def extract_job_moves(job, step_mm=0.5, force_ball=False, default_machine_mode="5Axis_AC"):
    """Extract move segments from all active operations in a FreeCAD CAM Job."""
    if not job or not hasattr(job, "Operations"):
        return []

    default_rad = 2.5
    if hasattr(job, "Tools") and job.Tools.Group:
        default_rad, _, _ = cam_common.inspect_tool_controller(job.Tools.Group[0], default_rad=2.5)

    decoder = _GCodeMotionDecoder(step_mm=step_mm)
    for op in job.Operations.Group:
        if not getattr(op, "Active", True):
            continue
        path_obj = getattr(op, "Path", None)
        if not path_obj or not hasattr(path_obj, "Commands"):
            continue

        tc = getattr(op, "ToolController", None)
        tool_rad, _, _ = cam_common.inspect_tool_controller(tc, default_rad=default_rad)
        op_label = getattr(op, "Label", op.Name)
        is_ball = bool(force_ball) or _detect_is_ball_tool(tc, op_name=op_label)
        decoder.reset_op_modal()
        op_mm = str(getattr(op, "MachineMode", default_machine_mode) or default_machine_mode)

        for cmd_idx, cmd in enumerate(path_obj.Commands, start=1):
            g_num = _CMD_G_MAP.get(cmd.Name.upper())
            if g_num is None:
                continue
            params = cmd.Parameters
            coords = {ax: float(params[ax]) for ax in ("X", "Y", "Z", "A", "B", "C") if ax in params}
            ijk = {ax: float(params[ax]) for ax in ("I", "J", "K") if ax in params}
            extra = {ax: float(params[ax]) for ax in ("R", "Q") if ax in params}
            decoder.process_block([g_num], coords, ijk, extra, tool_rad, is_ball, op_label, cmd_idx, machine_mode=op_mm)

    return decoder.moves


def build_sim_frames(moves, pivot_len=0.0, step_mm=0.5, step_deg=2.5, machine_mode="5Axis_AC"):
    """Interpolate move segments into dense SimFrame records with precomputed part-space poses."""
    frames = []
    for m in moves:
        dx = m["x1"] - m["x0"]
        dy = m["y1"] - m["y0"]
        dz = m["z1"] - m["z0"]
        a0, b0, c0 = m.get("a0", 0.0), m.get("b0", 0.0), m.get("c0", 0.0)
        da = m.get("a1", 0.0) - a0
        db = m.get("b1", 0.0) - b0
        dc = m.get("c1", 0.0) - c0
        lin_dist = math.sqrt(dx * dx + dy * dy + dz * dz)
        rot_dist = max(abs(da), abs(db), abs(dc))

        if lin_dist < 1e-6 and rot_dist < 1e-6:
            continue

        if m["is_rapid"]:
            s_mm = min(max(step_mm * 2.0, 0.4), max(0.4, float(m["tool_rad"]) * 0.9))
        else:
            s_mm = step_mm
        n_sub = max(
            1,
            int(math.ceil(max(lin_dist / max(s_mm, 0.12), rot_dist / max(step_deg, 0.5)))),
        )
        m_mode = m.get("machine_mode", machine_mode) or machine_mode
        m_rtcp = bool(m.get("rtcp", False))
        is_rapid = bool(m["is_rapid"])
        is_ball = bool(m.get("is_ball", False))
        tool_rad = float(m["tool_rad"])
        op_label = m["op_label"]
        line_no = m["line_no"]

        for k in range(1, n_sub + 1):
            t = k / float(n_sub)
            mx = m["x0"] + dx * t
            my = m["y0"] + dy * t
            mz = m["z0"] + dz * t
            a = a0 + da * t
            b = b0 + db * t
            c = c0 + dc * t
            (px, py, pz), (vx, vy, vz) = inverse_machine_pose(
                a, b, c, mx, my, mz, pivot_len=pivot_len, machine_mode=m_mode, use_rtcp=m_rtcp
            )
            frames.append(
                SimFrame(
                    is_rapid, mx, my, mz, a, b, c,
                    px, py, pz, vx, vy, vz,
                    tool_rad, op_label, line_no, is_ball, m_mode, m_rtcp,
                )
            )
    return frames


def build_op_frame_ranges(frames):
    """Return ordered list of (op_label, start_idx, end_idx) for all operations in frames."""
    ranges = []
    if not frames:
        return ranges
    cur_label = frames[0].op_label
    cur_start = 0
    for idx in range(1, len(frames)):
        lbl = frames[idx].op_label
        if lbl != cur_label:
            ranges.append((cur_label, cur_start, idx - 1))
            cur_label = lbl
            cur_start = idx
    ranges.append((cur_label, cur_start, len(frames) - 1))
    return ranges


# =============================================================================
# 3. CHUNKED SDF + VECTORIZED INDEXED SURFACE NETS STOCK ENGINE
# =============================================================================

_CUBE_EDGES = (
    (0, 4), (1, 5), (2, 6), (3, 7),
    (0, 2), (1, 3), (4, 6), (5, 7),
    (0, 1), (2, 3), (4, 5), (6, 7),
)
_EDGE_E0 = np.array([e[0] for e in _CUBE_EDGES], dtype=np.intp)
_EDGE_E1 = np.array([e[1] for e in _CUBE_EDGES], dtype=np.intp)

_EMPTY_VERTS = np.empty((0, 3), dtype=np.float32)
_EMPTY_QUADS = np.empty((0, 4), dtype=np.int32)
_EMPTY_TRIS = np.empty((0, 3, 3), dtype=np.float32)

_SIM_EXECUTOR = None
_SIM_MAX_WORKERS = min(max(2, int(os.cpu_count() or 4)), 6)


def _get_sim_executor():
    global _SIM_EXECUTOR
    if _SIM_EXECUTOR is None:
        _SIM_EXECUTOR = ThreadPoolExecutor(
            max_workers=_SIM_MAX_WORKERS,
            thread_name_prefix="My5AxisSim",
        )
    return _SIM_EXECUTOR


def _shutdown_sim_executor():
    global _SIM_EXECUTOR
    pool = _SIM_EXECUTOR
    _SIM_EXECUTOR = None
    if pool is not None:
        pool.shutdown(wait=False)


atexit.register(_shutdown_sim_executor)


def _expand_changed_bounds(changed, ix0, iy0, iz0, bounds):
    """Expand mutable [gx0, gx1, gy0, gy1, gz0, gz1] to enclose all True entries in changed."""
    cx = np.flatnonzero(np.any(changed, axis=(1, 2)))
    cy = np.flatnonzero(np.any(changed, axis=(0, 2)))
    cz = np.flatnonzero(np.any(changed, axis=(0, 1)))
    lo_x, hi_x = ix0 + int(cx[0]), ix0 + int(cx[-1])
    lo_y, hi_y = iy0 + int(cy[0]), iy0 + int(cy[-1])
    lo_z, hi_z = iz0 + int(cz[0]), iz0 + int(cz[-1])
    if lo_x < bounds[0]:
        bounds[0] = lo_x
    if hi_x > bounds[1]:
        bounds[1] = hi_x
    if lo_y < bounds[2]:
        bounds[2] = lo_y
    if hi_y > bounds[3]:
        bounds[3] = hi_y
    if lo_z < bounds[4]:
        bounds[4] = lo_z
    if hi_z > bounds[5]:
        bounds[5] = hi_z


def _emit_axis_quads(quads_list, vid, s0, s1, ox, oy, oz, pos_offsets, neg_offsets):
    """Emit Surface Nets quads along one grid axis where sign flips between s0 and s1."""
    diff = s0 ^ s1
    if not np.any(diff):
        return
    for mask, offs in ((diff & s0, pos_offsets), (diff & s1, neg_offsets)):
        if np.any(mask):
            ii, jj, kk = np.nonzero(mask)
            ii += ox
            jj += oy
            kk += oz
            quads_list.append(
                np.stack(
                    tuple(vid[ii + dx, jj + dy, kk + dz] for dx, dy, dz in offs),
                    axis=1,
                )
            )


class SDFSurfaceNetStock:
    """Chunked Signed Distance Field (SDF) stock with vectorized indexed Surface Nets meshing."""

    CHUNK_SIZE = 24
    SKIP_BLOCK = 16
    MAX_NODES = 32_000_000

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

        sb = self.SKIP_BLOCK
        self.snx = (self.nx + sb - 1) // sb
        self.sny = (self.ny + sb - 1) // sb
        self.snz = (self.nz + sb - 1) // sb
        self._skip_ix = np.arange(0, self.nx, sb, dtype=np.intp)
        self._skip_iy = np.arange(0, self.ny, sb, dtype=np.intp)
        self._skip_iz = np.arange(0, self.nz, sb, dtype=np.intp)
        self._block_min_sdf = np.empty((self.snx, self.sny, self.snz), dtype=np.float32)
        self._block_max_sdf = np.empty((self.snx, self.sny, self.snz), dtype=np.float32)

        self.sdf = np.empty((self.nx, self.ny, self.nz), dtype=np.float32)
        self._chunk_meshes = {}
        self._dirty_chunks = set()
        self.dirty = True
        self.reset()

    def _reduce_slab_bounds(self, slab, sb0, sb1):
        """Compute exact per-block min/max SDF for X-block range [sb0, sb1)."""
        sb = self.SKIP_BLOCK
        ix_l = np.arange(0, slab.shape[0], sb, dtype=np.intp)
        iy_s = self._skip_iy
        iz_s = self._skip_iz
        mz = np.minimum.reduceat(slab, iz_s, axis=2)
        my = np.minimum.reduceat(mz, iy_s, axis=1)
        self._block_min_sdf[sb0:sb1] = np.minimum.reduceat(my, ix_l, axis=0)
        xz = np.maximum.reduceat(slab, iz_s, axis=2)
        xy = np.maximum.reduceat(xz, iy_s, axis=1)
        self._block_max_sdf[sb0:sb1] = np.maximum.reduceat(xy, ix_l, axis=0)

    def reset(self):
        f_res = np.float32(self.res)
        xs = np.float32(self.ox) + np.arange(self.nx, dtype=np.float32) * f_res
        ys = np.float32(self.oy) + np.arange(self.ny, dtype=np.float32) * f_res
        zs = np.float32(self.oz) + np.arange(self.nz, dtype=np.float32) * f_res
        sb = self.SKIP_BLOCK

        if self.cyl_info is not None:
            scx, scy, scz = (np.float32(v) for v in self.cyl_info["center"])
            sax, say, saz = (np.float32(v) for v in self.cyl_info["axis"])
            rad = np.float32(self.cyl_info["radius"])
            hl = np.float32(self.cyl_info["half_len"])
            dx1, dy1, dz1 = xs - scx, ys - scy, zs - scz
            dx_ax, dy_ax, dz_ax = dx1 * sax, dy1 * say, dz1 * saz
            dx2, dy2, dz2 = dx1 * dx1, dy1 * dy1, dz1 * dz1

            def _fill_slab(sb0, sb1):
                i0, i1 = sb0 * sb, min(sb1 * sb, self.nx)
                s = dx_ax[i0:i1, None, None] + dy_ax[None, :, None] + dz_ax[None, None, :]
                r2 = dx2[i0:i1, None, None] + dy2[None, :, None] + dz2[None, None, :]
                r2 -= s * s
                np.maximum(r2, _F32_ZERO, out=r2)
                d_r = np.sqrt(r2)
                d_r -= rad
                d_a = np.abs(s)
                d_a -= hl
                slab = self.sdf[i0:i1]
                slab[...] = _cyl_sdf_from_ra(d_r, d_a)
                self._reduce_slab_bounds(slab, sb0, sb1)
        else:
            cx = np.float32(0.5 * (self.box_xmin + self.box_xmax))
            cy = np.float32(0.5 * (self.box_ymin + self.box_ymax))
            cz = np.float32(0.5 * (self.box_zmin + self.box_zmax))
            hx = np.float32(0.5 * (self.box_xmax - self.box_xmin))
            hy = np.float32(0.5 * (self.box_ymax - self.box_ymin))
            hz = np.float32(0.5 * (self.box_zmax - self.box_zmin))

            qx, qy, qz = np.abs(xs - cx) - hx, np.abs(ys - cy) - hy, np.abs(zs - cz) - hz
            mx, my, mz = np.maximum(qx, _F32_ZERO), np.maximum(qy, _F32_ZERO), np.maximum(qz, _F32_ZERO)
            mx2, my2, mz2 = mx * mx, my * my, mz * mz

            def _fill_slab(sb0, sb1):
                i0, i1 = sb0 * sb, min(sb1 * sb, self.nx)
                outside = np.sqrt(mx2[i0:i1, None, None] + my2[None, :, None] + mz2[None, None, :])
                inside = np.minimum(
                    np.maximum(np.maximum(qx[i0:i1, None, None], qy[None, :, None]), qz[None, None, :]),
                    _F32_ZERO,
                )
                slab = self.sdf[i0:i1]
                np.add(outside, inside, out=slab)
                self._reduce_slab_bounds(slab, sb0, sb1)

        total_nodes = self.nx * self.ny * self.nz
        if total_nodes >= 2_000_000 and self.snx >= 4 and _SIM_MAX_WORKERS > 1:
            n_slabs = min(_SIM_MAX_WORKERS, self.snx)
            bounds = [
                ((self.snx * k) // n_slabs, (self.snx * (k + 1)) // n_slabs)
                for k in range(n_slabs)
            ]
            bounds = [(a, b) for a, b in bounds if a < b]
            list(_get_sim_executor().map(lambda ab: _fill_slab(ab[0], ab[1]), bounds))
        else:
            _fill_slab(0, self.snx)

        self._chunk_meshes.clear()

        # Surface-only initial dirty set using 1-Lipschitz Euclidean SDF bound at chunk centers
        cs = self.CHUNK_SIZE
        bx_c = np.minimum(np.arange(self.ncx) * cs + (cs // 2), self.nx - 1)
        by_c = np.minimum(np.arange(self.ncy) * cs + (cs // 2), self.ny - 1)
        bz_c = np.minimum(np.arange(self.ncz) * cs + (cs // 2), self.nz - 1)
        center_sdf = self.sdf[np.ix_(bx_c, by_c, bz_c)]
        chunk_bound = np.float32(math.sqrt(3.0) * (0.5 * cs + 1.5) * self.res)
        sbx, sby, sbz = np.nonzero(np.abs(center_sdf) <= chunk_bound)
        self._dirty_chunks = set(zip(sbx.tolist(), sby.tolist(), sbz.tolist()))
        self.dirty = True

    def _clip_ray_to_grid(self, rx, ry, rz, vx, vy, vz, t_min, t_max, pad):
        """Clip ray [t_min, t_max] against stock grid bounds expanded by pad; return (t0, t1) or None."""
        t0, t1 = t_min, t_max
        res = self.res
        bounds = (
            (rx, vx, self.ox + res - pad, self.ox + (self.nx - 2) * res + pad),
            (ry, vy, self.oy + res - pad, self.oy + (self.ny - 2) * res + pad),
            (rz, vz, self.oz + res - pad, self.oz + (self.nz - 2) * res + pad),
        )
        for p0, dv, lo, hi in bounds:
            if abs(dv) < 1e-9:
                if p0 < lo or p0 > hi:
                    return None
            else:
                ta = (lo - p0) / dv
                tb = (hi - p0) / dv
                if ta > tb:
                    ta, tb = tb, ta
                if ta > t0:
                    t0 = ta
                if tb < t1:
                    t1 = tb
                if t0 > t1:
                    return None
        return t0, t1

    def _commit_modified_bounds(self, bounds):
        """Refresh coarse skip bounds and mark overlapping Surface Nets chunks dirty."""
        gx0, gx1, gy0, gy1, gz0, gz1 = bounds
        sb = self.SKIP_BLOCK
        sx0, sx1 = gx0 // sb, gx1 // sb
        sy0, sy1 = gy0 // sb, gy1 // sb
        sz0, sz1 = gz0 // sb, gz1 // sb

        nx0, nx1 = sx0 * sb, min((sx1 + 1) * sb, self.nx)
        ny0, ny1 = sy0 * sb, min((sy1 + 1) * sb, self.ny)
        nz0, nz1 = sz0 * sb, min((sz1 + 1) * sb, self.nz)

        sub_b = self.sdf[nx0:nx1, ny0:ny1, nz0:nz1]
        iz_s = np.arange(0, nz1 - nz0, sb, dtype=np.intp)
        iy_s = np.arange(0, ny1 - ny0, sb, dtype=np.intp)
        ix_s = np.arange(0, nx1 - nx0, sb, dtype=np.intp)
        mz = np.minimum.reduceat(sub_b, iz_s, axis=2)
        my = np.minimum.reduceat(mz, iy_s, axis=1)
        self._block_min_sdf[sx0 : sx1 + 1, sy0 : sy1 + 1, sz0 : sz1 + 1] = np.minimum.reduceat(my, ix_s, axis=0)
        xz = np.maximum.reduceat(sub_b, iz_s, axis=2)
        xy = np.maximum.reduceat(xz, iy_s, axis=1)
        self._block_max_sdf[sx0 : sx1 + 1, sy0 : sy1 + 1, sz0 : sz1 + 1] = np.maximum.reduceat(xy, ix_s, axis=0)

        cs = self.CHUNK_SIZE
        bx0, bx1 = max(0, (gx0 - 1) // cs), min(self.ncx - 1, (gx1 + 1) // cs)
        by0, by1 = max(0, (gy0 - 1) // cs), min(self.ncy - 1, (gy1 + 1) // cs)
        bz0, bz1 = max(0, (gz0 - 1) // cs), min(self.ncz - 1, (gz1 + 1) // cs)
        for bx in range(bx0, bx1 + 1):
            for by in range(by0, by1 + 1):
                for bz in range(bz0, bz1 + 1):
                    self._dirty_chunks.add((bx, by, bz))
        self.dirty = True

    def _clip_box_to_active_blocks(self, ix0, ix1, iy0, iy1, iz0, iz1, thresh):
        """Skip empty air boxes and tighten AABB strictly to blocks with min_sdf < thresh."""
        sb = self.SKIP_BLOCK
        sx0, sx1 = ix0 // sb, (ix1 - 1) // sb
        sy0, sy1 = iy0 // sb, (iy1 - 1) // sb
        sz0, sz1 = iz0 // sb, (iz1 - 1) // sb
        active = self._block_min_sdf[sx0 : sx1 + 1, sy0 : sy1 + 1, sz0 : sz1 + 1] < thresh
        if not np.any(active):
            return None
        if np.all(active):
            return ix0, ix1, iy0, iy1, iz0, iz1
        ax = np.flatnonzero(np.any(active, axis=(1, 2)))
        ay = np.flatnonzero(np.any(active, axis=(0, 2)))
        az = np.flatnonzero(np.any(active, axis=(0, 1)))
        nx0 = max(ix0, (sx0 + int(ax[0])) * sb)
        nx1 = min(ix1, (sx0 + int(ax[-1]) + 1) * sb)
        ny0 = max(iy0, (sy0 + int(ay[0])) * sb)
        ny1 = min(iy1, (sy0 + int(ay[-1]) + 1) * sb)
        nz0 = max(iz0, (sz0 + int(az[0])) * sb)
        nz1 = min(iz1, (sz0 + int(az[-1]) + 1) * sb)
        if nx0 >= nx1 or ny0 >= ny1 or nz0 >= nz1:
            return None
        return nx0, nx1, ny0, ny1, nz0, nz1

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
        vx, vy, vz = _normalize_axis(v_axis)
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

        clipped_ray = self._clip_ray_to_grid(px, py, pz, vx, vy, vz, t_min, h, pad)
        if clipped_ray is None:
            return False
        t0, t1 = clipped_ray

        inv_res = 1.0 / res
        seg_len = t1 - t0
        non_axis = max(abs(vx), abs(vy), abs(vz)) < 0.96
        n_tiles = max(2, int(math.ceil(seg_len / max(pad * 1.4, 2.5)))) if (non_axis and seg_len > pad * 3.5) else 1

        f_res = np.float32(res)
        f_eff_r = np.float32(eff_r)
        f_t_min = np.float32(t_min)
        f_h = np.float32(h)
        f_px, f_py, f_pz = np.float32(px), np.float32(py), np.float32(pz)
        f_vx, f_vy, f_vz = np.float32(vx), np.float32(vy), np.float32(vz)
        f_ox, f_oy, f_oz = np.float32(self.ox), np.float32(self.oy), np.float32(self.oz)
        f_two_res = np.float32(2.0 * res)
        f_thresh = np.float32(sdf_thresh)
        use_ball = bool(is_ball and h > (t_min + eff_r))
        f_t_ball = np.float32(t_min + eff_r)

        mod_bounds = [self.nx, -1, self.ny, -1, self.nz, -1]
        any_changed = False

        for ti in range(n_tiles):
            ta = t0 + (seg_len * ti) / n_tiles
            tb = t0 + (seg_len * (ti + 1)) / n_tiles
            p1x, p1y, p1z = px + vx * ta, py + vy * ta, pz + vz * ta
            p2x, p2y, p2z = px + vx * tb, py + vy * tb, pz + vz * tb

            ix0 = max(1, int(math.floor((min(p1x, p2x) - pad - self.ox) * inv_res)))
            ix1 = min(self.nx - 1, int(math.ceil((max(p1x, p2x) + pad - self.ox) * inv_res)) + 1)
            iy0 = max(1, int(math.floor((min(p1y, p2y) - pad - self.oy) * inv_res)))
            iy1 = min(self.ny - 1, int(math.ceil((max(p1y, p2y) + pad - self.oy) * inv_res)) + 1)
            iz0 = max(1, int(math.floor((min(p1z, p2z) - pad - self.oz) * inv_res)))
            iz1 = min(self.nz - 1, int(math.ceil((max(p1z, p2z) + pad - self.oz) * inv_res)) + 1)
            if ix0 >= ix1 or iy0 >= iy1 or iz0 >= iz1:
                continue

            clipped = self._clip_box_to_active_blocks(
                ix0, ix1, iy0, iy1, iz0, iz1, f_thresh if is_rapid else f_two_res
            )
            if clipped is None:
                continue
            ix0, ix1, iy0, iy1, iz0, iz1 = clipped

            sub = self.sdf[ix0:ix1, iy0:iy1, iz0:iz1]
            if is_rapid:
                if not np.any(sub < f_thresh):
                    continue
            elif np.all(sub >= f_two_res):
                continue

            xs = (f_ox + np.arange(ix0, ix1, dtype=np.float32) * f_res) - f_px
            ys = (f_oy + np.arange(iy0, iy1, dtype=np.float32) * f_res) - f_py
            zs = (f_oz + np.arange(iz0, iz1, dtype=np.float32) * f_res) - f_pz

            t = (xs * f_vx)[:, None, None] + (ys * f_vy)[None, :, None] + (zs * f_vz)[None, None, :]
            r2 = (xs * xs)[:, None, None] + (ys * ys)[None, :, None] + (zs * zs)[None, None, :]
            r2 -= t * t
            np.maximum(r2, _F32_ZERO, out=r2)

            if is_rapid:
                r2_lim = f_eff_r * f_eff_r
                if use_ball and ta <= (t_min + eff_r + pad):
                    dt = t - f_t_ball
                    in_cutter = ((r2 + dt * dt) < r2_lim) | ((r2 < r2_lim) & (t >= f_t_ball) & (t < f_h))
                else:
                    t_lo_rap = f_t_ball if use_ball else f_t_min
                    in_cutter = (r2 < r2_lim) & (t > t_lo_rap) & (t < f_h)
                if np.any((sub < f_thresh) & in_cutter):
                    return True
                continue

            d_r = np.sqrt(r2)
            d_r -= f_eff_r
            t_lo_cyl = f_t_ball if use_ball else f_t_min
            d_a = np.maximum(t_lo_cyl - t, t - f_h)
            c_sdf = _cyl_sdf_from_ra(d_r, d_a)

            if use_ball and ta <= (t_min + eff_r + pad):
                dt = t - f_t_ball
                d_sph = np.sqrt(r2 + dt * dt)
                d_sph -= f_eff_r
                np.minimum(d_sph, c_sdf, out=c_sdf)

            np.negative(c_sdf, out=c_sdf)
            changed = c_sdf > sub
            if not np.any(changed):
                continue

            any_changed = True
            np.maximum(sub, c_sdf, out=sub)
            _expand_changed_bounds(changed, ix0, iy0, iz0, mod_bounds)

        if is_rapid or not any_changed:
            return False

        self._commit_modified_bounds(mod_bounds)
        return True

    def apply_cutter_swept(
        self,
        p_start,
        p_end,
        v_axis,
        tool_rad,
        flute_len,
        is_ball=False,
    ):
        """Subtract exact swept cutter SDF along linear constant-axis move p_start -> p_end.

        Uses exact closed-form single-eval kernels for pure lateral and pure axial sweeps,
        and an exact axial/radial overlap + rim-tangent + swept-ball-capsule kernel for
        oblique ramping sweeps, automatically sub-tiling long sweeps for tight L2 cache AABBs.
        """
        px0, py0, pz0 = float(p_start[0]), float(p_start[1]), float(p_start[2])
        px1, py1, pz1 = float(p_end[0]), float(p_end[1]), float(p_end[2])
        dx_s, dy_s, dz_s = px1 - px0, py1 - py0, pz1 - pz0
        dd_tot = dx_s * dx_s + dy_s * dy_s + dz_s * dz_s
        if dd_tot < 1e-8:
            return self.apply_cutter(
                p_end, v_axis, tool_rad, flute_len, is_rapid=False, is_ball=is_ball
            )

        vx, vy, vz = _normalize_axis(v_axis)
        r = float(tool_rad)
        h = float(flute_len)
        res = self.res
        pad = r + 2.0 * res
        inv_res = 1.0 / res

        seg_len_tot = math.sqrt(dd_tot)
        d_par_tot = dx_s * vx + dy_s * vy + dz_s * vz
        dp2_tot = max(0.0, dd_tot - d_par_tot * d_par_tot)
        is_pure_axial = dp2_tot < 1e-8
        is_pure_lateral = abs(d_par_tot) < 1e-5

        if is_pure_axial:
            n_sub = 1
        else:
            max_tile = max(pad * 2.2, 5.0) if is_pure_lateral else max(pad * 1.8, 4.0)
            n_sub = max(1, int(math.ceil(seg_len_tot / max_tile)))

        f_res = np.float32(res)
        f_r = np.float32(r)
        f_h = np.float32(h)
        f_two_res = np.float32(2.0 * res)
        f_vx, f_vy, f_vz = np.float32(vx), np.float32(vy), np.float32(vz)
        f_ox, f_oy, f_oz = np.float32(self.ox), np.float32(self.oy), np.float32(self.oz)
        use_ball = bool(is_ball and h > r)
        t_lo = f_r if use_ball else _F32_ZERO

        mod_bounds = [self.nx, -1, self.ny, -1, self.nz, -1]
        any_changed = False

        for si in range(n_sub):
            frac0 = si / float(n_sub)
            frac1 = (si + 1) / float(n_sub)
            ax0, ay0, az0 = px0 + dx_s * frac0, py0 + dy_s * frac0, pz0 + dz_s * frac0
            ax1, ay1, az1 = px0 + dx_s * frac1, py0 + dy_s * frac1, pz0 + dz_s * frac1

            Dx, Dy, Dz = ax1 - ax0, ay1 - ay0, az1 - az0
            dd = Dx * Dx + Dy * Dy + Dz * Dz
            if dd < 1e-10:
                continue

            d_par = Dx * vx + Dy * vy + Dz * vz
            Dpx, Dpy, Dpz = Dx - d_par * vx, Dy - d_par * vy, Dz - d_par * vz
            dp2 = max(0.0, Dpx * Dpx + Dpy * Dpy + Dpz * Dpz)
            L_p = math.sqrt(dp2)

            c_a = self._clip_ray_to_grid(ax0, ay0, az0, vx, vy, vz, 0.0, h, pad)
            c_b = self._clip_ray_to_grid(ax1, ay1, az1, vx, vy, vz, 0.0, h, pad)
            if c_a is None and c_b is None:
                c_m = self._clip_ray_to_grid(
                    0.5 * (ax0 + ax1), 0.5 * (ay0 + ay1), 0.5 * (az0 + az1),
                    vx, vy, vz, 0.0, h, pad,
                )
                if c_m is None:
                    continue
                ta0, ta1 = tb0, tb1 = c_m
            elif c_a is None:
                ta0, ta1 = tb0, tb1 = c_b
            elif c_b is None:
                ta0, ta1 = tb0, tb1 = c_a
            else:
                ta0, ta1 = c_a
                tb0, tb1 = c_b

            c_xs = (ax0 + vx * ta0, ax0 + vx * ta1, ax1 + vx * tb0, ax1 + vx * tb1)
            c_ys = (ay0 + vy * ta0, ay0 + vy * ta1, ay1 + vy * tb0, ay1 + vy * tb1)
            c_zs = (az0 + vz * ta0, az0 + vz * ta1, az1 + vz * tb0, az1 + vz * tb1)

            ix0 = max(1, int(math.floor((min(c_xs) - pad - self.ox) * inv_res)))
            ix1 = min(self.nx - 1, int(math.ceil((max(c_xs) + pad - self.ox) * inv_res)) + 1)
            iy0 = max(1, int(math.floor((min(c_ys) - pad - self.oy) * inv_res)))
            iy1 = min(self.ny - 1, int(math.ceil((max(c_ys) + pad - self.oy) * inv_res)) + 1)
            iz0 = max(1, int(math.floor((min(c_zs) - pad - self.oz) * inv_res)))
            iz1 = min(self.nz - 1, int(math.ceil((max(c_zs) + pad - self.oz) * inv_res)) + 1)
            if ix0 >= ix1 or iy0 >= iy1 or iz0 >= iz1:
                continue

            clipped = self._clip_box_to_active_blocks(ix0, ix1, iy0, iy1, iz0, iz1, f_two_res)
            if clipped is None:
                continue
            ix0, ix1, iy0, iy1, iz0, iz1 = clipped

            sub = self.sdf[ix0:ix1, iy0:iy1, iz0:iz1]
            if np.all(sub >= f_two_res):
                continue

            xs = (f_ox + np.arange(ix0, ix1, dtype=np.float32) * f_res) - np.float32(ax0)
            ys = (f_oy + np.arange(iy0, iy1, dtype=np.float32) * f_res) - np.float32(ay0)
            zs = (f_oz + np.arange(iz0, iz1, dtype=np.float32) * f_res) - np.float32(az0)

            q_dot_v = (xs * f_vx)[:, None, None] + (ys * f_vy)[None, :, None] + (zs * f_vz)[None, None, :]
            q2 = (xs * xs)[:, None, None] + (ys * ys)[None, :, None] + (zs * zs)[None, None, :]
            q_perp2 = q2 - q_dot_v * q_dot_v
            np.maximum(q_perp2, _F32_ZERO, out=q_perp2)

            f_dpar = np.float32(d_par)
            f_dp2 = np.float32(dp2)
            f_dd = np.float32(dd)
            f_inv_dd = np.float32(1.0 / dd)

            if dp2 > 1e-8:
                q_dot_Dp = (
                    (xs * np.float32(Dpx))[:, None, None]
                    + (ys * np.float32(Dpy))[None, :, None]
                    + (zs * np.float32(Dpz))[None, None, :]
                )
                u_perp = q_dot_Dp * np.float32(1.0 / dp2)
            else:
                q_dot_Dp = _F32_ZERO
                u_perp = None

            def _eval_cyl(u_val):
                t_u = q_dot_v - u_val * f_dpar
                r2_u = q_perp2 - _F32_TWO * u_val * q_dot_Dp + u_val * u_val * f_dp2
                np.maximum(r2_u, _F32_ZERO, out=r2_u)
                d_r = np.sqrt(r2_u)
                d_r -= f_r
                d_a = np.maximum(t_lo - t_u, t_u - f_h)
                return _cyl_sdf_from_ra(d_r, d_a)

            if abs(d_par) < 1e-5:
                best_sdf = _eval_cyl(np.clip(u_perp, _F32_ZERO, _F32_ONE))
            elif dp2 < 1e-8:
                t_min_sw = np.float32(min(float(t_lo), float(t_lo) + d_par))
                t_max_sw = np.float32(max(h, h + d_par))
                d_r = np.sqrt(q_perp2)
                d_r -= f_r
                d_a = np.maximum(t_min_sw - q_dot_v, q_dot_v - t_max_sw)
                best_sdf = _cyl_sdf_from_ra(d_r, d_a)
            else:
                inv_dp = np.float32(1.0 / d_par)
                u_lo_raw = (q_dot_v - t_lo) * inv_dp
                u_hi_raw = (q_dot_v - f_h) * inv_dp
                u_a0 = np.clip(np.minimum(u_lo_raw, u_hi_raw), _F32_ZERO, _F32_ONE)
                u_a1 = np.clip(np.maximum(u_lo_raw, u_hi_raw), _F32_ZERO, _F32_ONE)

                s_orth2 = q_perp2 - (q_dot_Dp * q_dot_Dp) * np.float32(1.0 / dp2)
                np.maximum(s_orth2, _F32_ZERO, out=s_orth2)
                chord = np.sqrt(np.maximum(_F32_ZERO, f_r * f_r - s_orth2))
                du_r = chord * np.float32(1.0 / L_p)
                u_r0 = np.clip(u_perp - du_r, _F32_ZERO, _F32_ONE)
                u_r1 = np.clip(u_perp + du_r, _F32_ZERO, _F32_ONE)

                ov0 = np.maximum(u_a0, u_r0)
                ov1 = np.minimum(u_a1, u_r1)
                best_sdf = _eval_cyl(_F32_HALF * (ov0 + ov1))
                np.minimum(best_sdf, _eval_cyl(np.clip(u_perp, _F32_ZERO, _F32_ONE)), out=best_sdf)

                q_dot_D = q_dot_Dp + q_dot_v * f_dpar
                sgn = np.float32(1.0 if d_par < 0.0 else -1.0)
                f_Lp = np.float32(L_p)
                u_bot = np.clip((q_dot_D - t_lo * f_dpar - sgn * chord * f_Lp) * f_inv_dd, _F32_ZERO, _F32_ONE)
                np.minimum(best_sdf, _eval_cyl(u_bot), out=best_sdf)
                if max(ta1, tb1) >= h - 2.0 * res:
                    u_top = np.clip((q_dot_D - f_h * f_dpar + sgn * chord * f_Lp) * f_inv_dd, _F32_ZERO, _F32_ONE)
                    np.minimum(best_sdf, _eval_cyl(u_top), out=best_sdf)

            if use_ball:
                q_dot_D = (q_dot_Dp if dp2 > 1e-8 else _F32_ZERO) + q_dot_v * f_dpar
                u_b_cap = np.clip((q_dot_D - f_r * f_dpar) * f_inv_dd, _F32_ZERO, _F32_ONE)
                dist2 = (
                    q2
                    + f_r * f_r
                    - _F32_TWO * f_r * q_dot_v
                    - _F32_TWO * u_b_cap * (q_dot_D - f_r * f_dpar)
                    + u_b_cap * u_b_cap * f_dd
                )
                np.maximum(dist2, _F32_ZERO, out=dist2)
                d_cap = np.sqrt(dist2)
                d_cap -= f_r
                np.minimum(best_sdf, d_cap, out=best_sdf)

            np.negative(best_sdf, out=best_sdf)
            changed = best_sdf > sub
            if not np.any(changed):
                continue

            any_changed = True
            np.maximum(sub, best_sdf, out=sub)
            _expand_changed_bounds(changed, ix0, iy0, iz0, mod_bounds)

        if not any_changed:
            return False

        self._commit_modified_bounds(mod_bounds)
        return True

    def _mesh_chunk(self, bx, by, bz):
        """Extract shared-vertex Surface Nets quads (verts (M,3) float32, quads (Q,4) int32) for one chunk."""
        cs = self.CHUNK_SIZE
        x0, x1 = bx * cs, min((bx + 1) * cs, self.cnx)
        y0, y1 = by * cs, min((by + 1) * cs, self.cny)
        z0, z1 = bz * cs, min((bz + 1) * cs, self.cnz)
        hx0, hy0, hz0 = max(0, x0 - 1), max(0, y0 - 1), max(0, z0 - 1)

        # Instant skip of uniform all-air or all-solid chunks via coarse min/max SDF tables
        sb = self.SKIP_BLOCK
        sx = slice(hx0 // sb, x1 // sb + 1)
        sy = slice(hy0 // sb, y1 // sb + 1)
        sz = slice(hz0 // sb, z1 // sb + 1)
        if (not np.any(self._block_min_sdf[sx, sy, sz] < _F32_ZERO)) or np.all(
            self._block_max_sdf[sx, sy, sz] < _F32_ZERO
        ):
            return _EMPTY_VERTS, _EMPTY_QUADS

        s = self.sdf[hx0 : x1 + 1, hy0 : y1 + 1, hz0 : z1 + 1]
        is_neg = s < _F32_ZERO
        if (not np.any(is_neg)) or np.all(is_neg):
            return _EMPTY_VERTS, _EMPTY_QUADS

        # Separable 3-step OR / 3-step AND (6 array ops instead of 14)
        oz = is_neg[:, :, :-1] | is_neg[:, :, 1:]
        oy = oz[:, :-1, :] | oz[:, 1:, :]
        any_n = oy[:-1, :, :] | oy[1:, :, :]

        az = is_neg[:, :, :-1] & is_neg[:, :, 1:]
        ay = az[:, :-1, :] & az[:, 1:, :]
        all_n = ay[:-1, :, :] & ay[1:, :, :]

        active = any_n & (~all_n)
        if not np.any(active):
            return _EMPTY_VERTS, _EMPTY_QUADS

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

        # Zero-BLAS vectorized 12-edge zero-crossing interpolation
        v0, v1 = vals[_EDGE_E0], vals[_EDGE_E1]
        cross = (v0 < _F32_ZERO) != (v1 < _F32_ZERO)
        denom = v0 - v1
        valid_d = np.abs(denom) > np.float32(1e-12)
        safe_denom = np.where(valid_d, denom, _F32_ONE)
        t = np.where(valid_d, v0 / safe_denom, _F32_HALF)
        np.clip(t, _F32_ZERO, _F32_ONE, out=t)

        w = cross.astype(np.float32)
        wt = w * t
        inv_cnt = _F32_ONE / np.maximum(w.sum(axis=0), _F32_ONE)
        lx = (w[6] + w[7] + w[10] + w[11] + wt[0] + wt[1] + wt[2] + wt[3]) * inv_cnt
        ly = (w[2] + w[3] + w[9] + w[11] + wt[4] + wt[5] + wt[6] + wt[7]) * inv_cnt
        lz = (w[1] + w[3] + w[5] + w[7] + wt[8] + wt[9] + wt[10] + wt[11]) * inv_cnt

        f_res = np.float32(self.res)
        v_coords = np.empty((m, 3), dtype=np.float32)
        v_coords[:, 0] = np.float32(self.ox) + (np.float32(hx0) + ai.astype(np.float32) + lx) * f_res
        v_coords[:, 1] = np.float32(self.oy) + (np.float32(hy0) + aj.astype(np.float32) + ly) * f_res
        v_coords[:, 2] = np.float32(self.oz) + (np.float32(hz0) + ak.astype(np.float32) + lz) * f_res

        vid = np.full(active.shape, -1, dtype=np.int32)
        vid[ai, aj, ak] = np.arange(m, dtype=np.int32)

        ox_l, oy_l, oz_l = x0 - hx0, y0 - hy0, z0 - hz0
        ex_l, ey_l, ez_l = x1 - hx0, y1 - hy0, z1 - hz0
        ix0_l = ox_l + (1 if x0 == 0 else 0)
        jy0 = oy_l + (1 if y0 == 0 else 0)
        kz0 = oz_l + (1 if z0 == 0 else 0)

        quads_list = []
        if ex_l > ox_l and ey_l > jy0 and ez_l > kz0:
            _emit_axis_quads(
                quads_list, vid,
                is_neg[ox_l:ex_l, jy0:ey_l, kz0:ez_l],
                is_neg[ox_l + 1 : ex_l + 1, jy0:ey_l, kz0:ez_l],
                ox_l, jy0, kz0,
                ((0, -1, -1), (0, 0, -1), (0, 0, 0), (0, -1, 0)),
                ((0, -1, -1), (0, -1, 0), (0, 0, 0), (0, 0, -1)),
            )
        if ex_l > ix0_l and ey_l > oy_l and ez_l > kz0:
            _emit_axis_quads(
                quads_list, vid,
                is_neg[ix0_l:ex_l, oy_l:ey_l, kz0:ez_l],
                is_neg[ix0_l:ex_l, oy_l + 1 : ey_l + 1, kz0:ez_l],
                ix0_l, oy_l, kz0,
                ((-1, 0, -1), (-1, 0, 0), (0, 0, 0), (0, 0, -1)),
                ((-1, 0, -1), (0, 0, -1), (0, 0, 0), (-1, 0, 0)),
            )
        if ex_l > ix0_l and ey_l > jy0 and ez_l > oz_l:
            _emit_axis_quads(
                quads_list, vid,
                is_neg[ix0_l:ex_l, jy0:ey_l, oz_l:ez_l],
                is_neg[ix0_l:ex_l, jy0:ey_l, oz_l + 1 : ez_l + 1],
                ix0_l, jy0, oz_l,
                ((-1, -1, 0), (0, -1, 0), (0, 0, 0), (-1, 0, 0)),
                ((-1, -1, 0), (-1, 0, 0), (0, 0, 0), (0, -1, 0)),
            )

        if not quads_list:
            return _EMPTY_VERTS, _EMPTY_QUADS
        return v_coords, np.concatenate(quads_list, axis=0)

    def pop_dirty_chunk_meshes(self):
        """Re-mesh only dirty chunks (with instant uniform-chunk skip) and return updates."""
        updates = {}
        if self._dirty_chunks:
            for key in self._dirty_chunks:
                v_coords, quads = self._mesh_chunk(*key)
                if quads.shape[0] > 0:
                    self._chunk_meshes[key] = (v_coords, quads)
                else:
                    self._chunk_meshes.pop(key, None)
                updates[key] = (v_coords, quads)
            self._dirty_chunks.clear()
        self.dirty = False
        return updates

    def _sample_sdf_slice(self, pts):
        """Vectorized trilinear SDF interpolation for a contiguous (N, 3) float32 batch."""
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
        fx, fy, fz = gx_c - ix, gy_c - iy, gz_c - iz

        s = self.sdf
        c00 = s[ix, iy, iz] * (1.0 - fz) + s[ix, iy, iz + 1] * fz
        c01 = s[ix, iy + 1, iz] * (1.0 - fz) + s[ix, iy + 1, iz + 1] * fz
        c10 = s[ix + 1, iy, iz] * (1.0 - fz) + s[ix + 1, iy, iz + 1] * fz
        c11 = s[ix + 1, iy + 1, iz] * (1.0 - fz) + s[ix + 1, iy + 1, iz + 1] * fz

        c0 = c00 * (1.0 - fy) + c01 * fy
        c1 = c10 * (1.0 - fy) + c11 * fy
        out = (c0 * (1.0 - fx) + c1 * fx).astype(np.float32)

        if not np.all(in_bounds):
            oob = ~in_bounds
            out[oob] = np.maximum(_F32_ZERO, self.sample_initial_stock_sdf(pts[oob]))

        return out

    def sample_sdf(self, pts_xyz):
        """Vectorized trilinear interpolation of the SDF at (N, 3) world points (parallel for large meshes)."""
        pts = np.asarray(pts_xyz, dtype=np.float32)
        if pts.size == 0:
            return np.empty((0,), dtype=np.float32)
        n = pts.shape[0]
        if n >= 32_000 and _SIM_MAX_WORKERS > 1:
            n_slabs = min(_SIM_MAX_WORKERS, max(2, n // 16_000))
            slices = [pts[(n * k) // n_slabs : (n * (k + 1)) // n_slabs] for k in range(n_slabs)]
            return np.concatenate(list(_get_sim_executor().map(self._sample_sdf_slice, slices)), axis=0)
        return self._sample_sdf_slice(pts)

    def sample_initial_stock_sdf(self, pts_xyz):
        """Exact analytical signed distance to the uncut box or cylindrical stock at (N, 3) points."""
        pts = np.asarray(pts_xyz, dtype=np.float32)
        if pts.size == 0:
            return np.empty((0,), dtype=np.float32)
        if self.cyl_info is not None:
            scx, scy, scz = (np.float32(v) for v in self.cyl_info["center"])
            sax, say, saz = (np.float32(v) for v in self.cyl_info["axis"])
            rad = np.float32(self.cyl_info["radius"])
            hl = np.float32(self.cyl_info["half_len"])
            dx, dy, dz = pts[:, 0] - scx, pts[:, 1] - scy, pts[:, 2] - scz
            s_ax = dx * sax + dy * say + dz * saz
            r2 = np.maximum(
                _F32_ZERO,
                (dx - s_ax * sax) ** 2 + (dy - s_ax * say) ** 2 + (dz - s_ax * saz) ** 2,
            )
            return _cyl_sdf_from_ra(np.sqrt(r2) - rad, np.abs(s_ax) - hl).astype(np.float32)
        cx = np.float32(0.5 * (self.box_xmin + self.box_xmax))
        cy = np.float32(0.5 * (self.box_ymin + self.box_ymax))
        cz = np.float32(0.5 * (self.box_zmin + self.box_zmax))
        hx = np.float32(0.5 * (self.box_xmax - self.box_xmin))
        hy = np.float32(0.5 * (self.box_ymax - self.box_ymin))
        hz = np.float32(0.5 * (self.box_zmax - self.box_zmin))
        qx = np.abs(pts[:, 0] - cx) - hx
        qy = np.abs(pts[:, 1] - cy) - hy
        qz = np.abs(pts[:, 2] - cz) - hz
        mx, my, mz = np.maximum(qx, _F32_ZERO), np.maximum(qy, _F32_ZERO), np.maximum(qz, _F32_ZERO)
        outside = np.sqrt(mx * mx + my * my + mz * mz)
        inside = np.minimum(np.maximum(np.maximum(qx, qy), qz), _F32_ZERO)
        return (outside + inside).astype(np.float32)

    def extract_exposed_tris(self):
        """Re-mesh dirty chunks and return full concatenated (N, 3, 3) float32 triangle array."""
        self.pop_dirty_chunk_meshes()
        if not self._chunk_meshes:
            return _EMPTY_TRIS
        tri_parts = []
        for v_coords, quads in self._chunk_meshes.values():
            if quads.shape[0] > 0:
                tri_parts.append(v_coords[quads[:, (0, 1, 2)]])
                tri_parts.append(v_coords[quads[:, (0, 2, 3)]])
        if not tri_parts:
            return _EMPTY_TRIS
        return np.concatenate(tri_parts, axis=0)


# =============================================================================
# 4. COIN3D LIVE RENDERERS (STOCK, CUTTER & GOUGE HEATMAP)
# =============================================================================

class _ChunkedCoinStockRenderer:
    """Per-chunk Coin3D (pivy.coin) live stock renderer using shared-vertex SoIndexedFaceSet quads."""

    def __init__(self, color=(0.60, 0.75, 0.90), transparency=0.12):
        self.sg = None
        self.root = None
        self.switch = None
        self.mat = None
        self.chunks_group = None
        self.visible = True
        self.color = tuple(float(c) for c in color)
        self.transparency = float(max(0.0, min(0.95, transparency)))
        self._chunk_nodes = {}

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

            self.sg, self.root, self.switch, self.mat, self.chunks_group = sg, root, sw, mat, chunks_group
            return True
        except _GUI_ERRORS:
            self.detach()
            return False

    def clear_chunks(self):
        if self.chunks_group is not None:
            try:
                self.chunks_group.removeAllChildren()
            except _GUI_ERRORS:
                pass
        self._chunk_nodes.clear()

    def update_chunks(self, chunk_updates):
        if not chunk_updates:
            return
        if self.chunks_group is None and not self.attach():
            return
        for key, (v_coords, quads) in chunk_updates.items():
            n_quads = int(quads.shape[0]) if (quads is not None and quads.size > 0) else 0
            existing = self._chunk_nodes.get(key)
            if n_quads == 0:
                if existing is not None:
                    try:
                        self.chunks_group.removeChild(existing[0])
                    except _GUI_ERRORS:
                        pass
                    self._chunk_nodes.pop(key, None)
                continue

            if existing is None:
                sep = coin.SoSeparator()
                coords = coin.SoCoordinate3()
                faces = coin.SoIndexedFaceSet()
                sep.addChild(coords)
                sep.addChild(faces)
                self.chunks_group.addChild(sep)
                self._chunk_nodes[key] = (sep, coords, faces)
            else:
                _, coords, faces = existing

            n_verts = int(v_coords.shape[0])
            idx_arr = np.empty((n_quads, 5), dtype=np.int32)
            idx_arr[:, :4] = quads
            idx_arr[:, 4] = -1
            idx_flat = idx_arr.ravel()

            coords.point.deleteValues(0)
            coords.point.setValues(0, n_verts, v_coords.tolist())
            faces.coordIndex.deleteValues(0)
            faces.coordIndex.setValues(0, int(idx_flat.shape[0]), idx_flat.tolist())

    def detach(self):
        self.clear_chunks()
        if self.sg is not None and self.root is not None:
            try:
                self.sg.removeChild(self.root)
            except _GUI_ERRORS:
                pass
        self.sg = self.root = self.switch = self.mat = self.chunks_group = None

    def set_visible(self, visible):
        self.visible = bool(visible)
        if self.switch is not None and coin is not None:
            try:
                self.switch.whichChild = coin.SO_SWITCH_ALL if self.visible else coin.SO_SWITCH_NONE
            except _GUI_ERRORS:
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
            except _GUI_ERRORS:
                pass


class _CoinCutterRenderer:
    """Zero-overhead Coin3D cutter visual (tip at (0,0,0), axis +Z) bypassing FreeCAD document tree."""

    def __init__(self):
        self.sg = None
        self.root = None
        self.xf = None
        self.mat = None
        self.geom_group = None
        self._geom_sig = None
        self._color_key = None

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
            comp = coin.SoComplexity()
            comp.value = 0.35
            root.addChild(comp)

            xf = coin.SoTransform()
            root.addChild(xf)

            mat = coin.SoMaterial()
            mat.diffuseColor.setValue(0.95, 0.65, 0.10)
            mat.specularColor.setValue(0.45, 0.45, 0.45)
            mat.shininess = 0.55
            root.addChild(mat)

            geom_group = coin.SoSeparator()
            root.addChild(geom_group)
            sg.addChild(root)

            self.sg, self.root, self.xf, self.mat, self.geom_group = sg, root, xf, mat, geom_group
            self._geom_sig = None
            self._color_key = None
            return True
        except _GUI_ERRORS:
            self.detach()
            return False

    def _add_z_cylinder(self, radius, height, z_bottom):
        if height <= 1e-4 or radius <= 1e-4:
            return
        sep = coin.SoSeparator()
        tr = coin.SoTranslation()
        tr.translation.setValue(0.0, 0.0, float(z_bottom + 0.5 * height))
        sep.addChild(tr)
        # Coin3D SoCylinder is aligned along +Y; rotate +90 deg around +X to align with +Z
        rot = coin.SoRotation()
        rot.rotation.setValue(coin.SbVec3f(1.0, 0.0, 0.0), float(0.5 * math.pi))
        sep.addChild(rot)
        cyl = coin.SoCylinder()
        cyl.radius = float(radius)
        cyl.height = float(height)
        sep.addChild(cyl)
        self.geom_group.addChild(sep)

    def set_geometry(self, tool_rad=2.5, flute_len=25.0, shank_len=35.0, is_ball=False):
        if self.geom_group is None and not self.attach():
            return
        r = max(0.05, float(tool_rad))
        fl = max(0.5, float(flute_len))
        sl = max(1.0, float(shank_len))
        sig = (round(r, 3), round(fl, 3), round(sl, 3), bool(is_ball))
        if self._geom_sig == sig:
            return
        self._geom_sig = sig
        self.geom_group.removeAllChildren()

        if is_ball and fl > r:
            b_sep = coin.SoSeparator()
            b_tr = coin.SoTranslation()
            b_tr.translation.setValue(0.0, 0.0, r)
            b_sep.addChild(b_tr)
            sph = coin.SoSphere()
            sph.radius = r
            b_sep.addChild(sph)
            self.geom_group.addChild(b_sep)
            self._add_z_cylinder(r, fl - r, r)
        else:
            self._add_z_cylinder(r, fl, 0.0)

        self._add_z_cylinder(max(r * 1.4, r + 1.5), sl, fl)

    def set_placement(self, px, py, pz, rot_quat):
        if self.xf is None:
            return
        try:
            self.xf.translation.setValue(float(px), float(py), float(pz))
            self.xf.rotation.setValue(
                float(rot_quat[0]), float(rot_quat[1]), float(rot_quat[2]), float(rot_quat[3])
            )
        except _GUI_ERRORS:
            pass

    def set_color(self, is_rapid, is_crash):
        key = (bool(is_rapid), bool(is_crash))
        if self.mat is None or self._color_key == key:
            return
        self._color_key = key
        try:
            if is_crash:
                self.mat.diffuseColor.setValue(1.0, 0.1, 0.1)
            elif is_rapid:
                self.mat.diffuseColor.setValue(0.2, 0.75, 1.0)
            else:
                self.mat.diffuseColor.setValue(0.95, 0.65, 0.10)
        except _GUI_ERRORS:
            pass

    def detach(self):
        if self.geom_group is not None:
            try:
                self.geom_group.removeAllChildren()
            except _GUI_ERRORS:
                pass
        if self.sg is not None and self.root is not None:
            try:
                self.sg.removeChild(self.root)
            except _GUI_ERRORS:
                pass
        self.sg = self.root = self.xf = self.mat = self.geom_group = None
        self._geom_sig = self._color_key = None


# =============================================================================
# 5. HYBRID EXACT ANALYTICAL CAD GOUGE & STOCK INSPECTION
# =============================================================================

def _subdivide_triangles_np(tri_pts, max_edge_mm=1.0, max_iters=4, max_tris=120000):
    """Uniformly subdivide large CAD triangles so flat floors & walls have dense SDF coverage."""
    if tri_pts is None or tri_pts.shape[0] == 0:
        return _EMPTY_TRIS

    tris = np.asarray(tri_pts, dtype=np.float32)
    lim2 = float(max(max_edge_mm, 0.25)) ** 2
    for _ in range(int(max_iters)):
        if tris.shape[0] >= max_tris:
            break
        v0, v1, v2 = tris[:, 0, :], tris[:, 1, :], tris[:, 2, :]
        e01 = np.sum((v1 - v0) ** 2, axis=1)
        e12 = np.sum((v2 - v1) ** 2, axis=1)
        e20 = np.sum((v0 - v2) ** 2, axis=1)
        need = np.maximum(np.maximum(e01, e12), e20) > lim2
        if not np.any(need):
            break

        keep, sp = tris[~need], tris[need]
        if keep.shape[0] + sp.shape[0] * 4 > max_tris:
            break
        a, b, c = sp[:, 0, :], sp[:, 1, :], sp[:, 2, :]
        mab, mbc, mca = 0.5 * (a + b), 0.5 * (b + c), 0.5 * (c + a)
        tris = np.concatenate(
            (
                keep,
                np.stack((a, mab, mca), axis=1),
                np.stack((mab, b, mbc), axis=1),
                np.stack((mca, mbc, c), axis=1),
                np.stack((mab, mbc, mca), axis=1),
            ),
            axis=0,
        )
    return tris


def _collect_job_model_triangles(job, doc, max_edge_mm=1.0, deflection=0.01):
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
        except _GUI_ERRORS:
            continue

    if not tri_chunks:
        return _EMPTY_TRIS
    return _subdivide_triangles_np(np.concatenate(tri_chunks, axis=0), max_edge_mm=max_edge_mm)


def _extract_carved_cut_segments(frames, carved_count):
    """Merge carved cutting (G1) frames into minimal exact swept/stamped cutter segments.

    Excludes G0 rapid moves so rapid collisions remain reported separately from cut gouges.
    """
    if not frames or carved_count <= 0:
        return []
    end_lim = min(int(carved_count), len(frames)) - 1
    segs = []
    i = 0
    while i <= end_lim:
        f = frames[i]
        if f.is_rapid:
            i += 1
            continue
        sx, sy, sz, ex, ey, ez, vx, vy, vz, j, prev_rot_mid = _find_collinear_run(
            frames, i, end_lim, line_tol_mm=0.005, max_step_mm=1.25, include_rot_mid=True
        )
        tool_rad = float(f.tool_rad)
        is_ball = bool(f.is_ball)
        if prev_rot_mid is not None:
            mx_p, my_p, mz_p, mvx, mvy, mvz = prev_rot_mid
            segs.append((mx_p, my_p, mz_p, mx_p, my_p, mz_p, mvx, mvy, mvz, tool_rad, is_ball))
        segs.append((sx, sy, sz, ex, ey, ez, vx, vy, vz, tool_rad, is_ball))
        i = j + 1
    return segs


def _eval_exact_cutter_penetration(pts, segments, flute_len):
    """Exact analytical maximum cutter penetration depth (>= 0.0 mm) at (M, 3) float32 points.

    Eliminates voxel trilinear corner-averaging false positives completely while detecting
    true gouges to sub-micron accuracy across flat, ball-nose, swept, and 5-axis cuts.
    """
    m = int(pts.shape[0])
    out = np.zeros(m, dtype=np.float32)
    if m == 0 or not segments:
        return out

    order = np.argsort(pts[:, 0], kind="mergesort")
    px = np.ascontiguousarray(pts[order, 0], dtype=np.float32)
    py = np.ascontiguousarray(pts[order, 1], dtype=np.float32)
    pz = np.ascontiguousarray(pts[order, 2], dtype=np.float32)
    pen_s = np.zeros(m, dtype=np.float32)

    h = float(flute_len)
    f_h = np.float32(h)
    f_third = np.float32(1.0 / 3.0)

    g_x0, g_x1 = float(px[0]), float(px[-1])
    g_y0, g_y1 = float(np.min(py)), float(np.max(py))
    g_z0, g_z1 = float(np.min(pz)), float(np.max(pz))

    for sx, sy, sz, ex, ey, ez, vx, vy, vz, r, is_ball in segments:
        pad = r + 1e-3
        vhx, vhy, vhz = vx * h, vy * h, vz * h
        x0, x1 = min(sx, ex, sx + vhx, ex + vhx) - pad, max(sx, ex, sx + vhx, ex + vhx) + pad
        if x1 < g_x0 or x0 > g_x1:
            continue
        y0, y1 = min(sy, ey, sy + vhy, ey + vhy) - pad, max(sy, ey, sy + vhy, ey + vhy) + pad
        if y1 < g_y0 or y0 > g_y1:
            continue
        z0, z1 = min(sz, ez, sz + vhz, ez + vhz) - pad, max(sz, ez, sz + vhz, ez + vhz) + pad
        if z1 < g_z0 or z0 > g_z1:
            continue

        lo = int(np.searchsorted(px, x0, side="left"))
        hi = int(np.searchsorted(px, x1, side="right"))
        if lo >= hi:
            continue

        sy_sl, sz_sl = py[lo:hi], pz[lo:hi]
        mask = (sy_sl >= y0) & (sy_sl <= y1) & (sz_sl >= z0) & (sz_sl <= z1)
        if not np.any(mask):
            continue
        loc_idx = np.flatnonzero(mask) + lo

        qx = px[loc_idx] - np.float32(sx)
        qy = py[loc_idx] - np.float32(sy)
        qz = pz[loc_idx] - np.float32(sz)

        f_r = np.float32(r)
        f_r2 = f_r * f_r
        f_vx, f_vy, f_vz = np.float32(vx), np.float32(vy), np.float32(vz)
        use_ball = bool(is_ball and h > r)

        Dx, Dy, Dz = ex - sx, ey - sy, ez - sz
        dd = Dx * Dx + Dy * Dy + Dz * Dz

        q_dot_v = qx * f_vx + qy * f_vy + qz * f_vz
        q2 = qx * qx + qy * qy + qz * qz
        q_perp2 = q2 - q_dot_v * q_dot_v
        np.maximum(q_perp2, _F32_ZERO, out=q_perp2)

        if dd < 1e-8:
            in_m = (q_perp2 < f_r2) & (q_dot_v > _F32_ZERO) & (q_dot_v < f_h)
            if np.any(in_m):
                ii = loc_idx[in_m]
                pen = _cutter_penetration_from_tr(q_perp2[in_m], q_dot_v[in_m], f_r, f_h, use_ball)
                pen_s[ii] = np.maximum(pen_s[ii], pen)
            continue

        d_par = Dx * vx + Dy * vy + Dz * vz
        Dpx, Dpy, Dpz = Dx - d_par * vx, Dy - d_par * vy, Dz - d_par * vz
        dp2 = max(0.0, Dpx * Dpx + Dpy * Dpy + Dpz * Dpz)

        if abs(d_par) < 1e-5:
            in_ax = (q_dot_v > _F32_ZERO) & (q_dot_v < f_h)
            if not np.any(in_ax):
                continue
            ii0 = loc_idx[in_ax]
            qv_a = q_dot_v[in_ax]
            q_dot_Dp = qx[in_ax] * np.float32(Dpx) + qy[in_ax] * np.float32(Dpy) + qz[in_ax] * np.float32(Dpz)
            u = np.clip(q_dot_Dp * np.float32(1.0 / dp2), _F32_ZERO, _F32_ONE)
            r2_u = q_perp2[in_ax] - _F32_TWO * u * q_dot_Dp + u * u * np.float32(dp2)
            in_r = r2_u < f_r2
            if np.any(in_r):
                ii = ii0[in_r]
                pen = _cutter_penetration_from_tr(
                    np.maximum(_F32_ZERO, r2_u[in_r]), qv_a[in_r], f_r, f_h, use_ball
                )
                pen_s[ii] = np.maximum(pen_s[ii], pen)
        elif dp2 < 1e-8:
            t_min_sw = np.float32(min(0.0, d_par))
            t_max_sw = np.float32(max(h, h + d_par))
            in_m = (q_perp2 < f_r2) & (q_dot_v > t_min_sw) & (q_dot_v < t_max_sw)
            if np.any(in_m):
                ii = loc_idx[in_m]
                pen = _cutter_penetration_from_tr(
                    q_perp2[in_m], q_dot_v[in_m], f_r, t_max_sw, use_ball, t_min=t_min_sw
                )
                pen_s[ii] = np.maximum(pen_s[ii], pen)
        else:
            f_dpar = np.float32(d_par)
            f_dp2 = np.float32(dp2)
            f_dd = np.float32(dd)
            f_inv_dd = np.float32(1.0 / dd)
            q_dot_Dp = qx * np.float32(Dpx) + qy * np.float32(Dpy) + qz * np.float32(Dpz)
            s_orth2 = q_perp2 - (q_dot_Dp * q_dot_Dp) * np.float32(1.0 / dp2)
            t_lo_glob = np.float32(min(0.0, d_par))
            t_hi_glob = np.float32(max(h, h + d_par))
            corridor = (s_orth2 < f_r2) & (q_dot_v > t_lo_glob) & (q_dot_v < t_hi_glob)
            if not np.any(corridor):
                continue

            ii_c = loc_idx[corridor]
            qv_c, q2_c = q_dot_v[corridor], q2[corridor]
            qp2_c, qDp_c = q_perp2[corridor], q_dot_Dp[corridor]
            s_o2_c = np.maximum(_F32_ZERO, s_orth2[corridor])

            u_perp = qDp_c * np.float32(1.0 / dp2)
            t_lo = f_r if use_ball else _F32_ZERO
            inv_dp = np.float32(1.0 / d_par)
            u_lo_raw = (qv_c - t_lo) * inv_dp
            u_hi_raw = (qv_c - f_h) * inv_dp
            u_a0 = np.clip(np.minimum(u_lo_raw, u_hi_raw), _F32_ZERO, _F32_ONE)
            u_a1 = np.clip(np.maximum(u_lo_raw, u_hi_raw), _F32_ZERO, _F32_ONE)

            chord = np.sqrt(np.maximum(_F32_ZERO, f_r2 - s_o2_c))
            du_r = chord * np.float32(1.0 / math.sqrt(dp2))
            ov0 = np.maximum(u_a0, np.clip(u_perp - du_r, _F32_ZERO, _F32_ONE))
            ov1 = np.minimum(u_a1, np.clip(u_perp + du_r, _F32_ZERO, _F32_ONE))
            in_cyl = ov1 > ov0
            if np.any(in_cyl):
                ii_cy = ii_c[in_cyl]
                qv_y, qp2_y, qDp_y = qv_c[in_cyl], qp2_c[in_cyl], qDp_c[in_cyl]
                a_t, b_t = ov0[in_cyl], ov1[in_cyl]

                def _cyl_pen(u_v):
                    t_u = qv_y - u_v * f_dpar
                    r2_u = np.maximum(_F32_ZERO, qp2_y - _F32_TWO * u_v * qDp_y + u_v * u_v * f_dp2)
                    if use_ball:
                        return np.minimum(f_r - np.sqrt(r2_u), f_h - t_u)
                    return np.minimum(f_r - np.sqrt(r2_u), np.minimum(t_u, f_h - t_u))

                for _ in range(10):
                    m1 = a_t + f_third * (b_t - a_t)
                    m2 = b_t - f_third * (b_t - a_t)
                    go_right = _cyl_pen(m1) < _cyl_pen(m2)
                    a_t = np.where(go_right, m1, a_t)
                    b_t = np.where(go_right, b_t, m2)
                pen_s[ii_cy] = np.maximum(pen_s[ii_cy], _cyl_pen(_F32_HALF * (a_t + b_t)))

            if use_ball:
                q_dot_D = qDp_c + qv_c * f_dpar
                u_b = np.clip((q_dot_D - f_r * f_dpar) * f_inv_dd, _F32_ZERO, _F32_ONE)
                dist2 = (
                    q2_c + f_r2 - _F32_TWO * f_r * qv_c
                    - _F32_TWO * u_b * (q_dot_D - f_r * f_dpar) + u_b * u_b * f_dd
                )
                in_b = dist2 < f_r2
                if np.any(in_b):
                    ii_b = ii_c[in_b]
                    pen_s[ii_b] = np.maximum(pen_s[ii_b], f_r - np.sqrt(np.maximum(_F32_ZERO, dist2[in_b])))

    out[order] = pen_s
    return out


def compute_hybrid_gouge_and_stock_distances(
    sdf_stock,
    tri_pts,
    frames=None,
    carved_count=0,
    flute_len=25.0,
):
    """Compute signed CAD distances with exact analytical gouge verification.

    Uses the SDF grid for Stock Left (d < 0) and as a broad-phase filter, then verifies all
    near-surface / positive points against exact analytical cutter geometry + initial stock bounds
    to eliminate voxel trilinear corner-averaging false gouges.
    """
    tris = np.asarray(tri_pts, dtype=np.float32)
    n_tris = int(tris.shape[0])
    if n_tris == 0:
        return None

    v0, v1, v2 = tris[:, 0, :], tris[:, 1, :], tris[:, 2, :]
    cross = np.cross(v1 - v0, v2 - v0)
    cross_len = np.linalg.norm(cross, axis=1)
    areas = (0.5 * cross_len).astype(np.float32)
    centroids = ((v0 + v1 + v2) / np.float32(3.0)).astype(np.float32)

    # Deduplicate shared triangle vertices + centroids so SDF & exact checks run ~3x faster
    flat_verts = np.ascontiguousarray(tris.reshape(-1, 3), dtype=np.float32)
    all_pts = np.ascontiguousarray(np.concatenate((flat_verts, centroids), axis=0), dtype=np.float32)
    n_fv = flat_verts.shape[0]

    raw_view = all_pts.view(np.dtype((np.void, all_pts.dtype.itemsize * 3))).ravel()
    _, uniq_idx, inv_idx = np.unique(raw_view, return_index=True, return_inverse=True)
    uniq_pts = np.ascontiguousarray(all_pts[uniq_idx], dtype=np.float32)

    d_uniq = sdf_stock.sample_sdf(uniq_pts)

    if frames is not None:
        cand_mask = d_uniq > np.float32(-0.45 * sdf_stock.res)
        if np.any(cand_mask):
            cand_idx = np.flatnonzero(cand_mask)
            cand_pts = uniq_pts[cand_idx]
            cut_segs = _extract_carved_cut_segments(frames, carved_count)
            pen_cut = _eval_exact_cutter_penetration(cand_pts, cut_segs, flute_len)
            pen_stock = np.maximum(_F32_ZERO, sdf_stock.sample_initial_stock_sdf(cand_pts))
            true_gouge = np.maximum(pen_cut, pen_stock)

            d_c = d_uniq[cand_idx]
            d_uniq[cand_idx] = np.where(
                true_gouge > np.float32(1e-4),
                true_gouge,
                np.minimum(d_c, _F32_ZERO),
            )

    d_mapped = d_uniq[inv_idx]
    safe_len = np.where(cross_len > 1e-8, cross_len, 1.0)
    normals = (cross / safe_len[:, None]).astype(np.float32)
    biased_tris = tris + normals[:, None, :] * np.float32(0.015)

    return {
        "d_verts": d_mapped[:n_fv].reshape(n_tris, 3),
        "d_cent": d_mapped[n_fv:],
        "areas": areas,
        "biased_tris": biased_tris,
    }


def _colorize_gouge_and_stock(dist_data, tol_mm=0.10):
    """Apply +/- tol_mm threshold & RGB heatmap coloring to precomputed signed distances."""
    d_verts, d_cent, areas = dist_data["d_verts"], dist_data["d_cent"], dist_data["areas"]
    n_tris = int(d_verts.shape[0])
    tol = max(0.01, float(tol_mm))

    d_all = np.concatenate((d_verts.ravel(), d_cent))
    max_gouge = float(max(0.0, float(np.max(d_all))))
    max_stock = float(max(0.0, float(-np.min(d_all))))

    total_area = float(np.sum(areas))
    if total_area > 1e-9:
        pct_gouged = 100.0 * float(np.sum(areas[d_cent > tol])) / total_area
        pct_stock = 100.0 * float(np.sum(areas[d_cent < -tol])) / total_area
        pct_onspec = max(0.0, 100.0 - pct_gouged - pct_stock)
    else:
        pct_gouged = pct_onspec = pct_stock = 0.0

    d_flat = d_verts.ravel()
    colors = np.empty((d_flat.shape[0], 3), dtype=np.float32)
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

    return {
        "max_gouge_mm": max_gouge,
        "max_stock_mm": max_stock,
        "pct_gouged": pct_gouged,
        "pct_onspec": pct_onspec,
        "pct_stock": pct_stock,
        "vertex_colors": colors.reshape(n_tris, 3, 3),
        "biased_tris": dist_data["biased_tris"],
    }


def evaluate_sdf_gouge_and_stock(
    sdf_stock,
    tri_pts,
    tol_mm=0.10,
    frames=None,
    carved_count=0,
    flute_len=25.0,
):
    """Evaluate CAD gouge/stock stats & RGB heatmap (hybrid SDF + exact analytical cutter verification)."""
    dist_data = compute_hybrid_gouge_and_stock_distances(
        sdf_stock, tri_pts, frames=frames, carved_count=carved_count, flute_len=flute_len
    )
    if dist_data is None:
        return None
    return _colorize_gouge_and_stock(dist_data, tol_mm=tol_mm)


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
            self.sg, self.root, self.active = sg, root, True
            return True
        except _GUI_ERRORS:
            self.detach()
            return False

    def detach(self):
        if self.sg is not None and self.root is not None:
            try:
                self.sg.removeChild(self.root)
            except _GUI_ERRORS:
                pass
        self.sg = self.root = None
        self.active = False


# =============================================================================
# 6. REAL-TIME SIMULATOR DIALOG + SPINDLE-LOCKED TRUNNION CAMERA
# =============================================================================

def _detect_job_machine_mode(job):
    """Return the first active op's MachineMode from job, or '5Axis_AC'."""
    if not job or not hasattr(job, "Operations"):
        return "5Axis_AC"
    for op in getattr(job.Operations, "Group", []):
        if getattr(op, "Active", True) and hasattr(op, "MachineMode"):
            mm = str(getattr(op, "MachineMode", ""))
            if mm in kinematics.MACHINE_PROFILES:
                return mm
    return "5Axis_AC"


def _detect_job_pivot_length(job):
    """Inspect active operations in job and return (pivot_len, has_mismatch)."""
    if not job or not hasattr(job, "Operations"):
        return 0.0, False
    found = []
    for op in getattr(job.Operations, "Group", []):
        if getattr(op, "Active", True) and hasattr(op, "PivotLength"):
            try:
                found.append(round(float(op.PivotLength), 4))
            except (TypeError, ValueError):
                pass
    if not found:
        return 0.0, False
    mismatch = len(set(found)) > 1
    non_zero = [v for v in found if abs(v) > 1e-6]
    return (non_zero[0] if non_zero else found[0]), mismatch


def _get_stock_bounds_from_moves(job, moves, pivot_len=0.0, machine_mode="5Axis_AC"):
    """Fast stock bounds lookup from Job.Stock, or inferred from raw move endpoints before frame interpolation."""
    bbox = cam_common.get_stock_bbox_tuple(job)
    if bbox is not None:
        return bbox
    if moves:
        def _collect(include_rapids):
            pts = []
            for m in moves:
                if (not include_rapids) and m.get("is_rapid", False):
                    continue
                mm = m.get("machine_mode", machine_mode) or machine_mode
                p, _ = inverse_machine_pose(
                    m.get("a1", 0.0), m.get("b1", 0.0), m.get("c1", 0.0),
                    m["x1"], m["y1"], m["z1"],
                    pivot_len=pivot_len, machine_mode=mm, use_rtcp=bool(m.get("rtcp", False)),
                )
                pts.append(p)
            return pts

        pts = _collect(include_rapids=False) or _collect(include_rapids=True)
        if pts:
            xs, ys, zs = [p[0] for p in pts], [p[1] for p in pts], [p[2] for p in pts]
            pad = 10.0
            return (min(xs) - pad, max(xs) + pad, min(ys) - pad, max(ys) + pad, min(zs) - 5.0, max(zs) + pad)
    return (-50.0, 50.0, -30.0, 30.0, 0.0, 30.0)


def _compute_adaptive_step_mm(actual_res, min_tool_rad):
    """Compute scallop-safe frame spacing tied to the actual auto-scaled grid resolution and tool radius."""
    r_grid = max(float(actual_res), 0.10)
    r_tool = max(float(min_tool_rad), 0.25)
    scallop_step = math.sqrt(max(0.02, r_grid * r_tool))
    return max(r_grid * 1.15, min(scallop_step, max(r_grid * 2.5, 0.65), 1.0))


def _make_cutter_shape(tool_rad=2.5, flute_len=25.0, shank_len=35.0, is_ball=False):
    """Build a visual cutter compound (ball or flat flute + holder collar) with tip at (0,0,0), axis +Z."""
    collar = Part.makeCylinder(
        max(tool_rad * 1.4, tool_rad + 1.5),
        shank_len,
        App.Vector(0, 0, flute_len),
        App.Vector(0, 0, 1),
    )
    if is_ball and flute_len > tool_rad:
        tip_ball = Part.makeSphere(tool_rad, App.Vector(0, 0, tool_rad))
        flute = Part.makeCylinder(
            tool_rad, flute_len - tool_rad, App.Vector(0, 0, tool_rad), App.Vector(0, 0, 1)
        )
        return Part.makeCompound([tip_ball, flute, collar])
    flute = Part.makeCylinder(tool_rad, flute_len, App.Vector(0, 0, 0), App.Vector(0, 0, 1))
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


_CAMERA_MODES = (
    ("iso_fr", "Machine View — Front-Right (Spindle Vertical)"),
    ("iso_fl", "Machine View — Front-Left (Spindle Vertical)"),
    ("side_front", "Machine View — Low Front/Side (Spindle Vertical)"),
    ("follow_tip", "Follow Cutter Tip (Spindle Vertical)"),
    ("custom_lock", "Custom Locked Angle (Set Current View)"),
    ("free", "Free Camera (Part Fixed)"),
)

_STOCK_COLOR_PRESETS = (
    ("Steel Blue", (0.60, 0.75, 0.90)),
    ("Brushed Aluminum", (0.78, 0.80, 0.84)),
    ("Brass / Bronze", (0.82, 0.68, 0.34)),
    ("Dark Steel", (0.36, 0.40, 0.46)),
    ("Machinable Wax", (0.20, 0.56, 0.72)),
    ("High-Contrast Orange", (0.88, 0.45, 0.20)),
)

_GRID_RESOLUTIONS = (
    (0.75, "0.75 mm (Fast Live)"),
    (0.50, "0.50 mm (Balanced)"),
    (0.35, "0.35 mm (Fine)"),
    (0.25, "0.25 mm (Ultra)"),
    (0.20, "0.20 mm (Inspect)"),
    (0.10, "0.10 mm (Micro)"),
)
_DEFAULT_GRID_RES = 0.20


class FiveAxisSimDialog(QtWidgets.QDialog):
    """Non-modal real-time 5-axis SDF simulator panel."""

    _TICK_BUDGET_S = 0.016
    _TICK_TARGET_MS = 30.0
    _TICK_MIN_YIELD_MS = 12
    _SCRUB_BUDGET_S = 0.028
    _SCRUB_YIELD_MS = 10
    _SCRUB_MESH_REFRESH_S = 0.45
    _COIN_MESH_REFRESH_S = 0.04
    _FALLBACK_MESH_REFRESH_S = 0.16

    def __init__(self, job=None):
        super().__init__(Gui.getMainWindow())
        self.setWindowTitle("My 5-Axis CAM — Real-Time SDF Simulator")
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
        self.stock_transparency = 12
        self.coin_renderer = _ChunkedCoinStockRenderer(
            color=self.stock_color, transparency=self.stock_transparency / 100.0
        )
        self.coin_cutter = _CoinCutterRenderer()
        self.heatmap_overlay = _GougeHeatmapOverlay()
        self._cached_model_tris = None
        self._cached_inspect_key = None
        self._cached_inspect_dist = None
        self.use_coin_live = False
        self.use_coin_cutter = False
        self.cutter_obj = None
        self.cur_cutter_sig = None
        self._last_cutter_color_key = None

        self.orig_cam_pos = None
        self.orig_cam_ori = None
        self.orig_cam_focal = None
        self.orig_cam_height = None
        self.trunnion_base_pos = None
        self.trunnion_base_ori = None
        self.cur_a = 0.0
        self.cur_b = 0.0
        self.cur_c = 0.0
        self.cur_machine_mode = "5Axis_AC"
        self.stock_center = App.Vector(0.0, 0.0, 0.0)
        self.stock_diag = 100.0

        self.is_playing = False
        self.last_mesh_refresh = 0.0
        self.timer = QtCore.QTimer(self)
        self.timer.setSingleShot(True)
        self.timer.timeout.connect(self._on_tick)

        self._scrub_target = None
        self._scrub_post_idx = None
        self._scrub_last_mesh = 0.0
        self.scrub_timer = QtCore.QTimer(self)
        self.scrub_timer.setSingleShot(True)
        self.scrub_timer.timeout.connect(self._on_scrub_tick)

        self._build_ui()
        self._save_original_camera()
        self._load_from_job()

    # ------------------------------------------------------------------
    # UI Construction
    # ------------------------------------------------------------------

    def _build_ui(self):
        layout = QtWidgets.QVBoxLayout(self)
        self._build_settings_section(layout)
        self._build_controls_section(layout)
        self._build_inspection_section(layout)
        self.close_btn = QtWidgets.QPushButton("Close Simulator")
        layout.addWidget(self.close_btn)
        self._connect_signals()
        self.btn_capture_cam.setVisible(False)
        self._update_color_swatch()

    def _build_settings_section(self, layout):
        src_row = QtWidgets.QHBoxLayout()
        self.src_label = QtWidgets.QLabel("<b>Source:</b> Active CAM Job")
        src_row.addWidget(self.src_label, 1)
        self.btn_job = QtWidgets.QPushButton("Reload Job")
        self.btn_nc = QtWidgets.QPushButton("Load .nc File...")
        src_row.addWidget(self.btn_job)
        src_row.addWidget(self.btn_nc)
        layout.addLayout(src_row)

        self.settings_form = QtWidgets.QFormLayout()
        form = self.settings_form

        res_row = QtWidgets.QHBoxLayout()
        self.res_combo = QtWidgets.QComboBox()
        for val, label in _GRID_RESOLUTIONS:
            self.res_combo.addItem(label, val)
        default_idx = self.res_combo.findData(_DEFAULT_GRID_RES)
        self.res_combo.setCurrentIndex(default_idx if default_idx >= 0 else 0)
        self.res_combo.setToolTip(
            "SDF + Surface Nets uses per-chunk indexed Coin3D updates for smooth live playback.\n"
            "0.10 mm (Micro) auto-scales on very large blanks to stay within the 32M-node RAM cap."
        )
        self.res_note_lbl = QtWidgets.QLabel("")
        self.res_note_lbl.setStyleSheet("QLabel { color: #f59e0b; font-size: 11px; }")
        self.res_note_lbl.setVisible(False)
        res_row.addWidget(self.res_combo, 1)
        res_row.addWidget(self.res_note_lbl)
        form.addRow("Grid Resolution:", res_row)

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

        self.machine_mode_cb = QtWidgets.QComboBox()
        for val, label in kinematics.MACHINE_MODES:
            self.machine_mode_cb.addItem(label, val)
        self.machine_mode_cb.setCurrentIndex(0)
        self.machine_mode_cb.setToolTip(
            "Machine kinematic profile used to decode external .nc / .gcode files "
            "(CAM Job operations automatically use each operation's own Machine Profile)."
        )
        form.addRow("G-Code Machine Profile:", self.machine_mode_cb)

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

    def _build_controls_section(self, layout):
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

        spd_row = QtWidgets.QHBoxLayout()
        spd_row.addWidget(QtWidgets.QLabel("Speed:"))
        self.speed_slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.speed_slider.setRange(1, 50)
        self.speed_slider.setValue(6)
        self.speed_lbl = QtWidgets.QLabel("6x")
        spd_row.addWidget(self.speed_slider, 1)
        spd_row.addWidget(self.speed_lbl)
        layout.addLayout(spd_row)

        self.timeline = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.timeline.setRange(0, 0)
        layout.addWidget(self.timeline)

        self.dro_label = QtWidgets.QLabel("Ready.")
        self.dro_label.setStyleSheet(
            "QLabel { font-family: monospace; background: #0f172a; color: #e2e8f0; "
            "padding: 8px; border-radius: 4px; }"
        )
        layout.addWidget(self.dro_label)

        self.status_label = QtWidgets.QLabel("G0 Crashes: 0")
        self.status_label.setStyleSheet("QLabel { font-weight: bold; color: #16a34a; }")
        layout.addWidget(self.status_label)

    def _build_inspection_section(self, layout):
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

    def _connect_signals(self):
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
        self.machine_mode_cb.currentIndexChanged.connect(self._on_nc_machine_mode_changed)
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
        self.close_btn.clicked.connect(self.close)

    # ------------------------------------------------------------------
    # Small UI & State Helpers
    # ------------------------------------------------------------------

    def _set_form_row_visible(self, field_widget, visible):
        if ui_helpers is not None and hasattr(ui_helpers, "set_form_row_visible"):
            ui_helpers.set_form_row_visible(self.settings_form, field_widget, visible)
            return
        vis = bool(visible)
        if hasattr(self.settings_form, "setRowVisible"):
            try:
                self.settings_form.setRowVisible(field_widget, vis)
                return
            except _GUI_ERRORS:
                pass
        field_widget.setVisible(vis)
        lbl = self.settings_form.labelForField(field_widget)
        if lbl is not None:
            lbl.setVisible(vis)

    def _set_timeline_value(self, idx):
        self.timeline.blockSignals(True)
        self.timeline.setValue(int(idx))
        self.timeline.blockSignals(False)

    def _invalidate_inspection_cache(self):
        self._cached_inspect_key = None
        self._cached_inspect_dist = None

    def _sync_source_widgets(self):
        is_nc = bool(self.nc_filepath)
        self._set_form_row_visible(self.nc_dia_spin, is_nc)
        self._set_form_row_visible(self.machine_mode_cb, is_nc)
        self.ball_override_cb.setVisible(is_nc)

    def _update_color_swatch(self):
        r, g, b = (int(round(c * 255.0)) for c in self.stock_color)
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
            except _GUI_ERRORS:
                pass

    def _on_color_preset_changed(self):
        rgb = self.color_preset_cb.currentData()
        if rgb is None:
            self._pick_stock_color()
            return
        self.stock_color = tuple(float(c) for c in rgb)
        self._apply_stock_appearance()

    def _pick_stock_color(self):
        r, g, b = (int(round(c * 255.0)) for c in self.stock_color)
        chosen = QtWidgets.QColorDialog.getColor(QtGui.QColor(r, g, b), self, "Select Simulated Stock Color")
        if chosen.isValid():
            self.stock_color = (chosen.red() / 255.0, chosen.green() / 255.0, chosen.blue() / 255.0)
            self.color_preset_cb.blockSignals(True)
            self.color_preset_cb.setCurrentIndex(self.color_preset_cb.count() - 1)
            self.color_preset_cb.blockSignals(False)
            self._apply_stock_appearance()

    def _on_transparency_changed(self, val):
        self.stock_transparency = int(val)
        self.transp_lbl.setText(f"{self.stock_transparency}%")
        self._apply_stock_appearance()

    def _selected_res(self):
        val = self.res_combo.currentData()
        if val is not None:
            return float(val)
        idx = self.res_combo.currentIndex()
        if 0 <= idx < len(_GRID_RESOLUTIONS):
            return float(_GRID_RESOLUTIONS[idx][0])
        return _DEFAULT_GRID_RES

    # ------------------------------------------------------------------
    # Camera Controls
    # ------------------------------------------------------------------

    def _save_original_camera(self):
        try:
            cam = Gui.ActiveDocument.ActiveView.getCameraNode()
            p = cam.position.getValue().getValue()
            q = cam.orientation.getValue().getValue()
            self.orig_cam_pos = App.Vector(p[0], p[1], p[2])
            self.orig_cam_ori = App.Rotation(q[0], q[1], q[2], q[3])
            self.orig_cam_focal = float(cam.focalDistance.getValue()) if hasattr(cam, "focalDistance") else None
            self.orig_cam_height = float(cam.height.getValue()) if hasattr(cam, "height") else None
            self.trunnion_base_pos = App.Vector(p[0], p[1], p[2])
            self.trunnion_base_ori = App.Rotation(q[0], q[1], q[2], q[3])
        except _GUI_ERRORS:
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
            f = self.frames[min(max(0, self.frame_idx), len(self.frames) - 1)]
            self.cur_machine_mode = f.machine_mode
            self._update_trunnion_camera(
                f.a, f.b, f.c, p_tip=(f.px, f.py, f.pz), v_axis=(f.vx, f.vy, f.vz)
            )

    def _capture_trunnion_camera(self):
        """Capture current viewport angle relative to (cur_a, cur_b, cur_c) around (0,0,0)."""
        try:
            cam = Gui.ActiveDocument.ActiveView.getCameraNode()
            p = cam.position.getValue().getValue()
            q = cam.orientation.getValue().getValue()
            cur_pos = App.Vector(p[0], p[1], p[2])
            cur_ori = App.Rotation(q[0], q[1], q[2], q[3])

            r_fwd = kinematics.get_alignment_rotation(
                self.cur_a, self.cur_b, self.cur_c, machine_mode=self.cur_machine_mode
            )
            self.trunnion_base_pos = r_fwd.multVec(cur_pos)
            self.trunnion_base_ori = r_fwd.multiply(cur_ori)
            App.Console.PrintMessage("[My5AxisCAM] Captured custom spindle-locked camera angle.\n")
        except _GUI_ERRORS:
            pass

    def _update_trunnion_camera(self, a_deg, b_deg, c_deg, p_tip=None, v_axis=None):
        """Position Coin3D camera with spindle strictly vertical on screen (preserving user zoom)."""
        mode = self.cam_mode_cb.currentData() or "iso_fr"
        if mode == "free":
            return
        try:
            cam = Gui.ActiveDocument.ActiveView.getCameraNode()
            r_inv = kinematics.get_alignment_rotation(
                a_deg, b_deg, c_deg, machine_mode=self.cur_machine_mode
            ).inverted()

            if mode == "custom_lock":
                if self.trunnion_base_pos is None or self.trunnion_base_ori is None:
                    return
                new_pos = r_inv.multVec(self.trunnion_base_pos)
                new_ori = r_inv.multiply(self.trunnion_base_ori)
                cam.orientation.setValue(*new_ori.Q)
                cam.position.setValue(new_pos.x, new_pos.y, new_pos.z)
                return

            presets = {
                "iso_fr": (38.0, 28.0),
                "iso_fl": (-38.0, 28.0),
                "side_front": (16.0, 16.0),
                "follow_tip": (35.0, 30.0),
            }
            az_deg, el_deg = presets.get(mode, (38.0, 28.0))
            az, el = math.radians(az_deg), math.radians(el_deg)

            dir_mach = App.Vector(math.sin(az) * math.cos(el), -math.cos(az) * math.cos(el), math.sin(el))
            dir_part = r_inv.multVec(dir_mach)
            dir_part.normalize()

            up_part = App.Vector(*v_axis) if v_axis is not None else r_inv.multVec(App.Vector(0.0, 0.0, 1.0))
            if up_part.Length < 1e-6:
                up_part = App.Vector(0.0, 0.0, 1.0)
            else:
                up_part.normalize()

            if mode == "follow_tip" and p_tip is not None:
                flute_off = min(max(self.flute_spin.value() * 0.25, 3.0), 12.0)
                target = App.Vector(*p_tip) + (up_part * flute_off)
            else:
                target = App.Vector(self.stock_center)

            default_dist = max(120.0, self.stock_diag * 2.2)
            cur_focal = float(cam.focalDistance.getValue()) if hasattr(cam, "focalDistance") else default_dist
            dist = cur_focal if (25.0 <= cur_focal <= 5000.0) else default_dist

            new_pos = target + (dir_part * dist)
            new_ori = _make_lookat_rotation(new_pos, target, up_part)
            cam.orientation.setValue(*new_ori.Q)
            cam.position.setValue(new_pos.x, new_pos.y, new_pos.z)
            if hasattr(cam, "focalDistance"):
                cam.focalDistance.setValue(dist)
        except _GUI_ERRORS:
            pass

    def _restore_original_camera(self):
        if self.orig_cam_pos is None or self.orig_cam_ori is None:
            return
        try:
            cam = Gui.ActiveDocument.ActiveView.getCameraNode()
            cam.orientation.setValue(*self.orig_cam_ori.Q)
            cam.position.setValue(self.orig_cam_pos.x, self.orig_cam_pos.y, self.orig_cam_pos.z)
            if self.orig_cam_focal is not None and hasattr(cam, "focalDistance"):
                cam.focalDistance.setValue(self.orig_cam_focal)
            if self.orig_cam_height is not None and hasattr(cam, "height"):
                cam.height.setValue(self.orig_cam_height)
        except _GUI_ERRORS:
            pass

    # ------------------------------------------------------------------
    # Scene Objects & Mesh Sync
    # ------------------------------------------------------------------

    def _ensure_scene_objects(self, init_tool_rad=2.5, init_is_ball=False):
        if not self.doc:
            return
        self.use_coin_live = bool(App.GuiUp and coin is not None and self.coin_renderer.attach())

        if self.use_coin_live:
            if self.mesh_obj is not None and self.doc.getObject(self.mesh_obj.Name) is not None:
                try:
                    self.doc.removeObject(self.mesh_obj.Name)
                except _GUI_ERRORS:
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

        self.use_coin_cutter = bool(App.GuiUp and coin is not None and self.coin_cutter.attach())
        if self.use_coin_cutter:
            if self.cutter_obj is not None and self.doc.getObject(self.cutter_obj.Name) is not None:
                try:
                    self.doc.removeObject(self.cutter_obj.Name)
                except _GUI_ERRORS:
                    pass
            self.cutter_obj = None
        else:
            self.coin_cutter.detach()
            if self.cutter_obj is None or self.doc.getObject(self.cutter_obj.Name) is None:
                self.cutter_obj = self.doc.addObject("Part::Feature", "Sim5Axis_Cutter")
                self.cutter_obj.Label = "Sim5Axis_Cutter"
                if App.GuiUp and self.cutter_obj.ViewObject:
                    self.cutter_obj.ViewObject.ShapeColor = (0.95, 0.65, 0.10)
                    self.cutter_obj.ViewObject.Transparency = 0

        self._last_cutter_color_key = None
        self._update_cutter_geometry(init_tool_rad, init_is_ball)

    def _on_nc_dia_changed(self):
        if self.nc_filepath:
            self._rebuild_sim_from_current_source()

    def _on_nc_machine_mode_changed(self):
        if self.nc_filepath:
            self._rebuild_sim_from_current_source()

    def _on_flute_changed(self):
        self._invalidate_inspection_cache()
        if self.cur_cutter_sig is not None:
            self._update_cutter_geometry(self.cur_cutter_sig[0], is_ball=self.cur_cutter_sig[2])

    def _update_cutter_geometry(self, tool_rad, is_ball=False):
        flute_len = float(self.flute_spin.value())
        sig = (round(float(tool_rad), 3), round(flute_len, 3), bool(is_ball))
        if self.use_coin_cutter:
            self.coin_cutter.set_geometry(
                tool_rad=tool_rad, flute_len=flute_len, shank_len=35.0, is_ball=bool(is_ball)
            )
            self.cur_cutter_sig = sig
            return
        if self.cutter_obj is not None and self.cur_cutter_sig != sig:
            self.cutter_obj.Shape = _make_cutter_shape(
                tool_rad=tool_rad, flute_len=flute_len, is_ball=bool(is_ball)
            )
            self.cur_cutter_sig = sig

    def _set_cutter_color(self, is_rapid, is_crash):
        if self.use_coin_cutter:
            self.coin_cutter.set_color(is_rapid, is_crash)
            return
        key = (bool(is_rapid), bool(is_crash))
        if self._last_cutter_color_key == key:
            return
        self._last_cutter_color_key = key
        if not (App.GuiUp and self.cutter_obj and self.cutter_obj.ViewObject):
            return
        if is_crash:
            self.cutter_obj.ViewObject.ShapeColor = (1.0, 0.1, 0.1)
        elif is_rapid:
            self.cutter_obj.ViewObject.ShapeColor = (0.2, 0.75, 1.0)
        else:
            self.cutter_obj.ViewObject.ShapeColor = (0.95, 0.65, 0.10)

    def _update_cutter_placement(self, px, py, pz, a_deg, b_deg, c_deg):
        rot = kinematics.get_alignment_rotation(
            a_deg, b_deg, c_deg, machine_mode=self.cur_machine_mode
        ).inverted()
        if self.use_coin_cutter:
            self.coin_cutter.set_placement(px, py, pz, rot.Q)
            return
        if self.cutter_obj is not None:
            self.cutter_obj.Placement = App.Placement(App.Vector(px, py, pz), rot)

    def _refresh_mesh(self, force=False):
        if self.voxel is None or (not force and not self.voxel.dirty):
            return
        if self.use_coin_live and hasattr(self.voxel, "pop_dirty_chunk_meshes"):
            self.coin_renderer.update_chunks(self.voxel.pop_dirty_chunk_meshes())
            self.last_mesh_refresh = time.perf_counter()
            return
        if self.mesh_obj is None:
            return
        tris = self.voxel.extract_exposed_tris()
        self.mesh_obj.Mesh = Mesh.Mesh(tris.tolist()) if tris.size > 0 else Mesh.Mesh()
        self.voxel.dirty = False
        self.last_mesh_refresh = time.perf_counter()

    # ------------------------------------------------------------------
    # Source Loading & Grid Rebuild
    # ------------------------------------------------------------------

    def _load_from_job(self):
        self._stop_play()
        self._stop_scrub(refresh=False)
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
        job_mm = _detect_job_machine_mode(self.job)
        idx_mm = self.machine_mode_cb.findData(job_mm)
        if idx_mm >= 0 and idx_mm != self.machine_mode_cb.currentIndex():
            self.machine_mode_cb.blockSignals(True)
            self.machine_mode_cb.setCurrentIndex(idx_mm)
            self.machine_mode_cb.blockSignals(False)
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
        self._stop_scrub(refresh=False)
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
        self._stop_scrub(refresh=False)
        self._clear_gouge_inspection()
        self._cached_model_tris = None
        self._invalidate_inspection_cache()
        res = self._selected_res()
        force_ball = self.ball_override_cb.isChecked()
        sel_mm = self.machine_mode_cb.currentData() or "5Axis_AC"
        self.cur_machine_mode = sel_mm
        piv_val = float(self.pivot_spin.value())

        # If Job.Stock is known upfront, build the SDF grid first so actual auto-scaled
        # voxel resolution drives both arc linearization and frame interpolation spacing.
        stock_bbox = cam_common.get_stock_bbox_tuple(self.job)
        stock_cyl = cam_common.get_stock_cylinder_info(self.job)
        if stock_bbox is not None:
            self.voxel = SDFSurfaceNetStock(*stock_bbox, res=res, cyl_info=stock_cyl)
            eff_res = self.voxel.res
        else:
            self.voxel = None
            eff_res = res
        arc_step = max(eff_res * 0.90, 0.15)

        if self.nc_filepath:
            self.all_moves = parse_nc_file(
                self.nc_filepath,
                default_tool_rad=self.nc_dia_spin.value() / 2.0,
                default_is_ball=force_ball,
                step_mm=arc_step,
                machine_mode=sel_mm,
            )
        elif self.job:
            self.all_moves = extract_job_moves(
                self.job, step_mm=arc_step, force_ball=force_ball, default_machine_mode=sel_mm
            )
        else:
            self.all_moves = []

        prev_op_sel = self.op_combo.currentData() if hasattr(self, "op_combo") else None
        unique_ops = list(dict.fromkeys(m["op_label"] for m in self.all_moves))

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

        if self.voxel is None:
            bounds = _get_stock_bounds_from_moves(
                self.job, self.moves, pivot_len=piv_val, machine_mode=sel_mm
            )
            self.voxel = SDFSurfaceNetStock(*bounds, res=res, cyl_info=stock_cyl)
            eff_res = self.voxel.res
        else:
            bounds = stock_bbox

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

        cut_rads = [float(m["tool_rad"]) for m in self.moves if m.get("tool_rad", 0.0) > 0.0]
        min_tool_rad = min(cut_rads) if cut_rads else (self.nc_dia_spin.value() / 2.0)
        step_mm = _compute_adaptive_step_mm(eff_res, min_tool_rad)

        self.frames = build_sim_frames(
            self.moves, pivot_len=piv_val, step_mm=step_mm, step_deg=2.5, machine_mode=sel_mm
        )
        self.op_ranges = build_op_frame_ranges(self.frames)
        self._sync_op_buttons()

        if stock_cyl is not None:
            App.Console.PrintMessage(
                f"[My5AxisCAM Sim] Detected cylindrical Job.Stock "
                f"(R={stock_cyl['radius']:.2f} mm, H={2.0 * stock_cyl['half_len']:.2f} mm).\n"
            )
        if self.voxel.res > res + 1e-4:
            self.res_note_lbl.setText(f"(actual: {self.voxel.res:.2f} mm)")
            self.res_note_lbl.setToolTip(
                f"Auto-scaled from {res:.2f} mm to {self.voxel.res:.3f} mm to stay within the "
                f"{SDFSurfaceNetStock.MAX_NODES:,}-node RAM cap."
            )
            self.res_note_lbl.setVisible(True)
            App.Console.PrintMessage(
                f"[My5AxisCAM Sim] Stock auto-scaled grid to {self.voxel.res:.3f} mm "
                f"(requested {res:.2f} mm, {SDFSurfaceNetStock.MAX_NODES:,} node cap).\n"
            )
        else:
            self.res_note_lbl.setText("")
            self.res_note_lbl.setVisible(False)

        init_rad = self.frames[0].tool_rad if self.frames else (self.nc_dia_spin.value() / 2.0)
        init_ball = self.frames[0].is_ball if self.frames else force_ball
        self._ensure_scene_objects(init_rad, init_ball)

        self.timeline.setRange(0, max(0, len(self.frames) - 1))
        self._reset_sim(skip_voxel_reset=True)

    # ------------------------------------------------------------------
    # Playback, Swept Batch Carving & Non-Blocking Scrubbing
    # ------------------------------------------------------------------

    def _reset_sim(self, skip_voxel_reset=False):
        self._stop_play()
        self._stop_scrub(refresh=False)
        self._clear_gouge_inspection()
        self._invalidate_inspection_cache()
        self.frame_idx = 0
        self.carved_count = 0
        self.crash_count = 0
        self.last_crash_line = None
        self.cur_a = self.cur_b = self.cur_c = 0.0
        if self.use_coin_live:
            self.coin_renderer.clear_chunks()
        if self.voxel is not None:
            if not skip_voxel_reset:
                self.voxel.reset()
            self._refresh_mesh(force=True)
        self._set_timeline_value(0)
        self._update_crash_status_label()
        if self.frames:
            self._display_frame(0, apply_voxel=False)
        else:
            self.dro_label.setText("No toolpath frames loaded.")

    def _toggle_play(self):
        if self._scrub_target is not None:
            self._stop_scrub(refresh=True)
        if self.is_playing:
            self._stop_play()
            return
        if not self.frames:
            return
        if self.frame_idx >= len(self.frames) - 1:
            self._reset_sim()
        if (self.cam_mode_cb.currentData() or "iso_fr") == "custom_lock":
            self._capture_trunnion_camera()
        self._clear_gouge_inspection()
        self.is_playing = True
        self.btn_play.setText("Pause")
        self.timer.start(0)

    def _stop_play(self):
        self.is_playing = False
        self.timer.stop()
        self.btn_play.setText("Play")

    def _stop_scrub(self, refresh=False):
        was_active = self._scrub_target is not None
        self.scrub_timer.stop()
        self._scrub_target = None
        self._scrub_post_idx = None
        if hasattr(self, "btn_fast_end"):
            self.btn_fast_end.setText("Run to End")
        if was_active and refresh and self.frames:
            self._refresh_mesh(force=True)
            disp_idx = max(0, min(self.carved_count - 1, len(self.frames) - 1))
            self.frame_idx = self.carved_count
            self._set_timeline_value(disp_idx)
            self._display_frame(disp_idx, apply_voxel=False)
            self._update_crash_status_label()

    def _update_crash_status_label(self):
        if self.crash_count > 0:
            self.status_label.setText(f"G0 CRASHES: {self.crash_count}")
            self.status_label.setStyleSheet("QLabel { font-weight: bold; color: #dc2626; }")
        else:
            self.status_label.setText("G0 Crashes: 0")
            self.status_label.setStyleSheet("QLabel { font-weight: bold; color: #16a34a; }")

    def _step_carve_frame(self, idx, flute_len, log_crashes=True):
        """Apply voxel carving / G0 crash check for one frame without touching UI or scene."""
        if self.voxel is None:
            return False, False
        f = self.frames[idx]
        if idx + 1 > self.carved_count:
            self.carved_count = idx + 1
        hit = self.voxel.apply_cutter(
            (f.px, f.py, f.pz),
            (f.vx, f.vy, f.vz),
            f.tool_rad,
            flute_len,
            is_rapid=f.is_rapid,
            is_ball=f.is_ball,
            g0_tip_margin=0.15,
        )
        crashed = False
        is_new_crash = False
        if f.is_rapid and hit:
            crashed = True
            if self.last_crash_line != (f.op_label, f.line_no):
                is_new_crash = True
                self.crash_count += 1
                self.last_crash_line = (f.op_label, f.line_no)
                if log_crashes:
                    rw_c = kinematics.format_rotary_words(f.a, f.b, f.c, machine_mode=f.machine_mode, decimals=1)
                    rot_log = " ".join(f"{k}{v:.1f}" for k, v in rw_c.items())
                    App.Console.PrintError(
                        f"[My5AxisCAM Sim] G0 RAPID CRASH #{self.crash_count} in '{f.op_label}' "
                        f"(cmd #{f.line_no}): X{f.mx:.2f} Y{f.my:.2f} Z{f.mz:.2f} {rot_log}\n"
                    )
            if log_crashes:
                pause_hint = (
                    " — Paused (click Play to continue)"
                    if (is_new_crash and self.pause_crash_cb.isChecked())
                    else ""
                )
                self.status_label.setText(
                    f"G0 CRASHES: {self.crash_count} ({f.op_label} #{f.line_no}){pause_hint}"
                )
                self.status_label.setStyleSheet("QLabel { font-weight: bold; color: #dc2626; }")
        return crashed, is_new_crash

    def _carve_frame_batch(
        self,
        start_idx,
        max_end_idx,
        flute_len,
        time_budget_s=None,
        pause_on_crash=False,
        log_crashes=True,
    ):
        """Carve frames [start_idx .. max_end_idx], merging collinear constant-axis cuts into swept segments.

        Returns (next_idx, last_idx, last_crashed, paused_on_crash).
        """
        frames = self.frames
        voxel = self.voxel
        n_frames = len(frames)
        if voxel is None or start_idx >= n_frames or start_idx > max_end_idx:
            return start_idx, None, False, False

        end_lim = min(max_end_idx, n_frames - 1)
        t_start = time.perf_counter() if time_budget_s is not None else 0.0

        i = start_idx
        last_idx = None
        last_crashed = False
        paused_on_crash = False

        while i <= end_lim:
            f = frames[i]
            if f.is_rapid:
                crashed, is_new_crash = self._step_carve_frame(i, flute_len, log_crashes=log_crashes)
                last_idx, last_crashed = i, crashed
                i += 1
                if is_new_crash and pause_on_crash:
                    paused_on_crash = True
                    break
                if time_budget_s is not None and (time.perf_counter() - t_start) >= time_budget_s:
                    break
                continue

            sx, sy, sz, ex, ey, ez, vx, vy, vz, j, _ = _find_collinear_run(
                frames, i, end_lim, line_tol_mm=0.015, max_step_mm=1.25, include_rot_mid=False
            )
            seg_d2 = (ex - sx) ** 2 + (ey - sy) ** 2 + (ez - sz) ** 2
            if j > i or seg_d2 > (0.05 * 0.05):
                voxel.apply_cutter_swept(
                    (sx, sy, sz), (ex, ey, ez), (vx, vy, vz), f.tool_rad, flute_len, is_ball=f.is_ball
                )
            else:
                voxel.apply_cutter(
                    (ex, ey, ez), (vx, vy, vz), f.tool_rad, flute_len, is_rapid=False, is_ball=f.is_ball
                )

            if j + 1 > self.carved_count:
                self.carved_count = j + 1
            last_idx, last_crashed = j, False
            i = j + 1

            if time_budget_s is not None and (time.perf_counter() - t_start) >= time_budget_s:
                break

        return i, last_idx, last_crashed, paused_on_crash

    def _display_frame(self, idx, apply_voxel=True, crashed_override=False):
        f = self.frames[idx]
        self.cur_a, self.cur_b, self.cur_c = f.a, f.b, f.c
        self.cur_machine_mode = f.machine_mode

        crashed = bool(crashed_override)
        is_new_crash = False
        if apply_voxel:
            crashed, is_new_crash = self._step_carve_frame(idx, float(self.flute_spin.value()))

        self._update_cutter_geometry(f.tool_rad, is_ball=f.is_ball)
        self._update_cutter_placement(f.px, f.py, f.pz, f.a, f.b, f.c)
        self._update_trunnion_camera(f.a, f.b, f.c, p_tip=(f.px, f.py, f.pz), v_axis=(f.vx, f.vy, f.vz))
        self._set_cutter_color(f.is_rapid, crashed)

        rtcp_str = " [RTCP]" if f.rtcp else ""
        mode_str = ("G0 RAPID" if f.is_rapid else ("G1 BALL " if f.is_ball else "G1 FLAT ")) + rtcp_str
        rw = kinematics.format_rotary_words(f.a, f.b, f.c, machine_mode=f.machine_mode, decimals=2)
        rot_str = " ".join(f"{k}:{v:6.2f}" for k, v in rw.items())
        self.dro_label.setText(
            f"{mode_str} | Op: {f.op_label} (#{f.line_no}) | Frame {idx + 1}/{len(self.frames)}\n"
            f"X:{f.mx:8.3f} Y:{f.my:8.3f} Z:{f.mz:8.3f} {rot_str}"
        )
        return is_new_crash

    def _on_tick(self):
        if not self.is_playing or not self.frames:
            self._stop_play()
            return

        t_tick0 = time.perf_counter()
        n_frames = len(self.frames)
        if self.frame_idx >= n_frames:
            self._stop_play()
            self._refresh_mesh(force=True)
            return

        steps_per_tick = max(1, self.speed_slider.value())
        max_end = min(self.frame_idx + steps_per_tick - 1, n_frames - 1)
        next_idx, last_idx, last_crashed, paused_on_crash = self._carve_frame_batch(
            self.frame_idx,
            max_end,
            float(self.flute_spin.value()),
            time_budget_s=self._TICK_BUDGET_S,
            pause_on_crash=self.pause_crash_cb.isChecked(),
            log_crashes=True,
        )
        self.frame_idx = next_idx
        reached_end = self.frame_idx >= n_frames

        if last_idx is not None:
            self._display_frame(last_idx, apply_voxel=False, crashed_override=last_crashed)
            self._set_timeline_value(last_idx)

        if paused_on_crash or reached_end:
            self._stop_play()
            self._refresh_mesh(force=True)
            return

        mesh_interval = self._COIN_MESH_REFRESH_S if self.use_coin_live else self._FALLBACK_MESH_REFRESH_S
        if (time.perf_counter() - self.last_mesh_refresh) >= mesh_interval:
            self._refresh_mesh(force=False)

        if self.is_playing:
            elapsed_ms = (time.perf_counter() - t_tick0) * 1000.0
            delay_ms = max(self._TICK_MIN_YIELD_MS, int(self._TICK_TARGET_MS - elapsed_ms))
            self.timer.start(delay_ms)

    def _step_once(self):
        self._stop_play()
        self._stop_scrub(refresh=True)
        self._clear_gouge_inspection()
        if not self.frames or self.frame_idx >= len(self.frames):
            return
        self._display_frame(self.frame_idx, apply_voxel=True)
        self.frame_idx += 1
        self._set_timeline_value(min(self.frame_idx, len(self.frames) - 1))
        self._refresh_mesh(force=False)

    def _finish_scrub(self, target_idx, post_display_idx=None):
        self.scrub_timer.stop()
        self._scrub_target = None
        self._scrub_post_idx = None
        self.btn_fast_end.setText("Run to End")
        self._refresh_mesh(force=True)
        disp_idx = target_idx if post_display_idx is None else max(0, min(int(post_display_idx), len(self.frames) - 1))
        self.frame_idx = disp_idx if post_display_idx is not None else (target_idx + 1)
        self._set_timeline_value(disp_idx)
        self._display_frame(disp_idx, apply_voxel=False)
        self._update_crash_status_label()

    def _scrub_to(self, target_idx, post_display_idx=None):
        self._stop_play()
        self._clear_gouge_inspection()
        if not self.frames or self.voxel is None:
            return
        target_idx = max(0, min(int(target_idx), len(self.frames) - 1))
        need_count = target_idx + 1

        if need_count < self.carved_count:
            self.scrub_timer.stop()
            self._invalidate_inspection_cache()
            if self.use_coin_live:
                self.coin_renderer.clear_chunks()
            self.voxel.reset()
            self.carved_count = 0
            self.crash_count = 0
            self.last_crash_line = None

        if need_count <= self.carved_count:
            self._finish_scrub(target_idx, post_display_idx=post_display_idx)
            return

        remaining = need_count - self.carved_count
        if remaining <= 40:
            self._carve_frame_batch(
                self.carved_count, target_idx, float(self.flute_spin.value()),
                time_budget_s=None, pause_on_crash=False, log_crashes=False,
            )
            self.carved_count = need_count
            self._finish_scrub(target_idx, post_display_idx=post_display_idx)
            return

        self._scrub_target = target_idx
        self._scrub_post_idx = post_display_idx
        self._scrub_last_mesh = time.perf_counter()
        self.btn_fast_end.setText("Cancel")
        self.scrub_timer.start(0)

    def _on_scrub_tick(self):
        if self._scrub_target is None or not self.frames or self.voxel is None:
            self._stop_scrub(refresh=False)
            return

        target_idx, post_idx = self._scrub_target, self._scrub_post_idx
        need_count = target_idx + 1
        next_idx, _, _, _ = self._carve_frame_batch(
            self.carved_count, target_idx, float(self.flute_spin.value()),
            time_budget_s=self._SCRUB_BUDGET_S, pause_on_crash=False, log_crashes=False,
        )
        self.carved_count = max(self.carved_count, next_idx)

        if self.carved_count >= need_count:
            self._finish_scrub(target_idx, post_display_idx=post_idx)
            return

        cur_disp = max(0, min(self.carved_count - 1, len(self.frames) - 1))
        pct = 100.0 * float(self.carved_count) / float(max(1, need_count))
        self._set_timeline_value(cur_disp)
        self.dro_label.setText(
            f"Fast-forwarding: {pct:5.1f}% (Frame {self.carved_count}/{need_count})\n"
            f"Click Cancel to stop early."
        )
        now = time.perf_counter()
        if self.use_coin_live and (now - self._scrub_last_mesh) >= self._SCRUB_MESH_REFRESH_S:
            self._refresh_mesh(force=False)
            self._scrub_last_mesh = now
        self.scrub_timer.start(self._SCRUB_YIELD_MS)

    # ------------------------------------------------------------------
    # Operation Navigation & Gouge Inspection
    # ------------------------------------------------------------------

    def _sync_op_buttons(self):
        has_sel = self.op_combo.currentData() is not None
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
        return (matches[0][0], matches[-1][1]) if matches else None

    def _jump_to_op_start(self):
        rng = self._get_selected_op_range()
        if rng is None or not self.frames:
            return
        start_idx, _ = rng
        if start_idx <= 0:
            self._reset_sim()
            return
        self._scrub_to(start_idx - 1, post_display_idx=start_idx)

    def _run_to_op_end(self):
        rng = self._get_selected_op_range()
        if rng is not None and self.frames:
            self._scrub_to(rng[1])

    def _run_to_end(self):
        if self._scrub_target is not None:
            self._stop_scrub(refresh=True)
            return
        if self.frames:
            self._scrub_to(len(self.frames) - 1)

    def _clear_gouge_inspection(self):
        was_active = self.heatmap_overlay.active
        self.heatmap_overlay.detach()
        if was_active:
            self.coin_renderer.set_visible(True)
            if App.GuiUp and self.mesh_obj is not None and getattr(self.mesh_obj, "ViewObject", None):
                try:
                    self.mesh_obj.ViewObject.Visibility = True
                except _GUI_ERRORS:
                    pass
        self.btn_clear_inspect.setVisible(False)
        self.inspect_label.setVisible(False)

    def _on_inspect_tol_changed(self):
        if self.heatmap_overlay.active:
            self._run_gouge_inspection()

    def _run_gouge_inspection(self):
        self._stop_play()
        self._stop_scrub(refresh=True)
        if self.voxel is None:
            return

        if self._cached_model_tris is None or self._cached_model_tris.size == 0:
            self._cached_model_tris = _collect_job_model_triangles(
                self.job, self.doc, max_edge_mm=max(0.6, self.voxel.res * 3.0), deflection=0.01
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
        flute_len = float(self.flute_spin.value())
        insp_key = (id(self.voxel), int(self.carved_count), round(flute_len, 3))
        if self._cached_inspect_key != insp_key or self._cached_inspect_dist is None:
            self._cached_inspect_dist = compute_hybrid_gouge_and_stock_distances(
                self.voxel,
                self._cached_model_tris,
                frames=self.frames,
                carved_count=self.carved_count,
                flute_len=flute_len,
            )
            self._cached_inspect_key = insp_key
        if self._cached_inspect_dist is None:
            return
        res = _colorize_gouge_and_stock(self._cached_inspect_dist, tol_mm=tol)

        if self.heatmap_overlay.show(res["biased_tris"], res["vertex_colors"]):
            self.coin_renderer.set_visible(False)
            if App.GuiUp and self.mesh_obj is not None and getattr(self.mesh_obj, "ViewObject", None):
                try:
                    self.mesh_obj.ViewObject.Visibility = False
                except _GUI_ERRORS:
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
        global _sim_dialog_ref
        self._stop_play()
        self._stop_scrub(refresh=False)
        self._restore_original_camera()
        self.heatmap_overlay.detach()
        self.coin_renderer.detach()
        self.coin_cutter.detach()

        doc_changed = False
        if self.doc:
            if self.cutter_obj and self.doc.getObject(self.cutter_obj.Name):
                self.doc.removeObject(self.cutter_obj.Name)
                doc_changed = True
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
                    doc_changed = True
            else:
                if self.mesh_obj and self.doc.getObject(self.mesh_obj.Name):
                    self.doc.removeObject(self.mesh_obj.Name)
                    doc_changed = True
            if doc_changed:
                self.doc.recompute()

        # Release heavy SDF arrays & cached inspection buffers immediately on close
        self.voxel = None
        self.all_moves = []
        self.moves = []
        self.frames = []
        self.op_ranges = []
        self._cached_model_tris = None
        self._invalidate_inspection_cache()
        self.mesh_obj = None
        self.cutter_obj = None
        if _sim_dialog_ref is self:
            _sim_dialog_ref = None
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
        except _GUI_ERRORS:
            pass
    _sim_dialog_ref = FiveAxisSimDialog()
    _sim_dialog_ref.show()
