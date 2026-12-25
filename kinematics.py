# -*- coding: utf-8 -*-
"""My5AxisCAM v2.6.2_Universal — Data-Driven 4/5-Axis Kinematics Engine (Non-TCP & RTCP/TCP).

Supported Machine Profiles (MACHINE_PROFILES):
  - 5Axis_AC      : 5-Axis A/C Trunnion (Table-Table: RotX(+A) * RotZ(+C))
  - 5Axis_BC      : 5-Axis B/C Trunnion (Table-Table: RotY(+B) * RotZ(+C))
  - 5Axis_AC_HT   : 5-Axis A/C Head-Table (A tilting spindle, C rotary table)
  - 5Axis_BC_HT   : 5-Axis B/C Head-Table (B tilting spindle, C rotary table)
  - 5Axis_AB_Head : 5-Axis A/B Swivel Head (Head-Head: RotY(+B) * RotX(+A))
  - 4Axis_A_X     : 4-Axis Rotary Around X (A-Axis, continuous 360 deg)
  - 4Axis_B_Y     : 4-Axis Rotary Around Y (B-Axis, continuous 360 deg)

Also supports RTCP / TCP Mode (use_rtcp=True):
  - Emits part-space X/Y/Z tool-tip coordinates with solved rotary angles (G43.4 / G49)
  - Skips non-TCP XYZ rotation and midpoint linearization
  - Provides exact inverse_machine_pose(..., use_rtcp=...) for 5X Sim verification
"""

import math

try:
    import FreeCAD as App
except ImportError:
    App = None


# -----------------------------------------------------------------------------
# Data-Driven Machine Profile Table
# -----------------------------------------------------------------------------

MACHINE_PROFILES = {
    "5Axis_AC": {
        "label": "5-Axis A/C Trunnion (Table-Table)",
        "is_5axis": True,
        "kin": "table_table",
        "axes": ("A", "C"),
        "tilt_axis": "A",
        "rotary_axis": "C",
        "polar_axis": ("C", "C (Z-axis)"),
        "rot_chain": (("X", "A"), ("Z", "C")),  # R_align = RotX(+A) * RotZ(+C)
        "has_tilt_limits": True,
    },
    "5Axis_BC": {
        "label": "5-Axis B/C Trunnion (Table-Table)",
        "is_5axis": True,
        "kin": "table_table",
        "axes": ("B", "C"),
        "tilt_axis": "B",
        "rotary_axis": "C",
        "polar_axis": ("C", "C (Z-axis)"),
        "rot_chain": (("Y", "B"), ("Z", "C")),  # R_align = RotY(+B) * RotZ(+C)
        "has_tilt_limits": True,
    },
    "5Axis_AC_HT": {
        "label": "5-Axis A/C Head-Table (A Head, C Table)",
        "is_5axis": True,
        "kin": "head_table",
        "axes": ("A", "C"),
        "tilt_axis": "A",
        "rotary_axis": "C",
        "polar_axis": ("C", "C (Z-axis)"),
        "rot_chain": (("X", "A"), ("Z", "C")),  # R_align = RotX(+A) * RotZ(+C)
        "has_tilt_limits": True,
    },
    "5Axis_BC_HT": {
        "label": "5-Axis B/C Head-Table (B Head, C Table)",
        "is_5axis": True,
        "kin": "head_table",
        "axes": ("B", "C"),
        "tilt_axis": "B",
        "rotary_axis": "C",
        "polar_axis": ("C", "C (Z-axis)"),
        "rot_chain": (("Y", "B"), ("Z", "C")),  # R_align = RotY(+B) * RotZ(+C)
        "has_tilt_limits": True,
    },
    "5Axis_AB_Head": {
        "label": "5-Axis A/B Swivel Head (Head-Head)",
        "is_5axis": True,
        "kin": "head_head",
        "axes": ("A", "B"),
        "tilt_axis": "A",
        "rotary_axis": "B",
        "polar_axis": (None, "None (No Z Rotary)"),
        "rot_chain": (("Y", "B"), ("X", "A")),  # R_align = RotY(+B) * RotX(+A)
        "has_tilt_limits": True,
    },
    "4Axis_A_X": {
        "label": "4-Axis Rotary Around X (A-Axis)",
        "is_5axis": False,
        "kin": "table_table",
        "axes": ("A",),
        "tilt_axis": None,
        "rotary_axis": "A",
        "polar_axis": ("A", "A (X-axis)"),
        "rot_chain": (("X", "A"),),  # R_align = RotX(+A)
        "has_tilt_limits": False,
    },
    "4Axis_B_Y": {
        "label": "4-Axis Rotary Around Y (B-Axis)",
        "is_5axis": False,
        "kin": "table_table",
        "axes": ("B",),
        "tilt_axis": None,
        "rotary_axis": "B",
        "polar_axis": ("B", "B (Y-axis)"),
        "rot_chain": (("Y", "B"),),  # R_align = RotY(+B)
        "has_tilt_limits": False,
    },
}

MACHINE_MODES = [(k, v["label"]) for k, v in MACHINE_PROFILES.items()]
MACHINE_MODE_KEYS = [k for k, _ in MACHINE_MODES]


def get_machine_profile(machine_mode="5Axis_AC"):
    return MACHINE_PROFILES.get(str(machine_mode or "5Axis_AC"), MACHINE_PROFILES["5Axis_AC"])


def is_5axis_mode(machine_mode="5Axis_AC"):
    return bool(get_machine_profile(machine_mode)["is_5axis"])


def get_active_axes(machine_mode="5Axis_AC"):
    return get_machine_profile(machine_mode)["axes"]


def get_tilt_limit_label(machine_mode="5Axis_AC"):
    prof = get_machine_profile(machine_mode)
    if machine_mode == "5Axis_AB_Head":
        return "A/B Head Tilt"
    ta = prof.get("tilt_axis") or "A"
    return f"{ta}-Axis"


# -----------------------------------------------------------------------------
# Pure-Python 3D Vector & Elementary Rotation Utilities
# -----------------------------------------------------------------------------

def _to_xyz(v):
    if hasattr(v, "x"):
        return float(v.x), float(v.y), float(v.z)
    return float(v[0]), float(v[1]), float(v[2])


def _make_vec(x, y, z):
    if App is not None:
        return App.Vector(float(x), float(y), float(z))
    return (float(x), float(y), float(z))


def _v_add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _v_sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _v_scale(a, s):
    return (a[0] * s, a[1] * s, a[2] * s)


def _v_dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _v_cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _v_len(a):
    return math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])


def _v_norm(a, fallback=(0.0, 0.0, 1.0)):
    l = _v_len(a)
    if l < 1e-9:
        return fallback
    return (a[0] / l, a[1] / l, a[2] / l)


def _rot_elem(vec, axis_char, deg):
    """Rotate 3-tuple vec by deg (right-hand rule) around X, Y, or Z."""
    if abs(deg) < 1e-12:
        return vec
    r = math.radians(deg)
    c, s = math.cos(r), math.sin(r)
    x, y, z = vec
    if axis_char == "X":
        return (x, y * c - z * s, y * s + z * c)
    if axis_char == "Y":
        return (x * c + z * s, y, -x * s + z * c)
    return (x * c - y * s, x * s + y * c, z)


def _rodrigues_rotate(vec, axis_unit, angle_rad):
    ca = math.cos(angle_rad)
    sa = math.sin(angle_rad)
    k_dot_v = _v_dot(axis_unit, vec)
    k_x_v = _v_cross(axis_unit, vec)
    return (
        vec[0] * ca + k_x_v[0] * sa + axis_unit[0] * k_dot_v * (1.0 - ca),
        vec[1] * ca + k_x_v[1] * sa + axis_unit[1] * k_dot_v * (1.0 - ca),
        vec[2] * ca + k_x_v[2] * sa + axis_unit[2] * k_dot_v * (1.0 - ca),
    )


def slerp_unit_vec(v0, v1, t):
    a = _v_norm(_to_xyz(v0))
    b = _v_norm(_to_xyz(v1))
    dot = max(-1.0, min(1.0, _v_dot(a, b)))
    if dot > 0.9995:
        return _v_norm(_v_add(_v_scale(a, 1.0 - t), _v_scale(b, t)), fallback=a)
    if dot < -0.9995:
        ref = (1.0, 0.0, 0.0) if abs(a[0]) < 0.9 else (0.0, 1.0, 0.0)
        ortho = _v_norm(_v_cross(a, ref))
        return _v_norm(_rodrigues_rotate(a, ortho, math.pi * t), fallback=a)
    theta = math.acos(dot)
    sin_t = math.sin(theta)
    w0 = math.sin((1.0 - t) * theta) / sin_t
    w1 = math.sin(t * theta) / sin_t
    return _v_norm(_v_add(_v_scale(a, w0), _v_scale(b, w1)), fallback=a)


def project_axis_to_machine_mode(v_axis, machine_mode="5Axis_AC"):
    """Project a unit tool axis onto the reachable plane for 4-axis modes (or keep 3D for 5-axis)."""
    v = _v_norm(_to_xyz(v_axis), fallback=(0.0, 0.0, 1.0))
    if machine_mode == "4Axis_A_X":
        if math.hypot(v[1], v[2]) < 1e-6:
            return (0.0, 0.0, 1.0)
        return _v_norm((0.0, v[1], v[2]), fallback=(0.0, 0.0, 1.0))
    if machine_mode == "4Axis_B_Y":
        if math.hypot(v[0], v[2]) < 1e-6:
            return (0.0, 0.0, 1.0)
        return _v_norm((v[0], 0.0, v[2]), fallback=(0.0, 0.0, 1.0))
    return v


# -----------------------------------------------------------------------------
# Centralized Rotary Word Formatting & Alignment Rotations
# -----------------------------------------------------------------------------

def format_rotary_words(a_deg, b_deg, c_deg, machine_mode="5Axis_AC", offset_deg=0.0, decimals=4):
    """Return G-code rotary dict containing only active axis letters for machine_mode."""
    prof = get_machine_profile(machine_mode)
    vals = {"A": float(a_deg), "B": float(b_deg), "C": float(c_deg)}
    p_ax = prof["polar_axis"][0]
    out = {}
    for ax in prof["axes"]:
        v = vals[ax] + (float(offset_deg) if ax == p_ax else 0.0)
        if abs(v) < 1e-9:
            v = 0.0
        out[ax] = round(v, int(decimals))
    return out


def get_zero_rotary_words(machine_mode="5Axis_AC"):
    return {ax: 0.0 for ax in get_machine_profile(machine_mode)["axes"]}


def format_angle_id(a_deg, b_deg, c_deg, machine_mode="5Axis_AC"):
    """Compact identifier string for object labels (e.g. 'A30_C45', 'B30_C45', 'A30_B15', 'B45')."""
    vals = {"A": float(a_deg), "B": float(b_deg), "C": float(c_deg)}
    return "_".join(f"{ax}{vals[ax]:.0f}" for ax in get_machine_profile(machine_mode)["axes"])


def format_angle_readable(a_deg, b_deg, c_deg, machine_mode="5Axis_AC"):
    """Human-readable angle summary string for dialogs & logs."""
    vals = {"A": float(a_deg), "B": float(b_deg), "C": float(c_deg)}
    return ", ".join(f"{ax}={vals[ax]:.1f} deg" for ax in get_machine_profile(machine_mode)["axes"])


def get_alignment_rotation(a_deg, b_deg, c_deg, machine_mode="5Axis_AC"):
    """Return FreeCAD App.Rotation R_align that maps tool axis v_part -> +Z for machine_mode."""
    if App is None:
        return None
    prof = get_machine_profile(machine_mode)
    vals = {"A": float(a_deg), "B": float(b_deg), "C": float(c_deg)}
    axis_vecs = {
        "X": App.Vector(1.0, 0.0, 0.0),
        "Y": App.Vector(0.0, 1.0, 0.0),
        "Z": App.Vector(0.0, 0.0, 1.0),
    }
    rot = App.Rotation()
    for axis_char, letter in prof["rot_chain"]:
        rot = rot.multiply(App.Rotation(axis_vecs[axis_char], vals[letter]))
    return rot


def apply_alignment_rotation_vec(vec, a_deg, b_deg, c_deg, machine_mode="5Axis_AC", inverse=False):
    """Apply R_align (or R_align^-1) to a 3-tuple without requiring FreeCAD App.Rotation."""
    prof = get_machine_profile(machine_mode)
    vals = {"A": float(a_deg), "B": float(b_deg), "C": float(c_deg)}
    v = _to_xyz(vec)
    chain = prof["rot_chain"]
    if not inverse:
        # R_align = R_outer * R_inner -> apply inner first, then outer
        for axis_char, letter in reversed(chain):
            v = _rot_elem(v, axis_char, vals[letter])
    else:
        # R_align^-1 = R_inner^-1 * R_outer^-1 -> apply -outer first, then -inner
        for axis_char, letter in chain:
            v = _rot_elem(v, axis_char, -vals[letter])
    return v


# -----------------------------------------------------------------------------
# Core Right-Hand Universal Inverse Kinematics Solvers
# -----------------------------------------------------------------------------

def unwind_angle(target_deg, prev_deg):
    diff = (target_deg - prev_deg + 180.0) % 360.0 - 180.0
    return prev_deg + diff


def _select_2branch_angles(t1, r1, t2, r2, prev_t, prev_r, t_min, t_max):
    """Pick the shortest-travel branch honoring [t_min, t_max] on the tilt axis."""
    r1_adj = unwind_angle(r1, prev_r)
    r2_adj = unwind_angle(r2, prev_r)
    in1 = (t_min <= t1 <= t_max)
    in2 = (t_min <= t2 <= t_max)

    if in1 and not in2:
        return t1, r1_adj, False
    if in2 and not in1:
        return t2, r2_adj, False

    cost1 = 2.0 * abs(t1 - prev_t) + abs(r1_adj - prev_r)
    cost2 = 2.0 * abs(t2 - prev_t) + abs(r2_adj - prev_r)
    best_t, best_r = (t1, r1_adj) if cost1 <= cost2 else (t2, r2_adj)

    clamped = False
    if best_t < t_min:
        best_t = t_min
        clamped = True
    elif best_t > t_max:
        best_t = t_max
        clamped = True
    return best_t, best_r, clamped


def solve_ac_angles(dx, dy, dz, prev_a=0.0, prev_c=0.0, a_min=-140.0, a_max=140.0):
    """Solve right-hand A (tilt around X) and C (rotary around Z) so RotX(+A)*RotZ(+C)*v -> +Z."""
    r = math.hypot(dx, dy)
    if r < 1e-6:
        a1 = 0.0 if dz >= 0.0 else 180.0
        c1 = prev_c
    else:
        a1 = math.degrees(math.atan2(r, dz))
        c1 = math.degrees(math.atan2(dx, dy))
    return _select_2branch_angles(a1, c1, -a1, c1 + 180.0, prev_a, prev_c, a_min, a_max)


def solve_bc_angles(dx, dy, dz, prev_b=0.0, prev_c=0.0, b_min=-140.0, b_max=140.0):
    """Solve right-hand B (tilt around Y) and C (rotary around Z) so RotY(+B)*RotZ(+C)*v -> +Z."""
    r = math.hypot(dx, dy)
    if r < 1e-6:
        b1 = 0.0 if dz >= 0.0 else 180.0
        c1 = prev_c
    else:
        b1 = math.degrees(math.atan2(r, dz))
        c1 = math.degrees(math.atan2(dy, -dx))
    return _select_2branch_angles(b1, c1, -b1, c1 + 180.0, prev_b, prev_c, b_min, b_max)


def solve_ab_head_angles(dx, dy, dz, prev_a=0.0, prev_b=0.0, lim_min=-140.0, lim_max=140.0):
    """Solve right-hand A (X) and B (Y) so RotY(+B)*RotX(+A)*v -> +Z (v = RotX(-A)*RotY(-B)*Z)."""
    ux, uy, uz = _v_norm((dx, dy, dz))
    b1 = math.degrees(math.asin(max(-1.0, min(1.0, -ux))))
    if math.hypot(uy, uz) < 1e-6:
        a1 = prev_a
    else:
        a1 = math.degrees(math.atan2(uy, uz))

    # Branch 2: B = 180 - b1 (wrapped), A = a1 + 180 (wrapped)
    b2_raw = ((180.0 - b1 + 180.0) % 360.0) - 180.0
    a1_adj = unwind_angle(a1, prev_a)
    a2_adj = unwind_angle(a1 + 180.0, prev_a)
    b1_adj = unwind_angle(b1, prev_b)
    b2_adj = unwind_angle(b2_raw, prev_b)

    in1 = (lim_min <= a1_adj <= lim_max) and (lim_min <= b1_adj <= lim_max)
    in2 = (lim_min <= a2_adj <= lim_max) and (lim_min <= b2_adj <= lim_max)

    if in1 and not in2:
        best_a, best_b = a1_adj, b1_adj
    elif in2 and not in1:
        best_a, best_b = a2_adj, b2_adj
    else:
        c1 = abs(a1_adj - prev_a) + abs(b1_adj - prev_b)
        c2 = abs(a2_adj - prev_a) + abs(b2_adj - prev_b)
        best_a, best_b = (a1_adj, b1_adj) if c1 <= c2 else (a2_adj, b2_adj)

    clamped = False
    if best_a < lim_min:
        best_a = lim_min
        clamped = True
    elif best_a > lim_max:
        best_a = lim_max
        clamped = True
    if best_b < lim_min:
        best_b = lim_min
        clamped = True
    elif best_b > lim_max:
        best_b = lim_max
        clamped = True

    return best_a, best_b, clamped


def solve_4axis_angle(dx, dy, dz, rotary_axis="X", prev_angle=0.0):
    """Solve continuous 360-deg 4th-axis angle to align (dx, dy, dz) -> +Z.

    Returns (angle_deg_unwound, off_plane_deg).
    """
    v_len = math.sqrt(dx * dx + dy * dy + dz * dz)
    if v_len < 1e-9:
        return prev_angle, 0.0
    ux, uy, uz = dx / v_len, dy / v_len, dz / v_len

    if str(rotary_axis).upper() == "Y":
        off_plane = math.degrees(math.asin(max(0.0, min(1.0, abs(uy)))))
        if math.hypot(ux, uz) < 1e-6:
            return prev_angle, off_plane
        raw_ang = math.degrees(math.atan2(-ux, uz))
    else:
        off_plane = math.degrees(math.asin(max(0.0, min(1.0, abs(ux)))))
        if math.hypot(uy, uz) < 1e-6:
            return prev_angle, off_plane
        raw_ang = math.degrees(math.atan2(uy, uz))

    return unwind_angle(raw_ang, prev_angle), off_plane


def solve_rotary_angles(
    vx,
    vy,
    vz,
    prev_a=0.0,
    prev_b=0.0,
    prev_c=0.0,
    a_min=-140.0,
    a_max=140.0,
    machine_mode="5Axis_AC",
):
    """Unified rotary-angle solver for all 7 machine profiles.

    Returns (a_deg, b_deg, c_deg, clamped, off_plane_deg).
    """
    if machine_mode == "4Axis_A_X":
        a_deg, off_deg = solve_4axis_angle(vx, vy, vz, rotary_axis="X", prev_angle=prev_a)
        return a_deg, 0.0, 0.0, False, off_deg
    if machine_mode == "4Axis_B_Y":
        b_deg, off_deg = solve_4axis_angle(vx, vy, vz, rotary_axis="Y", prev_angle=prev_b)
        return 0.0, b_deg, 0.0, False, off_deg
    if machine_mode in ("5Axis_BC", "5Axis_BC_HT"):
        b_deg, c_deg, clamped = solve_bc_angles(vx, vy, vz, prev_b=prev_b, prev_c=prev_c, b_min=a_min, b_max=a_max)
        return 0.0, b_deg, c_deg, clamped, 0.0
    if machine_mode == "5Axis_AB_Head":
        a_deg, b_deg, clamped = solve_ab_head_angles(vx, vy, vz, prev_a=prev_a, prev_b=prev_b, lim_min=a_min, lim_max=a_max)
        return a_deg, b_deg, 0.0, clamped, 0.0
    a_deg, c_deg, clamped = solve_ac_angles(vx, vy, vz, prev_a=prev_a, prev_c=prev_c, a_min=a_min, a_max=a_max)
    return a_deg, 0.0, c_deg, clamped, 0.0


# -----------------------------------------------------------------------------
# Universal Forward & Exact Inverse Coordinate Transforms (Non-TCP & RTCP/TCP)
# -----------------------------------------------------------------------------

def head_head_transform(a_deg, c_deg, px, py, pz, pivot_len=0.0):
    """Legacy 5Axis_AC forward transform kept for full backward compatibility."""
    rad_c = math.radians(c_deg)
    rad_a = math.radians(a_deg)
    xc = px * math.cos(rad_c) - py * math.sin(rad_c)
    yc = px * math.sin(rad_c) + py * math.cos(rad_c)
    z_rel = pz + pivot_len
    fy = (yc * math.cos(rad_a)) - (z_rel * math.sin(rad_a))
    fz = (yc * math.sin(rad_a)) + (z_rel * math.cos(rad_a)) - pivot_len
    return xc, fy, fz


def rotary_4axis_transform(angle_deg, px, py, pz, rotary_axis="X", pivot_len=0.0):
    """Legacy 4-axis forward transform kept for full backward compatibility."""
    rad = math.radians(angle_deg)
    ca, sa = math.cos(rad), math.sin(rad)
    z_rel = pz + pivot_len
    if str(rotary_axis).upper() == "Y":
        fx = (px * ca) + (z_rel * sa)
        fy = py
        fz = (-px * sa) + (z_rel * ca) - pivot_len
        return fx, fy, fz
    fx = px
    fy = (py * ca) - (z_rel * sa)
    fz = (py * sa) + (z_rel * ca) - pivot_len
    return fx, fy, fz


def forward_machine_transform(
    a_deg,
    b_deg,
    c_deg,
    px,
    py,
    pz,
    pivot_len=0.0,
    machine_mode="5Axis_AC",
    use_rtcp=False,
):
    """Map part-space tool tip (px, py, pz) to machine (mx, my, mz) for any profile & RTCP mode.

    - use_rtcp=True: returns exact part-space (px, py, pz) directly (controller runs RTCP/TCPC).
    - table_table (5Axis_AC, 5Axis_BC, 4Axis_A_X, 4Axis_B_Y):
        M = T(0,0,-p) * R_align(a,b,c) * T(0,0,+p) * p_part
    - head_table (5Axis_AC_HT, 5Axis_BC_HT):
        Table rotates part by C; head tilts around X (A) or Y (B) with spindle gauge length pivot_len:
        p_c = RotZ(+C) * p_part; v_c = R_head^-1 * (0,0,1); M = p_c + pivot_len * (v_c - (0,0,1))
    - head_head (5Axis_AB_Head):
        Part is fixed on table; head tilts with spindle gauge length pivot_len:
        v_part = R_align^-1 * (0,0,1); M = p_part + pivot_len * (v_part - (0,0,1))
    """
    p = (float(px), float(py), float(pz))
    if use_rtcp:
        return p

    prof = get_machine_profile(machine_mode)
    kin = prof["kin"]
    piv = float(pivot_len)

    if kin == "table_table":
        shifted = (p[0], p[1], p[2] + piv)
        rot_p = apply_alignment_rotation_vec(shifted, a_deg, b_deg, c_deg, machine_mode=machine_mode, inverse=False)
        return (rot_p[0], rot_p[1], rot_p[2] - piv)

    if kin == "head_table":
        p_c = _rot_elem(p, "Z", float(c_deg))
        if abs(piv) <= 1e-9:
            return p_c
        head_axis, head_letter = prof["rot_chain"][0]
        head_ang = float(a_deg) if head_letter == "A" else float(b_deg)
        v_c = _rot_elem((0.0, 0.0, 1.0), head_axis, -head_ang)
        return (
            p_c[0] + piv * v_c[0],
            p_c[1] + piv * v_c[1],
            p_c[2] + piv * (v_c[2] - 1.0),
        )

    # head_head (5Axis_AB_Head)
    if abs(piv) <= 1e-9:
        return p
    v_part = apply_alignment_rotation_vec((0.0, 0.0, 1.0), a_deg, b_deg, c_deg, machine_mode=machine_mode, inverse=True)
    return (
        p[0] + piv * v_part[0],
        p[1] + piv * v_part[1],
        p[2] + piv * (v_part[2] - 1.0),
    )


def inverse_machine_pose(
    a_deg,
    b_deg,
    c_deg,
    mx,
    my,
    mz,
    pivot_len=0.0,
    machine_mode="5Axis_AC",
    use_rtcp=False,
):
    """Exact inverse of forward_machine_transform -> ((px, py, pz), (vx, vy, vz)) in part space.

    When called with default machine_mode='5Axis_AC' and use_rtcp=False, also supports pure
    4-axis B moves seamlessly for generic .nc playback (when A==0 and C==0 and B!=0).
    """
    m = (float(mx), float(my), float(mz))
    eff_mode = str(machine_mode or "5Axis_AC")
    # Backward-compatible auto-sense when caller doesn't pass machine_mode on a pure B-axis move
    if eff_mode == "5Axis_AC" and abs(float(b_deg)) > 1e-6 and abs(float(a_deg)) < 1e-6:
        eff_mode = "5Axis_BC" if abs(float(c_deg)) > 1e-6 else "4Axis_B_Y"

    v_part = apply_alignment_rotation_vec((0.0, 0.0, 1.0), a_deg, b_deg, c_deg, machine_mode=eff_mode, inverse=True)
    if use_rtcp:
        return m, v_part

    prof = get_machine_profile(eff_mode)
    kin = prof["kin"]
    piv = float(pivot_len)

    if kin == "table_table":
        shifted = (m[0], m[1], m[2] + piv)
        p_inv = apply_alignment_rotation_vec(shifted, a_deg, b_deg, c_deg, machine_mode=eff_mode, inverse=True)
        return (p_inv[0], p_inv[1], p_inv[2] - piv), v_part

    if kin == "head_table":
        if abs(piv) > 1e-9:
            head_axis, head_letter = prof["rot_chain"][0]
            head_ang = float(a_deg) if head_letter == "A" else float(b_deg)
            v_c = _rot_elem((0.0, 0.0, 1.0), head_axis, -head_ang)
            p_c = (
                m[0] - piv * v_c[0],
                m[1] - piv * v_c[1],
                m[2] - piv * (v_c[2] - 1.0),
            )
        else:
            p_c = m
        p_part = _rot_elem(p_c, "Z", -float(c_deg))
        return p_part, v_part

    # head_head
    if abs(piv) > 1e-9:
        p_part = (
            m[0] - piv * v_part[0],
            m[1] - piv * v_part[1],
            m[2] - piv * (v_part[2] - 1.0),
        )
    else:
        p_part = m
    return p_part, v_part


def solve_machine_pose(
    px,
    py,
    pz,
    vx,
    vy,
    vz,
    prev_a=0.0,
    prev_b=0.0,
    prev_c=0.0,
    pivot_len=0.0,
    a_min=-140.0,
    a_max=140.0,
    machine_mode="5Axis_AC",
    use_rtcp=False,
):
    """Unified pose solver for all 7 machine profiles in Non-TCP or RTCP/TCP mode.

    Returns (mx, my, mz, a_deg, b_deg, c_deg, clamped, off_plane_deg).
    """
    a_deg, b_deg, c_deg, clamped, off_deg = solve_rotary_angles(
        vx, vy, vz,
        prev_a=prev_a, prev_b=prev_b, prev_c=prev_c,
        a_min=a_min, a_max=a_max, machine_mode=machine_mode,
    )
    mx, my, mz = forward_machine_transform(
        a_deg, b_deg, c_deg, px, py, pz,
        pivot_len=pivot_len, machine_mode=machine_mode, use_rtcp=use_rtcp,
    )
    return mx, my, mz, a_deg, b_deg, c_deg, clamped, off_deg


# -----------------------------------------------------------------------------
# Ball-Nose 4/5-Axis Orientation & Tip-Offset Solver
# -----------------------------------------------------------------------------

def compute_tilted_tool_axis(
    normal,
    tangent=None,
    lead_deg=12.0,
    tilt_deg=0.0,
    tilt_mode="LeadTilt",
    point_xyz=None,
    hub_axis=(0.0, 0.0, 1.0),
    radial_weight=0.35,
    pole_avoid_deg=0.0,
    machine_mode="5Axis_AC",
):
    """Compute a smooth unit tool axis v from surface normal and local cut tangent."""
    n = _v_norm(_to_xyz(normal), fallback=(0.0, 0.0, 1.0))

    if tangent is not None:
        t_raw = _to_xyz(tangent)
        t_proj = _v_sub(t_raw, _v_scale(n, _v_dot(t_raw, n)))
        if _v_len(t_proj) > 1e-6:
            t_u = _v_norm(t_proj)
        else:
            ref = (1.0, 0.0, 0.0) if abs(n[0]) < 0.9 else (0.0, 1.0, 0.0)
            t_u = _v_norm(_v_cross(n, ref))
    else:
        ref = (1.0, 0.0, 0.0) if abs(n[0]) < 0.9 else (0.0, 1.0, 0.0)
        t_u = _v_norm(_v_cross(n, ref))

    b_u = _v_norm(_v_cross(n, t_u))

    if tilt_mode == "FixedWorldTilt":
        world_z = (0.0, 0.0, 1.0)
        axis = _v_cross(n, world_z)
        angle_to_z = math.acos(max(-1.0, min(1.0, n[2])))
        if _v_len(axis) < 1e-6 or angle_to_z < 1e-5:
            v = n
        else:
            axis = _v_norm(axis)
            req_rad = math.radians(lead_deg)
            if req_rad >= 0.0:
                eff_rad = min(req_rad, angle_to_z)
            else:
                eff_rad = -min(-req_rad, math.pi - angle_to_z)
            v = _rodrigues_rotate(n, axis, eff_rad)
    else:
        v = _rodrigues_rotate(n, b_u, math.radians(lead_deg))
        if abs(tilt_deg) > 1e-6:
            v = _rodrigues_rotate(v, t_u, math.radians(tilt_deg))

    if tilt_mode == "RadialFromAxis" and point_xyz is not None and abs(radial_weight) > 1e-6:
        p = _to_xyz(point_xyz)
        h = _v_norm(_to_xyz(hub_axis))
        rad = _v_sub(p, _v_scale(h, _v_dot(p, h)))
        if _v_len(rad) > 1e-4:
            rad_u = _v_norm(rad)
            w = max(0.0, min(0.85, float(radial_weight)))
            cand = _v_norm(_v_add(_v_scale(v, 1.0 - w), _v_scale(rad_u, w)), fallback=v)
            if _v_dot(cand, n) > 0.15:
                v = cand

    v = _v_norm(v, fallback=n)

    if not is_5axis_mode(machine_mode):
        return project_axis_to_machine_mode(v, machine_mode=machine_mode)

    # Pole avoidance only applies to C-rotary 5-axis machines (A/B head has no pole at +Z!)
    if pole_avoid_deg > 1e-3 and machine_mode != "5Axis_AB_Head":
        r_xy = math.hypot(v[0], v[1])
        tilt_from_z = math.degrees(math.atan2(r_xy, v[2]))
        if tilt_from_z < pole_avoid_deg:
            push_dir = (t_u[0], t_u[1], 0.0)
            if _v_len(push_dir) < 1e-6:
                push_dir = (1.0, 0.0, 0.0)
            else:
                push_dir = _v_norm(push_dir)
            rad_p = math.radians(pole_avoid_deg)
            v = _v_norm(
                (
                    push_dir[0] * math.sin(rad_p),
                    push_dir[1] * math.sin(rad_p),
                    math.cos(rad_p),
                ),
                fallback=v,
            )

    return v


def calculate_ball_pose(
    ball_center,
    v_axis,
    prev_a=0.0,
    prev_b=0.0,
    prev_c=0.0,
    pivot_len=0.0,
    tool_rad=3.0,
    a_min=-140.0,
    a_max=140.0,
    machine_mode="5Axis_AC",
    use_rtcp=False,
):
    """Solve machine (X, Y, Z, A, B, C, p_tip, clamped) for a ball-nose cutter."""
    c_xyz = _to_xyz(ball_center)
    v_u = project_axis_to_machine_mode(v_axis, machine_mode=machine_mode)
    p_tip_t = _v_sub(c_xyz, _v_scale(v_u, float(tool_rad)))

    mx, my, mz, ba, bb, bc, clamped, _ = solve_machine_pose(
        p_tip_t[0], p_tip_t[1], p_tip_t[2],
        v_u[0], v_u[1], v_u[2],
        prev_a=prev_a, prev_b=prev_b, prev_c=prev_c,
        pivot_len=pivot_len, a_min=a_min, a_max=a_max,
        machine_mode=machine_mode, use_rtcp=use_rtcp,
    )
    return mx, my, mz, ba, bb, bc, _make_vec(*p_tip_t), clamped


# -----------------------------------------------------------------------------
# Recursive Non-TCP Linearization (Skipped automatically when use_rtcp=True)
# -----------------------------------------------------------------------------

def subdivide_5axis_segment(
    p0_ref,
    v0,
    pose0,
    p1_ref,
    v1,
    pose1,
    pivot_len=0.0,
    tool_rad=0.0,
    is_ball=False,
    lin_tol_mm=0.01,
    max_deg_step=5.0,
    a_min=-140.0,
    a_max=140.0,
    max_depth=6,
    machine_mode="5Axis_AC",
    use_rtcp=False,
):
    """Recursively subdivide a 4/5-axis non-TCP move until part-space midpoint error <= lin_tol_mm.

    In RTCP/TCP mode (use_rtcp=True), the controller interpolates TCP linearly in part space,
    so no non-TCP subdivision is needed and [pose1] is returned immediately.
    """
    if use_rtcp:
        return [pose1]

    c0 = _to_xyz(p0_ref)
    c1 = _to_xyz(p1_ref)
    u0 = project_axis_to_machine_mode(v0, machine_mode=machine_mode)
    u1 = project_axis_to_machine_mode(v1, machine_mode=machine_mode)
    tol = max(1e-4, float(lin_tol_mm))
    deg_lim = max(0.5, float(max_deg_step))

    def _recurse(r0, ax0, st0, r1, ax1, st1, depth):
        da = abs(st1[3] - st0[3])
        db = abs(st1[4] - st0[4])
        dc = abs(st1[5] - st0[5])

        if da < 1e-4 and db < 1e-4 and dc < 1e-4:
            return [st1]

        mx_m = 0.5 * (st0[0] + st1[0])
        my_m = 0.5 * (st0[1] + st1[1])
        mz_m = 0.5 * (st0[2] + st1[2])
        a_m = 0.5 * (st0[3] + st1[3])
        b_m = 0.5 * (st0[4] + st1[4])
        c_m = 0.5 * (st0[5] + st1[5])
        p_actual_tip, v_actual = inverse_machine_pose(
            a_m, b_m, c_m, mx_m, my_m, mz_m,
            pivot_len=pivot_len, machine_mode=machine_mode, use_rtcp=False,
        )

        r_mid = (0.5 * (r0[0] + r1[0]), 0.5 * (r0[1] + r1[1]), 0.5 * (r0[2] + r1[2]))
        ax_mid = project_axis_to_machine_mode(slerp_unit_vec(ax0, ax1, 0.5), machine_mode=machine_mode)
        if is_ball:
            p_ideal_tip = _v_sub(r_mid, _v_scale(ax_mid, float(tool_rad)))
            p_actual_check = _v_add(p_actual_tip, _v_scale(v_actual, float(tool_rad)))
            err_mm = _v_len(_v_sub(p_actual_check, r_mid))
        else:
            p_ideal_tip = r_mid
            err_mm = _v_len(_v_sub(p_actual_tip, p_ideal_tip))

        if depth >= max_depth or (err_mm <= tol and max(da, db, dc) <= deg_lim):
            return [st1]

        m_x, m_y, m_z, ba, bb, bc, _, _ = solve_machine_pose(
            p_ideal_tip[0], p_ideal_tip[1], p_ideal_tip[2],
            ax_mid[0], ax_mid[1], ax_mid[2],
            prev_a=st0[3], prev_b=st0[4], prev_c=st0[5],
            pivot_len=pivot_len, a_min=a_min, a_max=a_max,
            machine_mode=machine_mode, use_rtcp=False,
        )
        st_mid = (m_x, m_y, m_z, ba, bb, bc, _make_vec(*p_ideal_tip))

        if machine_mode == "4Axis_A_X":
            st1_adj = (st1[0], st1[1], st1[2], unwind_angle(st1[3], ba), 0.0, 0.0, st1[6])
        elif machine_mode == "4Axis_B_Y":
            st1_adj = (st1[0], st1[1], st1[2], 0.0, unwind_angle(st1[4], bb), 0.0, st1[6])
        elif machine_mode == "5Axis_AB_Head":
            st1_adj = (st1[0], st1[1], st1[2], unwind_angle(st1[3], ba), unwind_angle(st1[4], bb), 0.0, st1[6])
        else:
            st1_adj = (st1[0], st1[1], st1[2], st1[3], st1[4], unwind_angle(st1[5], bc), st1[6])

        left = _recurse(r0, ax0, st0, r_mid, ax_mid, st_mid, depth + 1)
        right = _recurse(r_mid, ax_mid, st_mid, r1, ax1, st1_adj, depth + 1)
        return left + right

    return _recurse(c0, u0, pose0, c1, u1, pose1, 0)


# -----------------------------------------------------------------------------
# Aligned 3-Axis Path Transformer (for 3+2 / 3+1 RTCP, Head-Table & Head-Head)
# -----------------------------------------------------------------------------

def _linearize_arc_xy_pts(x0, y0, z0, x1, y1, z1, i_off, j_off, cw=True, step_mm=0.25):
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
    n_seg = max(2, int(math.ceil((sweep * r0) / max(step_mm, 0.1))))
    return [
        (
            cx + r0 * math.cos(ang0 + sign * sweep * (k / float(n_seg))),
            cy + r0 * math.sin(ang0 + sign * sweep * (k / float(n_seg))),
            z0 + (z1 - z0) * (k / float(n_seg)),
        )
        for k in range(1, n_seg + 1)
    ]


def transform_aligned_path_commands(
    base_cmds,
    a_deg,
    b_deg,
    c_deg,
    pivot_len=0.0,
    machine_mode="5Axis_AC",
    use_rtcp=False,
    path_mod=None,
):
    """Map aligned-plane 3-axis Path.Commands into target machine/RTCP space.

    - For Table-Table Non-TCP modes (5Axis_AC, 5Axis_BC, 4Axis_A_X, 4Axis_B_Y with use_rtcp=False),
      aligned-plane coordinates already equal machine coordinates, so base_cmds are returned as-is.
    - For RTCP/TCP mode OR Head-Table / Head-Head machines, converts every aligned point back to
      part space via inverse(T(-p) * R_align * T(+p)), then forward_machine_transform() into
      exact part-space (RTCP) or machine-space (Head-Head/Head-Table) coordinates, linearizing
      G2/G3 arcs and expanding G73/G81/G82/G83 canned drilling cycles along the tilted axis.
    """
    prof = get_machine_profile(machine_mode)
    if (not use_rtcp) and prof["kin"] == "table_table":
        return list(base_cmds)

    if path_mod is None:
        return list(base_cmds)

    piv = float(pivot_len)
    # In RTCP mode, TempGeo/OCL was aligned with pivot_len=0 (or baked pivot_len); caller passes baked pivot_len
    def _map_pt(x_al, y_al, z_al):
        p_inv = apply_alignment_rotation_vec(
            (x_al, y_al, z_al + piv), a_deg, b_deg, c_deg, machine_mode=machine_mode, inverse=True
        )
        p_part = (p_inv[0], p_inv[1], p_inv[2] - piv)
        return forward_machine_transform(
            a_deg, b_deg, c_deg,
            p_part[0], p_part[1], p_part[2],
            pivot_len=piv, machine_mode=machine_mode, use_rtcp=use_rtcp,
        )

    out = []
    cur = {"X": 0.0, "Y": 0.0, "Z": 50.0}
    cur_f = None
    return_mode = 98
    canned_init_z = 50.0
    canned_r = 5.0
    canned_z = 0.0
    canned_q = 0.0
    in_canned = False

    def _emit(cmd_name, x_al, y_al, z_al, feed=None):
        mx, my, mz = _map_pt(x_al, y_al, z_al)
        p = {"X": round(mx, 4), "Y": round(my, 4), "Z": round(mz, 4)}
        if cmd_name == "G1" and feed is not None:
            p["F"] = feed
        out.append(path_mod.Command(cmd_name, p))

    for cmd in base_cmds:
        cname = cmd.Name.upper()
        params = cmd.Parameters
        if "F" in params:
            cur_f = params["F"]

        if cname in ("G98", "G99"):
            return_mode = int(cname[1:])
            continue
        if cname == "G80":
            in_canned = False
            continue
        if cname in ("G73", "G81", "G82", "G83"):
            if not in_canned:
                canned_init_z = cur["Z"]
                in_canned = True
            tx = float(params.get("X", cur["X"]))
            ty = float(params.get("Y", cur["Y"]))
            if "Z" in params:
                canned_z = float(params["Z"])
            if "R" in params:
                canned_r = float(params["R"])
            if "Q" in params:
                canned_q = abs(float(params["Q"]))
            ret_z = max(canned_init_z, canned_r) if return_mode == 98 else canned_r
            z_c = cur["Z"]
            if z_c < canned_r - 1e-4:
                _emit("G0", cur["X"], cur["Y"], canned_r)
                z_c = canned_r
            _emit("G0", tx, ty, z_c)
            if abs(z_c - canned_r) > 1e-4:
                _emit("G0", tx, ty, canned_r)
            if cname in ("G73", "G83") and canned_q > 1e-4 and canned_r > canned_z + canned_q + 1e-4:
                cd = canned_r
                while cd > canned_z + 1e-4:
                    nd = max(canned_z, cd - canned_q)
                    _emit("G1", tx, ty, nd, feed=cur_f)
                    if nd > canned_z + 1e-4:
                        if cname == "G83":
                            _emit("G0", tx, ty, canned_r)
                            _emit("G0", tx, ty, min(canned_r, nd + 0.5))
                        else:
                            _emit("G0", tx, ty, min(canned_r, nd + 1.0))
                    cd = nd
            else:
                _emit("G1", tx, ty, canned_z, feed=cur_f)
            _emit("G0", tx, ty, ret_z)
            cur["X"], cur["Y"], cur["Z"] = tx, ty, ret_z
            continue

        if cname in ("G0", "G00", "G1", "G01", "G2", "G02", "G3", "G03"):
            has_xyz = any(k in params for k in ("X", "Y", "Z"))
            if not has_xyz:
                continue
            nx = float(params.get("X", cur["X"]))
            ny = float(params.get("Y", cur["Y"]))
            nz = float(params.get("Z", cur["Z"]))
            if cname in ("G2", "G02", "G3", "G03") and ("I" in params or "J" in params):
                arc_pts = _linearize_arc_xy_pts(
                    cur["X"], cur["Y"], cur["Z"], nx, ny, nz,
                    float(params.get("I", 0.0)), float(params.get("J", 0.0)),
                    cw=(cname in ("G2", "G02")), step_mm=0.25,
                )
                for px_a, py_a, pz_a in arc_pts:
                    _emit("G1", px_a, py_a, pz_a, feed=cur_f)
            else:
                out_name = "G0" if cname in ("G0", "G00") else "G1"
                _emit(out_name, nx, ny, nz, feed=cur_f if out_name == "G1" else None)
            cur["X"], cur["Y"], cur["Z"] = nx, ny, nz
            continue

        # Preserve non-motion commands (spindle M3/S, coolant, comments, etc.)
        if cname not in ("G17", "G18", "G19", "G90", "G94"):
            out.append(cmd)

    return out


# -----------------------------------------------------------------------------
# G93 Inverse Time Feedrate
# -----------------------------------------------------------------------------

def compute_inverse_time_feed(
    d_part_mm,
    feed_mm_per_min,
    delta_rot_deg=0.0,
    rotary_equiv_radius_mm=10.0,
    min_inv_feed=0.1,
    max_inv_feed=6000.0,
):
    eff_dist = d_part_mm
    if eff_dist < 1e-4 and delta_rot_deg > 1e-4:
        eff_dist = math.radians(delta_rot_deg) * max(rotary_equiv_radius_mm, 1.0)
    if eff_dist < 1e-5:
        return max_inv_feed

    f_inv = float(feed_mm_per_min) / eff_dist
    return max(min_inv_feed, min(max_inv_feed, f_inv))


# -----------------------------------------------------------------------------
# Polar Patterning Around Active Rotary Axis (5-Axis C, 4-Axis A or B)
# -----------------------------------------------------------------------------

def polar_pattern_axis_info(machine_mode="5Axis_AC"):
    """Return (axis_letter_or_None, human_label) for the natural rotary pattern axis."""
    return get_machine_profile(machine_mode)["polar_axis"]


def compute_polar_pattern_offsets(count, span_deg=360.0):
    """Return list of rotary angle offsets (deg) for a polar pattern."""
    n = max(1, int(count))
    if n == 1:
        return [0.0]
    span = float(span_deg)
    if abs(abs(span) - 360.0) < 1e-4:
        step = span / float(n)
    else:
        step = span / float(n - 1)
    return [k * step for k in range(n)]


def format_polar_pattern_summary(count, span_deg, machine_mode="5Axis_AC"):
    """Format a concise UI preview string for the active polar pattern."""
    axis_letter, axis_lbl = polar_pattern_axis_info(machine_mode)
    if axis_letter is None:
        return "Polar Pattern unavailable on Head-Head A/B (no rotary table)"
    n = max(1, int(count))
    offsets = compute_polar_pattern_offsets(n, span_deg)
    step = (offsets[1] - offsets[0]) if len(offsets) >= 2 else 0.0
    return f"{n} copies @ {step:.2f} deg step around {axis_lbl}"


def apply_polar_pattern_to_commands(
    body_cmds,
    machine_mode="5Axis_AC",
    count=1,
    span_deg=360.0,
    clearance_z=50.0,
    path_mod=None,
    use_rtcp=False,
):
    """Repeat body_cmds around the active rotary axis with safe Z retracts between copies.

    - Non-TCP Table-Table / Head-Table: shifts the active rotary letter (C, A, or B).
    - RTCP / TCP mode: shifts the active rotary letter AND rotates part-space X/Y/Z around
      that rotary axis by -off_deg so each patterned copy lands on its exact part-space feature.
    """
    axis_letter, _ = polar_pattern_axis_info(machine_mode)
    offsets = compute_polar_pattern_offsets(count, span_deg)
    if axis_letter is None or len(offsets) <= 1 or not body_cmds:
        return list(body_cmds)

    rot_geom_axis = {"A": "X", "B": "Y", "C": "Z"}[axis_letter]
    cz = round(float(clearance_z), 4)
    out = []

    for copy_idx, off_deg in enumerate(offsets):
        if copy_idx > 0:
            out.append(path_mod.Command("G94"))
            out.append(path_mod.Command("G0", {"Z": cz}))
        if abs(off_deg) < 1e-6:
            out.extend(body_cmds)
        else:
            cur_xyz = [0.0, 0.0, cz]
            for cmd in body_cmds:
                params = dict(cmd.Parameters)
                if axis_letter in params:
                    params[axis_letter] = round(float(params[axis_letter]) + off_deg, 4)
                if use_rtcp and any(k in params for k in ("X", "Y", "Z")):
                    if "X" in params: cur_xyz[0] = float(params["X"])
                    if "Y" in params: cur_xyz[1] = float(params["Y"])
                    if "Z" in params: cur_xyz[2] = float(params["Z"])
                    rx, ry, rz = _rot_elem(tuple(cur_xyz), rot_geom_axis, -off_deg)
                    params["X"] = round(rx, 4)
                    params["Y"] = round(ry, 4)
                    params["Z"] = round(rz, 4)
                out.append(path_mod.Command(cmd.Name, params))
    return out
