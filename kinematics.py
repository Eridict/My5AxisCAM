# -*- coding: utf-8 -*-
"""My5AxisCAM v2.6.1 Shared 4-Axis & 5-Axis Non-TCP Kinematics Engine (Right-Hand Convention).

Supported Machine Modes:
 - 5Axis_AC  : 5-axis A (tilt around X) + C (rotary around Z), forward RotX(+A) * RotZ(+C)
 - 4Axis_A_X : 4-axis rotary around X (G-code word A, continuous 360 deg unwinding, no C)
 - 4Axis_B_Y : 4-axis rotary around Y (G-code word B, continuous 360 deg unwinding, no A/C)

Includes:
 - Forward & exact inverse transforms (RotX(+A)*RotY(+B)*RotZ(+C) / RotZ(-C)*RotY(-B)*RotX(-A))
 - Weighted combined-cost A/C solver (prevents 180-deg C-axis flips crossing A = 0 deg)
 - 4-axis continuous 360-deg solver & rotary-plane axis projection for 4-axis ball surfacing
 - Recursive non-TCP linearization (subdivide_5axis_segment) for both 4-axis and 5-axis moves
 - G93 Inverse Time Feedrate calculation
"""

import math

try:
    import FreeCAD as App
except ImportError:
    App = None


MACHINE_MODES = [
    ("5Axis_AC", "5-Axis (A around X, C around Z)"),
    ("4Axis_A_X", "4-Axis Rotary Around X (A-Axis)"),
    ("4Axis_B_Y", "4-Axis Rotary Around Y (B-Axis)"),
]


# -----------------------------------------------------------------------------
# Pure-Python 3D Vector Utilities (work with FreeCAD App.Vector or 3-tuples)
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
# Core Right-Hand 4-Axis & 5-Axis Kinematics (Forward & Exact Inverse)
# -----------------------------------------------------------------------------

def unwind_angle(target_deg, prev_deg):
    diff = (target_deg - prev_deg + 180.0) % 360.0 - 180.0
    return prev_deg + diff


def solve_ac_angles(dx, dy, dz, prev_a=0.0, prev_c=0.0, a_min=-140.0, a_max=140.0):
    """Solve right-hand A (tilt) and C (rotary) angles from tool vector (dx, dy, dz)."""
    r = math.hypot(dx, dy)

    if r < 1e-6:
        a1 = 0.0 if dz >= 0.0 else 180.0
        c1 = prev_c
    else:
        a1 = math.degrees(math.atan2(r, dz))
        c1 = math.degrees(math.atan2(dx, dy))

    c1_adj = unwind_angle(c1, prev_c)
    c2_adj = unwind_angle(c1 + 180.0, prev_c)

    cand1 = (a1, c1_adj)
    cand2 = (-a1, c2_adj)

    in1 = (a_min <= cand1[0] <= a_max)
    in2 = (a_min <= cand2[0] <= a_max)

    if in1 and not in2:
        return cand1[0], cand1[1], False
    if in2 and not in1:
        return cand2[0], cand2[1], False

    cost1 = 2.0 * abs(cand1[0] - prev_a) + abs(cand1[1] - prev_c)
    cost2 = 2.0 * abs(cand2[0] - prev_a) + abs(cand2[1] - prev_c)
    best_a, best_c = cand1 if cost1 <= cost2 else cand2

    clamped = False
    if best_a < a_min:
        best_a = a_min
        clamped = True
    elif best_a > a_max:
        best_a = a_max
        clamped = True

    return best_a, best_c, clamped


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


def head_head_transform(a_deg, c_deg, px, py, pz, pivot_len=0.0):
    rad_c = math.radians(c_deg)
    rad_a = math.radians(a_deg)

    xc = px * math.cos(rad_c) - py * math.sin(rad_c)
    yc = px * math.sin(rad_c) + py * math.cos(rad_c)
    z_rel = pz + pivot_len

    fy = (yc * math.cos(rad_a)) - (z_rel * math.sin(rad_a))
    fz = (yc * math.sin(rad_a)) + (z_rel * math.cos(rad_a)) - pivot_len
    return xc, fy, fz


def rotary_4axis_transform(angle_deg, px, py, pz, rotary_axis="X", pivot_len=0.0):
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
):
    """Unified pose solver for 5Axis_AC, 4Axis_A_X, and 4Axis_B_Y.

    Returns (mx, my, mz, a_deg, b_deg, c_deg, clamped, off_plane_deg).
    """
    if machine_mode == "4Axis_A_X":
        a_deg, off_deg = solve_4axis_angle(vx, vy, vz, rotary_axis="X", prev_angle=prev_a)
        mx, my, mz = rotary_4axis_transform(a_deg, px, py, pz, rotary_axis="X", pivot_len=pivot_len)
        return mx, my, mz, a_deg, 0.0, 0.0, False, off_deg

    if machine_mode == "4Axis_B_Y":
        b_deg, off_deg = solve_4axis_angle(vx, vy, vz, rotary_axis="Y", prev_angle=prev_b)
        mx, my, mz = rotary_4axis_transform(b_deg, px, py, pz, rotary_axis="Y", pivot_len=pivot_len)
        return mx, my, mz, 0.0, b_deg, 0.0, False, off_deg

    a_deg, c_deg, clamped = solve_ac_angles(vx, vy, vz, prev_a, prev_c, a_min=a_min, a_max=a_max)
    mx, my, mz = head_head_transform(a_deg, c_deg, px, py, pz, pivot_len=pivot_len)
    return mx, my, mz, a_deg, 0.0, c_deg, clamped, 0.0


def inverse_machine_pose(a_deg, b_deg, c_deg, mx, my, mz, pivot_len=0.0):
    """Exact inverse of RotX(+A) * RotY(+B) * RotZ(+C) -> ((px, py, pz), (vx, vy, vz))."""
    ra = math.radians(a_deg)
    rb = math.radians(b_deg)
    rc = math.radians(c_deg)
    ca, sa = math.cos(ra), math.sin(ra)
    cb, sb = math.cos(rb), math.sin(rb)
    cc, sc = math.cos(rc), math.sin(rc)

    z_m = mz + pivot_len

    # 1. RotX(-A)
    x1 = mx
    y1 = my * ca + z_m * sa
    z1 = -my * sa + z_m * ca

    # 2. RotY(-B)
    x2 = x1 * cb - z1 * sb
    y2 = y1
    z2 = x1 * sb + z1 * cb

    # 3. Remove pivot_len, then RotZ(-C)
    pz = z2 - pivot_len
    px = x2 * cc + y2 * sc
    py = -x2 * sc + y2 * cc

    ax2 = -ca * sb
    ay2 = sa
    az2 = ca * cb
    vx = ax2 * cc + ay2 * sc
    vy = -ax2 * sc + ay2 * cc
    vz = az2
    return (px, py, pz), (vx, vy, vz)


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

    # In 4-axis modes, project tool axis cleanly onto the reachable rotary plane
    # (no A=0 pole singularity exists on a 4-axis chuck!)
    if machine_mode != "5Axis_AC":
        return project_axis_to_machine_mode(v, machine_mode=machine_mode)

    if pole_avoid_deg > 1e-3:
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
):
    """Solve machine (X, Y, Z, A, B, C, p_tip, clamped) for a ball-nose cutter.

    In 4-axis modes, projects v_axis into the active rotary plane before computing
    P_tip = C - R * v_proj so the ball hemisphere touches the exact contact point.
    """
    c_xyz = _to_xyz(ball_center)
    v_u = project_axis_to_machine_mode(v_axis, machine_mode=machine_mode)
    p_tip_t = _v_sub(c_xyz, _v_scale(v_u, float(tool_rad)))

    mx, my, mz, ba, bb, bc, clamped, _ = solve_machine_pose(
        p_tip_t[0], p_tip_t[1], p_tip_t[2],
        v_u[0], v_u[1], v_u[2],
        prev_a=prev_a, prev_b=prev_b, prev_c=prev_c,
        pivot_len=pivot_len, a_min=a_min, a_max=a_max,
        machine_mode=machine_mode,
    )
    return mx, my, mz, ba, bb, bc, _make_vec(*p_tip_t), clamped


# -----------------------------------------------------------------------------
# Recursive Non-TCP Linearization (4-Axis & 5-Axis)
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
):
    """Recursively subdivide a 4/5-axis non-TCP move until part-space midpoint error <= lin_tol_mm.

    pose0 / pose1 are 7-tuples: (mx, my, mz, a_deg, b_deg, c_deg, p_tip_vec).
    """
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
        p_actual_tip, v_actual = inverse_machine_pose(a_m, b_m, c_m, mx_m, my_m, mz_m, pivot_len=pivot_len)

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
            machine_mode=machine_mode,
        )
        st_mid = (m_x, m_y, m_z, ba, bb, bc, _make_vec(*p_ideal_tip))

        if machine_mode == "4Axis_A_X":
            st1_adj = (st1[0], st1[1], st1[2], unwind_angle(st1[3], ba), 0.0, 0.0, st1[6])
        elif machine_mode == "4Axis_B_Y":
            st1_adj = (st1[0], st1[1], st1[2], 0.0, unwind_angle(st1[4], bb), 0.0, st1[6])
        else:
            st1_adj = (st1[0], st1[1], st1[2], st1[3], 0.0, unwind_angle(st1[5], bc), st1[6])

        left = _recurse(r0, ax0, st0, r_mid, ax_mid, st_mid, depth + 1)
        right = _recurse(r_mid, ax_mid, st_mid, r1, ax1, st1_adj, depth + 1)
        return left + right

    return _recurse(c0, u0, pose0, c1, u1, pose1, 0)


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
    """Return (axis_letter, human_label) for the natural rotary pattern axis."""
    if machine_mode == "4Axis_A_X":
        return "A", "A (X-axis)"
    if machine_mode == "4Axis_B_Y":
        return "B", "B (Y-axis)"
    return "C", "C (Z-axis)"


def compute_polar_pattern_offsets(count, span_deg=360.0):
    """Return list of rotary angle offsets (deg) for a polar pattern.

    - Full circle (|span_deg| == 360 deg): divides by count so 0 deg is not double-cut
      (e.g. 7 copies over 360 deg -> 0, 51.43, ..., 308.57 deg).
    - Partial arc (|span_deg| != 360 deg): divides by (count - 1) so endpoints match span_deg
      (e.g. 3 copies over 90 deg -> 0, 45, 90 deg).
    """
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
    n = max(1, int(count))
    offsets = compute_polar_pattern_offsets(n, span_deg)
    step = (offsets[1] - offsets[0]) if len(offsets) >= 2 else 0.0
    _, axis_lbl = polar_pattern_axis_info(machine_mode)
    return f"{n} copies @ {step:.2f} deg step around {axis_lbl}"


def apply_polar_pattern_to_commands(
    body_cmds,
    machine_mode="5Axis_AC",
    count=1,
    span_deg=360.0,
    clearance_z=50.0,
    path_mod=None,
):
    """Repeat body_cmds around the active rotary axis with safe Z retracts between copies.

    Only shifts the active rotary letter (C for 5Axis_AC, A for 4Axis_A_X, B for 4Axis_B_Y)
    while leaving X, Y, Z (and A tilt in 5-axis mode) untouched.
    """
    offsets = compute_polar_pattern_offsets(count, span_deg)
    if len(offsets) <= 1 or not body_cmds:
        return list(body_cmds)

    axis_letter, _ = polar_pattern_axis_info(machine_mode)
    cz = round(float(clearance_z), 4)
    out = []

    for copy_idx, off_deg in enumerate(offsets):
        if copy_idx > 0:
            out.append(path_mod.Command("G94"))
            out.append(path_mod.Command("G0", {"Z": cz}))
        if abs(off_deg) < 1e-6:
            out.extend(body_cmds)
        else:
            for cmd in body_cmds:
                params = dict(cmd.Parameters)
                if axis_letter in params:
                    params[axis_letter] = round(float(params[axis_letter]) + off_deg, 4)
                out.append(path_mod.Command(cmd.Name, params))
    return out
