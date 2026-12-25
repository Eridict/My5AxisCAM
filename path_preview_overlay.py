# -*- coding: utf-8 -*-
"""My5AxisCAM — True Part-Space Coin3D Path Preview Overlay.

FreeCAD's built-in C++ ViewProviderPath always assumes Non-TCP Table-Table kinematics
around (0, 0, 0), which visually tilts or offsets toolpaths in the 3D viewport whenever
an operation uses:
  - RTCP / TCP Mode (G43.4 / G49) on any machine profile
  - Head-Table kinematics (5Axis_AC_HT, 5Axis_BC_HT)
  - Head-Head kinematics (5Axis_AB_Head)
  - Non-zero PivotLength in Non-TCP mode

This module decodes each My5AxisCAM operation's Path.Commands through
kinematics.inverse_machine_pose() into exact part-space coordinates and renders them
inside the object's Coin3D display-mode separator while suppressing FreeCAD's native
C++ path nodes via node-level SoDrawStyle.setOverride(True) (INVISIBLE) and
SoPickStyle.setOverride(True) (UNPICKABLE) — never reparenting C++ nodes, never
altering obj.Path, and never modifying saved FreeCAD properties.
"""

import math

try:
    import FreeCAD as App
    import FreeCADGui as Gui
except ImportError:
    App = None
    Gui = None

try:
    from PySide6 import QtCore
except ImportError:
    try:
        from PySide import QtCore
    except ImportError:
        QtCore = None

try:
    from pivy import coin
except ImportError:
    coin = None

import kinematics


# Active overlay registry keyed by (doc_name, obj_name)
_OVERLAY_REGISTRY = {}
_OBSERVER_INSTANCE = None

_CMD_G_MAP = {
    "G0": 0,
    "G00": 0,
    "G1": 1,
    "G01": 1,
    "G2": 2,
    "G02": 2,
    "G3": 3,
    "G03": 3,
    "G43.4": 43.4,
    "G49": 49,
    "G73": 73,
    "G80": 80,
    "G81": 81,
    "G82": 82,
    "G83": 83,
    "G90": 90,
    "G91": 91,
    "G98": 98,
    "G99": 99,
}

_WATCHED_PROPS = frozenset(
    ("Path", "MachineMode", "UseRTCP", "PivotLength", "Active", "Label")
)

_DEFAULT_FEED_COLOR = (0.0, 0.78, 0.0)
_DEFAULT_RAPID_COLOR = (0.90, 0.18, 0.18)


def _safe_doc_name(doc):
    """Safely extract document Name without raising ReferenceError on deleted wrappers."""
    if doc is None:
        return ""
    try:
        return str(doc.Name)
    except Exception:
        return ""


def _safe_obj_key(obj):
    """Safely extract (doc_name, obj_name) or None if obj/doc was already deleted."""
    if obj is None:
        return None
    try:
        doc = obj.Document
        if doc is None:
            return None
        doc_name = str(doc.Name)
        obj_name = str(obj.Name)
        if not doc_name or not obj_name:
            return None
        return (doc_name, obj_name)
    except Exception:
        return None


def _get_live_document(doc_name):
    """Return live App.Document by name, or None if closed/deleted."""
    if not doc_name or App is None:
        return None
    try:
        docs = App.listDocuments()
        if doc_name in docs:
            return docs[doc_name]
    except Exception:
        pass
    try:
        return App.getDocument(doc_name)
    except Exception:
        return None


def _get_live_object(doc_name, obj_name):
    """Return live FreeCAD document object by (doc_name, obj_name), or None."""
    doc = _get_live_document(doc_name)
    if doc is None or not obj_name:
        return None
    try:
        return doc.getObject(obj_name)
    except Exception:
        return None


def is_my5axis_operation(obj):
    """Return True if obj is a live My5AxisCAM 4/5-axis Path operation."""
    if obj is None:
        return False
    try:
        return bool(hasattr(obj, "Path") and hasattr(obj, "MachineMode"))
    except Exception:
        return False


def needs_part_space_preview(obj):
    """Return True when FreeCAD's built-in ViewProviderPath would render obj.Path offset/tilted."""
    if not is_my5axis_operation(obj):
        return False
    try:
        if bool(getattr(obj, "UseRTCP", False)):
            return True
        mm = str(getattr(obj, "MachineMode", "5Axis_AC") or "5Axis_AC")
        prof = kinematics.get_machine_profile(mm)
        if prof.get("kin", "table_table") != "table_table":
            return True
        piv = float(getattr(obj, "PivotLength", 0.0) or 0.0)
        if abs(piv) > 1e-4:
            return True
    except Exception:
        return False
    return False


def _linearize_arc_xy(x0, y0, z0, x1, y1, z1, i_off, j_off, cw=True, step_mm=0.5):
    """Linearize a planar or helical XY arc into intermediate (x, y, z) waypoints."""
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
    n_seg = max(2, min(96, int(math.ceil(arc_len / max(float(step_mm), 0.25)))))
    pts = []
    for k in range(1, n_seg + 1):
        t = k / float(n_seg)
        ang = ang0 + sign * sweep * t
        pts.append(
            (
                cx + r0 * math.cos(ang),
                cy + r0 * math.sin(ang),
                z0 + (z1 - z0) * t,
            )
        )
    return pts


def _append_segment_to_polylines(polylines, p0, p1, eps2=1e-10):
    """Append segment p0 -> p1 into a compact list of contiguous polylines."""
    dx = p1[0] - p0[0]
    dy = p1[1] - p0[1]
    dz = p1[2] - p0[2]
    if dx * dx + dy * dy + dz * dz <= eps2:
        return
    if polylines:
        last = polylines[-1][-1]
        ex = last[0] - p0[0]
        ey = last[1] - p0[1]
        ez = last[2] - p0[2]
        if ex * ex + ey * ey + ez * ez <= 1e-6:
            polylines[-1].append(p1)
            return
    polylines.append([p0, p1])


def decode_commands_to_part_space(
    commands,
    machine_mode="5Axis_AC",
    pivot_len=0.0,
    use_rtcp_default=False,
    rot_subdiv_deg=4.0,
):
    """Decode Path.Commands into true part-space (feed_polylines, rapid_polylines).

    Uses kinematics.inverse_machine_pose() identically to 5X Sim so the viewport preview
    matches simulated material removal across all 7 machine profiles and RTCP/Non-TCP modes.
    """
    if not commands:
        return [], []

    mm = str(machine_mode or "5Axis_AC")
    piv = float(pivot_len or 0.0)
    has_explicit_g434 = any(
        getattr(c, "Name", "").upper() == "G43.4" for c in commands
    )
    rtcp_active = bool(use_rtcp_default) and (not has_explicit_g434)

    cur = {"X": 0.0, "Y": 0.0, "Z": 0.0, "A": 0.0, "B": 0.0, "C": 0.0}
    has_pos = False
    modal_g = 0
    abs_mode = True
    return_mode = 98
    canned_init_z = 50.0
    canned_r = 5.0
    canned_z = 0.0
    canned_q = 0.0

    feed_polylines = []
    rapid_polylines = []
    sub_deg = max(1.0, float(rot_subdiv_deg))

    def _to_part(st, is_rtcp):
        p_part, _ = kinematics.inverse_machine_pose(
            st["A"],
            st["B"],
            st["C"],
            st["X"],
            st["Y"],
            st["Z"],
            pivot_len=piv,
            machine_mode=mm,
            use_rtcp=is_rtcp,
        )
        return (float(p_part[0]), float(p_part[1]), float(p_part[2]))

    def _emit_motion(st0, st1, is_rapid, is_rtcp):
        target = rapid_polylines if is_rapid else feed_polylines
        if is_rtcp:
            p0 = _to_part(st0, True)
            p1 = _to_part(st1, True)
            _append_segment_to_polylines(target, p0, p1)
            return

        d_rot = max(
            abs(st1["A"] - st0["A"]),
            abs(st1["B"] - st0["B"]),
            abs(st1["C"] - st0["C"]),
        )
        if d_rot > sub_deg * 0.5:
            n_sub = max(2, min(32, int(math.ceil(d_rot / sub_deg))))
            prev_p = _to_part(st0, False)
            for k in range(1, n_sub + 1):
                t = k / float(n_sub)
                mid = {
                    ax: st0[ax] + (st1[ax] - st0[ax]) * t
                    for ax in ("X", "Y", "Z", "A", "B", "C")
                }
                cur_p = _to_part(mid, False)
                _append_segment_to_polylines(target, prev_p, cur_p)
                prev_p = cur_p
        else:
            p0 = _to_part(st0, False)
            p1 = _to_part(st1, False)
            _append_segment_to_polylines(target, p0, p1)

    for cmd in commands:
        cname = str(getattr(cmd, "Name", "") or "").upper()
        g_num = _CMD_G_MAP.get(cname)
        params = getattr(cmd, "Parameters", None) or {}

        if g_num is not None:
            if isinstance(g_num, float) and abs(g_num - 43.4) < 0.05:
                rtcp_active = True
                continue
            gi = int(round(g_num))
            if gi in (0, 1, 2, 3):
                modal_g = gi
            elif gi == 49:
                rtcp_active = False
                continue
            elif gi in (73, 81, 82, 83):
                if modal_g not in (73, 81, 82, 83):
                    canned_init_z = cur["Z"]
                modal_g = gi
            elif gi == 80:
                modal_g = 0
                continue
            elif gi == 90:
                abs_mode = True
                continue
            elif gi == 91:
                abs_mode = False
                continue
            elif gi in (98, 99):
                return_mode = gi
                continue
        else:
            continue

        # Canned drilling cycles (for Non-TCP Table-Table w/ PivotLength != 0)
        if modal_g in (73, 81, 82, 83):
            if "R" in params:
                canned_r = float(params["R"]) if abs_mode else (cur["Z"] + float(params["R"]))
            if "Q" in params:
                canned_q = abs(float(params["Q"]))
            if "Z" in params:
                canned_z = float(params["Z"]) if abs_mode else (cur["Z"] + float(params["Z"]))
            tx = (
                (float(params["X"]) if abs_mode else cur["X"] + float(params["X"]))
                if "X" in params
                else cur["X"]
            )
            ty = (
                (float(params["Y"]) if abs_mode else cur["Y"] + float(params["Y"]))
                if "Y" in params
                else cur["Y"]
            )
            ret_z = max(canned_init_z, canned_r) if return_mode == 98 else canned_r
            if not has_pos:
                cur["X"], cur["Y"], cur["Z"] = tx, ty, ret_z
                has_pos = True

            def _step_z(nx, ny, nz, is_rap):
                st1 = dict(cur)
                st1["X"], st1["Y"], st1["Z"] = nx, ny, nz
                _emit_motion(cur, st1, is_rap, rtcp_active)
                cur["X"], cur["Y"], cur["Z"] = nx, ny, nz

            if cur["Z"] < canned_r - 1e-4:
                _step_z(cur["X"], cur["Y"], canned_r, True)
            _step_z(tx, ty, cur["Z"], True)
            if abs(cur["Z"] - canned_r) > 1e-4:
                _step_z(tx, ty, canned_r, True)
            if modal_g in (73, 83) and canned_q > 1e-4 and canned_r > canned_z + canned_q + 1e-4:
                cd = canned_r
                while cd > canned_z + 1e-4:
                    nd = max(canned_z, cd - canned_q)
                    _step_z(tx, ty, nd, False)
                    if nd > canned_z + 1e-4:
                        if modal_g == 83:
                            _step_z(tx, ty, canned_r, True)
                            _step_z(tx, ty, min(canned_r, nd + 0.5), True)
                        else:
                            _step_z(tx, ty, min(canned_r, nd + 1.0), True)
                    cd = nd
            else:
                _step_z(tx, ty, canned_z, False)
            _step_z(tx, ty, ret_z, True)
            continue

        has_coord = any(ax in params for ax in ("X", "Y", "Z", "A", "B", "C"))
        has_ij = ("I" in params) or ("J" in params)
        if not has_coord and not has_ij:
            continue

        nxt = dict(cur)
        for ax in ("X", "Y", "Z", "A", "B", "C"):
            if ax in params:
                v = float(params[ax])
                nxt[ax] = v if abs_mode else (cur[ax] + v)

        if not has_pos:
            # Anchor start cleanly at the first move with XYZ coordinates (no bogus origin spike)
            cur = nxt
            if any(ax in params for ax in ("X", "Y", "Z")):
                has_pos = True
            continue

        if modal_g in (2, 3) and has_ij:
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
                step_mm=0.5,
            )
            st_prev = dict(cur)
            for ax_p, ay_p, az_p in arc_pts:
                st_cur = dict(nxt)
                st_cur["X"], st_cur["Y"], st_cur["Z"] = ax_p, ay_p, az_p
                _emit_motion(st_prev, st_cur, False, rtcp_active)
                st_prev = st_cur
        else:
            _emit_motion(cur, nxt, modal_g == 0, rtcp_active)

        cur = nxt

    return feed_polylines, rapid_polylines


def _build_lineset_branch(polylines, rgb_color, line_width=2.0):
    """Build a lightweight Coin3D SoSeparator rendering a list of polylines in one draw call."""
    if coin is None or not polylines:
        return None
    pts = []
    counts = []
    for pl in polylines:
        if len(pl) >= 2:
            pts.extend(pl)
            counts.append(len(pl))
    if not counts:
        return None

    sep = coin.SoSeparator()
    lm = coin.SoLightModel()
    lm.model.setValue(coin.SoLightModel.BASE_COLOR)
    sep.addChild(lm)

    ds = coin.SoDrawStyle()
    ds.style.setValue(coin.SoDrawStyle.LINES)
    ds.lineWidth.setValue(float(line_width))
    sep.addChild(ds)

    col = coin.SoBaseColor()
    col.rgb.setValue(float(rgb_color[0]), float(rgb_color[1]), float(rgb_color[2]))
    sep.addChild(col)

    coords = coin.SoCoordinate3()
    coords.point.setValues(0, len(pts), pts)
    sep.addChild(coords)

    lines = coin.SoLineSet()
    lines.numVertices.setValues(0, len(counts), counts)
    sep.addChild(lines)
    return sep


def _get_mode_separator(vobj):
    """Locate the Coin3D display-mode separator inside ViewProviderPath.SwitchNode."""
    if vobj is None or coin is None:
        return None
    try:
        sw = getattr(vobj, "SwitchNode", None)
        if sw is None:
            return None
        n_ch = int(sw.getNumChildren())
        if n_ch <= 0:
            return None
        which = int(sw.whichChild.getValue())
        idx = which if (0 <= which < n_ch) else 0
        child = sw.getChild(idx)
        if isinstance(child, coin.SoGroup):
            return child
    except Exception:
        return None
    return None


def _resolve_colors_and_width(vobj):
    """Match the operation's configured PathColor / NormalColor and LineWidth when available."""
    feed_col = _DEFAULT_FEED_COLOR
    rapid_col = _DEFAULT_RAPID_COLOR
    lw = 2.0
    if vobj is None:
        return feed_col, rapid_col, lw
    try:
        for attr in ("PathColor", "NormalColor"):
            c = getattr(vobj, attr, None)
            if isinstance(c, (tuple, list)) and len(c) >= 3:
                feed_col = (float(c[0]), float(c[1]), float(c[2]))
                break
        rc = getattr(vobj, "RapidColor", None)
        if isinstance(rc, (tuple, list)) and len(rc) >= 3:
            rapid_col = (float(rc[0]), float(rc[1]), float(rc[2]))
        v_lw = float(getattr(vobj, "LineWidth", 2.0))
        if 0.5 <= v_lw <= 8.0:
            lw = v_lw
    except Exception:
        pass
    return feed_col, rapid_col, lw


def _remove_nodes_from_sep(mode_sep, nodes):
    if mode_sep is None:
        return
    for node in nodes:
        if node is None:
            continue
        try:
            idx = mode_sep.findChild(node)
            if idx >= 0:
                mode_sep.removeChild(idx)
        except Exception:
            pass


def detach_object_preview(obj_or_key):
    """Remove any attached part-space overlay and restore FreeCAD's native C++ path display."""
    key = obj_or_key if isinstance(obj_or_key, tuple) else _safe_obj_key(obj_or_key)
    if key is None:
        return False
    entry = _OVERLAY_REGISTRY.pop(key, None)
    if not entry:
        return False
    _remove_nodes_from_sep(
        entry.get("mode_sep"),
        (entry.get("overlay_sep"), entry.get("hide_style"), entry.get("hide_pick")),
    )
    return True


def _build_signature(obj, cmds, feed_col, rapid_col, lw):
    n = len(cmds)
    first_s = cmds[0].toGCode() if n > 0 else ""
    mid_s = cmds[n // 2].toGCode() if n > 2 else ""
    last_s = cmds[-1].toGCode() if n > 1 else ""
    return (
        n,
        first_s,
        mid_s,
        last_s,
        str(getattr(obj, "MachineMode", "5Axis_AC")),
        bool(getattr(obj, "UseRTCP", False)),
        round(float(getattr(obj, "PivotLength", 0.0) or 0.0), 4),
        bool(getattr(obj, "Active", True)),
        feed_col,
        rapid_col,
        lw,
    )


def sync_object_preview(obj):
    """Attach, update, or detach the true part-space Coin3D path preview for obj.

    Returns True if a part-space preview is active, False if native rendering is used.
    """
    if coin is None or not is_my5axis_operation(obj):
        return False
    if App is not None and not getattr(App, "GuiUp", False):
        return False

    key = _safe_obj_key(obj)
    if key is None:
        return False

    if not needs_part_space_preview(obj):
        detach_object_preview(key)
        return False

    try:
        vobj = getattr(obj, "ViewObject", None)
        mode_sep = _get_mode_separator(vobj)
        if mode_sep is None:
            return False

        path_obj = getattr(obj, "Path", None)
        cmds = (
            list(getattr(path_obj, "Commands", None) or [])
            if getattr(obj, "Active", True)
            else []
        )
        feed_col, rapid_col, lw = _resolve_colors_and_width(vobj)
        sig = _build_signature(obj, cmds, feed_col, rapid_col, lw)
    except Exception:
        return False

    existing = _OVERLAY_REGISTRY.get(key)
    if (
        existing is not None
        and existing.get("mode_sep") is mode_sep
        and existing.get("sig") == sig
    ):
        try:
            if (
                mode_sep.findChild(existing["overlay_sep"]) == 0
                and mode_sep.findChild(existing["hide_style"]) == 1
                and mode_sep.findChild(existing["hide_pick"]) == 2
            ):
                return True
        except Exception:
            pass

    # Rebuild overlay cleanly
    detach_object_preview(key)

    try:
        mm = str(getattr(obj, "MachineMode", "5Axis_AC") or "5Axis_AC")
        use_rtcp = bool(getattr(obj, "UseRTCP", False))
        piv = 0.0 if use_rtcp else float(getattr(obj, "PivotLength", 0.0) or 0.0)
        feed_pls, rapid_pls = decode_commands_to_part_space(
            cmds,
            machine_mode=mm,
            pivot_len=piv,
            use_rtcp_default=use_rtcp,
        )

        overlay_sep = coin.SoSeparator()
        rapid_branch = _build_lineset_branch(rapid_pls, rapid_col, line_width=max(1.0, lw - 0.5))
        feed_branch = _build_lineset_branch(feed_pls, feed_col, line_width=lw)
        if rapid_branch is not None:
            overlay_sep.addChild(rapid_branch)
        if feed_branch is not None:
            overlay_sep.addChild(feed_branch)

        # In Coin3D, setOverride(True) lives on the SoNode (SoDrawStyle / SoPickStyle),
        # NOT on the SoSFEnum field — this prevents FreeCAD's native child SoDrawStyle
        # from resetting style back to LINES and drawing the mis-rotated native path.
        hide_style = coin.SoDrawStyle()
        hide_style.style.setValue(coin.SoDrawStyle.INVISIBLE)
        if hasattr(hide_style, "setOverride"):
            hide_style.setOverride(True)

        hide_pick = coin.SoPickStyle()
        hide_pick.style.setValue(coin.SoPickStyle.UNPICKABLE)
        if hasattr(hide_pick, "setOverride"):
            hide_pick.setOverride(True)

        # Mount order inside mode_sep (SoSeparator):
        #   0: overlay_sep  -> draws true part-space path in isolated SoSeparator scope
        #   1: hide_style   -> forces INVISIBLE + drawStyleOverride for all native C++ siblings
        #   2: hide_pick    -> forces UNPICKABLE + pickStyleOverride for all native C++ siblings
        #   3+: native FreeCAD ViewProviderPath nodes (suppressed cleanly, never reparented)
        mode_sep.insertChild(overlay_sep, 0)
        mode_sep.insertChild(hide_style, 1)
        mode_sep.insertChild(hide_pick, 2)

        _OVERLAY_REGISTRY[key] = {
            "mode_sep": mode_sep,
            "overlay_sep": overlay_sep,
            "hide_style": hide_style,
            "hide_pick": hide_pick,
            "sig": sig,
        }
        return True
    except Exception:
        detach_object_preview(key)
        return False


def sync_document_previews(doc_or_name):
    """Sync all My5AxisCAM operations in a FreeCAD document (accepts Document or name string)."""
    if isinstance(doc_or_name, str):
        doc = _get_live_document(doc_or_name)
    else:
        doc = doc_or_name
    if doc is None:
        return 0
    try:
        objs = list(getattr(doc, "Objects", None) or [])
    except Exception:
        # Gracefully ignore transient/deleted FreeCAD App::Document wrappers
        return 0
    count = 0
    for obj in objs:
        if is_my5axis_operation(obj):
            if sync_object_preview(obj):
                count += 1
    return count


def sync_all_documents():
    """Sync all My5AxisCAM operations across all currently open FreeCAD documents."""
    if App is None or not getattr(App, "GuiUp", False):
        return 0
    total = 0
    try:
        doc_names = list(App.listDocuments().keys())
    except Exception:
        doc_names = []
    for doc_name in doc_names:
        total += sync_document_previews(doc_name)
    return total


class _PathPreviewObserver:
    """App.DocumentObserver keeping part-space Coin3D path previews synced automatically.

    Stores only string names (doc_name, obj_name) across QTimer callbacks so deleted
    transient documents/objects on startup never trigger ReferenceError.
    """

    def __init__(self):
        self._pending_keys = set()
        self._pending_docs = set()
        self._obj_timer_scheduled = False
        self._doc_timer_scheduled = False

    def _queue_key(self, key):
        if key is None:
            return
        self._pending_keys.add(key)
        if QtCore is not None:
            if not self._obj_timer_scheduled:
                self._obj_timer_scheduled = True
                QtCore.QTimer.singleShot(0, self._flush_pending_objs)
        else:
            self._flush_pending_objs()

    def _queue_doc(self, doc, delay_ms=100):
        doc_name = _safe_doc_name(doc)
        if not doc_name:
            return
        self._pending_docs.add(doc_name)
        if QtCore is not None:
            if not self._doc_timer_scheduled:
                self._doc_timer_scheduled = True
                QtCore.QTimer.singleShot(int(delay_ms), self._flush_pending_docs)
        else:
            self._flush_pending_docs()

    def _flush_pending_objs(self):
        self._obj_timer_scheduled = False
        batch = list(self._pending_keys)
        self._pending_keys.clear()
        retry = []
        for doc_name, obj_name in batch:
            obj = _get_live_object(doc_name, obj_name)
            if obj is None:
                detach_object_preview((doc_name, obj_name))
                continue
            try:
                if (
                    needs_part_space_preview(obj)
                    and _get_mode_separator(getattr(obj, "ViewObject", None)) is None
                ):
                    retry.append((doc_name, obj_name))
                else:
                    sync_object_preview(obj)
            except Exception:
                pass
        if retry and QtCore is not None:
            def _retry_once(keys=retry):
                for dn, on in keys:
                    o = _get_live_object(dn, on)
                    if o is not None:
                        sync_object_preview(o)
            QtCore.QTimer.singleShot(120, _retry_once)

    def _flush_pending_docs(self):
        self._doc_timer_scheduled = False
        doc_names = list(self._pending_docs)
        self._pending_docs.clear()
        for doc_name in doc_names:
            sync_document_previews(doc_name)

    def slotChangedObject(self, obj, prop):
        if prop in _WATCHED_PROPS and is_my5axis_operation(obj):
            self._queue_key(_safe_obj_key(obj))

    def slotRecomputedObject(self, obj):
        if is_my5axis_operation(obj):
            self._queue_key(_safe_obj_key(obj))

    def slotFinishRestoreDocument(self, doc):
        self._queue_doc(doc, delay_ms=150)

    def slotActivateDocument(self, doc):
        self._queue_doc(doc, delay_ms=80)

    def slotDeletedObject(self, obj):
        key = _safe_obj_key(obj)
        if key is not None:
            detach_object_preview(key)

    def slotDeletedDocument(self, doc):
        doc_name = _safe_doc_name(doc)
        if not doc_name:
            return
        self._pending_docs.discard(doc_name)
        stale = [k for k in list(_OVERLAY_REGISTRY.keys()) if k[0] == doc_name]
        for k in stale:
            _OVERLAY_REGISTRY.pop(k, None)


def install_preview_observer():
    """Install the singleton DocumentObserver once per FreeCAD GUI session."""
    global _OBSERVER_INSTANCE
    if App is None or not getattr(App, "GuiUp", False) or coin is None:
        return None
    if _OBSERVER_INSTANCE is not None:
        return _OBSERVER_INSTANCE
    obs = _PathPreviewObserver()
    App.addDocumentObserver(obs)
    _OBSERVER_INSTANCE = obs
    if QtCore is not None:
        QtCore.QTimer.singleShot(400, sync_all_documents)
    return obs
