# -*- coding: utf-8 -*-
"""My5AxisCAM v2.6.2_Universal 3+2 Indexed Auto-Positional & OCL 3D Surface Operation (Multi-Plane Auto-Grouping, Camera-View OCL Alignment, Direct OCL Flat/Ball/Bullnose, Live Visual Preview, Stock-Swing Safe Retract)."""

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

try:
    from pivy import coin
except ImportError:
    coin = None

import cam_common
import kinematics
import ui_helpers


class IndexOpProxy:
    def __init__(
        self,
        obj,
        angle_a=0.0,
        angle_b=0.0,
        angle_c=0.0,
        machine_mode="5Axis_AC",
        base_op=None,
        tool_controller=None,
        clearance_z=50.0,
        pivot_len=0.0,
        return_to_zero=True,
        polar_pattern=False,
        polar_count=6,
        polar_span=360.0,
        use_rtcp=False,
    ):
        obj.Proxy = self
        self.init_props(obj)
        obj.MachineMode = str(machine_mode)
        obj.UseRTCP = bool(use_rtcp)
        obj.AngleA = float(angle_a)
        obj.AngleB = float(angle_b)
        obj.AngleC = float(angle_c)
        obj.Base = base_op
        if tool_controller is not None:
            obj.ToolController = tool_controller
        elif base_op is not None and hasattr(base_op, "ToolController"):
            obj.ToolController = base_op.ToolController
        obj.ClearanceHeight = float(clearance_z)
        obj.PivotLength = float(pivot_len)
        obj.ReturnRotaryToZero = bool(return_to_zero)
        obj.PolarPattern = bool(polar_pattern)
        obj.PolarCount = max(2, int(polar_count))
        obj.PolarSpan = float(polar_span)

    def init_props(self, obj):
        props = [
            ("App::PropertyLink", "Base", "Index", "Source 3-axis CAM operation", None),
            ("App::PropertyLink", "ToolController", "Path", "Tool Controller for this operation", None),
            ("App::PropertyFloat", "AngleA", "Index", "Indexed A-axis angle around X (deg)", 0.0),
            ("App::PropertyFloat", "AngleB", "Index", "Indexed B-axis angle around Y (deg)", 0.0),
            ("App::PropertyFloat", "AngleC", "Index", "Indexed C-axis angle around Z (deg)", 0.0),
            ("App::PropertyFloat", "ClearanceHeight", "Index", "Safe Z retract before/after rotary index (mm)", 50.0),
            ("App::PropertyFloat", "PivotLength", "Index", "Tool-tip to rotary pivot length baked into TempGeo (mm)", 0.0),
            ("App::PropertyBool", "ReturnRotaryToZero", "Index", "Return rotary axes to 0 deg at ClearanceHeight after this indexed operation", True),
            ("App::PropertyBool", "PolarPattern", "Pattern", "Repeat this indexed operation around the active rotary axis", False),
            ("App::PropertyInteger", "PolarCount", "Pattern", "Number of polar pattern copies", 6),
            ("App::PropertyFloat", "PolarSpan", "Pattern", "Total angular span for polar pattern (deg; 360 = full circle)", 360.0),
            ("App::PropertyBool", "Active", "Path", "Enable or disable this operation", True),
        ]
        for ptype, pname, pgroup, pdoc, pval in props:
            if not hasattr(obj, pname):
                obj.addProperty(ptype, pname, pgroup, pdoc)
                setattr(obj, pname, pval)

        if not hasattr(obj, "UseRTCP"):
            obj.addProperty(
                "App::PropertyBool",
                "UseRTCP",
                "Index",
                "Emit part-space X/Y/Z with G43.4/G49 for RTCP/TCP controllers (transforms aligned 3-axis path to part coordinates)",
            )
            obj.UseRTCP = False

        if not hasattr(obj, "MachineMode"):
            obj.addProperty(
                "App::PropertyEnumeration",
                "MachineMode",
                "Index",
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
        base_op = getattr(obj, "Base", None)
        if not base_op or not hasattr(base_op, "Path"):
            return

        if hasattr(base_op, "ToolController") and base_op.ToolController is not None:
            if obj.ToolController != base_op.ToolController:
                obj.ToolController = base_op.ToolController

        cz = round(float(obj.ClearanceHeight), 4)
        mode = str(getattr(obj, "MachineMode", "5Axis_AC"))
        use_rtcp = bool(getattr(obj, "UseRTCP", False))
        piv = float(getattr(obj, "PivotLength", 0.0))
        ang_a = float(obj.AngleA)
        ang_b = float(getattr(obj, "AngleB", 0.0))
        ang_c = float(obj.AngleC)
        p_ax, _ = kinematics.polar_pattern_axis_info(mode)
        use_polar = (p_ax is not None) and bool(getattr(obj, "PolarPattern", False)) and int(getattr(obj, "PolarCount", 1)) >= 2
        offsets = (
            kinematics.compute_polar_pattern_offsets(
                int(getattr(obj, "PolarCount", 6)),
                float(getattr(obj, "PolarSpan", 360.0)),
            )
            if use_polar
            else [0.0]
        )

        cmds = [Path.Command("G94")]
        if use_rtcp:
            cmds.append(Path.Command("G0", {"Z": cz}))
            cmds.append(Path.Command("G43.4"))
        base_cmds = list(base_op.Path.Commands)
        for off_deg in offsets:
            cur_a = ang_a + (off_deg if p_ax == "A" else 0.0)
            cur_b = ang_b + (off_deg if p_ax == "B" else 0.0)
            cur_c = ang_c + (off_deg if p_ax == "C" else 0.0)
            rot_params = kinematics.format_rotary_words(
                cur_a, cur_b, cur_c, machine_mode=mode, decimals=3
            )
            cmds.append(Path.Command("G0", {"Z": cz}))
            cmds.append(Path.Command("G0", rot_params))
            mapped = kinematics.transform_aligned_path_commands(
                base_cmds, cur_a, cur_b, cur_c,
                pivot_len=piv, machine_mode=mode, use_rtcp=use_rtcp, path_mod=Path,
            )
            cmds.extend(mapped)
        cmds.append(Path.Command("G0", {"Z": cz}))
        if bool(getattr(obj, "ReturnRotaryToZero", True)):
            cmds.append(Path.Command("G0", kinematics.get_zero_rotary_words(mode)))
        if use_rtcp:
            cmds.append(Path.Command("G49"))
        obj.Path = Path.Path(cmds)


_INDEX_SNAPSHOT_PROPS = (
    "ToolController",
    "MachineMode",
    "UseRTCP",
    "AngleA",
    "AngleB",
    "AngleC",
    "ClearanceHeight",
    "PivotLength",
    "ReturnRotaryToZero",
    "PolarPattern",
    "PolarCount",
    "PolarSpan",
)


class IndexOpEditDialog(QtWidgets.QDialog):
    """Non-modal editor for 3+2 / 3+1 INDEX_ operations with live Apply and nested BASE op jump."""

    def __init__(self, obj):
        super().__init__(Gui.getMainWindow())
        self.obj = obj
        self._snapshot = ui_helpers.snapshot_obj_props(obj, _INDEX_SNAPSHOT_PROPS)
        self._applied = False
        self._committed = False
        self.setWindowTitle(f"My 5-Axis CAM — Indexed Op: {getattr(obj, 'Label', 'INDEX')}")
        self.setMinimumWidth(420)

        layout = QtWidgets.QVBoxLayout(self)

        self.form = QtWidgets.QFormLayout()

        self.tc_cb = QtWidgets.QComboBox()
        ui_helpers.populate_tool_controller_combo(self.tc_cb, obj)
        self.tc_cb.setToolTip("Tool Controller assigned to both this indexed wrapper and its nested 2.5D operation.")
        self.form.addRow("Tool Controller:", self.tc_cb)

        self.mode_cb = QtWidgets.QComboBox()
        for val, label in kinematics.MACHINE_MODES:
            self.mode_cb.addItem(label, val)
        cur_mode = str(getattr(obj, "MachineMode", "5Axis_AC"))
        idx_m = self.mode_cb.findData(cur_mode)
        self.mode_cb.setCurrentIndex(idx_m if idx_m >= 0 else 0)
        self.form.addRow("Machine Mode:", self.mode_cb)

        self.a_spin = QtWidgets.QDoubleSpinBox()
        self.a_spin.setRange(-360.0, 360.0)
        self.a_spin.setDecimals(3)
        self.a_spin.setSuffix(" deg")
        self.a_spin.setValue(float(getattr(obj, "AngleA", 0.0)))
        self.form.addRow("Indexed Angle A:", self.a_spin)

        self.b_spin = QtWidgets.QDoubleSpinBox()
        self.b_spin.setRange(-360.0, 360.0)
        self.b_spin.setDecimals(3)
        self.b_spin.setSuffix(" deg")
        self.b_spin.setValue(float(getattr(obj, "AngleB", 0.0)))
        self.form.addRow("Indexed Angle B:", self.b_spin)

        self.c_spin = QtWidgets.QDoubleSpinBox()
        self.c_spin.setRange(-360.0, 360.0)
        self.c_spin.setDecimals(3)
        self.c_spin.setSuffix(" deg")
        self.c_spin.setValue(float(getattr(obj, "AngleC", 0.0)))
        self.form.addRow("Indexed Angle C:", self.c_spin)

        self.pivot_spin = QtWidgets.QDoubleSpinBox()
        self.pivot_spin.setRange(-2000.0, 2000.0)
        self.pivot_spin.setDecimals(3)
        self.pivot_spin.setSuffix(" mm")
        self.pivot_spin.setValue(float(getattr(obj, "PivotLength", 0.0)))
        self.pivot_spin.setToolTip("PivotLength used when TempGeo was rotated for this indexed plane.")
        self.form.addRow("Pivot Length:", self.pivot_spin)

        self.unlock_angles_cb = QtWidgets.QCheckBox("Unlock Rotary Angles / Mode (Manual Override)")
        self.unlock_angles_cb.setChecked(False)
        self.unlock_angles_cb.setToolTip(
            "By default angles and machine mode are locked so they stay matched to the baked TempGeo / BASE 2.5D path. "
            "Check only if you intentionally want a raw rotary G-code override."
        )
        self.form.addRow("", self.unlock_angles_cb)

        self.override_warn_lbl = QtWidgets.QLabel(
            "Warning: Manual angle override updates G0 rotary commands only; it does NOT re-rotate TempGeo or regenerate the nested BASE op."
        )
        self.override_warn_lbl.setWordWrap(True)
        self.override_warn_lbl.setStyleSheet(
            "QLabel { background: #451a03; color: #fde68a; border: 1px solid #f59e0b; "
            "padding: 5px; border-radius: 4px; font-size: 11px; }"
        )
        self.override_warn_lbl.setVisible(False)
        self.form.addRow("", self.override_warn_lbl)

        self.clear_spin = QtWidgets.QDoubleSpinBox()
        self.clear_spin.setRange(-500.0, 1000.0)
        self.clear_spin.setDecimals(2)
        self.clear_spin.setSuffix(" mm")
        self.clear_spin.setValue(float(getattr(obj, "ClearanceHeight", 50.0)))
        self.clear_spin.setToolTip("Safe Z retract height before and after rotary indexing.")
        self.form.addRow("Clearance Height:", self.clear_spin)

        self.rtcp_cb = QtWidgets.QCheckBox("Use RTCP / TCP Mode (G43.4 — Part-Space XYZ)")
        self.rtcp_cb.setChecked(bool(getattr(obj, "UseRTCP", False)))
        self.rtcp_cb.setToolTip("Emit part-space X/Y/Z with G43.4/G49 for controllers with RTCP/TCPC.")
        self.form.addRow("", self.rtcp_cb)

        self.ret_zero_cb = QtWidgets.QCheckBox("Return Rotary Axes to 0 deg After Operation")
        self.ret_zero_cb.setChecked(bool(getattr(obj, "ReturnRotaryToZero", True)))
        self.form.addRow("", self.ret_zero_cb)

        self.polar_cb = QtWidgets.QCheckBox("Polar Pattern (Around Rotary Axis)")
        self.polar_cb.setChecked(bool(getattr(obj, "PolarPattern", False)))
        self.polar_cb.setToolTip(
            "Repeat this indexed operation around the machine's rotary axis (C in 5-axis, A/B in 4-axis)."
        )
        self.form.addRow("", self.polar_cb)

        self.polar_count_spin = QtWidgets.QSpinBox()
        self.polar_count_spin.setRange(2, 360)
        self.polar_count_spin.setValue(max(2, int(getattr(obj, "PolarCount", 6))))
        self.form.addRow("Pattern Copies:", self.polar_count_spin)

        self.polar_span_spin = QtWidgets.QDoubleSpinBox()
        self.polar_span_spin.setRange(-3600.0, 3600.0)
        self.polar_span_spin.setDecimals(1)
        self.polar_span_spin.setSuffix(" deg")
        self.polar_span_spin.setValue(float(getattr(obj, "PolarSpan", 360.0)))
        self.form.addRow("Total Span:", self.polar_span_spin)

        self.polar_info_lbl = QtWidgets.QLabel("")
        self.polar_info_lbl.setStyleSheet("QLabel { color: #38bdf8; font-size: 11px; }")
        self.form.addRow("", self.polar_info_lbl)

        layout.addLayout(self.form)

        base_op = getattr(obj, "Base", None)
        if ui_helpers.is_obj_alive(base_op):
            self.edit_base_btn = QtWidgets.QPushButton(f"Edit Nested 2.5D Operation ({base_op.Label})...")
            self.edit_base_btn.setToolTip("Open FreeCAD's native task panel for the nested BASE_ operation.")
            self.edit_base_btn.clicked.connect(self._open_base_editor)
            layout.addWidget(self.edit_base_btn)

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

        self.mode_cb.currentIndexChanged.connect(self._sync_mode_widgets)
        self.unlock_angles_cb.toggled.connect(self._sync_mode_widgets)
        self.polar_cb.toggled.connect(self._sync_mode_widgets)
        self.polar_count_spin.valueChanged.connect(self._sync_mode_widgets)
        self.polar_span_spin.valueChanged.connect(self._sync_mode_widgets)
        self._sync_mode_widgets()

    def _sync_mode_widgets(self):
        mode = self.mode_cb.currentData() or "5Axis_AC"
        unlocked = self.unlock_angles_cb.isChecked()
        self.mode_cb.setEnabled(unlocked)
        self.a_spin.setEnabled(unlocked)
        self.b_spin.setEnabled(unlocked)
        self.c_spin.setEnabled(unlocked)
        self.pivot_spin.setEnabled(False)
        ui_helpers.set_form_row_visible(self.form, self.override_warn_lbl, unlocked)
        active_ax = kinematics.get_active_axes(mode)
        ui_helpers.set_form_row_visible(self.form, self.a_spin, "A" in active_ax)
        ui_helpers.set_form_row_visible(self.form, self.b_spin, "B" in active_ax)
        ui_helpers.set_form_row_visible(self.form, self.c_spin, "C" in active_ax)
        p_on = self.polar_cb.isChecked()
        ui_helpers.set_form_row_visible(self.form, self.polar_count_spin, p_on)
        ui_helpers.set_form_row_visible(self.form, self.polar_span_spin, p_on)
        ui_helpers.set_form_row_visible(self.form, self.polar_info_lbl, p_on)
        if p_on:
            self.polar_info_lbl.setText(
                kinematics.format_polar_pattern_summary(
                    self.polar_count_spin.value(), self.polar_span_spin.value(), machine_mode=mode
                )
            )

    def _open_base_editor(self):
        global _active_base_watcher
        if not ui_helpers.is_obj_alive(self.obj):
            return
        base_op = getattr(self.obj, "Base", None)
        if ui_helpers.is_obj_alive(base_op) and Gui.ActiveDocument:
            try:
                if _active_base_watcher is not None:
                    try:
                        _active_base_watcher.cleanup()
                    except Exception:
                        pass
                _active_base_watcher = _BaseOpPreviewWatcher(self.obj, base_op)
                _active_base_watcher.start()
                Gui.ActiveDocument.setEdit(base_op.Name)
            except Exception as exc:
                if _active_base_watcher is not None:
                    try:
                        _active_base_watcher.cleanup()
                    except Exception:
                        pass
                    _active_base_watcher = None
                App.Console.PrintWarning(f"[My5AxisCAM] Could not open nested op editor: {exc}\n")

    def apply_changes(self):
        if not ui_helpers.is_obj_alive(self.obj):
            self.close()
            return False
        tc = self.tc_cb.currentData()
        if tc is not None:
            self.obj.ToolController = tc
            base_op = getattr(self.obj, "Base", None)
            if ui_helpers.is_obj_alive(base_op) and hasattr(base_op, "ToolController"):
                base_op.ToolController = tc
                try:
                    base_op.recompute()
                except Exception:
                    pass
        if self.unlock_angles_cb.isChecked():
            self.obj.MachineMode = self.mode_cb.currentData() or "5Axis_AC"
            self.obj.AngleA = self.a_spin.value()
            self.obj.AngleB = self.b_spin.value()
            self.obj.AngleC = self.c_spin.value()
        self.obj.ClearanceHeight = self.clear_spin.value()
        self.obj.UseRTCP = self.rtcp_cb.isChecked()
        self.obj.ReturnRotaryToZero = self.ret_zero_cb.isChecked()
        self.obj.PolarPattern = self.polar_cb.isChecked()
        self.obj.PolarCount = self.polar_count_spin.value()
        self.obj.PolarSpan = self.polar_span_spin.value()
        self.obj.Proxy.execute(self.obj)
        self.obj.Document.recompute()
        self._applied = True
        n_cmds = len(self.obj.Path.Commands) if getattr(self.obj, "Path", None) else 0
        self.status_lbl.setText(f"Applied: {n_cmds} path command(s).")
        self.status_lbl.setVisible(True)
        return True

    def save(self):
        if self.apply_changes():
            self._committed = True
            self.accept()

    def _rollback_if_needed(self):
        if (not self._committed) and self._applied and ui_helpers.is_obj_alive(self.obj):
            ui_helpers.restore_obj_props(self.obj, self._snapshot)
            base_op = getattr(self.obj, "Base", None)
            snap_tc = self._snapshot.get("ToolController")
            if snap_tc is not None and ui_helpers.is_obj_alive(base_op) and hasattr(base_op, "ToolController"):
                base_op.ToolController = snap_tc
                try:
                    base_op.recompute()
                except Exception:
                    pass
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


def open_index_dialog(obj):
    return ui_helpers.open_non_modal_dialog("index", obj, IndexOpEditDialog)


class IndexOpViewProvider:
    def __init__(self, vobj):
        self.Object = vobj.Object
        vobj.Proxy = self

    def attach(self, vobj):
        self.Object = vobj.Object

    def setEdit(self, vobj, mode):
        open_index_dialog(vobj.Object)
        return False

    def claimChildren(self):
        obj = getattr(self, "Object", None)
        if obj and hasattr(obj, "Base") and obj.Base is not None:
            return [obj.Base]
        return []

    def getIcon(self):
        return cam_common.icon_path("icon_positional.svg")

    def dumps(self):
        return None

    def loads(self, state):
        return None

    def __getstate__(self):
        return None

    def __setstate__(self, state):
        return None


def _get_qty_value(prop, default=0.0):
    if prop is None:
        return default
    try:
        return float(prop.Value)
    except AttributeError:
        try:
            return float(prop)
        except Exception:
            return default


def _get_setup_offsets(job):
    """Read SafeHeightOffset and ClearanceHeightOffset from Job SetupSheet (with sensible defaults)."""
    safe_off = 5.0
    clear_off = 5.0
    ss = getattr(job, "SetupSheet", None) if job else None
    if ss is not None:
        if hasattr(ss, "SafeHeightOffset"):
            v = _get_qty_value(ss.SafeHeightOffset, 5.0)
            if v > 0.0:
                safe_off = v
        if hasattr(ss, "ClearanceHeightOffset"):
            v = _get_qty_value(ss.ClearanceHeightOffset, 5.0)
            if v > 0.0:
                clear_off = v
    return safe_off, clear_off


def _build_pivot_transform_matrix(rot, pivot_len=0.0):
    """Build exact 4x4 non-TCP transform: Translate(0,0,-p) * Rot * Translate(0,0,+p).

    Matches kinematics.head_head_transform and rotary_4axis_transform identically across
    5Axis_AC, 4Axis_A_X, and 4Axis_B_Y.
    """
    p = float(pivot_len)
    rot_m = rot.toMatrix()
    if abs(p) <= 1e-6:
        return rot_m
    t_plus = App.Matrix()
    t_plus.move(App.Vector(0.0, 0.0, p))
    t_minus = App.Matrix()
    t_minus.move(App.Vector(0.0, 0.0, -p))
    return t_minus.multiply(rot_m).multiply(t_plus)


def _rotation_from_index_angles(angle_a, angle_b, angle_c, machine_mode="5Axis_AC"):
    """Reconstruct the forward alignment App.Rotation from stored INDEX_ rotary angles."""
    return kinematics.get_alignment_rotation(angle_a, angle_b, angle_c, machine_mode=machine_mode)


def _build_preview_sbmatrix(rot, pivot_len=0.0):
    """Build Coin3D SbMatrix for the inverse pivot-aware alignment transform (visual-only)."""
    if coin is None or rot is None:
        return None
    try:
        inv_mat = _build_pivot_transform_matrix(rot.inverted(), pivot_len=pivot_len)
        # Coin3D SbMatrix uses row-vector convention (transpose of FreeCAD's column-vector App.Matrix)
        return coin.SbMatrix(
            inv_mat.A11, inv_mat.A21, inv_mat.A31, inv_mat.A41,
            inv_mat.A12, inv_mat.A22, inv_mat.A32, inv_mat.A42,
            inv_mat.A13, inv_mat.A23, inv_mat.A33, inv_mat.A43,
            inv_mat.A14, inv_mat.A24, inv_mat.A34, inv_mat.A44,
        )
    except Exception:
        return None


def _attach_visual_preview_transform(op, rot, pivot_len=0.0):
    """Attach a temporary visual-only Coin3D SoMatrixTransform to op.ViewObject.RootNode.

    Displays the leveled 2.5D preview toolpath directly on the angled part face while
    FreeCAD's native task panel is open, without modifying op.Path or op.Placement.
    Returns (root_node, xf_node) handle for _detach_visual_preview_transform, or None.
    """
    if not (App.GuiUp and coin is not None and op is not None):
        return None
    vobj = getattr(op, "ViewObject", None)
    root = getattr(vobj, "RootNode", None) if vobj is not None else None
    if root is None:
        return None
    sb = _build_preview_sbmatrix(rot, pivot_len=pivot_len)
    if sb is None:
        return None
    try:
        xf = coin.SoMatrixTransform()
        xf.matrix.setValue(sb)
        root.insertChild(xf, 0)
        return (root, xf)
    except Exception:
        return None


def _detach_visual_preview_transform(handle):
    """Remove a previously attached temporary Coin3D preview transform."""
    if not handle:
        return
    root, xf = handle
    try:
        idx = root.findChild(xf)
        if idx >= 0:
            root.removeChild(idx)
    except Exception:
        pass


_active_base_watcher = None


class _BaseOpPreviewWatcher(QtCore.QObject):
    """Keeps a visual-only Coin3D transform on BASE_ while re-editing it via native task panel."""

    def __init__(self, index_op, base_op):
        super().__init__()
        self.index_op = index_op
        self.base_op = base_op
        self.preview_handle = None
        self.index_was_visible = True
        self._saw_dialog = False
        self._ticks = 0
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._poll)

    def start(self):
        if not (ui_helpers.is_obj_alive(self.index_op) and ui_helpers.is_obj_alive(self.base_op)):
            return
        rot = _rotation_from_index_angles(
            getattr(self.index_op, "AngleA", 0.0),
            getattr(self.index_op, "AngleB", 0.0),
            getattr(self.index_op, "AngleC", 0.0),
            getattr(self.index_op, "MachineMode", "5Axis_AC"),
        )
        piv = float(getattr(self.index_op, "PivotLength", 0.0))
        self.preview_handle = _attach_visual_preview_transform(self.base_op, rot, pivot_len=piv)
        if App.GuiUp:
            if getattr(self.index_op, "ViewObject", None):
                self.index_was_visible = bool(self.index_op.ViewObject.Visibility)
                self.index_op.ViewObject.Visibility = False
            if getattr(self.base_op, "ViewObject", None):
                self.base_op.ViewObject.Visibility = True
        self.timer.start(250)

    def _poll(self):
        self._ticks += 1
        active_dlg = bool(Gui.Control.activeDialog())
        if active_dlg:
            self._saw_dialog = True
            return
        # Give FreeCAD up to 1 second to open the task panel before cleaning up
        if (not self._saw_dialog) and self._ticks < 4:
            return
        self.cleanup()

    def cleanup(self):
        self.timer.stop()
        _detach_visual_preview_transform(self.preview_handle)
        self.preview_handle = None
        if App.GuiUp:
            if ui_helpers.is_obj_alive(self.base_op) and getattr(self.base_op, "ViewObject", None):
                try:
                    self.base_op.ViewObject.Visibility = False
                except Exception:
                    pass
            if ui_helpers.is_obj_alive(self.index_op):
                try:
                    if getattr(self.index_op, "ViewObject", None):
                        self.index_op.ViewObject.Visibility = self.index_was_visible
                    self.index_op.Proxy.execute(self.index_op)
                    if getattr(self.index_op, "Document", None):
                        self.index_op.Document.recompute()
                except Exception:
                    pass
        self.deleteLater()


def _apply_rotated_depths_and_heights(op, start_z, final_z, job):
    """Clear FreeCAD's unrotated OpStartDepth/OpFinalDepth expressions and apply rotated Z depths & heights."""
    if op is None:
        return False

    safe_off, clear_off = _get_setup_offsets(job)
    s_z = round(float(start_z), 4)
    f_z = round(float(final_z), 4)
    if s_z < f_z:
        s_z = f_z
    safe_z = round(s_z + safe_off, 4)
    clear_z = round(safe_z + clear_off, 4)

    changed = False
    for pname, val in (
        ("StartDepth", s_z),
        ("FinalDepth", f_z),
        ("SafeHeight", safe_z),
        ("ClearanceHeight", clear_z),
    ):
        if hasattr(op, pname):
            try:
                op.setExpression(pname, None)
            except Exception:
                pass
            try:
                setattr(op, pname, val)
                changed = True
            except Exception:
                pass

    if changed:
        try:
            op.recompute()
        except Exception:
            pass
        App.Console.PrintMessage(
            f"[My5AxisCAM] Auto-set rotated depths/heights: "
            f"StartDepth={s_z:.2f} mm, FinalDepth={f_z:.2f} mm, "
            f"SafeHeight={safe_z:.2f} mm, ClearanceHeight={clear_z:.2f} mm.\n"
        )
    return changed


def _ensure_safe_heights(op, rotated_z_max, job):
    """Automatically raise op.SafeHeight and op.ClearanceHeight above rotated StartDepth/ZMax."""
    if op is None:
        return False

    safe_off, clear_off = _get_setup_offsets(job)
    start_z = _get_qty_value(getattr(op, "StartDepth", None), rotated_z_max)
    ref_top = max(float(rotated_z_max), start_z)

    min_safe = ref_top + safe_off
    cur_safe = _get_qty_value(getattr(op, "SafeHeight", None), -1e9)
    cur_clear = _get_qty_value(getattr(op, "ClearanceHeight", None), -1e9)

    changed = False
    target_safe = cur_safe
    if hasattr(op, "SafeHeight") and cur_safe <= ref_top + 0.5:
        try:
            op.setExpression("SafeHeight", None)
        except Exception:
            pass
        op.SafeHeight = min_safe
        target_safe = min_safe
        changed = True

    min_clear = target_safe + clear_off
    if hasattr(op, "ClearanceHeight") and cur_clear < target_safe + 1.0:
        try:
            op.setExpression("ClearanceHeight", None)
        except Exception:
            pass
        op.ClearanceHeight = min_clear
        changed = True

    if changed:
        try:
            op.recompute()
        except Exception:
            pass
        App.Console.PrintMessage(
            f"[My5AxisCAM] Auto-adjusted heights for rotated face (Zmax={ref_top:.2f} mm): "
            f"SafeHeight={_get_qty_value(getattr(op, 'SafeHeight', None)):.2f} mm, "
            f"ClearanceHeight={_get_qty_value(getattr(op, 'ClearanceHeight', None)):.2f} mm.\n"
        )
    return changed


def _sync_taskpanel_depth_height_widgets(op):
    """Best-effort update of FreeCAD's open Depths & Heights task panel inputs."""
    if not App.GuiUp or op is None:
        return
    try:
        mw = Gui.getMainWindow()
        if mw is None:
            return
        field_map = {
            "startDepth": _get_qty_value(getattr(op, "StartDepth", None), None),
            "finalDepth": _get_qty_value(getattr(op, "FinalDepth", None), None),
            "safeHeight": _get_qty_value(getattr(op, "SafeHeight", None), None),
            "clearanceHeight": _get_qty_value(getattr(op, "ClearanceHeight", None), None),
        }
        for widget in mw.findChildren(QtWidgets.QWidget):
            val = field_map.get(widget.objectName())
            if val is not None and hasattr(widget, "setProperty"):
                widget.setProperty("rawValue", val)
    except Exception:
        pass


_SHARED_OP_PROPS = (
    "ToolController",
    "StepDown",
    "StepOverPercent",
    "StepOver",
    "CutMode",
    "OffsetPattern",
    "StartAt",
    "StartSide",
    "Side",
    "Direction",
    "UseComp",
    "KeepToolDown",
    "MinTravel",
    "ZigZagAngle",
    "ExtraOffset",
    "UseStartPoint",
    "Width",
    "ExtraDepth",
    "PathType",
    "Pitch",
    "MajorDiameter",
    "MinorDiameter",
    "ThreadType",
    "ThreadOrientation",
)


def _capture_shared_params(op):
    """Snapshot reusable cutting parameters from the first op to pre-fill subsequent planes."""
    params = {}
    for pname in _SHARED_OP_PROPS:
        if hasattr(op, pname):
            try:
                val = getattr(op, pname)
                params[pname] = val.Value if hasattr(val, "Value") else val
            except Exception:
                pass
    return params


def _apply_shared_params(op, shared_params):
    """Apply previously captured cutting parameters onto a newly spawned op."""
    if not op or not shared_params:
        return False
    applied = False
    for pname, val in shared_params.items():
        if hasattr(op, pname):
            try:
                setattr(op, pname, val)
                applied = True
            except Exception:
                pass
    if applied:
        try:
            op.recompute()
        except Exception:
            pass
    return applied


def _compute_alignment_rotation(world_normal, machine_mode="5Axis_AC", a_min=-140.0, a_max=140.0):
    """Compute right-hand-rule rotary angles and Rotation that aligns world_normal -> +Z.

    Returns (angle_a, angle_b, angle_c, rot, off_plane_deg, clamped).
    """
    a_raw, b_raw, c_raw, clamped, off_deg = kinematics.solve_rotary_angles(
        world_normal.x,
        world_normal.y,
        world_normal.z,
        prev_a=0.0,
        prev_b=0.0,
        prev_c=0.0,
        a_min=a_min,
        a_max=a_max,
        machine_mode=machine_mode,
    )
    a_deg = _wrap_angle_180(a_raw) if "A" in kinematics.get_active_axes(machine_mode) else 0.0
    b_deg = _wrap_angle_180(b_raw) if "B" in kinematics.get_active_axes(machine_mode) else 0.0
    c_deg = _wrap_angle_180(c_raw) if "C" in kinematics.get_active_axes(machine_mode) else 0.0

    rot = kinematics.get_alignment_rotation(a_deg, b_deg, c_deg, machine_mode=machine_mode)
    if kinematics.is_5axis_mode(machine_mode):
        aligned = rot.multVec(world_normal)
        if aligned.z < 0.999 and not clamped:
            App.Console.PrintWarning(
                f"[My5AxisCAM] Alignment check: aligned normal Z={aligned.z:.4f} for "
                f"{kinematics.format_angle_readable(a_deg, b_deg, c_deg, machine_mode=machine_mode)}\n"
            )
        if clamped:
            App.Console.PrintWarning(
                f"[My5AxisCAM] Face normal exceeded tilt limit [{a_min}, {a_max}] deg and was clamped.\n"
            )

    return a_deg, b_deg, c_deg, rot, off_deg, clamped


def _is_cylinder_or_cone_surface(face):
    surf = getattr(face, "Surface", None)
    if surf is None:
        return False
    for cls_name in ("Cylinder", "Cone"):
        cls = getattr(Part, cls_name, None)
        if cls is not None and isinstance(surf, cls):
            return True
    return type(surf).__name__ in ("Cylinder", "Cone")


def _detect_cylinder_world_axis(face, parent_shape, parent_rot, flip_axis=False):
    """Extract cylindrical/conical hole axis in world space, oriented toward the open entry end."""
    surf = face.Surface
    axis = App.Vector(surf.Axis)
    if axis.Length < 1e-7:
        return None
    axis.normalize()

    center = App.Vector(getattr(surf, "Center", getattr(surf, "Apex", App.Vector(0, 0, 0))))
    oriented = False

    # 1. For blind holes on a solid, orient axis out of the open end
    if parent_shape is not None and getattr(parent_shape, "Solids", None):
        v_pts = [v.Point for v in getattr(face, "Vertexes", [])]
        if v_pts:
            s_vals = [(p - center).dot(axis) for p in v_pts]
            s_min, s_max = min(s_vals), max(s_vals)
            p_hi = center + (axis * (s_max + 0.25))
            p_lo = center + (axis * (s_min - 0.25))
            try:
                in_hi = parent_shape.isInside(p_hi, 1e-4, False)
                in_lo = parent_shape.isInside(p_lo, 1e-4, False)
                if in_hi and not in_lo:
                    axis = axis * -1.0
                    oriented = True
                elif in_lo and not in_hi:
                    oriented = True
            except Exception:
                pass

    world_ax = App.Vector(parent_rot.multVec(axis))
    world_ax.normalize()

    # 2. For through-holes (both ends open), default to the +Z hemisphere (smallest tilt)
    if not oriented and world_ax.z < -1e-4:
        world_ax = world_ax * -1.0

    if flip_axis:
        world_ax = world_ax * -1.0
    return world_ax


def _fit_plane_from_edges(edges, parent_shape, parent_rot, flip_axis=False, planarity_tol=0.05):
    """Fit a unit world normal from a set of coplanar edges (e.g. Deburr / Engrave loops).

    Returns (world_normal, error_msg). If edges are collinear or non-planar, world_normal is None.
    """
    pts = []
    for e in edges:
        sampled = False
        if hasattr(e, "discretize"):
            try:
                d_pts = e.discretize(8)
                if d_pts:
                    pts.extend((float(p.x), float(p.y), float(p.z)) for p in d_pts)
                    sampled = True
            except Exception:
                pass
        if not sampled:
            for v in getattr(e, "Vertexes", []):
                p = v.Point
                pts.append((float(p.x), float(p.y), float(p.z)))

    if len(pts) < 3:
        return None, "Select at least 2 non-collinear edges, a curved/closed edge, or a planar face."

    arr = np.asarray(pts, dtype=np.float64)
    centroid = arr.mean(axis=0)
    centered = arr - centroid
    _, svals, vh = np.linalg.svd(centered, full_matrices=False)
    if svals.shape[0] < 3 or svals[1] < 1e-3:
        return None, "Selected edge(s) are collinear — select a loop, angled edge pair, or a reference face."

    n_np = vh[2]
    max_dev = float(np.max(np.abs(centered @ n_np)))
    if max_dev > float(planarity_tol):
        return None, f"Selected edges are not coplanar (max deviation {max_dev:.2f} mm)."

    local_n = App.Vector(float(n_np[0]), float(n_np[1]), float(n_np[2]))
    local_n.normalize()

    oriented = False
    if parent_shape is not None and getattr(parent_shape, "Solids", None):
        c_vec = App.Vector(float(centroid[0]), float(centroid[1]), float(centroid[2]))
        try:
            in_plus = parent_shape.isInside(c_vec + (local_n * 0.15), 1e-4, False)
            in_minus = parent_shape.isInside(c_vec - (local_n * 0.15), 1e-4, False)
            if in_plus and not in_minus:
                local_n = local_n * -1.0
                oriented = True
            elif in_minus and not in_plus:
                oriented = True
        except Exception:
            pass

    world_n = App.Vector(parent_rot.multVec(local_n))
    world_n.normalize()
    if not oriented and world_n.z < -1e-4:
        world_n = world_n * -1.0
    if flip_axis:
        world_n = world_n * -1.0
    return world_n, ""


def _infer_slot_open_axis_from_walls(face_a, face_b, n_wall_local, parent_shape, parent_rot, flip_axis=False):
    """Infer the open-top tool axis of a slot from two opposing parallel side walls."""
    pts = [v.Point for v in getattr(face_a, "Vertexes", [])] + [v.Point for v in getattr(face_b, "Vertexes", [])]
    if len(pts) < 4:
        return None

    arr = np.array([(p.x, p.y, p.z) for p in pts], dtype=np.float64)
    nw = np.array([n_wall_local.x, n_wall_local.y, n_wall_local.z], dtype=np.float64)
    nw_len = float(np.linalg.norm(nw))
    if nw_len < 1e-7:
        return None
    nw /= nw_len

    # Project vertices onto the plane orthogonal to nw to find slot length (major) and height (minor) axes
    centroid = arr.mean(axis=0)
    rel = arr - centroid
    proj = rel - np.outer(rel @ nw, nw)
    _, svals, vh = np.linalg.svd(proj, full_matrices=False)
    if svals.shape[0] < 2 or svals[1] < 1e-3:
        return None

    # Minor in-plane axis is slot depth/height; major is slot length
    h_np = vh[1]
    h_np = h_np - float(np.dot(h_np, nw)) * nw
    h_len = float(np.linalg.norm(h_np))
    if h_len < 1e-6:
        return None
    h_np /= h_len
    h_vec = App.Vector(float(h_np[0]), float(h_np[1]), float(h_np[2]))

    oriented = False
    if parent_shape is not None and getattr(parent_shape, "Solids", None):
        s_vals = [float(np.dot(r, h_np)) for r in rel]
        s_min, s_max = min(s_vals), max(s_vals)
        c_vec = App.Vector(float(centroid[0]), float(centroid[1]), float(centroid[2]))
        p_hi = c_vec + (h_vec * (s_max + 0.25))
        p_lo = c_vec + (h_vec * (s_min - 0.25))
        try:
            in_hi = parent_shape.isInside(p_hi, 1e-4, False)
            in_lo = parent_shape.isInside(p_lo, 1e-4, False)
            if in_hi and not in_lo:
                h_vec = h_vec * -1.0
                oriented = True
            elif in_lo and not in_hi:
                oriented = True
        except Exception:
            pass

    world_h = App.Vector(parent_rot.multVec(h_vec))
    world_h.normalize()
    if not oriented and world_h.z < -1e-4:
        world_h = world_h * -1.0
    if flip_axis:
        world_h = world_h * -1.0
    return world_h


# =============================================================================
# 3+2 / 3+1 INDEXED OCL 3D SURFACE ENGINE (Flat / Ball / Bullnose, Z-Stepdown)
# =============================================================================

_OCL_MAX_CL_POINTS = 250000


def _import_ocl():
    """Import OpenCamLib (ocl or opencamlib), returning the module or None."""
    try:
        import ocl
        return ocl
    except ImportError:
        try:
            import opencamlib as ocl
            return ocl
        except ImportError:
            return None


def _detect_ocl_cutter_from_tc(tc):
    """Inspect a FreeCAD ToolController and return (diameter_mm, cutter_kind, corner_rad_mm).

    cutter_kind is one of: 'Flat', 'Ball', 'Bullnose'.
    """
    rad, is_ball, t_lbl = cam_common.inspect_tool_controller(tc, default_rad=3.0)
    if rad <= 0.025:
        rad = 3.0
    dia = 2.0 * rad
    if is_ball:
        return dia, "Ball", rad

    tool = getattr(tc, "Tool", None) if tc is not None else None
    if tool is None:
        return dia, "Flat", 0.0

    corner_rad = 0.0
    if hasattr(tool, "CornerRadius"):
        cr = _get_qty_value(tool.CornerRadius, 0.0)
        if 1e-4 < cr < rad - 1e-4:
            corner_rad = cr
    if corner_rad <= 1e-4 and hasattr(tool, "FlatRadius"):
        fr = _get_qty_value(tool.FlatRadius, 0.0)
        if 1e-4 < fr < rad - 1e-4:
            corner_rad = rad - fr
    if corner_rad <= 1e-4 and hasattr(tool, "TorusRadius"):
        tr = _get_qty_value(tool.TorusRadius, 0.0)
        if 1e-4 < tr < rad - 1e-4:
            corner_rad = tr

    combined = (
        f"{getattr(tool, 'ShapeName', '')} {t_lbl} "
        f"{getattr(tool, 'ToolType', '')} {getattr(tc, 'Label', getattr(tc, 'Name', ''))}"
    ).lower()
    if "bull" in combined or "torus" in combined or corner_rad > 1e-4:
        if corner_rad <= 1e-4:
            corner_rad = min(0.5, rad * 0.25)
        return dia, "Bullnose", corner_rad

    return dia, "Flat", 0.0


def _resolve_ocl_cutter_info(obj):
    """Resolve effective (diameter_mm, cutter_kind, corner_rad_mm) honoring obj.CutterType override."""
    tc = getattr(obj, "ToolController", None)
    dia, det_kind, det_cr = _detect_ocl_cutter_from_tc(tc)
    rad = 0.5 * dia
    override = str(getattr(obj, "CutterType", "Auto"))
    if override == "Ball":
        return dia, "Ball", rad
    if override == "Flat":
        return dia, "Flat", 0.0
    if override == "Bullnose":
        user_cr = float(getattr(obj, "CornerRadius", 0.0))
        cr = user_cr if (1e-4 < user_cr < rad) else (det_cr if det_cr > 1e-4 else min(0.5, rad * 0.25))
        return dia, "Bullnose", min(cr, rad * 0.98)
    return dia, det_kind, det_cr


def _get_vert_feed_mm_min(obj, horiz_mm_min):
    """Return plunge feedrate in mm/min from ToolController.VertFeed, or 50% of horiz_mm_min."""
    tc = getattr(obj, "ToolController", None)
    if tc is not None and hasattr(tc, "VertFeed"):
        try:
            val = float(tc.VertFeed.getValueAs("mm/min").Value)
            if val > 0.0:
                return val
        except Exception:
            pass
    return max(float(horiz_mm_min) * 0.5, 1.0)


def _format_rotary_params(a_deg, b_deg, c_deg, machine_mode="5Axis_AC", offset_deg=0.0):
    """Return G0 rotary dictionary containing only active axis letters for machine_mode."""
    return kinematics.format_rotary_words(
        a_deg, b_deg, c_deg, machine_mode=machine_mode, offset_deg=offset_deg, decimals=3
    )


def _build_ocl_cutter(ocl, dia, cutter_kind, corner_rad, stock_allow, cutter_len):
    """Build the OpenCamLib cutter inflated by stock_allow (caller adds +stock_allow to returned CL Z)."""
    allow = max(0.0, float(stock_allow))
    eff_d = max(0.1, float(dia) + 2.0 * allow)
    length = max(50.0, float(cutter_len))
    if cutter_kind == "Ball":
        return ocl.BallCutter(eff_d, length)
    if cutter_kind == "Bullnose":
        eff_cr = float(corner_rad) + allow
        eff_r = 0.5 * eff_d
        if eff_cr <= 1e-4:
            return ocl.CylCutter(eff_d, length)
        if eff_cr >= eff_r * 0.995:
            return ocl.BallCutter(eff_d, length)
        return ocl.BullCutter(eff_d, eff_cr, length)
    return ocl.CylCutter(eff_d, length)


def _resolve_ocl_targets_to_job_model(targets, job=None):
    """Map faces selected on original design bodies to their Job.Model clone in CAM coordinates.

    Ensures scan bounds, footprint masks, and Job.Model obstacle meshes always share the same
    coordinate frame even if Model-Body was moved or rotated inside FreeCAD's Job Setup.
    """
    if not targets or job is None or not hasattr(job, "Model"):
        return list(targets)
    model_objs = [
        m for m in (getattr(job.Model, "Group", None) or [])
        if m is not None and getattr(m, "Shape", None) is not None
    ]
    if not model_objs:
        return list(targets)

    resolved = []
    remapped_pairs = set()
    for parent_obj, sname, face in targets:
        if parent_obj is None or not sname:
            resolved.append((parent_obj, sname, face))
            continue

        if any(
            m is parent_obj
            or (getattr(m, "Name", None) and getattr(m, "Name", None) == getattr(parent_obj, "Name", None))
            for m in model_objs
        ):
            resolved.append((parent_obj, sname, face))
            continue

        p_faces = getattr(getattr(parent_obj, "Shape", None), "Faces", None)
        p_nfaces = len(p_faces) if p_faces is not None else 0
        matched_entry = None
        for m_obj in model_objs:
            if not cam_common._shapes_match_as_clone(m_obj, parent_obj):
                continue
            m_faces = getattr(m_obj.Shape, "Faces", None)
            m_nfaces = len(m_faces) if m_faces is not None else 0
            if p_nfaces > 0 and m_nfaces != p_nfaces:
                continue
            try:
                m_sub = m_obj.getSubObject(sname)
                if m_sub is not None and hasattr(m_sub, "ParameterRange"):
                    matched_entry = (m_obj, sname, m_sub)
                    remapped_pairs.add((getattr(parent_obj, "Name", ""), getattr(m_obj, "Name", "")))
                    break
            except Exception:
                pass

        resolved.append(matched_entry if matched_entry is not None else (parent_obj, sname, face))

    if remapped_pairs:
        desc = ", ".join(f"{a}->{b}" for a, b in sorted(remapped_pairs) if a and b)
        if desc:
            App.Console.PrintMessage(
                f"[My5AxisCAM] Indexed OCL aligned target faces to Job.Model clone(s): {desc}\n"
            )
    return resolved


def _collect_ocl_obstacle_shapes(targets, job=None, include_full_solid=True):
    """Collect unique Part.Shape objects to mesh into ocl.STLSurf (target parents first, then Job.Model)."""
    if not include_full_solid:
        return [face for _, _, face in targets if face is not None]

    seen_objs = []
    shapes = []

    for parent_obj, _, face in targets:
        if parent_obj is None:
            if face is not None:
                shapes.append(face)
            continue
        if any(cam_common._shapes_match_as_clone(parent_obj, prev) for prev in seen_objs):
            continue
        shp = getattr(parent_obj, "Shape", None)
        if shp is not None and getattr(shp, "Faces", None):
            seen_objs.append(parent_obj)
            shapes.append(shp)
        elif face is not None:
            shapes.append(face)

    if job is not None and hasattr(job, "Model") and getattr(job.Model, "Group", None):
        for m_obj in job.Model.Group:
            if m_obj is None:
                continue
            if any(cam_common._shapes_match_as_clone(m_obj, prev) for prev in seen_objs):
                continue
            shp = getattr(m_obj, "Shape", None)
            if shp is not None and getattr(shp, "Faces", None):
                seen_objs.append(m_obj)
                shapes.append(shp)

    return shapes


def _apply_disk_morphology(mask, step_x, step_y, radius_mm, erode=False):
    """Pure-NumPy circular disk dilation (erode=False) or erosion (erode=True) on a 2D bool mask."""
    rad = abs(float(radius_mm))
    if rad <= 1e-4 or mask.size == 0:
        return mask
    dx = max(1e-5, float(step_x))
    dy = max(1e-5, float(step_y))
    rx = int(math.ceil(rad / dx))
    ry = int(math.ceil(rad / dy))
    ny, nx = mask.shape
    out = mask.copy()
    padded = np.pad(mask, ((ry, ry), (rx, rx)), mode="constant", constant_values=False)
    for j in range(-ry, ry + 1):
        for i in range(-rx, rx + 1):
            if (i * dx) ** 2 + (j * dy) ** 2 <= rad * rad + 1e-9:
                slc = padded[ry + j : ry + j + ny, rx + i : rx + i + nx]
                if erode:
                    out &= slc
                else:
                    out |= slc
    return out


def _build_footprint_mask(xs, ys, tris_xy, boundary_offset=0.0):
    """Vectorized 2D triangle-coverage mask over grid (ys[:, None], xs[None, :]).

    Includes an edge-proximity band so steep/vertical face slivers never vanish between grid rows,
    then applies circular disk dilation/erosion for positive/negative boundary_offset.
    """
    nx = int(xs.shape[0])
    ny = int(ys.shape[0])
    if nx == 0 or ny == 0:
        return np.zeros((ny, nx), dtype=bool)
    if tris_xy is None or len(tris_xy) == 0:
        return np.ones((ny, nx), dtype=bool)

    step_x = float(xs[1] - xs[0]) if nx > 1 else 1.0
    step_y = float(ys[1] - ys[0]) if ny > 1 else 1.0
    edge_band = 0.55 * max(step_x, step_y)
    edge_band2 = edge_band * edge_band
    x0_grid = float(xs[0])
    y0_grid = float(ys[0])

    mask = np.zeros((ny, nx), dtype=bool)
    tris = np.asarray(tris_xy, dtype=np.float64)

    for tri in tris:
        ax, ay = float(tri[0, 0]), float(tri[0, 1])
        bx, by = float(tri[1, 0]), float(tri[1, 1])
        cx, cy = float(tri[2, 0]), float(tri[2, 1])
        tmin_x = min(ax, bx, cx) - edge_band
        tmax_x = max(ax, bx, cx) + edge_band
        tmin_y = min(ay, by, cy) - edge_band
        tmax_y = max(ay, by, cy) + edge_band

        ix0 = max(0, int(math.floor((tmin_x - x0_grid) / max(step_x, 1e-6))))
        ix1 = min(nx - 1, int(math.ceil((tmax_x - x0_grid) / max(step_x, 1e-6))))
        iy0 = max(0, int(math.floor((tmin_y - y0_grid) / max(step_y, 1e-6))))
        iy1 = min(ny - 1, int(math.ceil((tmax_y - y0_grid) / max(step_y, 1e-6))))
        if ix0 > ix1 or iy0 > iy1:
            continue

        gx = xs[None, ix0 : ix1 + 1]
        gy = ys[iy0 : iy1 + 1, None]

        sub_hit = np.zeros((iy1 - iy0 + 1, ix1 - ix0 + 1), dtype=bool)

        e0 = (bx - ax) * (gy - ay) - (by - ay) * (gx - ax)
        e1 = (cx - bx) * (gy - by) - (cy - by) * (gx - bx)
        e2 = (ax - cx) * (gy - cy) - (ay - cy) * (gx - cx)
        area2 = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)
        if abs(area2) > 1e-10:
            eps = 1e-6 * abs(area2)
            sub_hit |= ((e0 >= -eps) & (e1 >= -eps) & (e2 >= -eps)) | (
                (e0 <= eps) & (e1 <= eps) & (e2 <= eps)
            )

        for px, py, qx, qy in ((ax, ay, bx, by), (bx, by, cx, cy), (cx, cy, ax, ay)):
            dx = qx - px
            dy = qy - py
            l2 = dx * dx + dy * dy
            if l2 < 1e-12:
                d2 = (gx - px) ** 2 + (gy - py) ** 2
            else:
                t = np.clip(((gx - px) * dx + (gy - py) * dy) / l2, 0.0, 1.0)
                d2 = (gx - (px + t * dx)) ** 2 + (gy - (py + t * dy)) ** 2
            sub_hit |= (d2 <= edge_band2)

        mask[iy0 : iy1 + 1, ix0 : ix1 + 1] |= sub_hit

    b_off = float(boundary_offset)
    if b_off > 1e-4:
        mask = _apply_disk_morphology(mask, step_x, step_y, b_off, erode=False)
    elif b_off < -1e-4:
        mask = _apply_disk_morphology(mask, step_x, step_y, -b_off, erode=True)
    return mask


def _compute_rotated_stock_top_grid(job, rot, pivot_len, xs, ys, active_mask, tool_rad, ocl=None):
    """Compute per-XY upper Z surface of rotated Job.Stock across grid (ys[:, None], xs[None, :]).

    Eliminates tilted-stock air-cutting during Z-stepdown roughing:
    - Cylindrical Job.Stock: exact analytical ray-cylinder + endcap intersection (expanded by tool_rad).
    - Rectangular box Job.Stock (or generic bbox fallback): exact Minkowski disk-expanded ray-AABB slab.
    - Arbitrary custom Job.Stock solid: OCL CylCutter drop-cutter upper envelope on rotated stock mesh.
    Returns (ny, nx) float64 array (NaN where cutter misses stock), or None if no Job.Stock exists.
    """
    if job is None or not hasattr(job, "Stock") or job.Stock is None:
        return None
    stock_shp = getattr(job.Stock, "Shape", None)
    if stock_shp is None:
        return None

    ny = int(ys.shape[0])
    nx = int(xs.shape[0])
    if ny == 0 or nx == 0:
        return None

    inv_rot = rot.inverted()
    p_len = float(pivot_len)
    ex = inv_rot.multVec(App.Vector(1.0, 0.0, 0.0))
    ey = inv_rot.multVec(App.Vector(0.0, 1.0, 0.0))
    ez = inv_rot.multVec(App.Vector(0.0, 0.0, 1.0))

    d_x, d_y, d_z = float(ez.x), float(ez.y), float(ez.z)
    d_norm = math.sqrt(d_x * d_x + d_y * d_y + d_z * d_z)
    if d_norm < 1e-9:
        return None
    d_x /= d_norm
    d_y /= d_norm
    d_z /= d_norm

    r_t = max(0.0, float(tool_rad))
    gx = xs[None, :]
    gy = ys[:, None]
    ox = float(ex.x) * gx + float(ey.x) * gy + (d_x * p_len)
    oy = float(ex.y) * gx + float(ey.y) * gy + (d_y * p_len)
    oz = float(ex.z) * gx + float(ey.z) * gy + (d_z * p_len - p_len)

    # 1. Exact analytical cylindrical stock
    cyl = cam_common.get_stock_cylinder_info(job)
    if cyl is not None:
        cx, cy, cz = cyl["center"]
        ax, ay, az = cyl["axis"]
        r_eff = float(cyl["radius"]) + r_t
        ad = ax * d_x + ay * d_y + az * d_z
        h_eff = float(cyl["half_len"]) + r_t * math.sqrt(max(0.0, 1.0 - ad * ad))

        qx = ox - cx
        qy = oy - cy
        qz = oz - cz
        s0 = qx * ax + qy * ay + qz * az

        qpx = qx - s0 * ax
        qpy = qy - s0 * ay
        qpz = qz - s0 * az
        dpx = d_x - ad * ax
        dpy = d_y - ad * ay
        dpz = d_z - ad * az

        A = dpx * dpx + dpy * dpy + dpz * dpz
        B = qpx * dpx + qpy * dpy + qpz * dpz
        C = (qpx * qpx + qpy * qpy + qpz * qpz) - (r_eff * r_eff)

        hit = np.ones((ny, nx), dtype=bool)
        if A < 1e-10:
            hit &= (C <= 0.0)
            t_min = np.full((ny, nx), -1e9, dtype=np.float64)
            t_max = np.full((ny, nx), 1e9, dtype=np.float64)
        else:
            disc = B * B - A * C
            hit &= (disc >= 0.0)
            sd = np.sqrt(np.maximum(disc, 0.0))
            t_min = (-B - sd) / A
            t_max = (-B + sd) / A

        if abs(ad) < 1e-9:
            hit &= (np.abs(s0) <= h_eff)
        else:
            ts1 = (-h_eff - s0) / ad
            ts2 = (h_eff - s0) / ad
            t_min = np.maximum(t_min, np.minimum(ts1, ts2))
            t_max = np.minimum(t_max, np.maximum(ts1, ts2))

        hit &= (t_max >= t_min) & (t_max < 1e8)
        return np.where(hit, t_max, np.nan)

    # 2. Arbitrary custom stock solid (not a plain 6-face AABB box) -> OCL CylCutter upper envelope
    bbox = cam_common.get_stock_bbox_tuple(job)
    if bbox is None:
        return None
    bmin_x, bmax_x, bmin_y, bmax_y, bmin_z, bmax_z = bbox
    is_plain_box = True
    try:
        s_faces = getattr(stock_shp, "Faces", None)
        s_vol = float(getattr(stock_shp, "Volume", 0.0))
        box_vol = max(0.0, (bmax_x - bmin_x) * (bmax_y - bmin_y) * (bmax_z - bmin_z))
        if s_faces is not None and len(s_faces) != 6 and box_vol > 1e-3 and s_vol > 1e-3:
            if abs(s_vol - box_vol) > 0.02 * box_vol:
                is_plain_box = False
    except Exception:
        is_plain_box = True

    if (not is_plain_box) and ocl is not None and active_mask is not None and np.any(active_mask):
        try:
            rot_mat = _build_pivot_transform_matrix(rot, pivot_len=pivot_len)
            s_cp = stock_shp.copy()
            s_cp.transformShape(rot_mat)
            verts, tris = s_cp.tessellate(0.25)
            if verts and tris:
                stock_stl = ocl.STLSurf()
                z_lo = 1e9
                z_hi = -1e9
                for v in verts:
                    if v.z < z_lo:
                        z_lo = float(v.z)
                    if v.z > z_hi:
                        z_hi = float(v.z)
                n_st = 0
                for i0, i1, i2 in tris:
                    v0, v1, v2 = verts[i0], verts[i1], verts[i2]
                    stock_stl.addTriangle(
                        ocl.Triangle(
                            ocl.Point(v0.x, v0.y, v0.z),
                            ocl.Point(v1.x, v1.y, v1.z),
                            ocl.Point(v2.x, v2.y, v2.z),
                        )
                    )
                    n_st += 1
                if n_st > 0:
                    cyl_c = ocl.CylCutter(max(0.1, 2.0 * r_t), max(50.0, (z_hi - z_lo) + 25.0))
                    return _run_ocl_dropcutter_grid(
                        ocl, stock_stl, cyl_c, xs, ys, active_mask, z_lo - 5.0, 0.0, clip_floor=None
                    )
        except Exception:
            pass

    # 3. Exact Minkowski disk-expanded ray-AABB slab intersection for rectangular box stock
    pad_x = r_t * math.sqrt(max(0.0, 1.0 - d_x * d_x))
    pad_y = r_t * math.sqrt(max(0.0, 1.0 - d_y * d_y))
    pad_z = r_t * math.sqrt(max(0.0, 1.0 - d_z * d_z))

    t_min = np.full((ny, nx), -1e9, dtype=np.float64)
    t_max = np.full((ny, nx), 1e9, dtype=np.float64)
    hit = np.ones((ny, nx), dtype=bool)

    for o_arr, d_k, lo_k, hi_k in (
        (ox, d_x, bmin_x - pad_x, bmax_x + pad_x),
        (oy, d_y, bmin_y - pad_y, bmax_y + pad_y),
        (oz, d_z, bmin_z - pad_z, bmax_z + pad_z),
    ):
        if abs(d_k) < 1e-9:
            hit &= (o_arr >= lo_k) & (o_arr <= hi_k)
        else:
            t1 = (lo_k - o_arr) / d_k
            t2 = (hi_k - o_arr) / d_k
            t_min = np.maximum(t_min, np.minimum(t1, t2))
            t_max = np.minimum(t_max, np.maximum(t1, t2))

    hit &= (t_max >= t_min) & (t_max < 1e8)
    return np.where(hit, t_max, np.nan)


def _compute_z_stepdown_levels(z_top, z_min_surf, step_down):
    """Build descending Z roughing slice levels from z_top - step_down down above z_min_surf."""
    sd = max(0.05, float(step_down))
    top = float(z_top)
    bot = float(z_min_surf)
    if top <= bot + 0.05:
        return []
    levels = []
    cur = top - sd
    while cur > bot + 0.05:
        levels.append(round(cur, 4))
        cur -= sd
    return levels


def _extract_grid_level_segments(xs, ys, z_grid, z_level=None, scan_dir="X", zig_zag=True, stock_z_grid=None):
    """Convert a 2D (ny, nx) heightmap into ordered cutting segments [(x, y, z), ...].

    - z_level is None: finish pass cutting exact z_grid[iy, ix] across valid cells.
    - z_level is float: horizontal roughing pass at z_level across cells where z_grid < z_level - 0.02
      (and, when stock_z_grid is provided, where rotated stock exists above z_level - 0.05).
    Returns list of {"pts": [(x,y,z), ...], "row_idx": int, "ij": [(iy,ix), ...]}.
    """
    ny, nx = z_grid.shape
    segments = []
    valid_all = np.isfinite(z_grid)
    if z_level is not None:
        zl = float(z_level)
        active = valid_all & (z_grid < zl - 0.02)
        if stock_z_grid is not None:
            active &= np.isfinite(stock_z_grid) & (stock_z_grid > zl - 0.05)
    else:
        zl = None
        active = valid_all

    if not np.any(active):
        return segments

    reverse_row = False
    n_outer, n_inner = (nx, ny) if scan_dir == "Y" else (ny, nx)

    for o_idx in range(n_outer):
        row_segs = []
        cur_pts = []
        cur_ij = []
        for i_idx in range(n_inner):
            iy, ix = (i_idx, o_idx) if scan_dir == "Y" else (o_idx, i_idx)
            if active[iy, ix]:
                zv = float(zl) if zl is not None else float(z_grid[iy, ix])
                cur_pts.append((float(xs[ix]), float(ys[iy]), zv))
                cur_ij.append((iy, ix))
            else:
                if len(cur_pts) >= 2:
                    row_segs.append({"pts": cur_pts, "row_idx": o_idx, "ij": cur_ij})
                cur_pts = []
                cur_ij = []
        if len(cur_pts) >= 2:
            row_segs.append({"pts": cur_pts, "row_idx": o_idx, "ij": cur_ij})

        if row_segs:
            if reverse_row and zig_zag:
                row_segs.reverse()
                for seg in row_segs:
                    seg["pts"].reverse()
                    seg["ij"].reverse()
            segments.extend(row_segs)
            reverse_row = not reverse_row

    return segments


def _can_stay_down_grid_link(ij_a, pt_a, ij_b, pt_b, z_grid, tool_rad):
    """Return True if a straight G1 link between two adjacent rows clears the heightmap safely."""
    dx = pt_b[0] - pt_a[0]
    dy = pt_b[1] - pt_a[1]
    dz = pt_b[2] - pt_a[2]
    d_xy = math.hypot(dx, dy)
    max_link = max(6.0, 3.0 * float(tool_rad))
    if d_xy > max_link:
        return False

    iy0, ix0 = ij_a
    iy1, ix1 = ij_b
    n_chk = max(3, int(max(abs(iy1 - iy0), abs(ix1 - ix0))) * 2 + 1)
    for k in range(n_chk + 1):
        t = k / float(n_chk)
        iy = max(0, min(z_grid.shape[0] - 1, int(round(iy0 + (iy1 - iy0) * t))))
        ix = max(0, min(z_grid.shape[1] - 1, int(round(ix0 + (ix1 - ix0) * t))))
        zg = float(z_grid[iy, ix])
        if not math.isfinite(zg):
            return False
        z_line = pt_a[2] + dz * t
        if z_line < zg - 0.05:
            return False
    return True


def _emit_indexed_ocl_commands(
    all_level_entries,
    angle_a,
    angle_b,
    angle_c,
    machine_mode,
    tool_rad,
    clearance_z,
    approach_z,
    horiz_mm_min,
    vert_mm_min,
    stay_down=True,
    return_to_zero=True,
    polar_pattern=False,
    polar_count=6,
    polar_span=360.0,
    pivot_len=0.0,
    use_rtcp=False,
):
    """Emit true 3+2 G-code: single G0 rotary index followed by pure 3-axis G94 X/Y/Z passes.

    all_level_entries: list of (level_id, segs, level_z_grid) so CrossXY uses each direction's exact grid.
    """
    f_horiz = round(max(float(horiz_mm_min), 1.0) / 60.0, 4)
    f_vert = round(max(float(vert_mm_min), 1.0) / 60.0, 4)
    cz = round(float(clearance_z), 4)
    az = round(min(float(approach_z), cz), 4)

    body_cmds = []
    prev_end_pt = None
    prev_end_ij = None
    prev_level_id = None

    for level_id, segs, level_grid in all_level_entries:
        for seg in segs:
            pts = seg["pts"]
            ijs = seg["ij"]
            if len(pts) < 2:
                continue
            p0 = pts[0]
            ij0 = ijs[0]

            linked = False
            if (
                stay_down
                and prev_end_pt is not None
                and prev_end_ij is not None
                and level_id == prev_level_id
                and _can_stay_down_grid_link(prev_end_ij, prev_end_pt, ij0, p0, level_grid, tool_rad)
            ):
                linked = True

            if linked:
                body_cmds.append(
                    Path.Command(
                        "G1",
                        {"X": round(p0[0], 4), "Y": round(p0[1], 4), "Z": round(p0[2], 4), "F": f_horiz},
                    )
                )
            else:
                if prev_end_pt is not None:
                    retract_z = min(round(max(az, prev_end_pt[2] + 2.0), 4), cz)
                    body_cmds.append(Path.Command("G0", {"Z": retract_z}))
                body_cmds.append(Path.Command("G0", {"X": round(p0[0], 4), "Y": round(p0[1], 4)}))
                if az > p0[2] + 0.5 and az < cz - 0.5:
                    body_cmds.append(Path.Command("G0", {"Z": az}))
                body_cmds.append(
                    Path.Command(
                        "G1",
                        {"X": round(p0[0], 4), "Y": round(p0[1], 4), "Z": round(p0[2], 4), "F": f_vert},
                    )
                )

            for p in pts[1:]:
                body_cmds.append(
                    Path.Command(
                        "G1",
                        {"X": round(p[0], 4), "Y": round(p[1], 4), "Z": round(p[2], 4), "F": f_horiz},
                    )
                )

            prev_end_pt = pts[-1]
            prev_end_ij = ijs[-1]
            prev_level_id = level_id

    if not body_cmds:
        return []

    p_ax, _ = kinematics.polar_pattern_axis_info(machine_mode)
    use_polar = (p_ax is not None) and bool(polar_pattern) and int(polar_count) >= 2
    offsets = kinematics.compute_polar_pattern_offsets(int(polar_count), float(polar_span)) if use_polar else [0.0]

    cmds = [
        Path.Command("G17"),
        Path.Command("G90"),
        Path.Command("G21"),
        Path.Command("G94"),
    ]
    if use_rtcp:
        cmds.append(Path.Command("G0", {"Z": cz}))
        cmds.append(Path.Command("G43.4"))
    for off_deg in offsets:
        cur_a = float(angle_a) + (off_deg if p_ax == "A" else 0.0)
        cur_b = float(angle_b) + (off_deg if p_ax == "B" else 0.0)
        cur_c = float(angle_c) + (off_deg if p_ax == "C" else 0.0)
        cmds.append(Path.Command("G0", {"Z": cz}))
        cmds.append(
            Path.Command(
                "G0",
                _format_rotary_params(cur_a, cur_b, cur_c, machine_mode=machine_mode, offset_deg=0.0),
            )
        )
        mapped = kinematics.transform_aligned_path_commands(
            body_cmds, cur_a, cur_b, cur_c,
            pivot_len=pivot_len, machine_mode=machine_mode, use_rtcp=use_rtcp, path_mod=Path,
        )
        cmds.extend(mapped)

    cmds.append(Path.Command("G0", {"Z": cz}))
    if bool(return_to_zero):
        cmds.append(Path.Command("G0", kinematics.get_zero_rotary_words(machine_mode)))
    if use_rtcp:
        cmds.append(Path.Command("G49"))
    return cmds


def _run_ocl_dropcutter_grid(ocl, stl_surf, cutter, xs, ys, active_mask, z_floor, stock_allow, clip_floor=None):
    """Run ocl.BatchDropCutter strictly on active_mask cells and return (ny, nx) float64 z_grid."""
    ny = int(ys.shape[0])
    nx = int(xs.shape[0])
    z_grid = np.full((ny, nx), np.nan, dtype=np.float64)

    active_ij = np.argwhere(active_mask)
    if active_ij.shape[0] == 0:
        return z_grid

    bdc = ocl.BatchDropCutter()
    bdc.setSTL(stl_surf)
    bdc.setCutter(cutter)
    for iy, ix in active_ij:
        bdc.appendPoint(ocl.CLPoint(float(xs[ix]), float(ys[iy]), float(z_floor)))

    bdc.run()
    cl_pts = bdc.getCLPoints()
    allow = max(0.0, float(stock_allow))

    for (iy, ix), pt in zip(active_ij, cl_pts):
        if pt.z <= z_floor + 0.5:
            continue
        tip_z = float(pt.z) + allow
        if clip_floor is not None and tip_z < float(clip_floor):
            continue
        z_grid[int(iy), int(ix)] = tip_z
    return z_grid


def _generate_indexed_ocl_path(obj):
    """Execute full 3+2 / 3+1 Indexed OCL 3D Surface pipeline and return (commands, stats_dict)."""
    ocl = _import_ocl()
    if ocl is None:
        return [], {
            "error": "OpenCamLib (ocl) is not installed in this FreeCAD build.",
            "passes": 0,
            "levels": 0,
            "cl_pts": 0,
            "cutter_desc": "N/A",
        }

    raw_targets = cam_common.collect_target_faces(obj, allow_legacy_baseface=True)
    if not raw_targets:
        return [], {"error": "No target faces selected.", "passes": 0, "levels": 0, "cl_pts": 0, "cutter_desc": ""}

    parent_job = cam_common.find_parent_job(obj)
    targets = _resolve_ocl_targets_to_job_model(raw_targets, job=parent_job)

    machine_mode = str(getattr(obj, "MachineMode", "5Axis_AC"))
    angle_a = float(getattr(obj, "AngleA", 0.0))
    angle_b = float(getattr(obj, "AngleB", 0.0))
    angle_c = float(getattr(obj, "AngleC", 0.0))
    pivot_len = float(getattr(obj, "PivotLength", 0.0))
    rot = _rotation_from_index_angles(angle_a, angle_b, angle_c, machine_mode=machine_mode)
    rot_mat = _build_pivot_transform_matrix(rot, pivot_len=pivot_len)

    dia, cutter_kind, corner_rad = _resolve_ocl_cutter_info(obj)
    tool_rad = 0.5 * dia
    stock_allow = max(0.0, float(getattr(obj, "StockAllowance", 0.0)))
    pass_mode = str(getattr(obj, "PassMode", "RoughAndFinish"))
    stepover = max(0.05, float(getattr(obj, "Stepover", 1.0)))
    sample_int = max(0.05, float(getattr(obj, "SampleInterval", 1.0)))
    step_down = max(0.05, float(getattr(obj, "StepDown", 1.5)))
    scan_dir = str(getattr(obj, "ScanDirection", "Auto"))
    boundary_mode = str(getattr(obj, "BoundaryMode", "FaceFootprint"))
    boundary_off = float(getattr(obj, "BoundaryOffset", 0.0))
    mesh_defl = max(0.01, min(0.5, float(getattr(obj, "MeshDeflection", 0.05))))
    include_full_solid = bool(getattr(obj, "UseFullSolidObstacles", True))
    clip_below = bool(getattr(obj, "ClipBelowFaces", True))
    zig_zag = bool(getattr(obj, "ZigZag", True))
    stay_down = bool(getattr(obj, "StayDownStepover", True)) and zig_zag

    cutter_desc = f"D{dia:.2f} {cutter_kind}" + (f" R{corner_rad:.2f}" if cutter_kind == "Bullnose" else "")

    fx_min = fy_min = fz_min = 1e9
    fx_max = fy_max = fz_max = -1e9
    face_tris_xy = []
    face_defl = max(0.05, mesh_defl)
    for _, _, face in targets:
        f_cp = face.copy()
        f_cp.transformShape(rot_mat)
        bb = f_cp.BoundBox
        fx_min = min(fx_min, float(bb.XMin))
        fx_max = max(fx_max, float(bb.XMax))
        fy_min = min(fy_min, float(bb.YMin))
        fy_max = max(fy_max, float(bb.YMax))
        fz_min = min(fz_min, float(bb.ZMin))
        fz_max = max(fz_max, float(bb.ZMax))
        verts, tris = f_cp.tessellate(face_defl)
        if verts and tris:
            v_arr = np.array([(v.x, v.y) for v in verts], dtype=np.float64)
            t_idx = np.array(tris, dtype=np.int32)
            face_tris_xy.append(v_arr[t_idx])

    if fx_max < fx_min or fy_max < fy_min:
        return [], {"error": "Invalid face bounds.", "passes": 0, "levels": 0, "cl_pts": 0, "cutter_desc": cutter_desc}

    tris_xy_all = np.concatenate(face_tris_xy, axis=0) if face_tris_xy else np.empty((0, 3, 2), dtype=np.float64)

    x_span_raw = max(0.2, fx_max - fx_min)
    y_span_raw = max(0.2, fy_max - fy_min)
    eff_pad = boundary_off if boundary_off >= 0.0 else max(boundary_off, -0.45 * min(x_span_raw, y_span_raw))
    x0, x1 = fx_min - eff_pad, fx_max + eff_pad
    y0, y1 = fy_min - eff_pad, fy_max + eff_pad
    if x1 - x0 < 0.2:
        xm = 0.5 * (fx_min + fx_max)
        x0, x1 = xm - 0.1, xm + 0.1
    if y1 - y0 < 0.2:
        ym = 0.5 * (fy_min + fy_max)
        y0, y1 = ym - 0.1, ym + 0.1

    obs_shapes = _collect_ocl_obstacle_shapes(targets, job=parent_job, include_full_solid=include_full_solid)
    stl_surf = ocl.STLSurf()
    zmin_stl = 1e9
    zmax_stl = -1e9
    tri_count = 0
    for shp in obs_shapes:
        s_cp = shp.copy()
        s_cp.transformShape(rot_mat)
        verts, tris = s_cp.tessellate(mesh_defl)
        if not verts or not tris:
            continue
        for v in verts:
            if v.z < zmin_stl:
                zmin_stl = float(v.z)
            if v.z > zmax_stl:
                zmax_stl = float(v.z)
        for i0, i1, i2 in tris:
            v0, v1, v2 = verts[i0], verts[i1], verts[i2]
            e1x, e1y, e1z = v1.x - v0.x, v1.y - v0.y, v1.z - v0.z
            e2x, e2y, e2z = v2.x - v0.x, v2.y - v0.y, v2.z - v0.z
            cx = e1y * e2z - e1z * e2y
            cy = e1z * e2x - e1x * e2z
            cz = e1x * e2y - e1y * e2x
            if (cx * cx + cy * cy + cz * cz) < 1e-18:
                continue
            stl_surf.addTriangle(
                ocl.Triangle(
                    ocl.Point(v0.x, v0.y, v0.z),
                    ocl.Point(v1.x, v1.y, v1.z),
                    ocl.Point(v2.x, v2.y, v2.z),
                )
            )
            tri_count += 1

    if tri_count == 0:
        return [], {"error": "No valid triangles generated from Job.Model / faces.", "passes": 0, "levels": 0, "cl_pts": 0, "cutter_desc": cutter_desc}

    cutter_len = max(50.0, (zmax_stl - zmin_stl) + 25.0)
    cutter = _build_ocl_cutter(ocl, dia, cutter_kind, corner_rad, stock_allow, cutter_len)
    z_floor = zmin_stl - 5.0
    clip_floor = (fz_min - 0.5) if clip_below else None

    if scan_dir == "Auto":
        eff_dirs = ["X"] if (x1 - x0) >= (y1 - y0) else ["Y"]
    elif scan_dir == "CrossXY":
        eff_dirs = ["X", "Y"]
    else:
        eff_dirs = [scan_dir]

    all_level_entries = []
    total_cl_pts = 0
    total_levels = 0
    max_cut_z = -1e9
    min_cut_z = 1e9
    level_counter = 0

    stock_corners = cam_common.get_stock_corners(parent_job)
    rot_stock_zmax = cam_common.compute_tilted_stock_zmax(
        stock_corners, angle_a, angle_b, angle_c, pivot_len=pivot_len, machine_mode=machine_mode
    )

    for d_idx, cur_dir in enumerate(eff_dirs):
        dx_req = sample_int if cur_dir == "X" else stepover
        dy_req = stepover if cur_dir == "X" else sample_int
        nx = max(2, int(math.ceil((x1 - x0) / dx_req)) + 1)
        ny = max(2, int(math.ceil((y1 - y0) / dy_req)) + 1)
        if nx * ny > _OCL_MAX_CL_POINTS:
            scale = math.sqrt((nx * ny) / float(_OCL_MAX_CL_POINTS))
            nx = max(2, int(nx / scale))
            ny = max(2, int(ny / scale))
            App.Console.PrintWarning(
                f"[My5AxisCAM] Indexed OCL grid auto-scaled to {nx}x{ny} to stay within {_OCL_MAX_CL_POINTS:,} points.\n"
            )

        xs = np.linspace(x0, x1, nx, dtype=np.float64)
        ys = np.linspace(y0, y1, ny, dtype=np.float64)

        if boundary_mode == "FaceFootprint":
            active_mask = _build_footprint_mask(xs, ys, tris_xy_all, boundary_offset=boundary_off)
        else:
            active_mask = np.ones((ny, nx), dtype=bool)

        z_grid = _run_ocl_dropcutter_grid(
            ocl, stl_surf, cutter, xs, ys, active_mask, z_floor, stock_allow, clip_floor=clip_floor
        )
        valid_vals = z_grid[np.isfinite(z_grid)]
        if valid_vals.size == 0:
            continue

        total_cl_pts += int(np.sum(active_mask))
        local_zmin = float(np.min(valid_vals))
        local_zmax = float(np.max(valid_vals))
        max_cut_z = max(max_cut_z, local_zmax)
        min_cut_z = min(min_cut_z, local_zmin)

        if pass_mode in ("RoughAndFinish", "RoughOnly") and d_idx == 0:
            stock_z_grid = _compute_rotated_stock_top_grid(
                parent_job, rot, pivot_len, xs, ys, active_mask, tool_rad, ocl=ocl
            )
            eff_stock_grid = None
            if stock_z_grid is not None:
                valid_overlap = np.isfinite(z_grid) & np.isfinite(stock_z_grid)
                if np.any(valid_overlap):
                    eff_stock_grid = stock_z_grid
                    z_top = max(float(np.max(stock_z_grid[valid_overlap])), local_zmax)
                else:
                    z_top = max(fz_max, local_zmax)
            else:
                z_top = max(float(rot_stock_zmax), local_zmax) if rot_stock_zmax is not None else max(fz_max, local_zmax)

            r_levels = _compute_z_stepdown_levels(z_top, local_zmin, step_down)
            if len(r_levels) > 120:
                App.Console.PrintWarning(
                    f"[My5AxisCAM] Indexed OCL generated {len(r_levels)} Z-stepdown roughing levels — "
                    f"consider increasing StepDown for shorter cycle time.\n"
                )
            for z_lvl in r_levels:
                segs = _extract_grid_level_segments(
                    xs, ys, z_grid, z_level=z_lvl, scan_dir=cur_dir, zig_zag=zig_zag, stock_z_grid=eff_stock_grid
                )
                if segs:
                    all_level_entries.append((level_counter, segs, z_grid))
                    level_counter += 1
                    total_levels += 1
                    max_cut_z = max(max_cut_z, z_lvl)

        if pass_mode in ("FinishOnly", "RoughAndFinish"):
            segs = _extract_grid_level_segments(xs, ys, z_grid, z_level=None, scan_dir=cur_dir, zig_zag=zig_zag)
            if segs:
                all_level_entries.append((level_counter, segs, z_grid))
                level_counter += 1
                total_levels += 1

    if not all_level_entries:
        return [], {
            "error": "No valid cutter-location hits found (check angle, boundary offset, or ClipBelowFaces).",
            "passes": 0,
            "levels": 0,
            "cl_pts": total_cl_pts,
            "cutter_desc": cutter_desc,
        }

    safe_off, _ = _get_setup_offsets(parent_job)
    stock_swing_z = cam_common.compute_stock_swing_clearance(stock_corners, pivot_len=pivot_len, margin=5.0, min_clearance=50.0)
    approach_z = max(
        float(getattr(obj, "SafeHeight", 20.0)),
        max_cut_z + max(3.0, safe_off),
        zmax_stl + 3.0,
        (float(rot_stock_zmax) + 3.0) if rot_stock_zmax is not None else -1e9,
    )
    clearance_z = max(float(getattr(obj, "ClearanceHeight", 50.0)), stock_swing_z, approach_z + 3.0)

    horiz_mm_min = cam_common.get_feedrate_mm_min(obj, default=400.0)
    vert_mm_min = _get_vert_feed_mm_min(obj, horiz_mm_min)

    cmds = _emit_indexed_ocl_commands(
        all_level_entries=all_level_entries,
        angle_a=angle_a,
        angle_b=angle_b,
        angle_c=angle_c,
        machine_mode=machine_mode,
        tool_rad=tool_rad,
        clearance_z=clearance_z,
        approach_z=approach_z,
        horiz_mm_min=horiz_mm_min,
        vert_mm_min=vert_mm_min,
        stay_down=stay_down,
        return_to_zero=bool(getattr(obj, "ReturnRotaryToZero", True)),
        polar_pattern=bool(getattr(obj, "PolarPattern", False)),
        polar_count=int(getattr(obj, "PolarCount", 6)),
        polar_span=float(getattr(obj, "PolarSpan", 360.0)),
        pivot_len=pivot_len,
        use_rtcp=bool(getattr(obj, "UseRTCP", False)),
    )

    total_segs = sum(len(segs) for _, segs, _ in all_level_entries)
    return cmds, {
        "error": "",
        "passes": total_segs,
        "levels": total_levels,
        "cl_pts": total_cl_pts,
        "tris": tri_count,
        "cutter_desc": cutter_desc,
        "z_min": min_cut_z,
        "z_max": max_cut_z,
        "clearance_z": clearance_z,
    }


class IndexOCLProxy:
    """Direct 3+2 / 3+1 Indexed OpenCamLib 3D Surface & Z-Stepdown Operation."""

    def __init__(
        self,
        obj,
        angle_a=0.0,
        angle_b=0.0,
        angle_c=0.0,
        machine_mode="5Axis_AC",
        tool_controller=None,
        clearance_z=50.0,
        safe_z=20.0,
        pivot_len=0.0,
        return_to_zero=True,
        polar_pattern=False,
        polar_count=6,
        polar_span=360.0,
        base_faces=None,
        use_rtcp=False,
    ):
        obj.Proxy = self
        self._last_stats = {}
        self.init_props(obj)
        obj.MachineMode = str(machine_mode)
        obj.UseRTCP = bool(use_rtcp)
        obj.AngleA = float(angle_a)
        obj.AngleB = float(angle_b)
        obj.AngleC = float(angle_c)
        if tool_controller is not None:
            obj.ToolController = tool_controller
        obj.ClearanceHeight = float(clearance_z)
        obj.SafeHeight = float(safe_z)
        obj.PivotLength = float(pivot_len)
        obj.ReturnRotaryToZero = bool(return_to_zero)
        obj.PolarPattern = bool(polar_pattern)
        obj.PolarCount = max(2, int(polar_count))
        obj.PolarSpan = float(polar_span)
        if base_faces is not None:
            obj.BaseFaces = base_faces

    def init_props(self, obj):
        props = [
            ("App::PropertyBool", "Active", "Path", "Enable or disable this operation", True),
            ("App::PropertyLink", "ToolController", "Path", "Tool Controller (Flat, Ball, or Bullnose)", None),
            ("App::PropertyLinkSubList", "BaseFaces", "CAM", "Target faces defining the 3+2 scan footprint", []),
            ("App::PropertyFloat", "AngleA", "Index", "Indexed A-axis angle around X (deg)", 0.0),
            ("App::PropertyFloat", "AngleB", "Index", "Indexed B-axis angle around Y (deg)", 0.0),
            ("App::PropertyFloat", "AngleC", "Index", "Indexed C-axis angle around Z (deg)", 0.0),
            ("App::PropertyFloat", "PivotLength", "Index", "Tool-tip to rotary pivot length (mm)", 0.0),
            ("App::PropertyFloat", "ClearanceHeight", "Heights", "Safe Z retract before/after rotary index (mm)", 50.0),
            ("App::PropertyFloat", "SafeHeight", "Heights", "Safe 3-axis retract Z inside the indexed plane (mm)", 20.0),
            ("App::PropertyBool", "ReturnRotaryToZero", "Index", "Return rotary axes to 0 deg at ClearanceHeight after this op", True),
            ("App::PropertyBool", "PolarPattern", "Pattern", "Repeat this indexed OCL op around the active rotary axis", False),
            ("App::PropertyInteger", "PolarCount", "Pattern", "Number of polar pattern copies", 6),
            ("App::PropertyFloat", "PolarSpan", "Pattern", "Total angular span for polar pattern (deg; 360 = full circle)", 360.0),
            ("App::PropertyFloat", "CornerRadius", "Cutting", "Corner radius override for Bullnose cutter (mm)", 0.5),
            ("App::PropertyFloat", "Stepover", "Cutting", "Distance between adjacent OCL scan rows (mm)", 1.0),
            ("App::PropertyFloat", "SampleInterval", "Cutting", "Point spacing along each scan row (mm)", 1.0),
            ("App::PropertyFloat", "StepDown", "Cutting", "Z stepdown per roughing level (mm)", 1.5),
            ("App::PropertyFloat", "StockAllowance", "Cutting", "Normal stock allowance left on the model (mm)", 0.0),
            ("App::PropertyFloat", "BoundaryOffset", "Cutting", "Expand (+) or shrink (-) the XY scan footprint (mm)", 0.0),
            ("App::PropertyBool", "ZigZag", "Cutting", "Alternate row directions to minimize retracts", True),
            ("App::PropertyBool", "StayDownStepover", "Cutting", "Stay down between adjacent rows when clear", True),
            ("App::PropertyBool", "UseFullSolidObstacles", "Safety", "Mesh full rotated Job.Model solids for collision lifting", True),
            ("App::PropertyBool", "ClipBelowFaces", "Safety", "Skip CL hits more than 0.5 mm below the selected faces", True),
            ("App::PropertyFloat", "MeshDeflection", "Safety", "STL tessellation deflection for OCL (mm)", 0.05),
            ("App::PropertyFloat", "FeedRate", "Cutting", "Fallback horizontal feedrate (mm/min)", 400.0),
        ]
        for ptype, pname, pgroup, pdoc, pval in props:
            if not hasattr(obj, pname):
                obj.addProperty(ptype, pname, pgroup, pdoc)
                setattr(obj, pname, pval)

        if not hasattr(obj, "UseRTCP"):
            obj.addProperty(
                "App::PropertyBool",
                "UseRTCP",
                "Index",
                "Emit part-space X/Y/Z with G43.4/G49 for controllers with RTCP/TCPC",
            )
            obj.UseRTCP = False

        enums = [
            ("MachineMode", "Index", "Machine kinematic profile", list(kinematics.MACHINE_MODE_KEYS), "5Axis_AC"),
            ("CutterType", "Cutting", "OCL cutter shape override", ["Auto", "Flat", "Ball", "Bullnose"], "Auto"),
            ("PassMode", "Cutting", "Z-stepdown roughing / finishing mode", ["RoughAndFinish", "FinishOnly", "RoughOnly"], "RoughAndFinish"),
            ("ScanDirection", "Cutting", "XY scan direction in indexed frame", ["Auto", "X", "Y", "CrossXY"], "Auto"),
            ("BoundaryMode", "Cutting", "Scan XY footprint mode", ["FaceFootprint", "BoundingBox"], "FaceFootprint"),
        ]
        for pname, pgroup, pdoc, choices, default_val in enums:
            if not hasattr(obj, pname):
                obj.addProperty("App::PropertyEnumeration", pname, pgroup, pdoc)
                setattr(obj, pname, choices)
                setattr(obj, pname, default_val)
            elif pname == "MachineMode":
                try:
                    cur_v = str(getattr(obj, pname))
                    if list(obj.getEnumerationsOfProperty(pname)) != list(choices):
                        setattr(obj, pname, choices)
                        setattr(obj, pname, cur_v if cur_v in choices else default_val)
                except Exception:
                    pass

    def onDocumentRestored(self, obj):
        self._last_stats = {}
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
            self._last_stats = {}
            return
        cmds, stats = _generate_indexed_ocl_path(obj)
        self._last_stats = stats
        if stats.get("error"):
            App.Console.PrintWarning(f"[My5AxisCAM] Indexed OCL: {stats['error']}\n")
        obj.Path = Path.Path(cmds)
        if cmds:
            App.Console.PrintMessage(
                f"[My5AxisCAM] Indexed OCL ({stats.get('cutter_desc', '')}): "
                f"{stats.get('levels', 0)} level(s), {stats.get('passes', 0)} segment(s), "
                f"{stats.get('cl_pts', 0)} CL pts, {stats.get('tris', 0)} tris, {len(cmds)} cmds.\n"
            )


_INDEX_OCL_SNAPSHOT_PROPS = (
    "ToolController",
    "BaseFaces",
    "CutterType",
    "CornerRadius",
    "PassMode",
    "ScanDirection",
    "Stepover",
    "SampleInterval",
    "StepDown",
    "StockAllowance",
    "BoundaryMode",
    "BoundaryOffset",
    "ZigZag",
    "StayDownStepover",
    "ClearanceHeight",
    "SafeHeight",
    "PolarPattern",
    "PolarCount",
    "PolarSpan",
    "MachineMode",
    "UseRTCP",
    "AngleA",
    "AngleB",
    "AngleC",
    "PivotLength",
    "UseFullSolidObstacles",
    "ClipBelowFaces",
    "ReturnRotaryToZero",
    "MeshDeflection",
    "FeedRate",
)


class IndexOCLDialog(QtWidgets.QDialog):
    """Non-modal 3-tab editor for 3+2 / 3+1 Indexed OCL 3D Surface operations."""

    _PASS_MODES = [
        ("RoughAndFinish", "Z-Stepdown Rough + Finish"),
        ("FinishOnly", "Finish Only (Single Surface Pass)"),
        ("RoughOnly", "Z-Stepdown Rough Only"),
    ]
    _SCAN_DIRS = [
        ("Auto", "Auto (Longest XY Span)"),
        ("X", "Along X (Step in Y)"),
        ("Y", "Along Y (Step in X)"),
        ("CrossXY", "Cross XY (X + Y Finish)"),
    ]
    _BOUNDARY_MODES = [
        ("FaceFootprint", "Selected Face Footprint (Trim Corners)"),
        ("BoundingBox", "Full XY Bounding Box"),
    ]
    _SNAP_OPTIONS = [
        (0.0, "Off"),
        (1.0, "1 deg"),
        (2.5, "2.5 deg"),
        (5.0, "5 deg"),
        (15.0, "15 deg"),
    ]

    def __init__(self, obj):
        super().__init__(Gui.getMainWindow())
        self.obj = obj
        self._snapshot = ui_helpers.snapshot_obj_props(obj, _INDEX_OCL_SNAPSHOT_PROPS)
        self._applied = False
        self._committed = False
        self._axis_overlay = _CameraAxisPreviewOverlay()
        self.setMinimumWidth(470)

        layout = QtWidgets.QVBoxLayout(self)
        tabs = QtWidgets.QTabWidget()
        layout.addWidget(tabs)

        # --- TAB 1: CUTTING ---
        tab_cut = QtWidgets.QWidget()
        cut_layout = QtWidgets.QVBoxLayout(tab_cut)
        self.cut_form = QtWidgets.QFormLayout()
        self.cut_form.setVerticalSpacing(4)

        self.tc_cb = QtWidgets.QComboBox()
        ui_helpers.populate_tool_controller_combo(self.tc_cb, obj)
        self.cut_form.addRow("Tool Controller:", self.tc_cb)

        self.cutter_type_cb = QtWidgets.QComboBox()
        for ct in ("Auto", "Flat", "Ball", "Bullnose"):
            self.cutter_type_cb.addItem(ct, ct)
        idx_ct = self.cutter_type_cb.findData(str(getattr(obj, "CutterType", "Auto")))
        self.cutter_type_cb.setCurrentIndex(idx_ct if idx_ct >= 0 else 0)

        self.cr_spin = QtWidgets.QDoubleSpinBox()
        self.cr_spin.setRange(0.05, 50.0)
        self.cr_spin.setDecimals(2)
        self.cr_spin.setSuffix(" mm")
        self.cr_spin.setValue(float(getattr(obj, "CornerRadius", 0.5)))
        self.cutter_row, self.cr_lbl = ui_helpers.make_pair_row(self.cutter_type_cb, "Corner R:", self.cr_spin)
        self.cut_form.addRow("OCL Cutter:", self.cutter_row)

        self.cutter_info_lbl = QtWidgets.QLabel("")
        self.cutter_info_lbl.setStyleSheet("QLabel { color: #38bdf8; font-size: 11px; }")
        self.cut_form.addRow("", self.cutter_info_lbl)

        self.pass_mode_cb = QtWidgets.QComboBox()
        for val, label in self._PASS_MODES:
            self.pass_mode_cb.addItem(label, val)
        idx_pm = self.pass_mode_cb.findData(str(getattr(obj, "PassMode", "RoughAndFinish")))
        self.pass_mode_cb.setCurrentIndex(idx_pm if idx_pm >= 0 else 0)
        self.cut_form.addRow("Pass Mode:", self.pass_mode_cb)

        self.scan_dir_cb = QtWidgets.QComboBox()
        for val, label in self._SCAN_DIRS:
            self.scan_dir_cb.addItem(label, val)
        idx_sd = self.scan_dir_cb.findData(str(getattr(obj, "ScanDirection", "Auto")))
        self.scan_dir_cb.setCurrentIndex(idx_sd if idx_sd >= 0 else 0)
        self.cut_form.addRow("Scan Direction:", self.scan_dir_cb)

        self.stepover_spin = QtWidgets.QDoubleSpinBox()
        self.stepover_spin.setRange(0.05, 50.0)
        self.stepover_spin.setDecimals(2)
        self.stepover_spin.setSingleStep(0.1)
        self.stepover_spin.setSuffix(" mm")
        self.stepover_spin.setValue(float(getattr(obj, "Stepover", 1.0)))

        self.sample_spin = QtWidgets.QDoubleSpinBox()
        self.sample_spin.setRange(0.05, 50.0)
        self.sample_spin.setDecimals(2)
        self.sample_spin.setSingleStep(0.1)
        self.sample_spin.setSuffix(" mm")
        self.sample_spin.setValue(float(getattr(obj, "SampleInterval", 1.0)))
        self.spacing_row, _ = ui_helpers.make_pair_row(self.stepover_spin, "Sample:", self.sample_spin)
        self.cut_form.addRow("Stepover:", self.spacing_row)

        self.stepdown_spin = QtWidgets.QDoubleSpinBox()
        self.stepdown_spin.setRange(0.05, 100.0)
        self.stepdown_spin.setDecimals(2)
        self.stepdown_spin.setSingleStep(0.25)
        self.stepdown_spin.setSuffix(" mm")
        self.stepdown_spin.setValue(float(getattr(obj, "StepDown", 1.5)))

        self.allow_spin = QtWidgets.QDoubleSpinBox()
        self.allow_spin.setRange(0.0, 50.0)
        self.allow_spin.setDecimals(2)
        self.allow_spin.setSingleStep(0.1)
        self.allow_spin.setSuffix(" mm")
        self.allow_spin.setValue(float(getattr(obj, "StockAllowance", 0.0)))
        self.depth_row, self.sd_pair_lbl = ui_helpers.make_pair_row(self.allow_spin, "Z Stepdown:", self.stepdown_spin)
        self.cut_form.addRow("Stock to Leave:", self.depth_row)

        self.bmode_cb = QtWidgets.QComboBox()
        for val, label in self._BOUNDARY_MODES:
            self.bmode_cb.addItem(label, val)
        idx_bm = self.bmode_cb.findData(str(getattr(obj, "BoundaryMode", "FaceFootprint")))
        self.bmode_cb.setCurrentIndex(idx_bm if idx_bm >= 0 else 0)
        self.cut_form.addRow("Scan Boundary:", self.bmode_cb)

        self.boff_spin = QtWidgets.QDoubleSpinBox()
        self.boff_spin.setRange(-50.0, 50.0)
        self.boff_spin.setDecimals(2)
        self.boff_spin.setSingleStep(0.5)
        self.boff_spin.setSuffix(" mm")
        self.boff_spin.setValue(float(getattr(obj, "BoundaryOffset", 0.0)))
        self.cut_form.addRow("Boundary Offset:", self.boff_spin)

        self.zz_cb = QtWidgets.QCheckBox("Zig-Zag Passes")
        self.zz_cb.setChecked(bool(getattr(obj, "ZigZag", True)))
        self.cut_form.addRow("", self.zz_cb)

        self.stay_down_cb = QtWidgets.QCheckBox("Stay-Down Between Adjacent Clear Rows")
        self.stay_down_cb.setChecked(bool(getattr(obj, "StayDownStepover", True)))
        self.cut_form.addRow("", self.stay_down_cb)

        self.clear_spin = QtWidgets.QDoubleSpinBox()
        self.clear_spin.setRange(-500.0, 1000.0)
        self.clear_spin.setDecimals(2)
        self.clear_spin.setSuffix(" mm")
        self.clear_spin.setValue(float(getattr(obj, "ClearanceHeight", 50.0)))

        self.safe_spin = QtWidgets.QDoubleSpinBox()
        self.safe_spin.setRange(-500.0, 1000.0)
        self.safe_spin.setDecimals(2)
        self.safe_spin.setSuffix(" mm")
        self.safe_spin.setValue(float(getattr(obj, "SafeHeight", 20.0)))
        self.heights_row, _ = ui_helpers.make_pair_row(self.clear_spin, "Safe Z:", self.safe_spin)
        self.cut_form.addRow("Clearance Z:", self.heights_row)

        self.polar_cb = QtWidgets.QCheckBox("Polar Pattern (Around Rotary Axis)")
        self.polar_cb.setChecked(bool(getattr(obj, "PolarPattern", False)))
        self.cut_form.addRow("", self.polar_cb)

        self.polar_count_spin = QtWidgets.QSpinBox()
        self.polar_count_spin.setRange(2, 360)
        self.polar_count_spin.setValue(max(2, int(getattr(obj, "PolarCount", 6))))
        self.polar_span_spin = QtWidgets.QDoubleSpinBox()
        self.polar_span_spin.setRange(-3600.0, 3600.0)
        self.polar_span_spin.setDecimals(1)
        self.polar_span_spin.setSuffix(" deg")
        self.polar_span_spin.setValue(float(getattr(obj, "PolarSpan", 360.0)))
        self.polar_row, _ = ui_helpers.make_pair_row(self.polar_count_spin, "Span:", self.polar_span_spin)
        self.cut_form.addRow("Pattern Copies:", self.polar_row)

        self.polar_info_lbl = QtWidgets.QLabel("")
        self.polar_info_lbl.setStyleSheet("QLabel { color: #38bdf8; font-size: 11px; }")
        self.cut_form.addRow("", self.polar_info_lbl)

        cut_layout.addLayout(self.cut_form)
        cut_layout.addStretch(1)
        tabs.addTab(tab_cut, "Cutting")

        # --- TAB 2: GEOMETRY ---
        tab_geo = QtWidgets.QWidget()
        geo_layout = QtWidgets.QVBoxLayout(tab_geo)
        self.face_picker = ui_helpers.BaseFacePickerWidget(obj, parent=tab_geo)
        geo_layout.addWidget(self.face_picker)
        tabs.addTab(tab_geo, "Geometry")

        # --- TAB 3: MACHINE & SAFETY ---
        tab_adv = QtWidgets.QWidget()
        adv_layout = QtWidgets.QVBoxLayout(tab_adv)
        self.adv_form = QtWidgets.QFormLayout()
        self.adv_form.setVerticalSpacing(4)

        self.mode_cb = QtWidgets.QComboBox()
        for val, label in kinematics.MACHINE_MODES:
            self.mode_cb.addItem(label, val)
        idx_m = self.mode_cb.findData(str(getattr(obj, "MachineMode", "5Axis_AC")))
        self.mode_cb.setCurrentIndex(idx_m if idx_m >= 0 else 0)
        self.adv_form.addRow("Machine Mode:", self.mode_cb)

        self.a_spin = QtWidgets.QDoubleSpinBox()
        self.a_spin.setRange(-360.0, 360.0)
        self.a_spin.setDecimals(2)
        self.a_spin.setSuffix(" deg")
        self.a_spin.setValue(float(getattr(obj, "AngleA", 0.0)))
        self.adv_form.addRow("Angle A:", self.a_spin)

        self.b_spin = QtWidgets.QDoubleSpinBox()
        self.b_spin.setRange(-360.0, 360.0)
        self.b_spin.setDecimals(2)
        self.b_spin.setSuffix(" deg")
        self.b_spin.setValue(float(getattr(obj, "AngleB", 0.0)))
        self.adv_form.addRow("Angle B:", self.b_spin)

        self.c_spin = QtWidgets.QDoubleSpinBox()
        self.c_spin.setRange(-360.0, 360.0)
        self.c_spin.setDecimals(2)
        self.c_spin.setSuffix(" deg")
        self.c_spin.setValue(float(getattr(obj, "AngleC", 0.0)))
        self.adv_form.addRow("Angle C:", self.c_spin)

        cam_rw = QtWidgets.QWidget()
        cam_hl = QtWidgets.QHBoxLayout(cam_rw)
        cam_hl.setContentsMargins(0, 0, 0, 0)
        self.btn_cap_cam = QtWidgets.QPushButton("Capture View")
        self.snap_cb = QtWidgets.QComboBox()
        for sv, sl in self._SNAP_OPTIONS:
            self.snap_cb.addItem(sl, sv)
        self.snap_cb.setCurrentIndex(3)
        self.btn_flip = QtWidgets.QPushButton("Flip 180")
        cam_hl.addWidget(self.btn_cap_cam, 1)
        cam_hl.addWidget(self.snap_cb)
        cam_hl.addWidget(self.btn_flip)
        self.adv_form.addRow("Camera Aim:", cam_rw)

        self.pivot_spin = QtWidgets.QDoubleSpinBox()
        self.pivot_spin.setRange(-2000.0, 2000.0)
        self.pivot_spin.setDecimals(3)
        self.pivot_spin.setSuffix(" mm")
        self.pivot_spin.setValue(float(getattr(obj, "PivotLength", 0.0)))
        self.adv_form.addRow("Pivot Length:", self.pivot_spin)

        self.defl_spin = QtWidgets.QDoubleSpinBox()
        self.defl_spin.setRange(0.01, 0.5)
        self.defl_spin.setDecimals(3)
        self.defl_spin.setSingleStep(0.01)
        self.defl_spin.setSuffix(" mm")
        self.defl_spin.setValue(float(getattr(obj, "MeshDeflection", 0.05)))
        self.adv_form.addRow("STL Deflection:", self.defl_spin)

        self.feed_spin = QtWidgets.QDoubleSpinBox()
        self.feed_spin.setRange(1.0, 20000.0)
        self.feed_spin.setSuffix(" mm/min")
        self.feed_spin.setValue(float(getattr(obj, "FeedRate", 400.0)))
        self.adv_form.addRow("Fallback Feed:", self.feed_spin)

        adv_layout.addLayout(self.adv_form)

        self.full_solid_cb = QtWidgets.QCheckBox("Include Full Job.Model Solids (Collision Lifting)")
        self.full_solid_cb.setChecked(bool(getattr(obj, "UseFullSolidObstacles", True)))
        adv_layout.addWidget(self.full_solid_cb)

        self.clip_below_cb = QtWidgets.QCheckBox("Clip Drops > 0.5 mm Below Selected Faces")
        self.clip_below_cb.setChecked(bool(getattr(obj, "ClipBelowFaces", True)))
        adv_layout.addWidget(self.clip_below_cb)

        self.rtcp_cb = QtWidgets.QCheckBox("Use RTCP / TCP Mode (G43.4 — Part-Space XYZ)")
        self.rtcp_cb.setChecked(bool(getattr(obj, "UseRTCP", False)))
        adv_layout.addWidget(self.rtcp_cb)

        self.ret_zero_cb = QtWidgets.QCheckBox("Return Rotary Axes to 0 deg After Operation")
        self.ret_zero_cb.setChecked(bool(getattr(obj, "ReturnRotaryToZero", True)))
        adv_layout.addWidget(self.ret_zero_cb)

        adv_layout.addStretch(1)
        tabs.addTab(tab_adv, "Machine & Safety")

        self.preview_ax_cb = QtWidgets.QCheckBox("Preview Spindle Axis Arrow (Cyan)")
        self.preview_ax_cb.setChecked(False)
        layout.addWidget(self.preview_ax_cb)

        self.status_lbl = QtWidgets.QLabel("")
        self.status_lbl.setWordWrap(True)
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
        self.cutter_type_cb.currentIndexChanged.connect(self._sync_widgets)
        self.cr_spin.valueChanged.connect(self._sync_widgets)
        self.pass_mode_cb.currentIndexChanged.connect(self._sync_widgets)
        self.zz_cb.toggled.connect(self._sync_widgets)
        self.polar_cb.toggled.connect(self._sync_widgets)
        self.polar_count_spin.valueChanged.connect(self._sync_widgets)
        self.polar_span_spin.valueChanged.connect(self._sync_widgets)
        self.mode_cb.currentIndexChanged.connect(self._sync_widgets)
        self.a_spin.valueChanged.connect(self._refresh_axis_overlay)
        self.b_spin.valueChanged.connect(self._refresh_axis_overlay)
        self.c_spin.valueChanged.connect(self._refresh_axis_overlay)
        self.btn_cap_cam.clicked.connect(self._capture_view_angles)
        self.btn_flip.clicked.connect(self._flip_angles_180)
        self.preview_ax_cb.toggled.connect(self._refresh_axis_overlay)
        if self.face_picker.facesChanged is not None:
            self.face_picker.facesChanged.connect(self._on_faces_changed)
        self._update_title(self.face_picker.face_count())
        self._sync_widgets()

    def _update_title(self, face_cnt):
        lbl = getattr(self.obj, "Label", "INDEX_OCL3D") if ui_helpers.is_obj_alive(self.obj) else "INDEX_OCL3D"
        self.setWindowTitle(
            f"My 5-Axis CAM — 3+2 Indexed OCL: {lbl} ({face_cnt} face{'s' if face_cnt != 1 else ''})"
        )

    def _sync_widgets(self):
        tc = self.tc_cb.currentData()
        dia, det_kind, det_cr = _detect_ocl_cutter_from_tc(tc)
        ov = self.cutter_type_cb.currentData() or "Auto"
        show_cr = (ov == "Bullnose")
        self.cr_lbl.setVisible(show_cr)
        self.cr_spin.setVisible(show_cr)
        eff_kind = det_kind if ov == "Auto" else ov
        eff_cr = self.cr_spin.value() if ov == "Bullnose" else det_cr
        cr_txt = f", R={eff_cr:.2f} mm" if eff_kind == "Bullnose" else ""
        self.cutter_info_lbl.setText(f"Active OCL cutter: D{dia:.2f} mm {eff_kind}{cr_txt}")

        pm = self.pass_mode_cb.currentData() or "RoughAndFinish"
        show_sd = (pm != "FinishOnly")
        self.sd_pair_lbl.setVisible(show_sd)
        self.stepdown_spin.setVisible(show_sd)
        ui_helpers.set_form_row_visible(self.cut_form, self.stay_down_cb, self.zz_cb.isChecked())

        mode = self.mode_cb.currentData() or "5Axis_AC"
        active_ax = kinematics.get_active_axes(mode)
        ui_helpers.set_form_row_visible(self.adv_form, self.a_spin, "A" in active_ax)
        ui_helpers.set_form_row_visible(self.adv_form, self.b_spin, "B" in active_ax)
        ui_helpers.set_form_row_visible(self.adv_form, self.c_spin, "C" in active_ax)

        p_on = self.polar_cb.isChecked()
        ui_helpers.set_form_row_visible(self.cut_form, self.polar_row, p_on)
        ui_helpers.set_form_row_visible(self.cut_form, self.polar_info_lbl, p_on)
        if p_on:
            self.polar_info_lbl.setText(
                kinematics.format_polar_pattern_summary(
                    self.polar_count_spin.value(), self.polar_span_spin.value(), machine_mode=mode
                )
            )
        self._refresh_axis_overlay()

    def _on_faces_changed(self, face_cnt):
        self._update_title(face_cnt)
        self._refresh_axis_overlay()

    def _capture_view_angles(self):
        cam_ax = _get_camera_spindle_axis()
        mode = self.mode_cb.currentData() or "5Axis_AC"
        snap = float(self.snap_cb.currentData() or 0.0)
        a_d, b_d, c_d, _, _, _, _ = _solve_camera_alignment(
            cam_ax, machine_mode=mode, snap_deg=snap, a_min=_last_a_min, a_max=_last_a_max
        )
        for sp, val in ((self.a_spin, a_d), (self.b_spin, b_d), (self.c_spin, c_d)):
            sp.blockSignals(True)
            sp.setValue(val)
            sp.blockSignals(False)
        self._refresh_axis_overlay()

    def _flip_angles_180(self):
        mode = self.mode_cb.currentData() or "5Axis_AC"
        rot = _rotation_from_index_angles(
            self.a_spin.value(), self.b_spin.value(), self.c_spin.value(), machine_mode=mode
        )
        cur_ax = App.Vector(rot.inverted().multVec(App.Vector(0.0, 0.0, 1.0)))
        a_d, b_d, c_d, _, _, _, _ = _solve_camera_alignment(
            cur_ax, machine_mode=mode, snap_deg=0.0, a_min=_last_a_min, a_max=_last_a_max, flip_axis=True
        )
        for sp, val in ((self.a_spin, a_d), (self.b_spin, b_d), (self.c_spin, c_d)):
            sp.blockSignals(True)
            sp.setValue(val)
            sp.blockSignals(False)
        self._refresh_axis_overlay()

    def _refresh_axis_overlay(self):
        if not self.preview_ax_cb.isChecked():
            self._axis_overlay.detach()
            return
        if not ui_helpers.is_obj_alive(self.obj):
            self._axis_overlay.detach()
            return
        mode = self.mode_cb.currentData() or "5Axis_AC"
        rot = _rotation_from_index_angles(
            self.a_spin.value(), self.b_spin.value(), self.c_spin.value(), machine_mode=mode
        )
        ax = App.Vector(rot.inverted().multVec(App.Vector(0.0, 0.0, 1.0)))
        picker_targets = []
        for parent_obj, sub_names in self.face_picker.get_link_sub_list():
            for sname in sub_names:
                try:
                    sub = parent_obj.getSubObject(sname)
                    if sub is not None and hasattr(sub, "ParameterRange"):
                        picker_targets.append((parent_obj, sname, sub))
                except Exception:
                    pass
        if not picker_targets:
            picker_targets = cam_common.collect_target_faces(self.obj)
        targets = _resolve_ocl_targets_to_job_model(picker_targets, job=cam_common.find_parent_job(self.obj))
        bb = App.BoundBox()
        valid = False
        for _, _, f in targets:
            try:
                if f.BoundBox.isValid():
                    bb.add(f.BoundBox)
                    valid = True
            except Exception:
                pass
        center = (
            App.Vector(0.5 * (bb.XMin + bb.XMax), 0.5 * (bb.YMin + bb.YMax), 0.5 * (bb.ZMin + bb.ZMax))
            if valid
            else App.Vector(0.0, 0.0, 0.0)
        )
        scale = max(12.0, min(45.0, float(bb.DiagonalLength) * 0.45)) if valid else 24.0
        self._axis_overlay.show(center, ax, scale_mm=scale)

    def apply_changes(self):
        if not ui_helpers.is_obj_alive(self.obj):
            self.close()
            return False
        tc = self.tc_cb.currentData()
        if tc is not None:
            self.obj.ToolController = tc
        self.obj.BaseFaces = self.face_picker.get_link_sub_list()
        self.obj.CutterType = self.cutter_type_cb.currentData() or "Auto"
        self.obj.CornerRadius = self.cr_spin.value()
        self.obj.PassMode = self.pass_mode_cb.currentData() or "RoughAndFinish"
        self.obj.ScanDirection = self.scan_dir_cb.currentData() or "Auto"
        self.obj.Stepover = self.stepover_spin.value()
        self.obj.SampleInterval = self.sample_spin.value()
        self.obj.StepDown = self.stepdown_spin.value()
        self.obj.StockAllowance = self.allow_spin.value()
        self.obj.BoundaryMode = self.bmode_cb.currentData() or "FaceFootprint"
        self.obj.BoundaryOffset = self.boff_spin.value()
        self.obj.ZigZag = self.zz_cb.isChecked()
        self.obj.StayDownStepover = self.stay_down_cb.isChecked()
        self.obj.ClearanceHeight = self.clear_spin.value()
        self.obj.SafeHeight = self.safe_spin.value()
        self.obj.PolarPattern = self.polar_cb.isChecked()
        self.obj.PolarCount = self.polar_count_spin.value()
        self.obj.PolarSpan = self.polar_span_spin.value()
        self.obj.MachineMode = self.mode_cb.currentData() or "5Axis_AC"
        self.obj.UseRTCP = self.rtcp_cb.isChecked()
        self.obj.AngleA = self.a_spin.value()
        self.obj.AngleB = self.b_spin.value()
        self.obj.AngleC = self.c_spin.value()
        self.obj.PivotLength = self.pivot_spin.value()
        self.obj.MeshDeflection = self.defl_spin.value()
        self.obj.FeedRate = self.feed_spin.value()
        self.obj.UseFullSolidObstacles = self.full_solid_cb.isChecked()
        self.obj.ClipBelowFaces = self.clip_below_cb.isChecked()
        self.obj.ReturnRotaryToZero = self.ret_zero_cb.isChecked()
        self.obj.Proxy.execute(self.obj)
        self.obj.Document.recompute()
        self._applied = True
        st = getattr(getattr(self.obj, "Proxy", None), "_last_stats", {}) or {}
        if st.get("error"):
            self.status_lbl.setText(f"Error: {st['error']}")
            self.status_lbl.setStyleSheet("QLabel { color: #f87171; font-size: 11px; }")
        else:
            n_cmds = len(self.obj.Path.Commands) if getattr(self.obj, "Path", None) else 0
            self.status_lbl.setText(
                f"Applied ({st.get('cutter_desc', '')}): {st.get('levels', 0)} lvl(s), "
                f"{st.get('passes', 0)} seg(s), {n_cmds} cmds"
            )
            self.status_lbl.setStyleSheet("QLabel { color: #38bdf8; font-size: 11px; }")
        self.status_lbl.setVisible(True)
        return True

    def save(self):
        if self.apply_changes():
            self._committed = True
            self._axis_overlay.detach()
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
        self._axis_overlay.detach()
        self._rollback_if_needed()
        super().reject()

    def closeEvent(self, event):
        self._axis_overlay.detach()
        self._rollback_if_needed()
        super().closeEvent(event)


def open_index_ocl_dialog(obj):
    return ui_helpers.open_non_modal_dialog("index_ocl", obj, IndexOCLDialog)


class IndexOCLViewProvider:
    """ViewProvider for INDEX_OCL3D_* (FreeCAD's ViewProviderPath renders G0 A/B/C natively in place)."""

    def __init__(self, vobj):
        self.Object = vobj.Object
        vobj.Proxy = self

    def attach(self, vobj):
        self.Object = vobj.Object

    def setEdit(self, vobj, mode):
        open_index_ocl_dialog(vobj.Object)
        return False

    def getIcon(self):
        return cam_common.icon_path("icon_positional.svg")

    def dumps(self):
        return None

    def loads(self, state):
        return None

    def __getstate__(self):
        return None

    def __setstate__(self, state):
        return None


def _build_base_faces_links_from_sel(sel, target_faces):
    """Map selected Face shapes back to FreeCAD PropertyLinkSubList [(obj, [FaceN, ...]), ...]."""
    target_ids = [f for f in target_faces if f is not None]
    grouped = {}
    order = []
    for s in sel:
        p_obj = getattr(s, "Object", None)
        if p_obj is None:
            continue
        sub_names = list(getattr(s, "SubElementNames", []) or [])
        sub_objs = list(getattr(s, "SubObjects", []) or [])
        for sname, sobj in zip(sub_names, sub_objs):
            if not sname.startswith("Face"):
                continue
            if any(sobj is tf or (hasattr(sobj, "isSame") and sobj.isSame(tf)) for tf in target_ids):
                pid = id(p_obj)
                if pid not in grouped:
                    grouped[pid] = [p_obj, []]
                    order.append(pid)
                if sname not in grouped[pid][1]:
                    grouped[pid][1].append(sname)
    if not grouped:
        for s in sel:
            p_obj = getattr(s, "Object", None)
            subs = [n for n in (getattr(s, "SubElementNames", []) or []) if n.startswith("Face")]
            if p_obj is not None and subs:
                grouped[id(p_obj)] = [p_obj, subs]
                order.append(id(p_obj))
    return [(grouped[pid][0], grouped[pid][1]) for pid in order]


def _create_indexed_ocl_ops(
    doc,
    job,
    sel,
    groups,
    machine_mode,
    pivot_len,
    return_to_zero,
    polar_pattern,
    polar_count,
    polar_span,
    use_rtcp=False,
):
    """Create one or more INDEX_OCL3D_* operations directly without TempGeo or task-panel chains."""
    existing_labels = {o.Label for o in doc.Objects}

    def _uniq(base_name):
        if base_name not in existing_labels:
            existing_labels.add(base_name)
            return base_name
        cnt = 1
        while f"{base_name}_{cnt:02d}" in existing_labels:
            cnt += 1
        nm = f"{base_name}_{cnt:02d}"
        existing_labels.add(nm)
        return nm

    tc = job.Tools.Group[0] if (job and hasattr(job, "Tools") and job.Tools.Group) else None
    stock_corners = cam_common.get_stock_corners(job)
    stock_swing_z = cam_common.compute_stock_swing_clearance(
        stock_corners, pivot_len=pivot_len, margin=5.0, min_clearance=50.0
    )

    created = []
    for idx_g, grp in enumerate(groups):
        face_links = _build_base_faces_links_from_sel(sel, grp.get("faces", []))
        if not face_links:
            App.Console.PrintError("[My5AxisCAM] 3D Surface (OCL) requires at least one selected face.\n")
            continue

        angle_str = _format_angle_id(grp, machine_mode)
        lbl = _uniq(f"INDEX_OCL3D_{angle_str}")
        op_obj = doc.addObject("Path::FeaturePython", lbl.replace(" ", "_"))
        op_obj.Label = lbl

        rot_stock_zmax = cam_common.compute_tilted_stock_zmax(
            stock_corners, grp["angle_a"], grp.get("angle_b", 0.0), grp["angle_c"],
            pivot_len=pivot_len, machine_mode=machine_mode,
        )
        safe_z = round((rot_stock_zmax + 5.0) if rot_stock_zmax is not None else 25.0, 2)
        clear_z = round(max(50.0, stock_swing_z, safe_z + 5.0), 2)
        is_last = (idx_g == len(groups) - 1)

        IndexOCLProxy(
            op_obj,
            angle_a=grp["angle_a"],
            angle_b=grp.get("angle_b", 0.0),
            angle_c=grp["angle_c"],
            machine_mode=machine_mode,
            tool_controller=tc,
            clearance_z=clear_z,
            safe_z=safe_z,
            pivot_len=pivot_len,
            return_to_zero=(return_to_zero and is_last),
            polar_pattern=polar_pattern,
            polar_count=polar_count,
            polar_span=polar_span,
            base_faces=face_links,
            use_rtcp=use_rtcp,
        )
        if App.GuiUp:
            IndexOCLViewProvider(op_obj.ViewObject)
        if job and hasattr(job, "Operations"):
            job.Operations.addObject(op_obj)
        op_obj.Proxy.execute(op_obj)
        if App.GuiUp and op_obj.ViewObject:
            op_obj.ViewObject.Visibility = True
            if hasattr(op_obj.ViewObject, "PathColor"):
                op_obj.ViewObject.PathColor = (1.0, 0.85, 0.0)
            if hasattr(op_obj.ViewObject, "LineWidth"):
                try:
                    op_obj.ViewObject.LineWidth = 2
                except Exception:
                    pass
        created.append(op_obj)

    doc.recompute()
    if created and App.GuiUp:
        open_index_ocl_dialog(created[0])
    return created


def _wrap_angle_180(deg):
    """Wrap an angle in degrees to (-180, 180]."""
    out = ((float(deg) + 180.0) % 360.0) - 180.0
    if abs(out + 180.0) < 1e-6:
        out = 180.0
    if abs(out) < 1e-6:
        out = 0.0
    return out


def _snap_angle(deg, snap_deg):
    """Snap an angle in degrees to the nearest increment of snap_deg (0 = no snap)."""
    step = float(snap_deg)
    val = float(deg)
    if step <= 1e-6:
        return val
    snapped = round(val / step) * step
    if abs(snapped) < 1e-6:
        snapped = 0.0
    return snapped


def _get_camera_spindle_axis():
    """Return unit world vector pointing from the part toward the active 3D viewport camera."""
    return cam_common.get_camera_spindle_axis(as_vector=True)


def _solve_camera_alignment(
    cam_axis,
    machine_mode="5Axis_AC",
    snap_deg=0.0,
    off_a=0.0,
    off_b=0.0,
    off_c=0.0,
    a_min=-140.0,
    a_max=140.0,
    flip_axis=False,
):
    """Solve snapped + offset rotary angles and exact matching App.Rotation from a camera axis.

    Rebuilds rot directly from the final (a_deg, b_deg, c_deg) so the live Coin3D preview,
    rotated OCL STL, and emitted G0 rotary commands stay locked in exact 0.0000-deg agreement.
    Returns (angle_a, angle_b, angle_c, rot, eff_normal, off_plane_deg, clamped).
    """
    axis = App.Vector(cam_axis) if cam_axis is not None else App.Vector(0.0, 0.0, 1.0)
    if axis.Length < 1e-7:
        axis = App.Vector(0.0, 0.0, 1.0)
    axis.normalize()
    if flip_axis:
        axis = axis * -1.0

    raw_a, raw_b, raw_c, _, off_deg, clamped = _compute_alignment_rotation(
        axis, machine_mode=machine_mode, a_min=a_min, a_max=a_max
    )

    active_ax = kinematics.get_active_axes(machine_mode)
    a_deg = _wrap_angle_180(_snap_angle(raw_a, snap_deg) + float(off_a)) if "A" in active_ax else 0.0
    b_deg = _wrap_angle_180(_snap_angle(raw_b, snap_deg) + float(off_b)) if "B" in active_ax else 0.0
    c_deg = _wrap_angle_180(_snap_angle(raw_c, snap_deg) + float(off_c)) if "C" in active_ax else 0.0

    if kinematics.is_5axis_mode(machine_mode):
        if machine_mode in ("5Axis_AC", "5Axis_AC_HT", "5Axis_AB_Head"):
            if a_deg < float(a_min):
                a_deg = float(a_min); clamped = True
            elif a_deg > float(a_max):
                a_deg = float(a_max); clamped = True
        if machine_mode in ("5Axis_BC", "5Axis_BC_HT", "5Axis_AB_Head"):
            if b_deg < float(a_min):
                b_deg = float(a_min); clamped = True
            elif b_deg > float(a_max):
                b_deg = float(a_max); clamped = True

    rot = _rotation_from_index_angles(a_deg, b_deg, c_deg, machine_mode=machine_mode)
    eff_normal = App.Vector(rot.inverted().multVec(App.Vector(0.0, 0.0, 1.0)))
    if eff_normal.Length > 1e-7:
        eff_normal.normalize()
    else:
        eff_normal = App.Vector(0.0, 0.0, 1.0)

    return a_deg, b_deg, c_deg, rot, eff_normal, off_deg, clamped


def _build_camera_plane_group(
    sel,
    cam_axis,
    machine_mode="5Axis_AC",
    snap_deg=0.0,
    off_a=0.0,
    off_b=0.0,
    off_c=0.0,
    a_min=-140.0,
    a_max=140.0,
    flip_axis=False,
):
    """Collect selected faces into a single indexed plane aligned to the camera axis (OCL-only)."""
    faces = []
    edges = []
    for s in sel:
        for sub_obj in getattr(s, "SubObjects", []):
            stype = getattr(sub_obj, "ShapeType", "")
            if stype == "Edge":
                edges.append(sub_obj)
            elif stype == "Face" or (hasattr(sub_obj, "ParameterRange") and len(sub_obj.ParameterRange) == 4):
                faces.append(sub_obj)

    meta = {
        "has_cylinders": False,
        "has_edges": bool(edges),
        "has_slot_walls": False,
        "edge_error": "",
    }
    if not faces:
        meta["edge_error"] = (
            "Camera View uses 3D Surface (OCL), which requires at least one selected face."
        )
        return [], meta

    a_deg, b_deg, c_deg, rot, eff_normal, off_deg, clamped = _solve_camera_alignment(
        cam_axis,
        machine_mode=machine_mode,
        snap_deg=snap_deg,
        off_a=off_a,
        off_b=off_b,
        off_c=off_c,
        a_min=a_min,
        a_max=a_max,
        flip_axis=flip_axis,
    )
    grp = {
        "normal": eff_normal,
        "faces": faces,
        "edges": [],
        "kinds": {"camera"},
        "angle_a": a_deg,
        "angle_b": b_deg,
        "angle_c": c_deg,
        "rot": rot,
        "off_plane_deg": off_deg,
        "clamped": clamped,
    }
    return [grp], meta


def _selection_center_and_radius(sel):
    """Return (center_vec, radius_mm) of all selected sub-objects for 3D axis overlay placement."""
    bb = App.BoundBox()
    valid = False
    for s in sel:
        for sub_obj in getattr(s, "SubObjects", []):
            try:
                sub_bb = sub_obj.BoundBox
                if sub_bb.isValid():
                    bb.add(sub_bb)
                    valid = True
            except Exception:
                pass
    if not valid:
        return App.Vector(0.0, 0.0, 0.0), 20.0
    center = App.Vector(
        0.5 * (bb.XMin + bb.XMax),
        0.5 * (bb.YMin + bb.YMax),
        0.5 * (bb.ZMin + bb.ZMax),
    )
    diag = max(10.0, float(bb.DiagonalLength))
    return center, max(12.0, min(45.0, diag * 0.45))


class _CameraAxisPreviewOverlay:
    """Temporary Coin3D spindle-axis arrow + workplane ring showing the 3+2 camera alignment."""

    def __init__(self):
        self.sg = None
        self.root = None

    def show(self, center, axis_vec, scale_mm=24.0):
        self.detach()
        if not (App.GuiUp and coin is not None):
            return False
        try:
            view = Gui.ActiveDocument.ActiveView if Gui.ActiveDocument else None
            sg = view.getSceneGraph() if view is not None else None
            if sg is None:
                return False

            ax = App.Vector(axis_vec)
            if ax.Length < 1e-6:
                return False
            ax.normalize()
            ref = App.Vector(1.0, 0.0, 0.0) if abs(ax.x) < 0.9 else App.Vector(0.0, 1.0, 0.0)
            u_vec = ax.cross(ref)
            u_vec.normalize()
            v_vec = ax.cross(u_vec)
            v_vec.normalize()

            c = App.Vector(center)
            shaft_len = max(16.0, float(scale_mm) * 1.4)
            ring_r = max(6.0, float(scale_mm) * 0.45)
            tip = c + (ax * shaft_len)
            head_base = c + (ax * (shaft_len * 0.78))
            head_r = max(1.8, shaft_len * 0.09)

            root = coin.SoSeparator()
            ds = coin.SoDrawStyle()
            ds.lineWidth = 3.0
            root.addChild(ds)

            mat = coin.SoMaterial()
            mat.diffuseColor.setValue(0.10, 0.90, 1.00)
            mat.emissiveColor.setValue(0.10, 0.90, 1.00)
            root.addChild(mat)

            pts = []
            counts = []

            # Main spindle-axis shaft
            pts.extend([(c.x, c.y, c.z), (tip.x, tip.y, tip.z)])
            counts.append(2)

            # 4 arrowhead barbs pointing outward along +Z_workplane (toward spindle)
            for bx, by in ((1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)):
                p_barb = head_base + (u_vec * (bx * head_r)) + (v_vec * (by * head_r))
                pts.extend([(tip.x, tip.y, tip.z), (p_barb.x, p_barb.y, p_barb.z)])
                counts.append(2)

            # Indexed workplane reference ring perpendicular to spindle axis
            n_ring = 32
            for k in range(n_ring + 1):
                ang = (2.0 * math.pi * k) / float(n_ring)
                pr = c + (u_vec * (math.cos(ang) * ring_r)) + (v_vec * (math.sin(ang) * ring_r))
                pts.append((pr.x, pr.y, pr.z))
            counts.append(n_ring + 1)

            coords = coin.SoCoordinate3()
            coords.point.setValues(0, len(pts), pts)
            root.addChild(coords)

            lines = coin.SoLineSet()
            lines.numVertices.setValues(0, len(counts), counts)
            root.addChild(lines)

            sg.addChild(root)
            self.sg = sg
            self.root = root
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


def _group_selected_faces_by_plane(
    sel,
    machine_mode="5Axis_AC",
    tol_deg=1.0,
    a_min=-140.0,
    a_max=140.0,
    op_type="Pocket",
    flip_axis=False,
):
    """Collect selected faces/edges across objects and group them by parallel alignment axis.

    - Planar faces: aligned by face normal.
    - Cylindrical/conical faces: aligned along hole/bore axis (oriented to open end).
    - Opposing parallel walls when op_type == 'Slot': grouped upright along open slot axis.
    - Coplanar edges (e.g. Deburr / Engrave): aligned by fitted edge-loop plane normal.
    """
    cos_tol = math.cos(math.radians(tol_deg))
    groups = []
    meta = {
        "has_cylinders": False,
        "has_edges": False,
        "has_slot_walls": False,
        "edge_error": "",
    }

    def _add_to_groups(world_n, face_obj=None, edge_objs=None, source_kind="planar"):
        for g in groups:
            if g["normal"].dot(world_n) >= cos_tol:
                if face_obj is not None:
                    g["faces"].append(face_obj)
                if edge_objs:
                    g["edges"].extend(edge_objs)
                g["kinds"].add(source_kind)
                return
        angle_a, angle_b, angle_c, rot, off_deg, clamped = _compute_alignment_rotation(
            world_n, machine_mode=machine_mode, a_min=a_min, a_max=a_max
        )
        groups.append(
            {
                "normal": world_n,
                "faces": [face_obj] if face_obj is not None else [],
                "edges": list(edge_objs) if edge_objs else [],
                "kinds": {source_kind},
                "angle_a": angle_a,
                "angle_b": angle_b,
                "angle_c": angle_c,
                "rot": rot,
                "off_plane_deg": off_deg,
                "clamped": clamped,
            }
        )

    for s in sel:
        if not s.SubObjects:
            continue
        global_rot = s.Object.getGlobalPlacement().Rotation
        local_rot = getattr(s.Object, "Placement", App.Placement()).Rotation
        parent_rot = global_rot.multiply(local_rot.inverted())
        parent_shape = getattr(s.Object, "Shape", None)

        obj_planar_faces = []
        obj_edges = []

        for sub_obj in s.SubObjects:
            stype = getattr(sub_obj, "ShapeType", "")
            if stype == "Edge":
                obj_edges.append(sub_obj)
                continue
            if stype != "Face" and not (hasattr(sub_obj, "ParameterRange") and len(sub_obj.ParameterRange) == 4):
                continue

            if _is_cylinder_or_cone_surface(sub_obj):
                world_ax = _detect_cylinder_world_axis(
                    sub_obj, parent_shape, parent_rot, flip_axis=flip_axis
                )
                if world_ax is not None:
                    meta["has_cylinders"] = True
                    _add_to_groups(world_ax, face_obj=sub_obj, source_kind="cylinder")
                continue

            try:
                u_min, u_max, v_min, v_max = sub_obj.ParameterRange
                local_n = App.Vector(sub_obj.normalAt(0.5 * (u_min + u_max), 0.5 * (v_min + v_max)))
                local_n.normalize()
                world_n = App.Vector(parent_rot.multVec(local_n))
                world_n.normalize()
            except Exception:
                continue

            obj_planar_faces.append((sub_obj, local_n, world_n))

        # Smart Slot handling: if 2 opposing parallel walls were selected for Slot, stand the slot upright
        if op_type == "Slot" and len(obj_planar_faces) == 2:
            f0, ln0, wn0 = obj_planar_faces[0]
            f1, _, wn1 = obj_planar_faces[1]
            if wn0.dot(wn1) <= -0.98:
                slot_ax = _infer_slot_open_axis_from_walls(
                    f0, f1, ln0, parent_shape, parent_rot, flip_axis=flip_axis
                )
                if slot_ax is not None:
                    meta["has_slot_walls"] = True
                    _add_to_groups(slot_ax, face_obj=f0, source_kind="slot_walls")
                    _add_to_groups(slot_ax, face_obj=f1, source_kind="slot_walls")
                    obj_planar_faces = []

        for f_obj, _, wn in obj_planar_faces:
            _add_to_groups(wn, face_obj=f_obj, source_kind="planar")

        if obj_edges:
            meta["has_edges"] = True
            # If user also selected a planar face on this object, attach edges to that plane
            if obj_planar_faces:
                _add_to_groups(obj_planar_faces[0][2], edge_objs=obj_edges, source_kind="edge_loop")
            else:
                edge_n, err_msg = _fit_plane_from_edges(
                    obj_edges, parent_shape, parent_rot, flip_axis=flip_axis
                )
                if edge_n is not None:
                    _add_to_groups(edge_n, edge_objs=obj_edges, source_kind="edge_loop")
                elif err_msg:
                    meta["edge_error"] = err_msg

    return groups, meta


def _format_angle_id(grp, machine_mode):
    return kinematics.format_angle_id(
        grp.get("angle_a", 0.0), grp.get("angle_b", 0.0), grp.get("angle_c", 0.0), machine_mode=machine_mode
    )


def _format_angle_readable(grp, machine_mode):
    return kinematics.format_angle_readable(
        grp.get("angle_a", 0.0), grp.get("angle_b", 0.0), grp.get("angle_c", 0.0), machine_mode=machine_mode
    )


def _get_or_create_group(doc, name, label):
    group = doc.getObject(name)
    if not group:
        group = doc.addObject("App::DocumentObjectGroup", name)
        group.Label = label
    return group


class MultiPositionalQueue(QtCore.QObject):
    """Runs 3+2 indexed operations sequentially across multiple detected face planes.

    Each plane gets its own rotated TempGeo, Base op, and INDEX_<Op>_A..._C... wrapper
    with a guaranteed stock-swing safe Z retract before and after rotary indexing.
    """

    def __init__(
        self,
        doc,
        job,
        geo_group,
        groups,
        op_type,
        op_cmd,
        machine_mode="5Axis_AC",
        prev_wb=None,
        pivot_len=0.0,
        return_to_zero=True,
        polar_pattern=False,
        polar_count=6,
        polar_span=360.0,
        use_rtcp=False,
    ):
        super().__init__()
        self.doc = doc
        self.job = job
        self.geo_group = geo_group
        self.groups = groups
        self.op_type = op_type
        self.op_cmd = op_cmd
        self.machine_mode = str(machine_mode)
        self.prev_wb = prev_wb
        self.pivot_len = float(pivot_len)
        self.return_to_zero = bool(return_to_zero)
        self.polar_pattern = bool(polar_pattern)
        self.polar_count = max(2, int(polar_count))
        self.polar_span = float(polar_span)
        self.use_rtcp = bool(use_rtcp)

        self.current_idx = 0
        self.created_ops = []
        self.shared_params = {}
        self.stock_corners = cam_common.get_stock_corners(job)
        self.stock_swing_z = cam_common.compute_stock_swing_clearance(
            self.stock_corners, pivot_len=self.pivot_len, margin=5.0, min_clearance=50.0
        )

        # Active step state
        self.active_group = None
        self.active_temp = None
        self.active_z_max = 0.0
        self.active_start_z = 0.0
        self.active_final_z = 0.0
        self.existing_objs = set()
        self.pre_adjusted = False
        self._preview_handle = None

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._check_status)

    def start(self):
        if not self.groups:
            self._finish_all()
            return
        if self.prev_wb != "CAMWorkbench":
            Gui.activateWorkbench("CAMWorkbench")
        self._launch_next_group()

    def _get_unique_label(self, base_suggestion):
        existing_labels = {o.Label for o in self.doc.Objects}
        if base_suggestion not in existing_labels:
            return base_suggestion
        counter = 1
        while f"{base_suggestion}_{counter:02d}" in existing_labels:
            counter += 1
        return f"{base_suggestion}_{counter:02d}"

    def _launch_next_group(self):
        if self.current_idx >= len(self.groups):
            self._finish_all()
            return

        grp = self.groups[self.current_idx]
        self.active_group = grp
        self.pre_adjusted = False

        rot_mat = _build_pivot_transform_matrix(grp["rot"], pivot_len=self.pivot_len)
        baked_faces = []
        for face in grp.get("faces", []):
            fcp = face.copy()
            fcp.transformShape(rot_mat)
            baked_faces.append(fcp)

        baked_edges = []
        for edge in grp.get("edges", []):
            ecp = edge.copy()
            ecp.transformShape(rot_mat)
            baked_edges.append(ecp)

        baked_all = baked_faces + baked_edges
        compound = Part.makeCompound(baked_all)
        self.active_z_max = compound.BoundBox.ZMax
        self.active_final_z = compound.BoundBox.ZMin
        rot_stock_zmax = cam_common.compute_tilted_stock_zmax(
            self.stock_corners, grp["angle_a"], grp.get("angle_b", 0.0), grp["angle_c"],
            pivot_len=self.pivot_len, machine_mode=self.machine_mode,
        )
        if self.op_type == "Deburr":
            self.active_start_z = self.active_z_max
        elif rot_stock_zmax is not None:
            self.active_start_z = max(self.active_z_max, rot_stock_zmax)
        else:
            self.active_start_z = self.active_z_max

        angle_id = _format_angle_id(grp, self.machine_mode)
        temp_label = self._get_unique_label(f"TempGeo_{angle_id}")

        temp = self.doc.addObject("Part::Feature", temp_label.replace(" ", "_"))
        temp.Label = temp_label
        temp.Shape = compound
        if App.GuiUp and temp.ViewObject:
            temp.ViewObject.Visibility = False
        self.geo_group.addObject(temp)
        self.active_temp = temp

        self.existing_objs = {obj.Name for obj in self.doc.Objects}

        sel_subnames = []
        if baked_edges and not baked_faces:
            sel_subnames = [f"Edge{i + 1}" for i in range(len(baked_edges))]
        elif baked_faces and not baked_edges:
            sel_subnames = [f"Face{i + 1}" for i in range(len(baked_faces))]
        else:
            # Mixed reference face + edges: pass the explicit edges (e.g. Deburr/Engrave)
            # Edges of faces come first in compound.Edges; explicit edges are the last len(baked_edges)
            total_e = len(compound.Edges)
            start_e = max(0, total_e - len(baked_edges))
            sel_subnames = [f"Edge{i + 1}" for i in range(start_e, total_e)]

        total = len(self.groups)
        step_num = self.current_idx + 1
        App.Console.PrintMessage(
            f"[My5AxisCAM] Indexed Plane {step_num}/{total} ({self.machine_mode}): "
            f"{_format_angle_readable(grp, self.machine_mode)} "
            f"({len(baked_faces)} face(s), {len(baked_edges)} edge(s), "
            f"StartZ={self.active_start_z:.1f} mm, FinalZ={self.active_final_z:.1f} mm).\n"
        )

        Gui.Selection.clearSelection()
        Gui.Selection.addSelection(temp, sel_subnames)
        Gui.runCommand(self.op_cmd)
        self.timer.start(300)

    def _find_new_op(self):
        for obj in reversed(self.doc.Objects):
            if obj.Name not in self.existing_objs and hasattr(obj, "Path"):
                if "INDEX" not in obj.Name and "Temp" not in obj.Name:
                    return obj
        return None

    def _check_status(self):
        if Gui.Control.activeDialog():
            if not self.pre_adjusted:
                new_op = self._find_new_op()
                if new_op is not None:
                    self.pre_adjusted = True
                    if self.shared_params:
                        _apply_shared_params(new_op, self.shared_params)
                    if _apply_rotated_depths_and_heights(
                        new_op, self.active_start_z, self.active_final_z, self.job
                    ):
                        _sync_taskpanel_depth_height_widgets(new_op)
                    if self.active_group is not None:
                        self._preview_handle = _attach_visual_preview_transform(
                            new_op, self.active_group["rot"], pivot_len=self.pivot_len
                        )
            return

        self.timer.stop()
        _detach_visual_preview_transform(self._preview_handle)
        self._preview_handle = None
        if not self.doc:
            self._finish_all()
            return

        new_op = self._find_new_op()
        if new_op:
            self._finalize_current(new_op)
            self.current_idx += 1
            if self.current_idx < len(self.groups):
                # Schedule next orientation dialog cleanly on the next event loop tick
                QtCore.QTimer.singleShot(150, self._launch_next_group)
            else:
                self._finish_all()
        else:
            # User canceled this plane — remove its TempGeo and stop the queue cleanly
            if self.active_temp and self.doc.getObject(self.active_temp.Name):
                self.doc.removeObject(self.active_temp.Name)
                self.doc.recompute()
            App.Console.PrintMessage(
                f"[My5AxisCAM] 3+2 Plane {self.current_idx + 1}/{len(self.groups)} canceled; "
                f"stopped queue ({len(self.created_ops)} indexed op(s) created).\n"
            )
            self._finish_all()

    def _finalize_current(self, new_op):
        grp = self.active_group
        out_a = grp["angle_a"]
        out_b = grp.get("angle_b", 0.0)
        out_c = ((grp["angle_c"] + 180.0) % 360.0) - 180.0
        if abs(out_c + 180.0) < 1e-6:
            out_c = 180.0

        angle_str = _format_angle_id(grp, self.machine_mode)
        unique_base_label = self._get_unique_label(f"BASE_{self.op_type}_{angle_str}")
        unique_final_label = self._get_unique_label(f"INDEX_{self.op_type}_{angle_str}")
        new_op.Label = unique_base_label

        # Ensure ToolController is assigned
        tc = getattr(new_op, "ToolController", None)
        if tc is None and self.job and hasattr(self.job, "Tools") and self.job.Tools.Group:
            tc = self.job.Tools.Group[0]
            if hasattr(new_op, "ToolController"):
                new_op.ToolController = tc

        # Capture cutting params from the first completed plane to carry into planes 2..N
        if not self.shared_params:
            self.shared_params = _capture_shared_params(new_op)

        _ensure_safe_heights(new_op, self.active_start_z, self.job)

        base_clear = _get_qty_value(getattr(new_op, "ClearanceHeight", None), 50.0)
        clearance_z = max(50.0, base_clear, self.stock_swing_z)

        final_op = self.doc.addObject("Path::FeaturePython", unique_final_label.replace(" ", "_"))
        final_op.Label = unique_final_label
        is_last_plane = (self.current_idx == len(self.groups) - 1)
        IndexOpProxy(
            final_op,
            angle_a=out_a,
            angle_b=out_b,
            angle_c=out_c,
            machine_mode=self.machine_mode,
            base_op=new_op,
            tool_controller=tc,
            clearance_z=clearance_z,
            pivot_len=self.pivot_len,
            return_to_zero=(self.return_to_zero and is_last_plane),
            polar_pattern=self.polar_pattern,
            polar_count=self.polar_count,
            polar_span=self.polar_span,
            use_rtcp=self.use_rtcp,
        )

        if App.GuiUp:
            IndexOpViewProvider(final_op.ViewObject)

        if self.job and hasattr(self.job, "Operations"):
            ops_group = list(self.job.Operations.Group)
            if new_op in ops_group:
                idx = ops_group.index(new_op)
                ops_group[idx] = final_op
                self.job.Operations.Group = ops_group
            else:
                self.job.Operations.addObject(final_op)

        self.doc.recompute()

        if App.GuiUp:
            if new_op.ViewObject:
                new_op.ViewObject.Visibility = False
            if final_op.ViewObject:
                final_op.ViewObject.Visibility = True
                if hasattr(final_op.ViewObject, "PathColor"):
                    final_op.ViewObject.PathColor = (1.0, 1.0, 0.0)
                if hasattr(final_op.ViewObject, "LineWidth"):
                    try:
                        final_op.ViewObject.LineWidth = 2
                    except Exception:
                        pass

        self.created_ops.append(final_op)
        App.Console.PrintMessage(
            f"[My5AxisCAM] Created 3+2 indexed op ({len(self.created_ops)}/{len(self.groups)}): "
            f"{unique_final_label} (Safe retract Z={clearance_z:.1f} mm)\n"
        )

    def _finish_all(self):
        _detach_visual_preview_transform(self._preview_handle)
        self._preview_handle = None
        # Ensure the final created op returns rotary axes to 0 deg even if the user canceled mid-queue
        if self.return_to_zero and self.created_ops:
            last_op = self.created_ops[-1]
            if hasattr(last_op, "ReturnRotaryToZero") and not bool(last_op.ReturnRotaryToZero):
                last_op.ReturnRotaryToZero = True
                try:
                    last_op.Proxy.execute(last_op)
                    if self.doc:
                        self.doc.recompute()
                except Exception:
                    pass
        if len(self.created_ops) > 1:
            App.Console.PrintMessage(
                f"[My5AxisCAM] Completed multi-plane 3+2 sequence: {len(self.created_ops)} indexed ops "
                f"with safe Z={self.stock_swing_z:.1f} mm retracts between planes.\n"
            )
        if self.prev_wb and self.prev_wb != "CAMWorkbench":
            try:
                wb = Gui.activeWorkbench()
                if wb is None or wb.name() != self.prev_wb:
                    Gui.activateWorkbench(self.prev_wb)
            except Exception:
                pass
        self.deleteLater()


_active_queue = None
_active_assistant_dlg = None
_last_machine_mode = "5Axis_AC"
_last_a_min = -140.0
_last_a_max = 140.0
_last_pivot_length = 0.0
_last_return_to_zero = True
_last_camera_snap = 5.0
_last_use_rtcp = False


def _classify_selection_geometry(sel):
    """Classify selected sub-objects into (has_planar, has_cyl, has_freeform, has_edges)."""
    has_planar = False
    has_cyl = False
    has_freeform = False
    has_edges = False
    plane_cls = getattr(Part, "Plane", None)

    for s in sel:
        for sub_obj in getattr(s, "SubObjects", []):
            stype = getattr(sub_obj, "ShapeType", "")
            if stype == "Edge":
                has_edges = True
            elif stype == "Face" or (
                hasattr(sub_obj, "ParameterRange") and len(sub_obj.ParameterRange) == 4
            ):
                if _is_cylinder_or_cone_surface(sub_obj):
                    has_cyl = True
                else:
                    surf = getattr(sub_obj, "Surface", None)
                    is_plane = (plane_cls is not None and isinstance(surf, plane_cls)) or (
                        type(surf).__name__ == "Plane"
                    )
                    if is_plane:
                        has_planar = True
                    else:
                        has_freeform = True
    return has_planar, has_cyl, has_freeform, has_edges


def _detect_selection_alignment_default(sel):
    """Default to 'camera' only when selection consists purely of freeform/non-planar faces."""
    has_planar, has_cyl, has_freeform, has_edges = _classify_selection_geometry(sel)
    if has_freeform and not has_planar and not has_cyl and not has_edges:
        return "camera"
    return "auto"


class _PositionalAssistantDialog(QtWidgets.QDialog):
    _ALIGN_SOURCES = [
        ("auto", "Auto (From Selected Faces / Edges)"),
        ("camera", "Camera View (3D Surface OCL Only)"),
    ]
    _CAMERA_ALLOWED_OPS = ("3D Surface (OCL)",)
    _SNAP_OPTIONS = [
        (0.0, "Off (Exact Camera Angle)"),
        (1.0, "1 deg"),
        (2.5, "2.5 deg"),
        (5.0, "5 deg"),
        (15.0, "15 deg"),
    ]

    def __init__(
        self,
        sel,
        ops_dict,
        default_mode="5Axis_AC",
        default_a_min=-140.0,
        default_a_max=140.0,
        default_pivot_len=0.0,
        default_return_to_zero=True,
        default_align_source="auto",
        default_camera_snap=5.0,
        default_use_rtcp=False,
    ):
        super().__init__(Gui.getMainWindow())
        self.sel = sel
        self.ops_dict = ops_dict
        self.groups = []
        self._last_auto_op = None
        self.captured_cam_axis = _get_camera_spindle_axis()
        self._sel_center, self._sel_radius = _selection_center_and_radius(sel)
        self._axis_overlay = _CameraAxisPreviewOverlay()
        self.setWindowTitle("My 5-Axis CAM — Indexed Milling Assistant (3+2 / 3+1)")
        self.setMinimumWidth(450)

        layout = QtWidgets.QVBoxLayout(self)

        self.form = QtWidgets.QFormLayout()
        self.mode_cb = QtWidgets.QComboBox()
        for val, label in kinematics.MACHINE_MODES:
            self.mode_cb.addItem(label, val)
        idx_m = self.mode_cb.findData(default_mode)
        self.mode_cb.setCurrentIndex(idx_m if idx_m >= 0 else 0)
        self.mode_cb.setToolTip(
            "Choose 5-Axis (A+C) or 4-Axis (A around X or B around Y).\n"
            "4-Axis modes omit unused rotary letters from G-code."
        )
        self.form.addRow("Machine Mode:", self.mode_cb)

        self.align_cb = QtWidgets.QComboBox()
        for val, label in self._ALIGN_SOURCES:
            self.align_cb.addItem(label, val)
        idx_al = self.align_cb.findData(default_align_source)
        self.align_cb.setCurrentIndex(idx_al if idx_al >= 0 else 0)
        self.align_cb.setToolTip(
            "Auto: aligns each selected planar face, bore, slot, or edge loop for 2.5D/3D ops.\n"
            "Camera View: orbit the 3D viewport to aim the spindle for 3D Surface (OCL) on "
            "curved/freeform faces."
        )
        self.form.addRow("Alignment Source:", self.align_cb)

        self.cam_row_widget = QtWidgets.QWidget()
        cam_row = QtWidgets.QHBoxLayout(self.cam_row_widget)
        cam_row.setContentsMargins(0, 0, 0, 0)
        self.capture_cam_btn = QtWidgets.QPushButton("Capture Current View")
        self.capture_cam_btn.setToolTip(
            "Orbit the 3D viewport freely while this dialog is open, then click to capture the new spindle angle."
        )
        self.cam_snap_cb = QtWidgets.QComboBox()
        for s_val, s_lbl in self._SNAP_OPTIONS:
            self.cam_snap_cb.addItem(s_lbl, s_val)
        idx_sn = self.cam_snap_cb.findData(float(default_camera_snap))
        self.cam_snap_cb.setCurrentIndex(idx_sn if idx_sn >= 0 else 3)
        self.cam_snap_cb.setToolTip("Snap captured rotary angles to clean increments.")
        cam_row.addWidget(self.capture_cam_btn, 1)
        cam_row.addWidget(QtWidgets.QLabel("Snap:"))
        cam_row.addWidget(self.cam_snap_cb)
        self.form.addRow("Camera Capture:", self.cam_row_widget)

        self.cam_off_widget = QtWidgets.QWidget()
        off_row = QtWidgets.QHBoxLayout(self.cam_off_widget)
        off_row.setContentsMargins(0, 0, 0, 0)
        self.off_a_lbl = QtWidgets.QLabel("dA:")
        self.off_a_spin = QtWidgets.QDoubleSpinBox()
        self.off_a_spin.setRange(-180.0, 180.0)
        self.off_a_spin.setDecimals(1)
        self.off_a_spin.setSingleStep(1.0)
        self.off_a_spin.setSuffix(" deg")
        self.off_a_spin.setValue(0.0)
        self.off_b_lbl = QtWidgets.QLabel("dB:")
        self.off_b_spin = QtWidgets.QDoubleSpinBox()
        self.off_b_spin.setRange(-180.0, 180.0)
        self.off_b_spin.setDecimals(1)
        self.off_b_spin.setSingleStep(1.0)
        self.off_b_spin.setSuffix(" deg")
        self.off_b_spin.setValue(0.0)
        self.off_c_lbl = QtWidgets.QLabel("dC:")
        self.off_c_spin = QtWidgets.QDoubleSpinBox()
        self.off_c_spin.setRange(-180.0, 180.0)
        self.off_c_spin.setDecimals(1)
        self.off_c_spin.setSingleStep(1.0)
        self.off_c_spin.setSuffix(" deg")
        self.off_c_spin.setValue(0.0)
        self.reset_off_btn = QtWidgets.QPushButton("0")
        self.reset_off_btn.setMaximumWidth(28)
        self.reset_off_btn.setToolTip("Reset fine angle offsets to 0 deg.")
        for w in (
            self.off_a_lbl, self.off_a_spin,
            self.off_b_lbl, self.off_b_spin,
            self.off_c_lbl, self.off_c_spin,
            self.reset_off_btn,
        ):
            off_row.addWidget(w)
        self.form.addRow("Fine Angle Offset:", self.cam_off_widget)

        self.op_cb = QtWidgets.QComboBox()
        self.form.addRow("Operation:", self.op_cb)

        self.a_min_spin = QtWidgets.QDoubleSpinBox()
        self.a_min_spin.setRange(-180.0, 0.0)
        self.a_min_spin.setDecimals(1)
        self.a_min_spin.setSuffix(" deg")
        self.a_min_spin.setValue(float(default_a_min))
        self.a_min_spin.setToolTip("Minimum A-axis tilt travel limit in 5-Axis mode.")
        self.form.addRow("A-Axis Min Limit:", self.a_min_spin)

        self.a_max_spin = QtWidgets.QDoubleSpinBox()
        self.a_max_spin.setRange(0.0, 180.0)
        self.a_max_spin.setDecimals(1)
        self.a_max_spin.setSuffix(" deg")
        self.a_max_spin.setValue(float(default_a_max))
        self.a_max_spin.setToolTip("Maximum A-axis tilt travel limit in 5-Axis mode.")
        self.form.addRow("A-Axis Max Limit:", self.a_max_spin)

        self.pivot_spin = QtWidgets.QDoubleSpinBox()
        self.pivot_spin.setRange(-2000.0, 2000.0)
        self.pivot_spin.setDecimals(3)
        self.pivot_spin.setSuffix(" mm")
        self.pivot_spin.setValue(float(default_pivot_len))
        self.pivot_spin.setToolTip(
            "Tool-tip to rotary pivot length (mm; 0 if Part origin sits on the rotary intersection)."
        )
        self.form.addRow("Pivot Length:", self.pivot_spin)

        self.flip_axis_cb = QtWidgets.QCheckBox("Flip Approach Axis (180 deg)")
        self.flip_axis_cb.setChecked(False)
        self.flip_axis_cb.setToolTip(
            "Approach through-holes, slots, edge loops, or camera view from the opposite side."
        )
        self.form.addRow("", self.flip_axis_cb)

        self.rtcp_cb = QtWidgets.QCheckBox("Use RTCP / TCP Mode (G43.4 — Part-Space XYZ)")
        self.rtcp_cb.setChecked(bool(default_use_rtcp))
        self.rtcp_cb.setToolTip(
            "Emit part-space X/Y/Z with G43.4/G49 for controllers with RTCP/TCPC."
        )
        self.form.addRow("", self.rtcp_cb)

        self.ret_zero_cb = QtWidgets.QCheckBox("Return Rotary Axes to 0 deg After Sequence")
        self.ret_zero_cb.setChecked(bool(default_return_to_zero))
        self.ret_zero_cb.setToolTip(
            "Returns rotary axes to 0 deg at Clearance Height once the final plane finishes "
            "(intermediate planes index directly to the next plane)."
        )
        self.form.addRow("", self.ret_zero_cb)

        self.polar_cb = QtWidgets.QCheckBox("Polar Pattern (Around Rotary Axis)")
        self.polar_cb.setChecked(False)
        self.polar_cb.setToolTip(
            "Repeat each indexed operation around the machine's rotary axis (C in 5-axis, A/B in 4-axis)."
        )
        self.form.addRow("", self.polar_cb)

        self.polar_count_spin = QtWidgets.QSpinBox()
        self.polar_count_spin.setRange(2, 360)
        self.polar_count_spin.setValue(6)
        self.form.addRow("Pattern Copies:", self.polar_count_spin)

        self.polar_span_spin = QtWidgets.QDoubleSpinBox()
        self.polar_span_spin.setRange(-3600.0, 3600.0)
        self.polar_span_spin.setDecimals(1)
        self.polar_span_spin.setSuffix(" deg")
        self.polar_span_spin.setValue(360.0)
        self.form.addRow("Total Span:", self.polar_span_spin)

        self.polar_info_lbl = QtWidgets.QLabel("")
        self.polar_info_lbl.setStyleSheet("QLabel { color: #38bdf8; font-size: 11px; }")
        self.form.addRow("", self.polar_info_lbl)

        layout.addLayout(self.form)

        self.preview_lbl = QtWidgets.QLabel("")
        self.preview_lbl.setWordWrap(True)
        self.preview_lbl.setStyleSheet(
            "QLabel { background: #0f172a; color: #e2e8f0; padding: 8px; border-radius: 4px; }"
        )
        layout.addWidget(self.preview_lbl)

        self.warn_lbl = QtWidgets.QLabel("")
        self.warn_lbl.setWordWrap(True)
        self.warn_lbl.setStyleSheet(
            "QLabel { background: #451a03; color: #fde68a; border: 1px solid #f59e0b; "
            "padding: 7px; border-radius: 4px; }"
        )
        self.warn_lbl.setVisible(False)
        layout.addWidget(self.warn_lbl)

        btns = QtWidgets.QDialogButtonBox(
            QtWidgets.QDialogButtonBox.Ok | QtWidgets.QDialogButtonBox.Cancel
        )
        self.ok_btn = btns.button(QtWidgets.QDialogButtonBox.Ok)
        btns.accepted.connect(self.accept)
        btns.rejected.connect(self.reject)
        layout.addWidget(btns)

        self.mode_cb.currentIndexChanged.connect(self._refresh_preview)
        self.align_cb.currentIndexChanged.connect(self._on_align_source_changed)
        self.capture_cam_btn.clicked.connect(self._capture_current_view)
        self.cam_snap_cb.currentIndexChanged.connect(self._refresh_preview)
        self.off_a_spin.valueChanged.connect(self._refresh_preview)
        self.off_b_spin.valueChanged.connect(self._refresh_preview)
        self.off_c_spin.valueChanged.connect(self._refresh_preview)
        self.reset_off_btn.clicked.connect(self._reset_camera_offsets)
        self.op_cb.currentIndexChanged.connect(self._on_op_changed)
        self.a_min_spin.valueChanged.connect(self._refresh_preview)
        self.a_max_spin.valueChanged.connect(self._refresh_preview)
        self.flip_axis_cb.toggled.connect(self._refresh_preview)
        self.polar_cb.toggled.connect(self._refresh_preview)
        self.polar_count_spin.valueChanged.connect(self._refresh_preview)
        self.polar_span_spin.valueChanged.connect(self._refresh_preview)
        self._sync_op_choices()
        self._refresh_preview()

    def _sync_op_choices(self):
        align_src = self.align_cb.currentData() or "auto"
        is_cam = (align_src == "camera")
        allowed = (
            [k for k in self.ops_dict.keys() if k in self._CAMERA_ALLOWED_OPS]
            if is_cam
            else list(self.ops_dict.keys())
        )

        self.op_cb.blockSignals(True)
        self.op_cb.clear()
        self.op_cb.addItems(allowed)
        if is_cam:
            self.op_cb.setCurrentIndex(0)
            self.op_cb.setToolTip(
                "Camera View alignment is restricted to 3D Surface (OCL) for curved/freeform faces."
            )
        else:
            idx = self.op_cb.findText(self._last_auto_op) if self._last_auto_op else -1
            if idx >= 0:
                self.op_cb.setCurrentIndex(idx)
            else:
                self._auto_select_best_default_op()
                self._last_auto_op = self.op_cb.currentText()
            self.op_cb.setToolTip("Select the 2.5D or 3D operation to run on each indexed plane.")
        self.op_cb.setEnabled(len(allowed) > 1)
        self.op_cb.blockSignals(False)

    def _on_op_changed(self):
        if (self.align_cb.currentData() or "auto") == "auto":
            txt = self.op_cb.currentText()
            if txt:
                self._last_auto_op = txt
        self._refresh_preview()

    def _on_align_source_changed(self):
        if (self.align_cb.currentData() or "auto") == "camera":
            self.captured_cam_axis = _get_camera_spindle_axis()
        self._sync_op_choices()
        self._refresh_preview()

    def _capture_current_view(self):
        self.captured_cam_axis = _get_camera_spindle_axis()
        self._refresh_preview()

    def _reset_camera_offsets(self):
        for sp in (self.off_a_spin, self.off_b_spin, self.off_c_spin):
            sp.blockSignals(True)
            sp.setValue(0.0)
            sp.blockSignals(False)
        self._refresh_preview()

    def _auto_select_best_default_op(self):
        """Auto-suggest 3D Surface (OCL) for freeform faces, Helix for bores, or Deburr for edges."""
        has_planar, has_cyl, has_freeform, has_edges = _classify_selection_geometry(self.sel)
        if has_freeform and not has_planar and not has_cyl and not has_edges:
            idx = self.op_cb.findText("3D Surface (OCL)")
            if idx >= 0:
                self.op_cb.setCurrentIndex(idx)
        elif has_cyl and not has_planar and not has_freeform and not has_edges:
            idx = self.op_cb.findText("Helix")
            if idx >= 0:
                self.op_cb.setCurrentIndex(idx)
        elif has_edges and not has_planar and not has_freeform and not has_cyl:
            idx = self.op_cb.findText("Deburr")
            if idx >= 0:
                self.op_cb.setCurrentIndex(idx)

    def _refresh_preview(self):
        mode = self.mode_cb.currentData() or "5Axis_AC"
        align_src = self.align_cb.currentData() or "auto"
        is_cam = (align_src == "camera")
        op_type = self.op_cb.currentText()
        is_5ax = kinematics.is_5axis_mode(mode)
        active_ax = kinematics.get_active_axes(mode)

        ui_helpers.set_form_row_visible(self.form, self.cam_row_widget, is_cam)
        ui_helpers.set_form_row_visible(self.form, self.cam_off_widget, is_cam)
        self.off_a_lbl.setVisible("A" in active_ax)
        self.off_a_spin.setVisible("A" in active_ax)
        self.off_b_lbl.setVisible("B" in active_ax)
        self.off_b_spin.setVisible("B" in active_ax)
        self.off_c_lbl.setVisible("C" in active_ax)
        self.off_c_spin.setVisible("C" in active_ax)
        ui_helpers.set_form_row_visible(self.form, self.a_min_spin, is_5ax)
        ui_helpers.set_form_row_visible(self.form, self.a_max_spin, is_5ax)

        a_min = float(self.a_min_spin.value())
        a_max = float(self.a_max_spin.value())

        if is_cam:
            snap_deg = float(self.cam_snap_cb.currentData() or 0.0)
            self.groups, meta = _build_camera_plane_group(
                self.sel,
                self.captured_cam_axis,
                machine_mode=mode,
                snap_deg=snap_deg,
                off_a=float(self.off_a_spin.value()),
                off_b=float(self.off_b_spin.value()),
                off_c=float(self.off_c_spin.value()),
                a_min=a_min,
                a_max=a_max,
                flip_axis=self.flip_axis_cb.isChecked(),
            )
            show_flip = True
        else:
            self.groups, meta = _group_selected_faces_by_plane(
                self.sel,
                machine_mode=mode,
                tol_deg=1.0,
                a_min=a_min,
                a_max=a_max,
                op_type=op_type,
                flip_axis=self.flip_axis_cb.isChecked(),
            )
            show_flip = bool(meta["has_cylinders"] or meta["has_edges"] or meta["has_slot_walls"])

        ui_helpers.set_form_row_visible(self.form, self.flip_axis_cb, show_flip)
        p_on = self.polar_cb.isChecked()
        ui_helpers.set_form_row_visible(self.form, self.polar_count_spin, p_on)
        ui_helpers.set_form_row_visible(self.form, self.polar_span_spin, p_on)
        ui_helpers.set_form_row_visible(self.form, self.polar_info_lbl, p_on)
        if p_on:
            self.polar_info_lbl.setText(
                kinematics.format_polar_pattern_summary(
                    self.polar_count_spin.value(), self.polar_span_spin.value(), machine_mode=mode
                )
            )

        if is_cam and self.groups:
            self._axis_overlay.show(self._sel_center, self.groups[0]["normal"], scale_mm=self._sel_radius)
        else:
            self._axis_overlay.detach()

        if self.ok_btn is not None:
            self.ok_btn.setEnabled(bool(self.groups))

        if not self.groups:
            err = meta.get("edge_error") or "No valid faces or coplanar edges found in selection."
            self.preview_lbl.setText(err)
            self.warn_lbl.setVisible(False)
            self.adjustSize()
            return

        def _describe_group(g):
            parts = []
            nf = len(g.get("faces", []))
            ne = len(g.get("edges", []))
            kinds = g.get("kinds", set())
            if nf:
                if kinds == {"cylinder"}:
                    parts.append(f"{nf} cylindrical bore(s)")
                elif kinds == {"slot_walls"}:
                    parts.append(f"{nf} slot walls (upright)")
                else:
                    parts.append(f"{nf} face(s)")
            if ne:
                parts.append(f"{ne} edge(s)")
            return ", ".join(parts)

        if is_cam:
            g = self.groups[0]
            snap_deg = float(self.cam_snap_cb.currentData() or 0.0)
            snap_txt = f"snapped to {snap_deg:g} deg" if snap_deg > 1e-6 else "exact"
            txt = (
                f"<b>Camera View — 3D Surface (OCL) ({snap_txt}):</b> "
                f"<b>{_format_angle_readable(g, mode)}</b> ({_describe_group(g)}).<br>"
                f"<i>Cyan 3D arrow shows the spindle approach axis. Orbit the viewport and click "
                f"<b>Capture Current View</b> to update.</i>"
            )
        elif len(self.groups) == 1:
            g = self.groups[0]
            txt = (
                f"Selection will be aligned at <b>{_format_angle_readable(g, mode)}</b> "
                f"({_describe_group(g)}) with a safe Z retract before and after indexing."
            )
        else:
            lines = [f"<b>Detected {len(self.groups)} distinct angled planes</b> (safe Z retract between each):"]
            for i, g in enumerate(self.groups, start=1):
                lines.append(f"&nbsp;&nbsp;{i}. {_format_angle_readable(g, mode)} ({_describe_group(g)})")
            lines.append("<i>Settings from Plane 1 carry over automatically to Planes 2..N.</i>")
            txt = "<br>".join(lines)
        self.preview_lbl.setText(txt)

        max_off = max((g.get("off_plane_deg", 0.0) for g in self.groups), default=0.0)
        any_clamped = any(g.get("clamped", False) for g in self.groups)
        if meta.get("edge_error"):
            self.warn_lbl.setText(f"<b>Edge Alignment Warning:</b> {meta['edge_error']}")
            self.warn_lbl.setVisible(True)
        elif op_type == "3D Surface (OCL)" and _import_ocl() is None:
            self.warn_lbl.setText(
                "<b>OpenCamLib Not Found:</b> <code>ocl</code> is not installed in this FreeCAD build; "
                "3D Surface (OCL) will generate an empty path until OCL is available."
            )
            self.warn_lbl.setVisible(True)
        elif (not is_5ax) and max_off > 1.5:
            rot_name = "Y (B-axis)" if mode == "4Axis_B_Y" else "X (A-axis)"
            src_lbl = "camera view" if is_cam else "at least one face"
            self.warn_lbl.setText(
                f"<b>4-Axis Alignment Warning:</b> {src_lbl.capitalize()} is tilted <b>{max_off:.1f} deg</b> "
                f"off the {rot_name} rotary plane and cannot be aligned completely without a 5th axis."
            )
            self.warn_lbl.setVisible(True)
        elif is_5ax and any_clamped:
            self.warn_lbl.setText(
                f"<b>A-Axis Limit Warning:</b> Alignment exceeds the configured A-axis limit "
                f"<b>[{a_min:.1f}, {a_max:.1f}] deg</b> and was clamped."
            )
            self.warn_lbl.setVisible(True)
        else:
            self.warn_lbl.setVisible(False)
        self.adjustSize()

    def _cleanup_overlay(self):
        self._axis_overlay.detach()

    def accept(self):
        self._cleanup_overlay()
        super().accept()

    def reject(self):
        self._cleanup_overlay()
        super().reject()

    def closeEvent(self, event):
        self._cleanup_overlay()
        super().closeEvent(event)


def run_normal_positional(sel, job):
    """Auto-group selected faces by plane orientation (or Camera View for OCL) and run 3+2 / 3+1 indexed ops."""
    global _active_queue, _active_assistant_dlg
    global _last_machine_mode, _last_a_min, _last_a_max, _last_pivot_length, _last_return_to_zero
    global _last_camera_snap
    doc = App.ActiveDocument
    if not sel or not any(s.SubObjects for s in sel):
        App.Console.PrintError("[My5AxisCAM] Please select one or more faces for indexed positional machining.\n")
        return

    prev_wb = None
    try:
        wb = Gui.activeWorkbench()
        if wb is not None:
            prev_wb = wb.name()
    except Exception:
        pass

    geo_group = _get_or_create_group(doc, "Geometry_Storage", "1. Geometry Storage (Hidden)")

    ops = {
        "Pocket": "CAM_Pocket_Shape",
        "3D Pocket": "CAM_Pocket3D",
        "3D Surface (OCL)": "__INDEXED_OCL__",
        "Profile": "CAM_Profile",
        "MillFace": "CAM_MillFace",
        "Adaptive": "CAM_Adaptive",
        "Helix": "CAM_Helix",
        "Slot": "CAM_Slot",
        "Drilling": "CAM_Drilling",
        "Thread Milling": "CAM_ThreadMilling",
        "Deburr": "CAM_Deburr",
        "Engrave": "CAM_Engrave",
    }

    # Auto-seed default PivotLength from existing active ops in the Job if non-zero
    default_piv = _last_pivot_length
    if abs(default_piv) < 1e-6 and job and hasattr(job, "Operations"):
        for existing_op in getattr(job.Operations, "Group", []):
            if getattr(existing_op, "Active", True) and hasattr(existing_op, "PivotLength"):
                try:
                    pv = float(existing_op.PivotLength)
                    if abs(pv) > 1e-6:
                        default_piv = pv
                        break
                except Exception:
                    pass

    if _active_assistant_dlg is not None:
        try:
            _active_assistant_dlg.close()
        except Exception:
            pass
        _active_assistant_dlg = None

    dlg = _PositionalAssistantDialog(
        sel,
        ops,
        default_mode=_last_machine_mode,
        default_a_min=_last_a_min,
        default_a_max=_last_a_max,
        default_pivot_len=default_piv,
        default_return_to_zero=_last_return_to_zero,
        default_align_source=_detect_selection_alignment_default(sel),
        default_camera_snap=_last_camera_snap,
        default_use_rtcp=_last_use_rtcp,
    )
    dlg.setModal(False)
    dlg.setAttribute(QtCore.Qt.WA_DeleteOnClose, True)
    dlg.setWindowFlags(dlg.windowFlags() | QtCore.Qt.WindowStaysOnTopHint)
    _active_assistant_dlg = dlg

    def _on_accepted():
        global _active_queue, _last_machine_mode, _last_a_min, _last_a_max
        global _last_pivot_length, _last_return_to_zero, _last_camera_snap, _last_use_rtcp
        machine_mode = dlg.mode_cb.currentData() or "5Axis_AC"
        align_src = dlg.align_cb.currentData() or "auto"
        _last_machine_mode = machine_mode
        _last_camera_snap = float(dlg.cam_snap_cb.currentData() or 0.0)
        _last_a_min = float(dlg.a_min_spin.value())
        _last_a_max = float(dlg.a_max_spin.value())
        _last_pivot_length = float(dlg.pivot_spin.value())
        _last_return_to_zero = bool(dlg.ret_zero_cb.isChecked())
        _last_use_rtcp = bool(dlg.rtcp_cb.isChecked())
        choice = dlg.op_cb.currentText()
        if align_src == "camera":
            choice = "3D Surface (OCL)"
        groups = dlg.groups
        if not groups:
            App.Console.PrintError("[My5AxisCAM] No valid faces found in selection.\n")
            return

        for i, g in enumerate(groups, start=1):
            if (not kinematics.is_5axis_mode(machine_mode)) and g.get("off_plane_deg", 0.0) > 1.5:
                App.Console.PrintWarning(
                    f"[My5AxisCAM] 4-Axis Plane {i}: alignment is {g['off_plane_deg']:.1f} deg off the rotary plane.\n"
                )

        if ops.get(choice) == "__INDEXED_OCL__":
            if _import_ocl() is None:
                App.Console.PrintWarning(
                    "[My5AxisCAM] OpenCamLib (ocl) is not installed in this FreeCAD build; "
                    "creating the op anyway, or switch to '5X Surf (Exp)' Flowlines.\n"
                )
            _create_indexed_ocl_ops(
                doc=doc,
                job=job,
                sel=sel,
                groups=groups,
                machine_mode=machine_mode,
                pivot_len=_last_pivot_length,
                return_to_zero=_last_return_to_zero,
                polar_pattern=dlg.polar_cb.isChecked(),
                polar_count=dlg.polar_count_spin.value(),
                polar_span=dlg.polar_span_spin.value(),
                use_rtcp=_last_use_rtcp,
            )
            return

        _active_queue = MultiPositionalQueue(
            doc=doc,
            job=job,
            geo_group=geo_group,
            groups=groups,
            op_type=choice,
            op_cmd=ops[choice],
            machine_mode=machine_mode,
            prev_wb=prev_wb,
            pivot_len=_last_pivot_length,
            return_to_zero=_last_return_to_zero,
            polar_pattern=dlg.polar_cb.isChecked(),
            polar_count=dlg.polar_count_spin.value(),
            polar_span=dlg.polar_span_spin.value(),
            use_rtcp=_last_use_rtcp,
        )
        _active_queue.start()

    def _on_finished(*_args):
        global _active_assistant_dlg
        if _active_assistant_dlg is dlg:
            _active_assistant_dlg = None

    dlg.accepted.connect(_on_accepted)
    dlg.finished.connect(_on_finished)
    dlg.show()
    dlg.raise_()
    dlg.activateWindow()
