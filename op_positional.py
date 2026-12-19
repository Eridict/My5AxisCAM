# -*- coding: utf-8 -*-
"""My5AxisCAM v2.6 3+2 Indexed Auto-Positional Operation (Multi-Plane Auto-Grouping, Live Visual Preview, Stock-Swing Safe Retract, Dressup Nesting)."""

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
    ):
        obj.Proxy = self
        self.init_props(obj)
        obj.MachineMode = str(machine_mode)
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

        if not hasattr(obj, "MachineMode"):
            obj.addProperty(
                "App::PropertyEnumeration",
                "MachineMode",
                "Index",
                "Machine rotary mode: 5Axis_AC, 4Axis_A_X, or 4Axis_B_Y",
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
        base_op = getattr(obj, "Base", None)
        if not base_op or not hasattr(base_op, "Path"):
            return

        if hasattr(base_op, "ToolController") and base_op.ToolController is not None:
            if obj.ToolController != base_op.ToolController:
                obj.ToolController = base_op.ToolController

        cz = round(float(obj.ClearanceHeight), 4)
        mode = str(getattr(obj, "MachineMode", "5Axis_AC"))
        use_polar = bool(getattr(obj, "PolarPattern", False)) and int(getattr(obj, "PolarCount", 1)) >= 2
        offsets = (
            kinematics.compute_polar_pattern_offsets(
                int(getattr(obj, "PolarCount", 6)),
                float(getattr(obj, "PolarSpan", 360.0)),
            )
            if use_polar
            else [0.0]
        )

        cmds = [Path.Command("G94")]
        base_cmds = list(base_op.Path.Commands)
        for off_deg in offsets:
            rot_params = {}
            if mode == "4Axis_A_X":
                rot_params["A"] = round(float(obj.AngleA) + off_deg, 3)
            elif mode == "4Axis_B_Y":
                rot_params["B"] = round(float(getattr(obj, "AngleB", 0.0)) + off_deg, 3)
            else:
                rot_params["A"] = round(float(obj.AngleA), 3)
                rot_params["C"] = round(float(obj.AngleC) + off_deg, 3)
            cmds.append(Path.Command("G0", {"Z": cz}))
            cmds.append(Path.Command("G0", rot_params))
            cmds.extend(base_cmds)
        cmds.append(Path.Command("G0", {"Z": cz}))
        if bool(getattr(obj, "ReturnRotaryToZero", True)):
            if mode == "4Axis_A_X":
                zero_params = {"A": 0.0}
            elif mode == "4Axis_B_Y":
                zero_params = {"B": 0.0}
            else:
                zero_params = {"A": 0.0, "C": 0.0}
            cmds.append(Path.Command("G0", zero_params))
        obj.Path = Path.Path(cmds)


_INDEX_SNAPSHOT_PROPS = (
    "ToolController",
    "MachineMode",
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
        ui_helpers.set_form_row_visible(self.form, self.a_spin, mode != "4Axis_B_Y")
        ui_helpers.set_form_row_visible(self.form, self.b_spin, mode == "4Axis_B_Y")
        ui_helpers.set_form_row_visible(self.form, self.c_spin, mode == "5Axis_AC")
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
    mode = str(machine_mode or "5Axis_AC")
    if mode == "4Axis_A_X":
        return App.Rotation(App.Vector(1, 0, 0), float(angle_a))
    if mode == "4Axis_B_Y":
        return App.Rotation(App.Vector(0, 1, 0), float(angle_b))
    return App.Rotation(App.Vector(1, 0, 0), float(angle_a)).multiply(
        App.Rotation(App.Vector(0, 0, 1), float(angle_c))
    )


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
    try:
        inv_mat = _build_pivot_transform_matrix(rot.inverted(), pivot_len=pivot_len)
        # Coin3D SbMatrix uses row-vector convention (transpose of FreeCAD's column-vector App.Matrix)
        sb = coin.SbMatrix(
            inv_mat.A11, inv_mat.A21, inv_mat.A31, inv_mat.A41,
            inv_mat.A12, inv_mat.A22, inv_mat.A32, inv_mat.A42,
            inv_mat.A13, inv_mat.A23, inv_mat.A33, inv_mat.A43,
            inv_mat.A14, inv_mat.A24, inv_mat.A34, inv_mat.A44,
        )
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


def _compute_rotated_stock_z_bounds(job, rot, pivot_len=0.0):
    """Return (z_min, z_max) of Job.Stock's 8 corners after applying pivot-aware alignment Rotation."""
    if not job or not hasattr(job, "Stock") or not job.Stock or not hasattr(job.Stock, "Shape"):
        return None, None
    try:
        bb = job.Stock.Shape.BoundBox
        if bb.XLength < 0.1 or bb.YLength < 0.1 or bb.ZLength < 0.1:
            return None, None
        p = float(pivot_len)
        zs = []
        for x in (bb.XMin, bb.XMax):
            for y in (bb.YMin, bb.YMax):
                for z in (bb.ZMin, bb.ZMax):
                    zs.append(rot.multVec(App.Vector(x, y, z + p)).z - p)
        return min(zs), max(zs)
    except Exception:
        return None, None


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
    if machine_mode == "4Axis_A_X":
        a_raw, off_deg = kinematics.solve_4axis_angle(
            world_normal.x, world_normal.y, world_normal.z, rotary_axis="X", prev_angle=0.0
        )
        a_deg = ((a_raw + 180.0) % 360.0) - 180.0
        if abs(a_deg + 180.0) < 1e-6:
            a_deg = 180.0
        rot = App.Rotation(App.Vector(1, 0, 0), a_deg)
        return a_deg, 0.0, 0.0, rot, off_deg, False

    if machine_mode == "4Axis_B_Y":
        b_raw, off_deg = kinematics.solve_4axis_angle(
            world_normal.x, world_normal.y, world_normal.z, rotary_axis="Y", prev_angle=0.0
        )
        b_deg = ((b_raw + 180.0) % 360.0) - 180.0
        if abs(b_deg + 180.0) < 1e-6:
            b_deg = 180.0
        rot = App.Rotation(App.Vector(0, 1, 0), b_deg)
        return 0.0, b_deg, 0.0, rot, off_deg, False

    a_deg, c_raw, clamped = kinematics.solve_ac_angles(
        world_normal.x,
        world_normal.y,
        world_normal.z,
        prev_a=0.0,
        prev_c=0.0,
        a_min=a_min,
        a_max=a_max,
    )
    c_deg = ((c_raw + 180.0) % 360.0) - 180.0
    if abs(c_deg + 180.0) < 1e-6:
        c_deg = 180.0

    rot = App.Rotation(App.Vector(1, 0, 0), a_deg).multiply(
        App.Rotation(App.Vector(0, 0, 1), c_deg)
    )

    aligned = rot.multVec(world_normal)
    if aligned.z < 0.999 and not clamped:
        App.Console.PrintWarning(
            f"[My5AxisCAM] Alignment check: aligned normal Z={aligned.z:.4f} for A={a_deg:.2f}, C={c_deg:.2f}\n"
        )
    if clamped:
        App.Console.PrintWarning(
            f"[My5AxisCAM] Face normal exceeded A-axis limit [{a_min}, {a_max}] deg and was clamped to A={a_deg:.1f}.\n"
        )

    return a_deg, 0.0, c_deg, rot, 0.0, clamped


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
    if machine_mode == "4Axis_A_X":
        return f"A{grp['angle_a']:.0f}"
    if machine_mode == "4Axis_B_Y":
        return f"B{grp['angle_b']:.0f}"
    return f"A{grp['angle_a']:.0f}_C{grp['angle_c']:.0f}"


def _format_angle_readable(grp, machine_mode):
    if machine_mode == "4Axis_A_X":
        return f"A={grp['angle_a']:.1f} deg"
    if machine_mode == "4Axis_B_Y":
        return f"B={grp['angle_b']:.1f} deg"
    return f"A={grp['angle_a']:.1f} deg, C={grp['angle_c']:.1f} deg"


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

        self.current_idx = 0
        self.created_ops = []
        self.shared_params = {}
        self.stock_swing_z = cam_common.compute_stock_swing_clearance(
            cam_common.get_stock_corners(job), pivot_len=self.pivot_len, margin=5.0, min_clearance=50.0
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
        _, rot_stock_zmax = _compute_rotated_stock_z_bounds(self.job, grp["rot"], pivot_len=self.pivot_len)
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
_last_machine_mode = "5Axis_AC"
_last_a_min = -140.0
_last_a_max = 140.0
_last_pivot_length = 0.0
_last_return_to_zero = True


class _PositionalAssistantDialog(QtWidgets.QDialog):
    def __init__(
        self,
        sel,
        ops_dict,
        default_mode="5Axis_AC",
        default_a_min=-140.0,
        default_a_max=140.0,
        default_pivot_len=0.0,
        default_return_to_zero=True,
    ):
        super().__init__(Gui.getMainWindow())
        self.sel = sel
        self.ops_dict = ops_dict
        self.groups = []
        self.setWindowTitle("My 5-Axis CAM — Indexed Milling Assistant (3+2 / 3+1)")
        self.setMinimumWidth(440)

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

        self.op_cb = QtWidgets.QComboBox()
        self.op_cb.addItems(list(ops_dict.keys()))
        self.form.addRow("2.5D Operation:", self.op_cb)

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

        self.flip_axis_cb = QtWidgets.QCheckBox("Flip Hole / Slot / Edge Axis (180 deg)")
        self.flip_axis_cb.setChecked(False)
        self.flip_axis_cb.setToolTip(
            "Approach through-holes, slots, or edge loops from the opposite side."
        )
        self.form.addRow("", self.flip_axis_cb)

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
        btns.accepted.connect(self.accept)
        btns.rejected.connect(self.reject)
        layout.addWidget(btns)

        self.mode_cb.currentIndexChanged.connect(self._refresh_preview)
        self.op_cb.currentIndexChanged.connect(self._refresh_preview)
        self.a_min_spin.valueChanged.connect(self._refresh_preview)
        self.a_max_spin.valueChanged.connect(self._refresh_preview)
        self.flip_axis_cb.toggled.connect(self._refresh_preview)
        self.polar_cb.toggled.connect(self._refresh_preview)
        self.polar_count_spin.valueChanged.connect(self._refresh_preview)
        self.polar_span_spin.valueChanged.connect(self._refresh_preview)
        self._auto_select_best_default_op()
        self._refresh_preview()

    def _auto_select_best_default_op(self):
        """Auto-suggest Helix for cylindrical bores or Deburr for edge-only selections."""
        has_cyl = False
        has_planar = False
        has_edges = False
        for s in self.sel:
            for sub_obj in getattr(s, "SubObjects", []):
                stype = getattr(sub_obj, "ShapeType", "")
                if stype == "Edge":
                    has_edges = True
                elif stype == "Face":
                    if _is_cylinder_or_cone_surface(sub_obj):
                        has_cyl = True
                    else:
                        has_planar = True
        if has_cyl and not has_planar and not has_edges:
            idx = self.op_cb.findText("Helix")
            if idx >= 0:
                self.op_cb.setCurrentIndex(idx)
        elif has_edges and not has_planar and not has_cyl:
            idx = self.op_cb.findText("Deburr")
            if idx >= 0:
                self.op_cb.setCurrentIndex(idx)

    def _refresh_preview(self):
        mode = self.mode_cb.currentData() or "5Axis_AC"
        op_type = self.op_cb.currentText()
        is_5ax = (mode == "5Axis_AC")
        ui_helpers.set_form_row_visible(self.form, self.a_min_spin, is_5ax)
        ui_helpers.set_form_row_visible(self.form, self.a_max_spin, is_5ax)
        a_min = float(self.a_min_spin.value())
        a_max = float(self.a_max_spin.value())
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

        if not self.groups:
            err = meta.get("edge_error") or "No valid faces or coplanar edges found in selection."
            self.preview_lbl.setText(err)
            self.warn_lbl.setVisible(False)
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

        if len(self.groups) == 1:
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
        elif mode != "5Axis_AC" and max_off > 1.5:
            rot_name = "Y (B-axis)" if mode == "4Axis_B_Y" else "X (A-axis)"
            self.warn_lbl.setText(
                f"<b>4-Axis Alignment Warning:</b> At least one face is tilted <b>{max_off:.1f} deg</b> "
                f"off the {rot_name} rotary plane and cannot be brought completely flat without a 5th axis."
            )
            self.warn_lbl.setVisible(True)
        elif is_5ax and any_clamped:
            self.warn_lbl.setText(
                f"<b>A-Axis Limit Warning:</b> At least one face exceeds the configured A-axis limit "
                f"<b>[{a_min:.1f}, {a_max:.1f}] deg</b> and was clamped."
            )
            self.warn_lbl.setVisible(True)
        else:
            self.warn_lbl.setVisible(False)


def run_normal_positional(sel, job):
    """Auto-group selected faces by plane orientation and run 3+2 / 3+1 indexed ops."""
    global _active_queue, _last_machine_mode, _last_a_min, _last_a_max, _last_pivot_length, _last_return_to_zero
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

    dlg = _PositionalAssistantDialog(
        sel,
        ops,
        default_mode=_last_machine_mode,
        default_a_min=_last_a_min,
        default_a_max=_last_a_max,
        default_pivot_len=default_piv,
        default_return_to_zero=_last_return_to_zero,
    )
    if dlg.exec() != QtWidgets.QDialog.Accepted:
        return

    machine_mode = dlg.mode_cb.currentData() or "5Axis_AC"
    _last_machine_mode = machine_mode
    _last_a_min = float(dlg.a_min_spin.value())
    _last_a_max = float(dlg.a_max_spin.value())
    _last_pivot_length = float(dlg.pivot_spin.value())
    _last_return_to_zero = bool(dlg.ret_zero_cb.isChecked())
    choice = dlg.op_cb.currentText()
    groups = dlg.groups
    if not groups:
        App.Console.PrintError("[My5AxisCAM] No valid faces found in selection.\n")
        return

    for i, g in enumerate(groups, start=1):
        if machine_mode != "5Axis_AC" and g.get("off_plane_deg", 0.0) > 1.5:
            App.Console.PrintWarning(
                f"[My5AxisCAM] 4-Axis Plane {i}: face normal is {g['off_plane_deg']:.1f} deg off the rotary plane.\n"
            )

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
    )
    _active_queue.start()
