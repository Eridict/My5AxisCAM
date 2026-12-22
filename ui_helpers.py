# -*- coding: utf-8 -*-
"""Shared Non-Modal Dialog Manager, Tool Controller Picker & Interactive Face Picker for My5AxisCAM v2.6.1."""

try:
    import FreeCAD as App
    import FreeCADGui as Gui
except ImportError:
    App = None
    Gui = None

try:
    from PySide6 import QtCore, QtWidgets
except ImportError:
    try:
        from PySide import QtCore, QtWidgets
    except ImportError:
        QtCore = None
        QtWidgets = None


import cam_common


_OPEN_DIALOGS = {}


def is_obj_alive(obj):
    """Return True if a FreeCAD document object still exists and is accessible."""
    if obj is None:
        return False
    try:
        doc = getattr(obj, "Document", None)
        if doc is None:
            return False
        return doc.getObject(obj.Name) is not None
    except Exception:
        return False


def _dialog_key(prefix, obj):
    try:
        doc_name = obj.Document.Name if getattr(obj, "Document", None) else "doc"
        return f"{prefix}:{doc_name}:{obj.Name}"
    except Exception:
        return f"{prefix}:{id(obj)}"


def open_non_modal_dialog(prefix, obj, dialog_cls):
    """Open (or raise if already open) a non-modal operation editor dialog."""
    if not (App and App.GuiUp and QtWidgets):
        return None
    key = _dialog_key(prefix, obj)
    existing = _OPEN_DIALOGS.get(key)
    if existing is not None:
        try:
            if existing.isVisible():
                existing.raise_()
                existing.activateWindow()
                return existing
        except Exception:
            pass
        _OPEN_DIALOGS.pop(key, None)

    dlg = dialog_cls(obj)
    dlg.setModal(False)
    dlg.setAttribute(QtCore.Qt.WA_DeleteOnClose, True)
    dlg.setWindowFlags(dlg.windowFlags() | QtCore.Qt.WindowStaysOnTopHint)
    _OPEN_DIALOGS[key] = dlg

    def _cleanup(*_args):
        if _OPEN_DIALOGS.get(key) is dlg:
            _OPEN_DIALOGS.pop(key, None)

    dlg.finished.connect(_cleanup)
    dlg.destroyed.connect(_cleanup)
    dlg.adjustSize()
    dlg.show()
    dlg.raise_()
    dlg.activateWindow()
    return dlg


def set_form_row_visible(form, field_widget, visible):
    """Collapse or show a QFormLayout row (uses Qt6 setRowVisible to eliminate dead vertical space)."""
    vis = bool(visible)
    if hasattr(form, "setRowVisible"):
        try:
            form.setRowVisible(field_widget, vis)
            return
        except Exception:
            pass
    field_widget.setVisible(vis)
    lbl = form.labelForField(field_widget)
    if lbl is not None:
        lbl.setVisible(vis)


def describe_tool_controller(tc):
    """Return (display_label, is_ball_detected) for a FreeCAD ToolController."""
    if tc is None:
        return "(None — fallback radius)", False
    tc_lbl = str(getattr(tc, "Label", getattr(tc, "Name", "ToolController")))
    t = getattr(tc, "Tool", None)
    is_ball = False
    dia_str = ""
    if t is not None:
        if hasattr(t, "Diameter"):
            try:
                dia = float(t.Diameter.Value)
            except AttributeError:
                dia = float(t.Diameter)
            dia_str = f"Ø{dia:.2f} mm"
        shape_name = str(getattr(t, "ShapeName", "")).lower()
        t_lbl = str(getattr(t, "Label", getattr(t, "Name", ""))).lower()
        t_type = str(getattr(t, "ToolType", "")).lower()
        if "ball" in shape_name or "ball" in t_lbl or "ball" in t_type or "ball" in tc_lbl.lower():
            is_ball = True
    kind = "Ball" if is_ball else "Flat/Other"
    if dia_str:
        return f"{tc_lbl}  [{dia_str} — {kind}]", is_ball
    return f"{tc_lbl}  [{kind}]", is_ball


def populate_tool_controller_combo(combo, obj):
    """Populate a QComboBox with all Job ToolControllers and select obj.ToolController."""
    combo.clear()
    job = cam_common.find_parent_job(obj)
    cur_tc = getattr(obj, "ToolController", None)
    tcs = []
    seen = set()

    if job is not None and hasattr(job, "Tools") and getattr(job.Tools, "Group", None):
        for tc in job.Tools.Group:
            if tc is not None and id(tc) not in seen:
                seen.add(id(tc))
                tcs.append(tc)

    if cur_tc is not None and id(cur_tc) not in seen:
        seen.add(id(cur_tc))
        tcs.insert(0, cur_tc)

    if not tcs:
        combo.addItem("(No Tool Controllers in Job)", None)
        combo.setCurrentIndex(0)
        return

    sel_idx = 0
    for idx, tc in enumerate(tcs):
        lbl, _ = describe_tool_controller(tc)
        combo.addItem(lbl, tc)
        if cur_tc is not None and tc == cur_tc:
            sel_idx = idx
    combo.setCurrentIndex(sel_idx)


def snapshot_obj_props(obj, prop_names):
    """Capture a shallow rollback snapshot of specified properties on obj."""
    snap = {}
    if not is_obj_alive(obj):
        return snap
    for pname in prop_names:
        if hasattr(obj, pname):
            val = getattr(obj, pname)
            if pname == "BaseFaces" and val is not None:
                val = [(p, list(subs) if isinstance(subs, (list, tuple)) else [subs]) for p, subs in val]
            elif hasattr(val, "Value") and not hasattr(val, "Document"):
                val = float(val.Value)
            snap[pname] = val
    return snap


def restore_obj_props(obj, snap):
    """Restore a previously captured property snapshot onto obj."""
    if not is_obj_alive(obj) or not snap:
        return False
    for pname, val in snap.items():
        if hasattr(obj, pname):
            try:
                setattr(obj, pname, val)
            except Exception:
                pass
    return True


class BaseFacePickerWidget(QtWidgets.QWidget if QtWidgets else object):
    """Interactive face-selection list widget for non-modal CAM operation dialogs."""

    facesChanged = QtCore.Signal(int) if (QtCore and hasattr(QtCore, "Signal")) else None

    def __init__(self, obj, parent=None):
        super().__init__(parent)
        self.obj = obj
        self._entries = []  # ordered list of (parent_obj, sub_name)

        layout = QtWidgets.QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)

        self.header_lbl = QtWidgets.QLabel("<b>Target Faces (0)</b>")
        layout.addWidget(self.header_lbl)

        hint = QtWidgets.QLabel(
            "Select faces in the 3D view and click <b>Add Selected</b> (click a row to highlight it in 3D)."
        )
        hint.setWordWrap(True)
        hint.setStyleSheet("QLabel { color: #94a3b8; font-size: 11px; }")
        layout.addWidget(hint)

        self.list_widget = QtWidgets.QListWidget()
        self.list_widget.setSelectionMode(QtWidgets.QAbstractItemView.ExtendedSelection)
        self.list_widget.setMinimumHeight(140)
        layout.addWidget(self.list_widget, 1)

        btn_row = QtWidgets.QHBoxLayout()
        self.btn_add = QtWidgets.QPushButton("Add Selected")
        self.btn_add.setToolTip("Append faces currently selected in FreeCAD's 3D view.")
        self.btn_remove = QtWidgets.QPushButton("Remove")
        self.btn_remove.setToolTip("Remove highlighted rows from the target face list.")
        self.btn_clear = QtWidgets.QPushButton("Clear All")
        self.btn_clear.setToolTip("Clear all faces from the target list.")
        btn_row.addWidget(self.btn_add)
        btn_row.addWidget(self.btn_remove)
        btn_row.addWidget(self.btn_clear)
        layout.addLayout(btn_row)

        self.btn_add.clicked.connect(self.add_from_3d_selection)
        self.btn_remove.clicked.connect(self.remove_selected_rows)
        self.btn_clear.clicked.connect(self.clear_faces)
        self.list_widget.itemSelectionChanged.connect(self._highlight_in_3d)

        self.load_from_obj(obj)

    def load_from_obj(self, obj):
        entries = []
        base_faces = getattr(obj, "BaseFaces", None) or []
        for parent_obj, sub_names in base_faces:
            if not parent_obj or not sub_names:
                continue
            if isinstance(sub_names, str):
                sub_names = [sub_names]
            for sname in sub_names:
                entries.append((parent_obj, str(sname)))
        self._entries = entries
        self._rebuild_list()

    def _rebuild_list(self):
        self.list_widget.blockSignals(True)
        self.list_widget.clear()
        for parent_obj, sname in self._entries:
            plbl = getattr(parent_obj, "Label", getattr(parent_obj, "Name", "Object"))
            self.list_widget.addItem(f"{plbl} : {sname}")
        self.list_widget.blockSignals(False)
        cnt = len(self._entries)
        self.header_lbl.setText(f"<b>Target Faces ({cnt})</b>")
        if self.facesChanged is not None:
            self.facesChanged.emit(cnt)

    def add_from_3d_selection(self):
        if Gui is None:
            return
        sel = Gui.Selection.getSelectionEx()
        existing = {(id(p), s) for p, s in self._entries}
        added = 0
        for s in sel:
            p_obj = getattr(s, "Object", None)
            if p_obj is None:
                continue
            subs = [name for name in s.SubElementNames if name.startswith("Face")]
            if not subs and s.SubElementNames:
                subs = list(s.SubElementNames)
            for sname in subs:
                key = (id(p_obj), str(sname))
                if key not in existing:
                    existing.add(key)
                    self._entries.append((p_obj, str(sname)))
                    added += 1
        if added > 0:
            self._rebuild_list()
        elif App is not None:
            App.Console.PrintMessage(
                "[My5AxisCAM] Select one or more new faces in the 3D view before clicking Add Selected.\n"
            )

    def remove_selected_rows(self):
        rows = sorted({idx.row() for idx in self.list_widget.selectedIndexes()}, reverse=True)
        if not rows:
            return
        for r in rows:
            if 0 <= r < len(self._entries):
                self._entries.pop(r)
        self._rebuild_list()

    def clear_faces(self):
        if not self._entries:
            return
        self._entries = []
        self._rebuild_list()

    def _highlight_in_3d(self):
        if Gui is None:
            return
        rows = [idx.row() for idx in self.list_widget.selectedIndexes()]
        if not rows:
            return
        try:
            Gui.Selection.clearSelection()
            for r in rows:
                if 0 <= r < len(self._entries):
                    p_obj, sname = self._entries[r]
                    if is_obj_alive(p_obj):
                        Gui.Selection.addSelection(p_obj, sname)
        except Exception:
            pass

    def face_count(self):
        return len(self._entries)

    def get_link_sub_list(self):
        """Return FreeCAD PropertyLinkSubList [(parent_obj, [sub1, sub2, ...]), ...]."""
        grouped = {}
        order = []
        for parent_obj, sname in self._entries:
            if not is_obj_alive(parent_obj):
                continue
            pid = id(parent_obj)
            if pid not in grouped:
                grouped[pid] = [parent_obj, []]
                order.append(pid)
            if sname not in grouped[pid][1]:
                grouped[pid][1].append(sname)
        return [(grouped[pid][0], grouped[pid][1]) for pid in order]
