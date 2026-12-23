# -*- coding: utf-8 -*-
"""FreeCAD GUI Commands and Strategy Picker for My5AxisCAM v2.6.2 (with per-button SVG symbols)."""

import os
import FreeCAD as App
import FreeCADGui as Gui

try:
    from PySide6 import QtGui, QtWidgets
except ImportError:
    from PySide import QtGui, QtWidgets

import cam_common
import op_swarf
import op_positional
import op_surface
import sim_voxel


def _validate_selection_and_job():
    doc = App.ActiveDocument
    if not doc:
        App.Console.PrintError("[My5AxisCAM] No active document.\n")
        return None, None
    sel = Gui.Selection.getSelectionEx()
    if not sel or not any(s.SubElementNames for s in sel):
        QtWidgets.QMessageBox.warning(
            Gui.getMainWindow(),
            "Selection Required",
            "Please select one or more target faces in the 3D view first.",
        )
        return None, None
    job = cam_common.find_active_job(doc, sel=sel)
    if not job:
        QtWidgets.QMessageBox.warning(
            Gui.getMainWindow(),
            "CAM Job Required",
            "No CAM Job found in the active document. Create a CAM Job first.",
        )
        return None, None
    return sel, job


def show_strategy_dialog():
    sel, job = _validate_selection_and_job()
    if not sel or not job:
        return

    dialog = QtWidgets.QDialog(Gui.getMainWindow())
    dialog.setWindowTitle("My 5-Axis CAM — Select Machining Strategy")
    dialog.setModal(True)
    dialog.setMinimumWidth(420)

    layout = QtWidgets.QVBoxLayout(dialog)
    layout.addWidget(QtWidgets.QLabel("<b>Choose a 4/5-axis strategy for the selected face(s):</b>"))

    def _make_btn(title, icon_file):
        btn = QtWidgets.QPushButton(title)
        ip = cam_common.icon_path(icon_file)
        if ip and os.path.exists(ip):
            btn.setIcon(QtGui.QIcon(ip))
        btn.setStyleSheet("QPushButton { font-size: 13px; padding: 10px; text-align: left; }")
        return btn

    swarf_btn = _make_btn(" 4/5-Axis Side-Wall Milling (Swarf)", "icon_swarf.svg")
    layout.addWidget(swarf_btn)
    layout.addWidget(
        QtWidgets.QLabel("<i>Cut flat, tapered, or smoothly curved side walls using the side of an endmill.</i>")
    )

    pos_btn = _make_btn(" 3+2 / 3+1 Indexed Milling (Angled Planes)", "icon_positional.svg")
    layout.addWidget(pos_btn)
    layout.addWidget(
        QtWidgets.QLabel("<i>Tilt angled faces flat to run standard 2.5D Pockets, Profiles, Adaptive, or Drilling.</i>")
    )

    surf_btn = _make_btn(" [EXPERIMENTAL] 4/5-Axis 3D Ball Surfacing", "icon_surface_exp.svg")
    layout.addWidget(surf_btn)
    layout.addWidget(
        QtWidgets.QLabel("<i>Point-mill compound-curved 3D surfaces and twisted blades with a ball-nose endmill.</i>")
    )

    cancel_btn = QtWidgets.QPushButton("Cancel")
    layout.addWidget(cancel_btn)

    chosen = {"mode": None}

    def pick(m):
        chosen["mode"] = m
        dialog.accept()

    swarf_btn.clicked.connect(lambda: pick("swarf"))
    pos_btn.clicked.connect(lambda: pick("positional"))
    surf_btn.clicked.connect(lambda: pick("surface"))
    cancel_btn.clicked.connect(dialog.reject)

    if dialog.exec() == QtWidgets.QDialog.Accepted:
        if chosen["mode"] == "swarf":
            op_swarf.run_swarf_milling(sel, job)
        elif chosen["mode"] == "positional":
            op_positional.run_normal_positional(sel, job)
        elif chosen["mode"] == "surface":
            op_surface.run_surface_milling(sel, job)


class CmdCombined:
    def GetResources(self):
        return {
            "Pixmap": cam_common.icon_path("icon_picker.svg"),
            "MenuText": "5-Axis Strategy Picker",
            "ToolTip": "Choose a 4/5-axis machining strategy for the selected faces",
        }

    def IsActive(self):
        return App.ActiveDocument is not None

    def Activated(self):
        show_strategy_dialog()


class CmdSwarf:
    def GetResources(self):
        return {
            "Pixmap": cam_common.icon_path("icon_swarf.svg"),
            "MenuText": "5-Axis Swarf",
            "ToolTip": "Cut flat, tapered, or smoothly curved side walls using the side of an endmill",
        }

    def IsActive(self):
        return App.ActiveDocument is not None

    def Activated(self):
        sel, job = _validate_selection_and_job()
        if sel and job:
            op_swarf.run_swarf_milling(sel, job)


class CmdPositional:
    def GetResources(self):
        return {
            "Pixmap": cam_common.icon_path("icon_positional.svg"),
            "MenuText": "3+2 Auto-Positional",
            "ToolTip": "Tilt angled faces flat to run standard 2.5D Pockets, Profiles, or Drilling",
        }

    def IsActive(self):
        return App.ActiveDocument is not None

    def Activated(self):
        sel, job = _validate_selection_and_job()
        if sel and job:
            op_positional.run_normal_positional(sel, job)


class CmdSurfaceExp:
    def GetResources(self):
        return {
            "Pixmap": cam_common.icon_path("icon_surface_exp.svg"),
            "MenuText": "5-Axis Ball Surface (Exp)",
            "ToolTip": "[EXPERIMENTAL] Point-mill compound-curved 3D surfaces and blades with a ball-nose endmill",
        }

    def IsActive(self):
        return App.ActiveDocument is not None

    def Activated(self):
        sel, job = _validate_selection_and_job()
        if sel and job:
            op_surface.run_surface_milling(sel, job)


class CmdSimulator:
    def GetResources(self):
        return {
            "Pixmap": cam_common.icon_path("icon_sim.svg"),
            "MenuText": "5-Axis Voxel Simulator",
            "ToolTip": "Preview stock removal and check for rapid crashes in real time",
        }

    def IsActive(self):
        return App.ActiveDocument is not None

    def Activated(self):
        sim_voxel.open_simulator()


Gui.addCommand("My5Axis_Combined", CmdCombined())
Gui.addCommand("My5Axis_Swarf", CmdSwarf())
Gui.addCommand("My5Axis_Positional", CmdPositional())
Gui.addCommand("My5Axis_Surface", CmdSurfaceExp())
Gui.addCommand("My5Axis_Simulator", CmdSimulator())
