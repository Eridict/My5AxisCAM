# -*- coding: utf-8 -*-
import FreeCAD as App
import FreeCADGui as Gui


class My5AxisCAMWorkbench(Gui.Workbench):
    MenuText = "My 5-Axis CAM"
    ToolTip = (
        "My5AxisCAM — Universal 4/5-Axis Side-Wall Milling (Swarf), 3+2/3+1 Indexed Milling, "
        "Experimental 3D Ball Surfacing, and Real-Time SDF Simulator"
    )

    def GetClassName(self):
        return "Gui::PythonWorkbench"

    def Initialize(self):
        import os
        import my5axiscam_commands

        icon_path = os.path.join(
            os.path.dirname(os.path.abspath(my5axiscam_commands.__file__)),
            "my5axiscam.svg",
        )
        if os.path.exists(icon_path):
            self.Icon = icon_path

        cmd_list = [
            "My5Axis_Combined",
            "My5Axis_Swarf",
            "My5Axis_Positional",
            "My5Axis_Surface",
            "My5Axis_Simulator",
        ]
        self.appendToolbar("My 5-Axis CAM", cmd_list)
        self.appendMenu("My 5-Axis CAM", cmd_list)

    def Activated(self):
        pass

    def Deactivated(self):
        pass


def _install_cam_toolbar_injector():
    """Embed My 5-Axis CAM toolbar (with per-button icons) directly into FreeCAD's CAM Workbench."""
    try:
        from PySide6 import QtCore, QtGui, QtWidgets
    except ImportError:
        from PySide import QtCore, QtGui, QtWidgets

    class _CAMToolbarInjector(QtCore.QObject):
        TOOLBAR_OBJ_NAME = "My5AxisCAM_EmbeddedCAMToolbar"

        def __init__(self, mw):
            super().__init__(mw)
            self.mw = mw
            self.toolbar = None
            mw.workbenchActivated.connect(self.on_wb_activated)
            QtCore.QTimer.singleShot(500, self.sync_current_wb)

        def _ensure_toolbar(self):
            if self.toolbar is not None:
                return self.toolbar

            existing = self.mw.findChild(QtWidgets.QToolBar, self.TOOLBAR_OBJ_NAME)
            if existing is not None:
                self.toolbar = existing
                return self.toolbar

            import os
            import cam_common
            import my5axiscam_commands  # noqa: F401 — registers Gui.addCommand('My5Axis_*')

            tb = QtWidgets.QToolBar("My 5-Axis CAM", self.mw)
            tb.setObjectName(self.TOOLBAR_OBJ_NAME)

            actions = [
                (
                    "5X Picker",
                    "My5Axis_Combined",
                    "icon_picker.svg",
                    "Choose a 4/5-axis machining strategy for the selected faces",
                ),
                (
                    "5X Swarf",
                    "My5Axis_Swarf",
                    "icon_swarf.svg",
                    "Cut flat, tapered, or smoothly curved side walls using the side of an endmill",
                ),
                (
                    "3+2 Pos",
                    "My5Axis_Positional",
                    "icon_positional.svg",
                    "Tilt angled faces flat to run standard 2.5D Pockets, Profiles, or Drilling",
                ),
                (
                    "5X Surf (Exp)",
                    "My5Axis_Surface",
                    "icon_surface_exp.svg",
                    "[EXPERIMENTAL] Point-mill compound-curved 3D surfaces and blades with a ball-nose endmill",
                ),
                (
                    "5X Sim",
                    "My5Axis_Simulator",
                    "icon_sim.svg",
                    "Preview stock removal and check for rapid crashes in real time",
                ),
            ]
            for label, cmd_name, icon_file, tip in actions:
                ipath = cam_common.icon_path(icon_file)
                icon = QtGui.QIcon(ipath) if (ipath and os.path.exists(ipath)) else QtGui.QIcon()
                act = QtGui.QAction(icon, label, tb)
                act.setToolTip(tip)

                def _run_cmd(checked=False, c=cmd_name):
                    import my5axiscam_commands  # noqa: F401
                    Gui.runCommand(c)

                act.triggered.connect(_run_cmd)
                tb.addAction(act)

            self.mw.addToolBar(QtCore.Qt.TopToolBarArea, tb)
            self.toolbar = tb
            return self.toolbar

        def on_wb_activated(self, wb_name):
            if wb_name == "CAMWorkbench":
                tb = self._ensure_toolbar()
                tb.setVisible(True)
            elif self.toolbar is not None:
                self.toolbar.setVisible(False)

        def sync_current_wb(self):
            try:
                wb = Gui.activeWorkbench()
                if wb is not None:
                    self.on_wb_activated(wb.name())
            except Exception:
                pass

    mw = Gui.getMainWindow()
    if mw is not None and not hasattr(mw, "_my5axiscam_injector"):
        mw._my5axiscam_injector = _CAMToolbarInjector(mw)


Gui.addWorkbench(My5AxisCAMWorkbench())
try:
    _install_cam_toolbar_injector()
except Exception as _exc:
    App.Console.PrintWarning(f"[My5AxisCAM] Could not attach embedded CAM toolbar: {_exc}\n")

try:
    import path_preview_overlay
    path_preview_overlay.install_preview_observer()
except Exception as _exc:
    App.Console.PrintWarning(f"[My5AxisCAM] Could not attach part-space path preview overlay: {_exc}\n")
