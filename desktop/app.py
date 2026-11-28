"""Minimal Qt Home window, independent of ROS and WSL."""

import sys

from desktop_style import apply_style
from PySide6.QtWidgets import QApplication
from ros_manager import RosDataManager
from simulation.runtime import attach_simulation
from tab_workspace import WorkspaceMainWindow
from tabs import discover_tabs


def main():
    app = QApplication(sys.argv)
    app.setApplicationName("Saprog")
    apply_style(app)

    window = WorkspaceMainWindow()
    window.setWindowTitle("Saprog")
    window.resize(1000, 700)
    window.setMinimumSize(640, 420)
    ros_manager = RosDataManager(parent=window)
    simulation = attach_simulation(ros_manager)
    app.aboutToQuit.connect(simulation.close)
    app.aboutToQuit.connect(ros_manager.close)

    for title, widget in discover_tabs(ros_manager=ros_manager):
        window.add_tab(widget, title)
    window.show()
    return app.exec()
