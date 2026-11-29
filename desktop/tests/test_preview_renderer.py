"""The embedded preview keeps its renderer across simulation resets."""

import os
import sys
import unittest
from pathlib import Path
from unittest.mock import Mock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from PySide6.QtCore import QEvent, Qt  # noqa: E402
from PySide6.QtWidgets import QApplication  # noqa: E402
from tabs.simulation.mujoco_tab import MuJoCoTab  # noqa: E402

APP = QApplication.instance() or QApplication([])


class PreviewRendererTests(unittest.TestCase):
    def setUp(self):
        self.tab = MuJoCoTab()
        self.tab.render_enabled.setChecked(False)
        self.tab.manager.start()

    def tearDown(self):
        self.tab.shutdown()
        self.tab.close()
        self.tab.deleteLater()
        APP.sendPostedEvents(None, QEvent.Type.DeferredDelete)

    def test_reset_keeps_renderer_and_stop_releases_it(self):
        # Building a renderer blocks the GUI thread for a few hundred ms; the
        # direction sweep resets between directions and must not trigger it.
        renderer = Mock()
        self.tab.renderer, self.tab.render_model = renderer, self.tab.manager.engine.model
        self.tab.manager.reset(grounded=True)
        self.assertIs(self.tab.renderer, renderer)
        renderer.close.assert_not_called()
        self.tab.manager.stop()
        renderer.close.assert_called_once_with()
        self.assertIsNone(self.tab.renderer)



class DirectionTableTests(unittest.TestCase):
    def setUp(self):
        self.tab = MuJoCoTab()
        self.tab.render_enabled.setChecked(False)

    def tearDown(self):
        self.tab.shutdown()
        self.tab.close()
        self.tab.deleteLater()
        APP.sendPostedEvents(None, QEvent.Type.DeferredDelete)

    def rows(self, tracking):
        return [{"command": command, "tracking_percent": tracking, "progress_percent": 50,
                 "net_progress": .1, "standstill_drift": 0., "mean_speed": .05,
                 "target_speed": .1, "fall_free_percent": 100, "state": "pending"}
                for command in ([.1, 0., 0.], [0., .05, 0.], [0., 0., .4])]

    def test_updates_in_place_and_moves_the_highlight(self):
        table = self.tab.direction_table
        self.tab.show_direction_rows(self.rows(10))
        first_item = table.item(0, 1)
        self.tab.set_active_command((.1, 0., 0.), "Testing")
        self.assertTrue(table.item(0, 0).text().startswith("▶ "))
        self.assertTrue(table.item(0, 1).font().bold())
        # A progress update edits the existing cells and keeps the active marker.
        self.tab.show_direction_rows(self.rows(20))
        self.assertIs(table.item(0, 1), first_item)
        self.assertEqual(table.item(0, 1).text(), "20%")
        self.assertTrue(table.item(0, 0).text().startswith("▶ "))
        # Moving to the next direction un-highlights the old row only.
        self.tab.set_active_command((0., .05, 0.), "Testing")
        self.assertFalse(table.item(0, 0).text().startswith("▶ "))
        self.assertFalse(table.item(0, 1).font().bold())
        self.assertTrue(table.item(1, 0).text().startswith("▶ "))
        self.assertEqual(table.item(1, 0).data(Qt.ItemDataRole.UserRole), [0., .05, 0.])


if __name__ == "__main__":
    unittest.main()
