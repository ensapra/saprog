"""Simulator-only policy preview: checkpoint polling, scoring and toggle safety."""

# ruff: noqa: E402 -- configure the Qt platform and desktop import path first.

import os
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from PySide6.QtCore import QEvent
from PySide6.QtWidgets import QApplication
from tabs.simulation.mujoco_tab import MuJoCoTab

APP = QApplication.instance() or QApplication([])


class PreviewTests(unittest.TestCase):
    def setUp(self):
        self.tab = MuJoCoTab()
        self.tab.render_enabled.setChecked(False)
        self.tab.resize(1100, 750)
        self.tab.show()
        APP.processEvents()

    def tearDown(self):
        self.tab.shutdown()
        self.tab.close()
        self.tab.deleteLater()
        APP.sendPostedEvents(None, QEvent.Type.DeferredDelete)

    def enable_without_polling(self):
        with patch.object(self.tab, "poll_live_policy") as poll:
            self.tab.live_policy_preview.setChecked(True)
            poll.assert_called_once_with()

    def test_direction_table_lives_in_walking_rl_tab_and_starts_disabled(self):
        tab = self.tab
        self.assertEqual(tab.tabs.tabText(1), "Walking / RL")
        self.assertEqual(tab.direction_table.parent().title(), "4 · Evaluate policy")
        headers = [tab.direction_table.horizontalHeaderItem(column).text()
                   for column in range(tab.direction_table.columnCount())]
        self.assertEqual(headers, [
            "Command (vx, vy, yaw)", "Track %", "Progress %", "Net / drift m",
            "Speed m/s", "Target m/s", "Gait %", "Slip m/s", "Cadence Hz",
            "Body osc", "Fall-free %"])
        self.assertFalse(tab.direction_table.isEnabled())

    def test_toggle_starts_and_stops_preview_without_touching_training(self):
        tab = self.tab
        with patch.object(tab, "stop_training") as stop:
            self.enable_without_polling()
            stop.assert_not_called()
            self.assertTrue(tab.live_policy_poll_timer.isActive())
            self.assertIsNone(tab.training)
            tab.live_policy_preview.setChecked(False)
            stop.assert_not_called()
        self.assertFalse(tab.live_policy_poll_timer.isActive())
        self.assertFalse(tab.live_policy_step_timer.isActive())
        self.assertIn("off", tab.live_policy_status.text())

    def test_stat_failure_on_current_checkpoint_does_not_raise(self):
        tab = self.tab
        with tempfile.TemporaryDirectory() as folder:
            path = (Path(folder) / "walk.json").resolve()
            path.write_text("{}")
            tab.policy_path.setText(str(path))
            self.enable_without_polling()
            tab.live_policy_path = path
            tab.live_policy_stamp = (11, 22)
            with patch.object(Path, "is_file", return_value=True), \
                    patch.object(Path, "stat", side_effect=OSError("file vanished")):
                tab.poll_live_policy()  # previously raised UnboundLocalError
            self.assertIn("could not load", tab.live_policy_status.text())
            self.assertEqual(tab.live_policy_stamp, (11, 22))

    def test_new_checkpoint_restarts_evaluation_and_displays_progress_scores(self):
        tab = self.tab
        with tempfile.TemporaryDirectory() as folder:
            path = (Path(folder) / "walk.json").resolve()
            path.write_text("{}")
            tab.policy_path.setText(str(path))
            evaluation = Mock()
            evaluation.policy.document = {"training_steps": 42}
            evaluation.total_episodes = 2
            evaluation.completed_episodes = 0
            evaluation.partial_return = 3.5
            evaluation.partial_tracking = 80.
            evaluation.partial_progress = 70
            evaluation.partial_speed = .08
            evaluation.per_command_rows.return_value = []
            self.enable_without_polling()
            with patch("tabs.simulation.mujoco_tab.LivePolicyEvaluation.from_policy",
                       return_value=evaluation) as load:
                tab.poll_live_policy()
                load.assert_called_once()
            self.assertTrue(tab.live_policy_step_timer.isActive())
            self.assertIn("Checkpoint 42", tab.live_policy_status.text())
            self.assertIn("0 / 2 episodes", tab.live_policy_status.text())

            result = {"mean_return": 12., "fall_free_percent": 90,
                      "tracking_percent": 88, "mean_speed": .09,
                      "target_speed": .1, "speed_ratio_percent": 90,
                      "progress_percent": 85, "net_progress": .17,
                      "expected_progress": .20, "episodes": 2,
                      "gait_percent": 72, "foot_slip": .012,
                      "cadence_hz": 2.1, "body_oscillation": .18}
            with patch.object(evaluation, "advance", return_value=result):
                tab.step_live_policy()
            self.assertEqual(tab.live_policy_score.value(), 90)
            self.assertEqual(tab.live_progress_score.value(), 85)
            text = tab.live_policy_status.text()
            self.assertIn("mean return 12.0", text)
            self.assertIn("baseline; best 12.0", text)
            self.assertIn("tracking 88%", text)
            self.assertIn("0.09 m/s vs 0.10 m/s commanded", text)
            self.assertIn("85% directional progress", text)
            self.assertIn("+0.17 m of 0.20 m expected", text)
            self.assertIn("gait 72%", text)
            self.assertIn("foot slip 0.012 m/s", text)
            self.assertIn("cadence 2.10 Hz", text)
            self.assertIn("body oscillation 0.18", text)
            self.assertNotIn("target speed", text)

            evaluation.completed_episodes = 1
            with patch.object(evaluation, "advance", return_value=None):
                tab.step_live_policy()
            text = tab.live_policy_status.text()
            self.assertIn("1 / 2 episodes", text)
            self.assertIn("tracking 80%", text)
            self.assertIn("directional progress 70%", text)
            self.assertIn("0.08 m/s", text)
            self.assertEqual(tab.live_progress_score.value(), 70)
            self.assertIn("(partial)", tab.live_progress_score.text())

    def test_disabling_preview_clears_both_score_bars(self):
        tab = self.tab
        tab.live_policy_score.setValue(70)
        tab.live_progress_score.setValue(80)
        self.enable_without_polling()
        tab.live_policy_preview.setChecked(False)
        self.assertEqual(tab.live_policy_score.value(), 0)
        self.assertEqual(tab.live_progress_score.value(), 0)
        self.assertIn("Directional progress: --", tab.live_progress_score.text())
        self.assertIn("Fall-free episodes: --", tab.live_policy_score.text())


if __name__ == "__main__":
    unittest.main()
