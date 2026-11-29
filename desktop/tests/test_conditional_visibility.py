"""Conditional setting visibility for the MuJoCo simulation UI."""

import os
import sys
import unittest
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from PySide6.QtCore import QEvent
from PySide6.QtWidgets import QApplication, QListWidgetItem
from tabs.simulation import SimulationTab
from tabs.simulation.mujoco_tab import MuJoCoTab

APP = QApplication.instance() or QApplication([])


class MuJoCoVisibilityTests(unittest.TestCase):
    def setUp(self):
        self.tab = MuJoCoTab()
        self.addCleanup(self._dispose_tab)

    def _dispose_tab(self):
        self.tab.shutdown()
        self.tab.deleteLater()
        APP.sendPostedEvents(None, QEvent.Type.DeferredDelete)

    def assert_form_row(self, form, field, visible):
        label = form.labelForField(field)
        self.assertIsNotNone(label)
        self.assertEqual(field.isHidden(), not visible)
        self.assertEqual(label.isHidden(), not visible)

    def test_preview_controls_hide_and_restore_with_render_toggle(self):
        tab = self.tab
        self.assertFalse(tab.render_enabled.isHidden())
        self.assertFalse(tab.preview.isHidden())
        self.assert_form_row(tab.camera_form, tab.azimuth, True)
        self.assert_form_row(tab.camera_form, tab.zoom, True)

        tab.render_enabled.setChecked(False)
        self.assertFalse(tab.render_enabled.isHidden())
        self.assertTrue(tab.preview.isHidden())
        self.assert_form_row(tab.camera_form, tab.azimuth, False)
        self.assert_form_row(tab.camera_form, tab.zoom, False)

        tab.render_enabled.setChecked(True)
        self.assertFalse(tab.preview.isHidden())
        self.assert_form_row(tab.camera_form, tab.azimuth, True)
        self.assert_form_row(tab.camera_form, tab.zoom, True)

    def test_training_rows_follow_continuous_mode_and_selected_motion_families(self):
        tab = self.tab
        self.assertTrue(tab.resume_training.isChecked())
        self.assert_form_row(tab.run_form, tab.training_steps, False)
        tab.training_steps.setValue(2048)
        tab.continuous_training.setChecked(False)
        self.assert_form_row(tab.run_form, tab.training_steps, True)
        self.assertTrue(tab.training_steps.isEnabled())
        tab.continuous_training.setChecked(True)
        self.assert_form_row(tab.run_form, tab.training_steps, False)
        self.assertEqual(tab.training_steps.value(), 2048)
        tab.continuous_training.setChecked(False)
        self.assert_form_row(tab.run_form, tab.training_steps, True)

        for motion, checkbox in tab.training_motions.items():
            field = tab.command_by_motion[motion]
            self.assert_form_row(tab.learning_form, field, True)
            checkbox.setChecked(False)
            self.assert_form_row(tab.learning_form, field, False)
            self.assertFalse(tab.training_speed_group.isHidden())
            checkbox.setChecked(True)
            self.assert_form_row(tab.learning_form, field, True)

        for checkbox in tab.training_motions.values():
            checkbox.setChecked(False)
        self.assertTrue(tab.training_speed_group.isHidden())
        for field in tab.command:
            self.assert_form_row(tab.learning_form, field, False)
        tab.training_motions["turning"].setChecked(True)
        self.assertFalse(tab.training_speed_group.isHidden())
        self.assert_form_row(
            tab.learning_form, tab.command_by_motion["turning"], True,
        )
        self.assert_form_row(
            tab.learning_form, tab.command_by_motion["forward_backward"], False,
        )

    def test_presets_select_task_and_manual_edits_become_custom(self):
        tab = self.tab
        self.assertEqual(tab.training_preset.currentText(), "All directions")
        tab.training_preset.setCurrentText("Forward walking (start here)")
        self.assertEqual([m for m, box in tab.training_motions.items() if box.isChecked()],
                         ["forward_backward"])
        self.assertEqual([s for s, box in tab.training_speed_levels.items() if box.isChecked()],
                         ["fast"])
        tab.training_speed_levels["slow"].setChecked(True)
        self.assertEqual(tab.training_preset.currentText(), "Custom")
        tab.training_speed_levels["slow"].setChecked(False)
        self.assertEqual(tab.training_preset.currentText(), "Forward walking (start here)")

    def test_new_run_and_run_state_describe_the_policy_file(self):
        import json
        import tempfile

        tab = self.tab
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "walk.json"
            tab.policy_path.setText(str(path))
            self.assertIn("New run", tab.run_state.text())
            path.write_text(json.dumps({"training_steps": 1234}), encoding="utf-8")
            tab.update_run_state()
            self.assertIn("1,234 steps", tab.run_state.text())
            self.assertIn("gait prior setting differs", tab.run_state.text())
            tab.resume_training.setChecked(False)
            self.assertIn("refuse to overwrite", tab.run_state.text())
            with self.assertRaisesRegex(ValueError, "already exists"):
                tab.train()
        tab.new_training_run()
        self.assertIn("run-", tab.policy_path.text())
        self.assertFalse(tab.resume_training.isChecked())
        self.assertIn("New run", tab.run_state.text())

    def test_train_button_passes_gait_prior_choice(self):
        from unittest.mock import patch

        tab = self.tab
        tab.new_training_run()
        tab.gait_prior.setChecked(False)
        with patch("tabs.simulation.mujoco_tab.QProcess.start") as start:
            tab.train()
        arguments = start.call_args.args[1]
        self.assertIn("--no-gait-prior", arguments)
        self.assertNotIn("--resume", arguments)
        self.assertFalse(tab.train_button.isEnabled())
        self.assertTrue(tab.stop_training_button.isEnabled())
        tab.training = None
        tab.update_direction_table_state()
        Path(tab.policy_path.text()).parent.rmdir()

    def test_animation_settings_follow_snapshot_and_sequence_selection(self):
        tab = self.tab
        self.assert_form_row(tab.animation_settings, tab.snapshot_speed, False)
        self.assert_form_row(tab.animation_settings, tab.snapshot_torque, False)
        self.assertTrue(tab.repeat.isHidden())

        snapshot = QListWidgetItem("snapshot")
        tab.animation_lists["snapshots"].addItem(snapshot)
        tab.snapshot_speed.setValue(321)
        tab.snapshot_torque.setValue(654)
        tab.animation_lists["snapshots"].setCurrentItem(snapshot)
        self.assert_form_row(tab.animation_settings, tab.snapshot_speed, True)
        self.assert_form_row(tab.animation_settings, tab.snapshot_torque, True)
        self.assertTrue(tab.repeat.isHidden())

        sequence = QListWidgetItem("sequence")
        tab.animation_lists["sequences"].addItem(sequence)
        tab.repeat.setChecked(True)
        tab.animation_lists["sequences"].setCurrentItem(sequence)
        self.assert_form_row(tab.animation_settings, tab.snapshot_speed, False)
        self.assert_form_row(tab.animation_settings, tab.snapshot_torque, False)
        self.assertFalse(tab.repeat.isHidden())

        tab.animation_lists["sequences"].setCurrentItem(None)
        self.assert_form_row(tab.animation_settings, tab.snapshot_speed, False)
        self.assert_form_row(tab.animation_settings, tab.snapshot_torque, False)
        self.assertTrue(tab.repeat.isHidden())
        self.assertTrue(tab.repeat.isChecked())

        tab.animation_lists["snapshots"].setCurrentItem(snapshot)
        self.assert_form_row(tab.animation_settings, tab.snapshot_speed, True)
        self.assertEqual(tab.snapshot_speed.value(), 321)
        self.assertEqual(tab.snapshot_torque.value(), 654)

    def test_simulation_start_options_remain_visible_when_unchecked(self):
        tab = SimulationTab()
        try:
            self.assertFalse(tab.viewer_on_start.isChecked())
            self.assertFalse(tab.start_paused.isChecked())
            self.assertFalse(tab.viewer_on_start.isHidden())
            self.assertFalse(tab.start_paused.isHidden())
        finally:
            tab.deleteLater()
            APP.sendPostedEvents(None, QEvent.Type.DeferredDelete)


if __name__ == "__main__":
    unittest.main()
