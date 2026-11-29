"""Training progress framing, pinned visibility and real subprocess completion."""

# ruff: noqa: E402 -- configure the Qt platform and desktop import path first.

import importlib.util
import json
import os
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from PySide6.QtCore import QEvent, QProcess
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication
from simulation.train import PROGRESS_PREFIX
from simulation.training import training_commands
from tabs.simulation.mujoco_tab import MuJoCoTab

APP = QApplication.instance() or QApplication([])


class TrainingProgressTests(unittest.TestCase):
    def setUp(self):
        self.tab = MuJoCoTab()
        self.tab.resize(1100, 750)
        self.tab.show()
        APP.processEvents()

    def tearDown(self):
        self.tab.shutdown()
        self.tab.close()
        self.tab.deleteLater()
        APP.sendPostedEvents(None, QEvent.Type.DeferredDelete)

    def test_split_records_pinned_visibility_and_stopped_percentage(self):
        tab = self.tab
        tab.training_progress.show()
        record = (PROGRESS_PREFIX + json.dumps({"completed": 256, "total": 1024}) + "\n").encode()
        tab.training_output(b"rollout log\n" + record[:20])
        self.assertEqual(tab.training_completed, 0)
        tab.training_output(record[20:])
        self.assertEqual(tab.training_progress.value(), 256)
        self.assertIn("25%", tab.training_progress.text())
        self.assertIn("256 / 1,024", tab.training_progress.text())
        self.assertNotIn(PROGRESS_PREFIX, tab.log.toPlainText())
        for index in range(tab.tabs.count()):
            tab.tabs.setCurrentIndex(index)
            APP.processEvents()
            self.assertTrue(tab.training_progress.isVisible())
        tab.training_output(record.replace(b"256", b"128"))
        self.assertEqual(tab.training_completed, 256)
        tab.training = Mock()
        tab.training.readAllStandardOutput.return_value = b""
        with tempfile.TemporaryDirectory() as folder:
            tab.stop_file = Path(folder) / "stop"
            tab.stop_training()
            self.assertTrue(tab.stop_file.exists())
            tab.training_finished(0, None)
        self.assertIn("Stopped", tab.training_progress.text())
        self.assertIn("25%", tab.training_progress.text())
        self.assertIsNone(tab.training)

    def test_training_command_selection_builds_all_requested_speed_targets(self):
        commands = training_commands(
            ("forward_backward", "turning"), ("slow", "fast"))
        self.assertEqual(len(commands), 8)
        self.assertIn((.1 / 3, 0., 0.), commands)
        self.assertIn((-.1, 0., 0.), commands)
        self.assertIn((0., 0., .4 / 3), commands)
        self.assertIn((0., 0., -.4), commands)
        custom = training_commands(
            ("forward_backward", "side_to_side", "turning"), ("fast",),
            forward_speed=.12, side_speed=.04, turn_speed=.3)
        self.assertIn((.12, 0., 0.), custom)
        self.assertIn((0., -.04, 0.), custom)
        self.assertIn((0., 0., .3), custom)
        with self.assertRaisesRegex(ValueError, "at least one"):
            training_commands((), ("fast",))

    def test_train_passes_selected_motion_families_and_speed_levels(self):
        tab = self.tab
        tab.resume_training.setChecked(False)
        tab.training_motions["forward_backward"].setChecked(False)
        tab.training_speed_levels["slow"].setChecked(False)
        tab.training_speed_levels["fast"].setChecked(False)
        tab.command[0].setValue(.12)
        tab.command[1].setValue(-.03)
        tab.command[2].setValue(.2)
        with tempfile.TemporaryDirectory() as folder, patch.object(QProcess, "start") as start:
            tab.policy_path.setText(str(Path(folder) / "policy.json"))
            tab.train()
            self.assertTrue(tab.direction_table.isEnabled())
            arguments = start.call_args.args[1]
            self.assertNotIn("--steps", arguments)
            self.assertEqual(arguments[arguments.index("--workers") + 1], "0")
            self.assertEqual(arguments[arguments.index("--device") + 1], "auto")
            motions_index = arguments.index("--motions")
            speeds_index = arguments.index("--speed-levels")
            self.assertEqual(arguments[motions_index + 1:speeds_index],
                             ["side_to_side", "turning"])
            self.assertEqual(arguments[speeds_index + 1:speeds_index + 2], ["medium"])
            self.assertEqual(arguments[arguments.index("--forward-speed") + 1], "0.12")
            self.assertEqual(arguments[arguments.index("--side-speed") + 1], "0.03")
            self.assertEqual(arguments[arguments.index("--turn-speed") + 1], "0.2")
        tab.training_finished(0, None)
        self.assertFalse(tab.direction_table.isEnabled())
        tab.stop_file = None

    @unittest.skipUnless(importlib.util.find_spec("stable_baselines3")
                         and importlib.util.find_spec("mujoco"), "Optional RL dependencies required")
    def test_real_training_can_stop_and_resume_from_checkpoint(self):
        tab = self.tab
        tab.continuous_training.setChecked(False)
        tab.resume_training.setChecked(False)
        tab.training_workers.setValue(1)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "policy.json"
            tab.policy_path.setText(str(path))
            tab.training_steps.setValue(2048)
            tab.train()
            self.assertTrue(tab.training_progress.isVisible())
            self.assertEqual(tab.training_progress.value(), 0)
            deadline = time.monotonic() + 90
            while (tab.training is not None and tab.training_completed < 512
                   and time.monotonic() < deadline):
                QTest.qWait(50)
            self.assertIsNotNone(tab.training, tab.log.toPlainText())
            self.assertGreaterEqual(tab.training_completed, 512, tab.log.toPlainText())
            tab.stop_training()
            deadline = time.monotonic() + 90
            while tab.training is not None and time.monotonic() < deadline:
                QTest.qWait(50)
            self.assertIsNone(tab.training, tab.log.toPlainText())
            self.assertTrue(path.is_file(), tab.log.toPlainText())
            self.assertLess(tab.training_progress.value(), 2048)
            self.assertIn("Stopped", tab.training_progress.text())
            checkpoint = path.with_name(path.name + ".ppo.zip")
            self.assertTrue(checkpoint.is_file())
            previous_steps = json.loads(path.read_text(encoding="utf-8"))["training_steps"]

            tab.resume_training.setChecked(True)
            tab.training_steps.setValue(512)
            tab.train()
            deadline = time.monotonic() + 90
            while tab.training is not None and time.monotonic() < deadline:
                QTest.qWait(50)
            self.assertIsNone(tab.training, tab.log.toPlainText())
            self.assertEqual(tab.training_progress.value(), 512)
            self.assertIn("Training complete", tab.training_progress.text())
            self.assertIn("100%", tab.training_progress.text())
            continued_steps = json.loads(path.read_text(encoding="utf-8"))["training_steps"]
            self.assertEqual(continued_steps, previous_steps + 512)

    def test_continuous_progress_has_no_total_or_integer_ceiling(self):
        tab = self.tab
        tab.training_output((PROGRESS_PREFIX + json.dumps({
            "completed": 3_000_000_000, "total": None, "phase": "evaluating",
            "device": "cpu", "workers": 2, "steps_per_second": 123.4,
            "best_selection": .81,
            "best_return": 10.5,
        }) + "\n").encode())
        self.assertIn("3,000,000,000 steps", tab.training_progress.text())
        self.assertIn("Evaluating", tab.training_progress.text())
        self.assertNotIn("%", tab.training_progress.text())
        self.assertIn("2 CPU workers", tab.training_details.text())
        self.assertIn("Best selection: 0.81", tab.training_details.text())

    def test_shutdown_waits_for_safe_export_without_killing_process(self):
        tab = self.tab
        process = tab.training = Mock()
        process.state.return_value = QProcess.ProcessState.Running
        process.waitForFinished.side_effect = lambda _timeout: setattr(tab, "training", None)
        with tempfile.TemporaryDirectory() as folder:
            tab.stop_file = Path(folder)/"stop"
            tab.shutdown()
            self.assertTrue(tab.stop_file.exists())
        process.waitForFinished.assert_called_once_with(100)
        process.kill.assert_not_called()


if __name__ == "__main__":
    unittest.main()
