"""A new run can start from a policy trained with an older trot prior."""

import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from simulation.policy import Policy, gait_prior_contract  # noqa: E402

DESKTOP = Path(__file__).resolve().parents[1]
ENVIRONMENT = dict(os.environ, PYTHONPATH=str(DESKTOP))


def train(output, *extra, steps=512):
    return subprocess.run(
        [sys.executable, "-m", "simulation.train", "--output", str(output), "--workers", "1",
         "--steps", str(steps), "--checkpoint-steps", "512", "--eval-steps", "100000",
         "--eval-episodes", "1", "--motions", "forward_backward", "--speed-levels", "fast",
         *extra],
        env=ENVIRONMENT, capture_output=True, text=True, timeout=240)


class WarmStartTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.folder = tempfile.TemporaryDirectory()
        cls.source = Path(cls.folder.name)/"old"/"walk.json"
        result = train(cls.source)
        assert result.returncode == 0, result.stdout + result.stderr
        # Pretend the source was trained with the previous trot prior.
        document = json.loads(cls.source.read_text(encoding="utf-8"))
        document["gait_prior"] = {**document["gait_prior"], "version": 5}
        cls.source.write_text(json.dumps(document), encoding="utf-8")
        cls.source_steps = document["training_steps"]

    @classmethod
    def tearDownClass(cls):
        cls.folder.cleanup()

    def test_older_prior_loads_only_for_warm_start(self):
        with self.assertRaisesRegex(ValueError, "older gait prior"):
            Policy(self.source)
        self.assertTrue(Policy(self.source, any_gait_prior=True).gait_prior)

    def test_new_run_copies_the_actor_and_uses_the_current_prior(self):
        output = Path(self.folder.name)/"new"/"walk.json"
        result = train(output, "--init-from", str(self.source))
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("Warm-starting a new run from the PPO checkpoint", result.stdout)
        policy = Policy(output)
        self.assertEqual(policy.document["gait_prior"], gait_prior_contract())
        self.assertEqual(policy.document["training_steps"], self.source_steps + 512)
        # Same widths as the source; the weights moved on from the copied ones.
        source = Policy(self.source, any_gait_prior=True)
        self.assertEqual([len(b) for _, b in policy.layers], [len(b) for _, b in source.layers])

    def test_policy_without_checkpoint_copies_the_actor_only(self):
        import shutil
        folder = Path(self.folder.name)/"json-only"
        folder.mkdir()
        source = folder/"walk.json"
        shutil.copy(self.source, source)
        output = Path(self.folder.name)/"from-json"/"walk.json"
        result = train(output, "--init-from", str(source))
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("no PPO checkpoint beside it", result.stdout)
        self.assertEqual(Policy(output).document["gait_prior"], gait_prior_contract())

    def test_warm_start_cannot_resume_or_use_a_missing_file(self):
        output = Path(self.folder.name)/"bad"/"walk.json"
        result = train(output, "--init-from", str(self.source), "--resume")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("cannot be combined with --resume", result.stderr)
        result = train(output, "--init-from", str(Path(self.folder.name)/"missing.json"))
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("no policy JSON found", result.stderr)


class NewRunButtonTests(unittest.TestCase):
    def setUp(self):
        from PySide6.QtWidgets import QApplication

        from tabs.simulation.mujoco_tab import MuJoCoTab

        self.app = QApplication.instance() or QApplication([])
        self.tab = MuJoCoTab()
        self.tab.render_enabled.setChecked(False)
        self.folder = tempfile.TemporaryDirectory()
        self.previous = Path(self.folder.name)/"walk.json"
        self.previous.write_text("{}", encoding="utf-8")

    def tearDown(self):
        from PySide6.QtCore import QEvent

        self.tab.shutdown()
        self.tab.close()
        self.tab.deleteLater()
        self.app.sendPostedEvents(None, QEvent.Type.DeferredDelete)
        self.folder.cleanup()

    def launched_arguments(self):
        from PySide6.QtCore import QProcess

        with patch.object(QProcess, "start") as start:
            self.tab.train()
        self.tab.training = None
        return start.call_args.args[1]

    def test_new_run_starts_from_the_previous_policy(self):
        self.tab.policy_path.setText(str(self.previous))
        with patch("time.strftime", return_value="run-test-warm"):
            self.tab.new_training_run()
        try:
            self.assertEqual(self.tab.warm_start_path(), self.previous.resolve())
            self.assertIn("starts from the policy", self.tab.run_state.text())
            arguments = self.launched_arguments()
            index = arguments.index("--init-from")
            self.assertEqual(Path(arguments[index+1]), self.previous.resolve())
            self.assertNotIn("--resume", arguments)
            # Unticked, the new run starts from random weights.
            self.tab.warm_start.setChecked(False)
            self.assertIsNone(self.tab.warm_start_path())
            self.assertNotIn("--init-from", self.launched_arguments())
        finally:
            folder = Path(self.tab.policy_path.text()).parent
            for item in folder.glob(".stop-*"):
                item.unlink()
            if folder.name == "run-test-warm" and folder.is_dir() and not any(folder.iterdir()):
                folder.rmdir()


if __name__ == "__main__":
    unittest.main()
