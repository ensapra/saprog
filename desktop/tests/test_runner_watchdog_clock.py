"""The policy runner's feedback watchdog uses simulated time in simulation."""

import os
import sys
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from PySide6.QtWidgets import QApplication  # noqa: E402
from simulation.policy_runner import PolicyRunner  # noqa: E402

APP = QApplication.instance() or QApplication([])


class WatchdogClockTests(unittest.TestCase):
    def test_simulation_uses_simulated_seconds(self):
        backend = SimpleNamespace(engine=object(), clock=Mock(return_value=12.5))
        runner = PolicyRunner.__new__(PolicyRunner)
        runner.manager = SimpleNamespace(backend=backend)
        self.assertEqual(runner._now(), 12.5)
        # A bare SimulationManager (no routing wrapper) is detected the same way.
        runner.manager = backend
        self.assertEqual(runner._now(), 12.5)

    def test_hardware_and_stopped_simulation_use_wall_clock(self):
        runner = PolicyRunner.__new__(PolicyRunner)
        runner.manager = SimpleNamespace(backend=SimpleNamespace(engine=None, clock=Mock(return_value=1.)))
        before = time.monotonic()
        self.assertGreaterEqual(runner._now(), before)
        runner.manager = SimpleNamespace()  # ROS hardware manager: no engine
        self.assertGreaterEqual(runner._now(), before)


if __name__ == "__main__":
    unittest.main()
