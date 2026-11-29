"""Manual all-directions sweep: nominal resets, full probe list and real scoring."""

import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from simulation.policy_sweep import PolicySweep  # noqa: E402


class Clock:
    def __init__(self, step=.05):
        self.value = 0.
        self.step = step

    def __call__(self):
        self.value += self.step
        return self.value


def engine_fixture():
    body = SimpleNamespace(xpos=np.zeros(3), xmat=np.eye(3).ravel())
    data = SimpleNamespace(body=lambda name: body, qvel=np.zeros(6))
    engine = SimpleNamespace(data=data, reset=Mock(),
                             metrics=Mock(return_value={"height": .16, "tilt": 0.}))
    return engine, body


class SweepTests(unittest.TestCase):
    def manager_fixture(self):
        engine, body = engine_fixture()
        manager = SimpleNamespace(
            engine=engine, position_published=Mock(), feedback=Mock(),
            reset=Mock(), require_engine=Mock(return_value=engine), clock=Clock())
        return manager, engine, body

    def test_starts_with_every_saved_command_and_nominal_reset(self):
        manager, engine, _body = self.manager_fixture()
        with patch("simulation.policy_sweep.PolicyRunner") as runner_cls, \
                patch("simulation.policy_sweep.Policy") as policy_cls:
            policy_cls.return_value.document = {
                "training_commands": [[.1, 0., 0.], [0., .05, 0.], [0., 0., .4]]}
            sweep = PolicySweep(manager)
            sweep.start("simulation-sweep", "policy.json", seconds=.05)
            self.assertEqual(len(sweep.rows), 3)
            self.assertEqual([row["state"] for row in sweep.rows],
                             ["running", "pending", "pending"])
            self.assertEqual(manager.reset.call_count, 1)
            self.assertGreaterEqual(runner_cls.return_value.stop.call_count, 2)
            self.assertEqual(runner_cls.return_value.start.call_args.kwargs,
                             {"command": (.1, 0., 0.), "torque": 1023})
            sweep.stop()
            runner_cls.return_value.stop.assert_called()

    def test_cycles_directions_and_scores_measured_movement(self):
        manager, engine, body = self.manager_fixture()
        with patch("simulation.policy_sweep.PolicyRunner") as runner_cls, \
                patch("simulation.policy_sweep.Policy") as policy_cls:
            policy_cls.return_value.document = {
                "training_commands": [[.1, 0., 0.], [0., .05, 0.]]}
            runner = runner_cls.return_value
            runner.pending = "command-1"
            sweep = PolicySweep(manager)
            sweep.start("simulation-sweep", "policy.json", seconds=.05)

            body.xpos[:] += np.asarray((.1, 0., 0.)) * .05
            sweep._published("command-1", 0)
            self.assertEqual(sweep.rows[0]["state"], "done")
            self.assertEqual(sweep.rows[0]["tracking_percent"], 100)
            self.assertEqual(sweep.rows[0]["progress_percent"], 100)
            self.assertAlmostEqual(sweep.rows[0]["net_progress"], .1 * .05)
            self.assertEqual(manager.reset.call_count, 2)
            self.assertEqual(runner.start.call_count, 2)
            self.assertEqual(runner.start.call_args.kwargs["command"], (0., .05, 0.))

            runner.pending = "command-2"
            body.xpos[:] += np.asarray((0., .05, 0.)) * .05
            sweep._published("command-2", 1)
            self.assertEqual([row["state"] for row in sweep.rows], ["done", "done"])
            self.assertEqual(sweep.rows[1]["tracking_percent"], 100)
            self.assertEqual(sweep.rows[1]["progress_percent"], 100)
            self.assertAlmostEqual(sweep.rows[1]["net_progress"], .05 * .05)
            self.assertFalse(sweep.active)
            runner.stop.assert_called()

    def test_wrong_direction_movement_reports_negative_progress(self):
        manager, _engine, body = self.manager_fixture()
        with patch("simulation.policy_sweep.PolicyRunner") as runner_cls, \
                patch("simulation.policy_sweep.Policy") as policy_cls:
            policy_cls.return_value.document = {"training_commands": [[.1, 0., 0.]]}
            runner_cls.return_value.pending = "command-1"
            sweep = PolicySweep(manager)
            sweep.start("simulation-sweep", "policy.json", seconds=.05)
            body.xpos[:] += np.asarray((-.1, 0., 0.)) * .05
            sweep._published("command-1", 0)
            self.assertEqual(sweep.rows[0]["progress_percent"], -100)
            self.assertAlmostEqual(sweep.rows[0]["net_progress"], -.1 * .05)

    def test_fall_advances_to_next_direction(self):
        manager, engine, body = self.manager_fixture()
        engine.metrics.return_value = {"height": .04, "tilt": 0.}
        with patch("simulation.policy_sweep.PolicyRunner") as runner_cls, \
                patch("simulation.policy_sweep.Policy") as policy_cls:
            policy_cls.return_value.document = {"training_commands": [[.1, 0., 0.]]}
            runner_cls.return_value.pending = "command-1"
            sweep = PolicySweep(manager)
            sweep.start("simulation-sweep", "policy.json", seconds=10.)
            body.xpos[:] += np.asarray((.1, 0., 0.)) * .05
            sweep._published("command-1", 0)
            self.assertFalse(sweep.active)
            self.assertEqual(sweep.rows[0]["state"], "fell")

    def test_rejects_policy_without_saved_commands(self):
        manager, _engine, _body = self.manager_fixture()
        with patch("simulation.policy_sweep.PolicyRunner"), \
                patch("simulation.policy_sweep.Policy") as policy_cls:
            policy_cls.return_value.document = {}
            sweep = PolicySweep(manager)
            with self.assertRaisesRegex(ValueError, "no saved evaluation commands"):
                sweep.start("simulation-sweep", "policy.json")


if __name__ == "__main__":
    unittest.main()
