"""Continuous commands, controller safety, and training coverage without hardware."""

# ruff: noqa: E402 -- set the desktop import path before importing application code.
import importlib.util
import json
import os
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from controller_input.policy_control import velocity_command
from PySide6.QtCore import QSettings
from simulation.model import SERVOS
from simulation.policy import COMMAND_SCALE, Policy
from simulation.training import CURRICULUM_STAGES, CommandSampler
from tabs.controller import ControllerTab
from test_controller import FakeManager, FakeMonitor, dispose


class MappingTests(unittest.TestCase):
    def setUp(self):
        self.config = {"x": [2, "inverted"], "y": [0, "signed"],
                       "limits": [.1, .05, .4], "deadzone": .2}

    def test_selectable_axes_radial_deadzone_and_diagonal_direction(self):
        self.assertEqual(velocity_command((.1, .9, -.1), set(), self.config), (0., 0., 0.))
        np.testing.assert_allclose(velocity_command((0, .9, -.6), set(), self.config), [.05, 0, 0])
        x, y, _ = velocity_command((1, 0, -1), set(), self.config)
        self.assertAlmostEqual(x, y)
        self.assertAlmostEqual((x/.1)**2 + (y/.05)**2, 1.)
        self.assertLessEqual(np.hypot(x, y), .1)

    def test_triggers_centered_unipolar_and_reversed(self):
        for mode, rest, half, full in (("trigger_centered", -1., 0., 1.),
                                       ("trigger_unipolar", 0., .5, 1.),
                                       ("trigger_reversed", 1., 0., -1.)):
            config = {"left": [0, mode], "right": [1, mode], "deadzone": 0.}
            with self.subTest(mode=mode):
                self.assertEqual(velocity_command((rest, rest), set(), config), (0., 0., 0.))
                self.assertAlmostEqual(velocity_command((half, rest), set(), config)[2], .2)
                self.assertAlmostEqual(velocity_command((rest, full), set(), config)[2], -.4)
                self.assertEqual(velocity_command((full, full), set(), config)[2], 0.)

    def test_buttons_and_analog_turn_combine_with_translation_and_clamp(self):
        self.config.update(turn=[1, "signed"], left_button="button:0", right_button="button:1")
        command = velocity_command((0, .6, -1), set(), self.config)
        np.testing.assert_allclose(command, [.1, 0., .2])
        self.assertEqual(velocity_command((0, 1, -1), {"button:0"}, self.config)[2], .4)
        self.assertEqual(velocity_command((0, 0, -1), {"button:1"}, self.config)[2], -.4)
        self.assertEqual(velocity_command((0, 0, 0), {"button:0", "button:1"}, self.config)[2], 0.)

    def test_invalid_missing_axes_and_neutral(self):
        for axes in ((0, 0), (0, 0, float("nan")), (0, 0, 2)):
            with self.subTest(axes=axes), self.assertRaises(ValueError):
                velocity_command(axes, set(), self.config)
        with self.assertRaises(ValueError):
            velocity_command((-1,), set(), {"left": [0, "trigger_unipolar"]})
        self.assertEqual(velocity_command((0, 0, 0), set(), self.config), (0., 0., 0.))

    def test_zero_translation_limits_disable_only_their_components(self):
        config = {"x": [0, "signed"], "y": [1, "signed"],
                  "limits": [0., .05, 0.], "deadzone": 0.}
        self.assertEqual(velocity_command((1., .4), set(), config), (0., .02, 0.))
        self.assertEqual(velocity_command((1., 0.), set(), config), (0., 0., 0.))
        config["limits"] = [0., 0., 0.]
        self.assertEqual(velocity_command((1., 1.), set(), config), (0., 0., 0.))


class TrainingCoverageTests(unittest.TestCase):
    def test_continuous_directions_speeds_combined_commands_and_neutral(self):
        sampler = CommandSampler()
        rng = np.random.default_rng(42)
        commands = np.array([sampler.sample(rng) for _ in range(10000)])
        normalized = commands / sampler.limits
        radii = np.linalg.norm(normalized[:, :2], axis=1)
        self.assertTrue(np.all(radii <= 1. + 1e-12))
        self.assertTrue(np.all(abs(normalized[:, 2]) <= 1.))
        self.assertTrue(np.any(np.all(commands == 0, axis=1)))
        combined = commands[np.all(commands != 0, axis=1)]
        self.assertGreater(len(combined), 4000)
        self.assertEqual(len(set(map(tuple, np.sign(combined)))), 8)
        angles = np.arctan2(combined[:, 1], combined[:, 0])
        self.assertTrue(np.all(np.histogram(angles, bins=16, range=(-np.pi, np.pi))[0] > 50))
        self.assertTrue(np.all(np.histogram(radii[radii > 0], bins=10, range=(0, 1))[0] > 300))
        self.assertGreater(len(np.unique(radii)), 5000)
        probes = np.asarray(sampler.evaluation_commands())
        self.assertTrue(np.any(np.all(probes == 0, axis=1)))
        self.assertTrue(np.any(np.all(probes != 0, axis=1)))
        self.assertTrue(np.all(np.linalg.norm(probes[:, :2] / sampler.limits[:2], axis=1) <= 1.))

    def test_curriculum_is_opt_in_and_evaluation_probes_stay_fixed(self):
        default = CommandSampler()
        curriculum = CommandSampler(curriculum=True)
        self.assertFalse(default.curriculum)
        self.assertEqual(default.sample_count, 0)
        self.assertEqual(default.evaluation_commands(), curriculum.evaluation_commands())

    def test_curriculum_requires_competence_and_preserves_evaluation_probes(self):
        from simulation.training import CURRICULUM_WINDOW

        sampler = CommandSampler(curriculum=True)
        rng = np.random.default_rng(7)
        probes = sampler.evaluation_commands()
        # Time and repeated failures cannot unlock harder commands.
        for _ in range(6000):
            self.assertEqual(sampler.sample(rng), (0., 0., 0.))
            sampler.record_outcome(False, 0., 0.)
        self.assertEqual(sampler.stage, 0)
        for _ in range(CURRICULUM_WINDOW):
            sampler.record_outcome(True, 0., 0.)
        self.assertEqual(sampler.stage, 0)  # surviving while drifting is not standing
        for _ in range(CURRICULUM_WINDOW):
            sampler.record_outcome(True, 1., 0.)
        self.assertEqual(sampler.stage, 1)
        forward = np.array([sampler.sample(rng) for _ in range(100)])
        self.assertTrue(np.all(forward[:, 0] > 0))
        self.assertTrue(np.all(forward[:, 1:] == 0))
        for _ in range(CURRICULUM_WINDOW):
            sampler.record_outcome(True, 0., 0.)
        self.assertEqual(sampler.stage, 1)
        for _ in range(CURRICULUM_WINDOW):
            sampler.record_outcome(True, .9, .8)
        self.assertEqual(sampler.stage, 2)
        translation = np.array([sampler.sample(rng) for _ in range(200)])
        self.assertTrue(np.all(translation[:, 2] == 0))
        self.assertTrue(np.any(np.all(translation[:, :2] != 0, axis=1)))
        restored = CommandSampler(curriculum=True)
        restored.restore(sampler.state())
        self.assertEqual(restored.state(), sampler.state())
        for _ in range(CURRICULUM_WINDOW):
            sampler.record_outcome(True, .9, .8)
        self.assertEqual(sampler.stage, 3)
        turns = np.array([sampler.sample(rng) for _ in range(500)])
        self.assertTrue(np.any(turns[:, 2] != 0))
        self.assertTrue(np.all(abs(turns[:, 2]) <= sampler.limits[2]*2/3))
        for _ in range(CURRICULUM_WINDOW):
            sampler.record_outcome(True, .9, .8)
        self.assertEqual(sampler.stage, len(CURRICULUM_STAGES)-1)
        full = np.array([sampler.sample(rng) for _ in range(500)])
        self.assertTrue(np.any(abs(full[:, 2]) > sampler.limits[2]*2/3))
        self.assertEqual(sampler.evaluation_commands(), probes)

    def test_disabled_families_and_selected_bands(self):
        sampler = CommandSampler(("forward_backward", "turning"), ("medium",),
                                 forward_speed=.12, turn_speed=.3)
        rng = np.random.default_rng(4)
        commands = np.array([sampler.sample(rng) for _ in range(1000)])
        self.assertTrue(np.all(commands[:, 1] == 0))
        for axis, maximum in ((0, .12), (2, .3)):
            nonzero = abs(commands[commands[:, axis] != 0, axis]) / maximum
            self.assertTrue(np.all((nonzero >= 1/3) & (nonzero <= 2/3)))
        np.testing.assert_allclose(sampler.metadata()["limits"], [.08, 0., .2])

    @unittest.skipUnless(importlib.util.find_spec("mujoco") and importlib.util.find_spec("gymnasium"),
                         "Optional simulation dependencies required")
    def test_environment_resamples_in_episode_and_reset_is_seeded(self):
        from simulation.environment import WalkingEnv

        env = WalkingEnv(randomize=False)
        try:
            self.assertFalse(env.command_sampler.curriculum)
            first, _ = env.reset(seed=17)
            second, _ = env.reset(seed=17)
            np.testing.assert_array_equal(first, second)
            env.steps = 39
            with patch.object(env.command_sampler, "sample", return_value=(.02, -.01, .1)):
                obs, *_ = env.step(np.zeros(12))
            np.testing.assert_allclose(obs[-47+36:-47+39], np.multiply([.02, -.01, .1], COMMAND_SCALE))
        finally:
            env.close()


class PolicyMetadataTests(unittest.TestCase):
    def policy(self, doc):
        policy = Policy.__new__(Policy)
        policy.document = doc
        return policy

    def test_continuous_and_mixed_legacy_metadata_support_directional_actions(self):
        for doc in ({"command_space": CommandSampler().metadata()},
                    {"training_commands": [[.1, .02, .3], [-.08, -.04, -.2]]}, {}):
            policy = self.policy(doc)
            self.assertGreater(policy.command_for_action("policy_forward")[0], 0)
            self.assertLess(policy.command_for_action("policy_turn_right")[2], 0)
            bounded = policy.bounded_command([1., 1., 1.])
            self.assertAlmostEqual(bounded[0], bounded[1])
            self.assertLessEqual(np.linalg.norm(bounded[:2] / policy.command_limits()[:2]), 1.)

    def test_unsupported_actions_and_corrupt_metadata(self):
        policy = self.policy({"command_space": CommandSampler(("turning",)).metadata()})
        with self.assertRaises(ValueError):
            policy.command_for_action("policy_forward")
        np.testing.assert_array_equal(policy.bounded_command([.1, .05, 0]), [0, 0, 0])
        for limits in ([float("nan"), .05, .4], [.5, .05, .4], [1, 2], [-.1, 0, 0]):
            with self.subTest(limits=limits), self.assertRaises(ValueError):
                self.policy({"command_space": {"version": 1, "sampling": "continuous_ellipse",
                                               "limits": limits}}).command_limits()


class ControllerPolicyTests(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.manager = FakeManager()
        self.addCleanup(dispose, self.manager)
        self.monitor = FakeMonitor()
        self.axes, self.pressed = (0., 0.), set()
        self.monitor.read_state = lambda: (self.axes, self.pressed)
        self.tab = ControllerTab(ros_manager=self.manager, monitor=self.monitor,
                                 settings=QSettings(str(Path(self.folder.name) / "settings.ini"),
                                                    QSettings.Format.IniFormat))
        self.addCleanup(dispose, self.tab)
        self.addCleanup(self.tab.close)
        self.monitor.select(1)
        panel = self.tab.policy_panel
        panel.path.addItem("Test policy", "test-policy.json")
        panel.path.setCurrentIndex(1)
        panel.axes["x"][0].setCurrentIndex(1)
        panel.axes["y"][0].setCurrentIndex(2)
        panel.buttons["left_button"].setCurrentIndex(1)
        panel.enabled.setChecked(True)
        self.policy = Policy.__new__(Policy)
        self.policy.document = {"schema_version": 1, "command_space": CommandSampler().metadata()}
        self.policy.nominal = np.zeros(12)
        self.policy.bounds = np.asarray([self.tab.policy_runner.limits.bounds[s] for s in SERVOS])
        patcher = patch("simulation.policy_runner.Policy", return_value=self.policy)
        patcher.start()
        self.addCleanup(patcher.stop)

    def start(self):
        self.tab._policy_tick()
        self.axes = (.5, .5)
        self.pressed = {"button:0"}
        self.tab._policy_tick()
        self.assertEqual(self.tab.policy_runner.owner, "policy_control")

    def test_policy_settings_hide_and_restore_without_losing_values(self):
        panel = self.tab.policy_panel
        conditional = panel._conditional_widgets
        self.assertFalse(panel.enabled.isHidden())
        self.assertTrue(all(not widget.isHidden() for widget in conditional))

        visible_height = panel.layout().sizeHint().height()
        panel.deadzone.setValue(.3)
        panel.enabled.setChecked(False)
        self.assertTrue(all(widget.isHidden() for widget in conditional))
        self.assertLess(panel.layout().sizeHint().height(), visible_height)
        self.assertEqual(panel.deadzone.value(), .3)
        panel.enabled.setChecked(True)
        self.assertTrue(all(not widget.isHidden() for widget in conditional))
        self.assertEqual(panel.layout().sizeHint().height(), visible_height)

        config = panel.config()
        panel.set_device(None, config, [])
        self.assertFalse(panel.enabled.isHidden())
        self.assertTrue(panel.enabled.isChecked())
        self.assertFalse(panel.isEnabled())
        self.assertTrue(all(not widget.isHidden() for widget in conditional))

    def test_action_target_selector_and_heading_follow_target_requirement(self):
        _label, action, target = self.tab.rows["button:0"]
        self.assertTrue(target.isHidden())
        self.assertTrue(self.tab.target_header.isHidden())

        for kind in ("snapshot", "sequence", "sequence_once", "policy_forward"):
            action.setCurrentIndex(action.findData(kind))
            self.assertFalse(target.isHidden(), kind)
            self.assertFalse(self.tab.target_header.isHidden(), kind)
            path = f"saved-{kind}.json"
            target.addItem("Saved target", path)
            target.setCurrentIndex(target.findData(path))
            action.setCurrentIndex(action.findData("torque_on"))
            self.assertTrue(target.isHidden(), kind)
            self.assertTrue(self.tab.target_header.isHidden(), kind)
            self.assertEqual(target.currentData(), path)
            action.setCurrentIndex(action.findData(kind))
            self.assertFalse(target.isHidden(), kind)
            self.assertEqual(target.currentData(), path)
            action.setCurrentIndex(action.findData("torque_on"))

    def test_live_changes_and_neutral_do_not_restart_runner(self):
        self.start()
        runner = self.tab.policy_runner
        started = runner.started
        self.assertTrue(np.all(runner.command > 0))
        self.axes, self.pressed = (-.7, .2), set()
        self.tab._policy_tick()
        self.assertLess(runner.command[0], 0)
        self.assertGreater(runner.command[1], 0)
        self.axes = (0., 0.)
        self.tab._policy_tick()
        np.testing.assert_array_equal(runner.command, [0, 0, 0])
        self.assertEqual(runner.started, started)
        self.assertEqual(runner.owner, "policy_control")

    def test_stop_cancels_pending_and_requires_neutral_before_restart(self):
        self.start()
        runner = self.tab.policy_runner
        runner.pending = "queued"
        self.tab._stop()
        self.assertIn("queued", self.manager.cancelled)
        np.testing.assert_array_equal(runner.command, [0, 0, 0])
        self.tab._policy_tick()
        self.assertIsNone(runner.owner)
        self.axes, self.pressed = (0., 0.), set()
        self.start()

    def test_fault_disconnect_and_torque_release_latch_until_neutral(self):
        for fault in ("invalid", "disconnect", "torque", "timeout"):
            with self.subTest(fault=fault):
                self.axes, self.pressed = (0., 0.), set()
                self.start()
                runner = self.tab.policy_runner
                if fault == "invalid":
                    self.axes = (float("nan"), 0.)
                    self.tab._policy_tick()
                elif fault == "disconnect":
                    self.monitor.select(None)
                    self.monitor.select(1)
                elif fault == "torque":
                    self.manager.torque_release_requested.emit()
                else:
                    runner.started -= 4
                    runner.tick()
                self.assertIsNone(runner.owner)
                self.axes = (.5, .5)
                self.tab._policy_tick()
                self.assertIsNone(runner.owner)

    def test_invalid_update_stops_and_wrong_owner_cannot_change_command(self):
        self.start()
        runner = self.tab.policy_runner
        before = runner.command.copy()
        runner.update_command("other", (0., 0., 0.))
        np.testing.assert_array_equal(runner.command, before)
        with self.assertRaises(ValueError):
            runner.update_command("policy_control", (float("nan"), 0., 0.))
        self.assertIsNone(runner.owner)

    def test_next_inference_receives_updated_and_neutral_velocity(self):
        self.start()
        runner = self.tab.policy_runner
        for command in ((-.04, .02, -.2), (0., 0., 0.)):
            runner.update_command("policy_control", command)
            stamp = time.time_ns()
            self.manager.message_received.emit("/saprog/joint_states", {
                "header": {"stamp": {"sec": stamp // 10**9, "nanosec": stamp % 10**9}},
                "_ros_received_at_ns": stamp, "name": list(SERVOS), "position": [0.] * 12,
            })
            runner.last_control -= 1
            with patch.object(self.policy, "predict", return_value=np.zeros(12)) as predict:
                runner.tick()
                np.testing.assert_allclose(predict.call_args.args[0][-3:], command)
            self.manager.acknowledge()

    def test_held_torque_off_button_wins_over_analog_motion(self):
        self.start()
        self.tab.profiles[self.tab.profile]["button:2"] = {"kind": "torque_off"}
        self.pressed = {"button:2"}
        self.tab._policy_tick()
        self.assertIsNone(self.tab.policy_runner.owner)
        self.axes = (0., 0.)
        self.tab._policy_tick()
        self.assertFalse(self.tab._policy_armed)

    def test_trigger_modes_persist_and_inactive_torque_release_disarms(self):
        panel = self.tab.policy_panel
        panel.axes["left"][0].setCurrentIndex(1)
        mode = panel.axes["left"][1]
        mode.setCurrentIndex(mode.findData("trigger_centered"))
        self.monitor.select(1)
        self.assertEqual(panel.config()["left"], [0, "trigger_centered"])
        # Restore non-overlapping translation before checking the idle safety gate.
        panel.axes["left"][0].setCurrentIndex(0)
        self.tab._policy_tick()
        self.assertTrue(self.tab._policy_armed)
        self.manager.torque_release_requested.emit()
        self.assertFalse(self.tab._policy_armed)
        self.axes = (.5, .5)
        self.tab._policy_tick()
        self.assertIsNone(self.tab.policy_runner.owner)

    def test_settings_restore_and_held_input_does_not_start_after_selection(self):
        saved = self.tab.policy_panel.config()
        self.monitor.select(2)
        self.assertFalse(self.tab.policy_panel.enabled.isChecked())
        self.assertIsNone(self.tab.policy_panel.config()["path"])
        self.monitor.select(1)
        self.assertEqual(self.tab.policy_panel.config(), saved)
        self.assertEqual(json.loads(self.tab.settings.value("mappings"))["guid-1"]["policy_control"], saved)
        self.axes = (.5, .5)
        self.tab._policy_tick()
        self.assertIsNone(self.tab.policy_runner.owner)


if __name__ == "__main__":
    unittest.main()
