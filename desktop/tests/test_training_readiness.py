"""Behavioral regressions for directional locomotion and deployment readiness."""

import math
import os
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from PySide6.QtWidgets import QApplication
from simulation.environment import DIAGONAL_PAIRS, WalkingEnv, gait_pattern_terms
from simulation.model import LEGS
from simulation.policy import (
    COMMAND_SCALE,
    PERIOD,
    DirectionCommand,
    advance_gait_phase,
    quaternion_heading,
)
from simulation.policy_runner import PolicyRunner
from simulation.runtime import SimulationManager
from simulation.training_runtime import (
    StopRequest,
    deployment_gates,
    evaluate,
    evaluate_transitions,
    transition_scenarios,
)

APP = QApplication.instance() or QApplication([])


class DirectionTests(unittest.TestCase):
    def test_heading_correction_preserves_world_intent_after_unintended_turn(self):
        controller = DirectionCommand()
        controller.resolve((.1, 0., 0.), 0.)
        corrected = controller.resolve((.1, 0., 0.), math.pi/2)
        np.testing.assert_allclose(corrected, (0., -.1, 0.), atol=1e-8)
        # The body-frame correction maps back to the original world direction.
        rotation = np.array([[0., -1.], [1., 0.]])
        np.testing.assert_allclose(rotation @ corrected[:2], [.1, 0.], atol=1e-8)
        np.testing.assert_allclose(controller.resolve((.1, 0., .4), math.pi/2), [.1, 0., .4])
        # Exiting a deliberate turn establishes a new straight heading.
        np.testing.assert_allclose(controller.resolve((.1, 0., 0.), math.pi/2), [.1, 0., 0.])

    def test_quaternion_heading_wrap_and_normalization(self):
        heading = quaternion_heading([0., 0., 2*math.sin(1.2), 2*math.cos(1.2)])
        self.assertAlmostEqual(heading, 2.4)
        controller = DirectionCommand()
        controller.resolve((.1, 0., 0.), math.pi-.01)
        corrected = controller.resolve((.1, 0., 0.), -math.pi+.01)
        self.assertAlmostEqual(np.linalg.norm(corrected[:2]), .1)
        self.assertLess(abs(corrected[1]), .003)

    def test_training_exposes_corrected_command_and_matches_its_tracking_reward(self):
        env = WalkingEnv(randomize=False)
        self.addCleanup(env.close)
        env.reset(options={"command": (.1, 0., 0.)})
        # Rotate the entire robot 90 degrees without changing commanded intent.
        env.sim.data.qpos[3:7] = [math.sqrt(.5), 0., 0., math.sqrt(.5)]
        env.sim.mj.mj_forward(env.sim.model, env.sim.data)
        obs = env._observation(env.sim.positions, env.sim.positions, np.zeros(12))
        expected = env.direction_command.resolve(env.command, math.pi/2)
        np.testing.assert_allclose(obs[-47+36:-47+39], expected*np.asarray(COMMAND_SCALE),
                                   atol=1e-5)
        delta = np.array([*env.command_world, 0.])*PERIOD
        with patch.object(env.sim, "step", side_effect=lambda _: env.sim.data.body("base").xpos.__iadd__(delta)):
            info = env.step(np.zeros(12))[-1]
        self.assertLess(info["translation_velocity_error"], .001)

    def test_runtime_and_training_receive_identical_correction_after_a_turn(self):
        env = WalkingEnv(randomize=False)
        self.addCleanup(env.close)
        initial, _ = env.reset(options={"command": (.1, 0., 0.)})
        manager = SimulationManager()
        manager.engine = env.sim
        manager.servo_limits._bounds.update(env.sim.profile["servo_bounds"])
        manager.publish_joint_command = Mock(return_value="command")
        policy = SimpleNamespace(document={"schema_version": 3, "signature": env.sim.signature},
                                 nominal=env.sim.initial, bounds=env.sim.bounds,
                                 observation_size=188, bounded_command=np.asarray,
                                 predict=Mock(return_value=np.zeros(12)))
        runner = PolicyRunner(manager)
        self.addCleanup(runner.stop)
        with patch("simulation.policy_runner.Policy", return_value=policy):
            runner.start("test", "unused.json", command=(.1, 0., 0.))
        runner.timer.stop()
        manager.control_boundary.disconnect(runner.tick)
        manager.feedback()
        runner.tick()
        np.testing.assert_allclose(policy.predict.call_args.args[0], initial, atol=1e-6)
        runner.result("command", True, "applied")
        env.sim.data.qpos[3:7] = [math.sqrt(.5), 0., 0., math.sqrt(.5)]
        env.sim.data.time = PERIOD
        env.sim.mj.mj_forward(env.sim.model, env.sim.data)
        env.gait_phase = advance_gait_phase(env.gait_phase, env.command)
        expected = env._observation(env.sim.positions, env.sim.positions, np.zeros(12))
        manager.feedback()
        runner.tick()
        np.testing.assert_allclose(policy.predict.call_args.args[0], expected, atol=1e-6)


class LocomotionRewardTests(unittest.TestCase):
    def test_zero_net_translation_or_yaw_cannot_earn_a_locomotion_bonus(self):
        env = WalkingEnv(randomize=False, episode_seconds=8.)
        self.addCleanup(env.close)
        for command in ((.1, 0., 0.), (0., 0., .4), (.1, 0., .4)):
            def episode(pattern):
                env.reset(options={"command": command})
                direction = np.array([*env.command_world, 0.])
                directions = iter(pattern)

                def move(_):
                    sign = next(directions)
                    env.sim.data.body("base").xpos[:] += direction*PERIOD*sign
                    env.sim.data.qvel[5] = command[2]*sign

                with patch.object(env.sim, "step", side_effect=move):
                    return sum(env.step(np.zeros(12))[1] for _ in range(env.max_steps))

            with self.subTest(command=command):
                idle = episode([0]*env.max_steps)
                travel = episode([1]*env.max_steps)
                self.assertGreater(travel, idle)
                for half_cycle in (1, 5, 10, 20, 40, 80):
                    pattern = ([1]*half_cycle + [-1]*half_cycle)*(env.max_steps//(2*half_cycle))
                    oscillation = episode(pattern)
                    self.assertLessEqual(oscillation, idle, (command, half_cycle))

    def test_gait_reward_requires_recent_alternations(self):
        contacts = {leg: leg in DIAGONAL_PAIRS[0] for leg in LEGS}
        positions = {leg: np.array([0., 0., 0. if contacts[leg] else .04]) for leg in LEGS}
        kwargs = {"contact_counts": dict.fromkeys(LEGS, 20), "phase": math.pi/2}
        static = gait_pattern_terms(contacts, positions, positions, 40, .1, alternations=0, **kwargs)
        alternating = gait_pattern_terms(contacts, positions, positions, 40, .1, alternations=4, **kwargs)
        self.assertGreater(alternating[0], static[0])
        self.assertEqual(static[2]["diagonal_coherence"], 0.)

    def test_swing_clearance_is_phase_locked_and_measured_from_ground(self):
        contacts = dict.fromkeys(LEGS, False)
        positions = {leg: np.array([0., 0., .02]) for leg in LEGS}
        kwargs = {"contact_counts": dict.fromkeys(LEGS, 20), "phase": math.pi/2}
        low = gait_pattern_terms(contacts, positions, positions, 40, .1,
                                 alternations=2, **kwargs)[2]["swing_clearance"]
        raised = {leg: value.copy() for leg, value in positions.items()}
        for leg in ("back_right", "front_left"):
            raised[leg][2] += .05
        high = gait_pattern_terms(contacts, raised, positions, 40, .1,
                                  alternations=2, **kwargs)[2]["swing_clearance"]
        self.assertGreater(high, low)

    def test_stopped_footfall_pattern_loses_its_old_cadence_credit(self):
        env = WalkingEnv(randomize=False)
        self.addCleanup(env.close)
        env.reset(options={"command": (.1, 0., 0.)})
        with patch("simulation.environment.foot_contact_speeds", return_value={}):
            for step in range(80):
                env.steps = step
                pair = DIAGONAL_PAIRS[(step//10) % 2]
                with patch.object(env, "_contacts", return_value={leg: leg in pair for leg in LEGS}):
                    _, _, details = env._gait_terms(.1)
            self.assertGreater(details["measured_cadence_hz"], 0.)
            for step in range(80, 131):
                env.steps = step
                with patch.object(env, "_contacts", return_value={leg: leg in pair for leg in LEGS}):
                    _, _, details = env._gait_terms(.1)
        self.assertEqual(details["measured_cadence_hz"], 0.)
        self.assertEqual(details["diagonal_coherence"], 0.)


class AcceptanceTests(unittest.TestCase):
    def passing(self):
        row = {"command": [.1, 0., 0.], "progress_percent": 100,
               "translation_velocity_error": 0., "yaw_velocity_error": 0., "cross_track_velocity": 0.,
               "fall_free_percent": 100, "gait_percent": 90, "foot_slip": .01,
               "body_oscillation": .1, "duty_error": .05, "cadence_error_fraction": .1}
        return {"per_command": [dict(row) for _ in range(20)], "commands_evaluated": 20,
                "progress_percent": 100, "fall_free_percent": 100, "gait_percent": 90,
                "foot_slip": .01, "body_oscillation": .1, "standstill_drift": 0.,
                "transitions": [{"pass": True}], "transitions_expected": 1}

    def test_one_bad_direction_cannot_hide_in_aggregate(self):
        self.assertTrue(deployment_gates(self.passing())["pass"])
        for key, value, gate in (("fall_free_percent", 0, "fall_free"),
                                 ("gait_percent", 0, "diagonal_gait"),
                                 ("foot_slip", .1, "foot_slip"),
                                 ("body_oscillation", 1., "body_oscillation"),
                                 ("duty_error", .5, "duty_cycle"),
                                 ("cadence_error_fraction", 1., "cadence")):
            for bad in (value, None, float("nan")):
                with self.subTest(key=key, value=bad):
                    result = self.passing()
                    result["per_command"][0][key] = bad
                    self.assertFalse(deployment_gates(result)[gate])
                    self.assertFalse(deployment_gates(result)["pass"])

    def test_missing_failed_or_partial_transitions_fail_closed(self):
        for changes in ({"transitions": []}, {"transitions_expected": 2},
                        {"transitions": [{"pass": False}]}):
            self.assertFalse(deployment_gates({**self.passing(), **changes})["pass"])

    def test_sideways_oscillation_within_episode_does_not_cancel(self):
        values = iter((.03, -.03))
        env = SimpleNamespace(commands=((.01, 0., 0.),), max_steps=2,
                              reset=Mock(return_value=(None, {})),
                              step=Mock(side_effect=lambda _: (None, 1., False, False,
                                        {"cross_track_velocity": next(values)})))
        agent = SimpleNamespace(predict=Mock(return_value=(np.zeros(12), None)))
        result = evaluate(agent, env, StopRequest(), episodes=1)
        self.assertAlmostEqual(result["per_command"][0]["cross_track_velocity"], .03)
        self.assertFalse(result["gates"]["cross_track"])


class TrackingTransitionEnv:
    """A controllable dynamics fixture: perfect tracking, stuck, late or falling."""

    def __init__(self, behavior="track"):
        self.behavior = behavior
        self.max_steps = 200
        self.resets = 0
        self.changes = []
        self.total = 0
        self.elapsed = 0
        self.command = np.zeros(3)

    def reset(self, *, seed, options):
        self.resets += 1
        self.total = 0
        self.set_command(options["command"])
        return self.command.copy(), {}

    def set_command(self, command):
        self.elapsed = 0
        self.command = np.array(command)
        self.changes.append(self.command.copy())
        return self.command.copy()

    def step(self, action):
        self.elapsed += 1
        self.total += 1
        track = self.behavior == "track" or (self.behavior == "late" and self.elapsed > 30)
        speed = np.linalg.norm(self.command[:2])
        yaw = abs(self.command[2])
        drift = .001 if self.behavior == "drift" else 0.
        info = {"translation_velocity_error": 0. if track else speed,
                "yaw_velocity_error": 0. if track else yaw,
                "progress": speed*PERIOD if track else 0.,
                "yaw_progress": yaw*PERIOD if track else 0.,
                "standstill_drift": drift if not speed and not yaw else 0.}
        return self.command.copy(), 1., self.behavior == "fall", self.total >= self.max_steps, info


class TransitionTests(unittest.TestCase):
    def run_scenario(self, behavior="track", stop=None, heartbeat=lambda: None):
        env = TrackingTransitionEnv(behavior)
        scenarios = transition_scenarios(((.1, 0., 0.), (-.1, 0., 0.)))
        agent = SimpleNamespace(predict=Mock(return_value=(np.zeros(12), None)))
        result = evaluate_transitions(agent, env, stop or StopRequest(), scenarios,
                                      seed=42, episodes=1, heartbeat=heartbeat)
        self.assertEqual(env.max_steps, 200)
        return result, env

    def test_reverse_and_stop_preserve_physics_and_measure_tracking(self):
        rows, env = self.run_scenario()
        self.assertEqual(env.resets, 1)
        self.assertEqual(len(env.changes), 3)
        self.assertTrue(rows[0]["pass"])
        self.assertEqual(len(rows[0]["segments"]), 3)
        for segment in rows[0]["segments"]:
            self.assertAlmostEqual(segment["settling_seconds"], PERIOD)

    def test_stuck_late_falling_and_drifting_policies_fail(self):
        for behavior in ("stuck", "late", "fall", "drift"):
            with self.subTest(behavior=behavior):
                rows, _ = self.run_scenario(behavior)
                self.assertFalse(rows[0]["pass"])

    def test_interrupted_transition_is_not_an_evaluation_result(self):
        stop = StopRequest()
        rows, _ = self.run_scenario(stop=stop, heartbeat=lambda: setattr(stop, "reason", "test"))
        self.assertIsNone(rows)

    def test_enabled_motion_families_determine_probe_coverage(self):
        plans = transition_scenarios(((.1, 0., 0.), (0., .05, 0.), (0., 0., .4)))
        self.assertEqual({row["name"] for row in plans}, {
            "axis_0_reverse_stop", "axis_1_reverse_stop", "axis_2_reverse_stop",
            "change_direction", "enter_exit_turn"})

    def test_real_environment_command_change_preserves_state_and_history(self):
        env = WalkingEnv(randomize=False)
        self.addCleanup(env.close)
        env.reset(options={"command": (.1, 0., 0.)})
        obs, *_ = env.step(np.zeros(12))
        qpos = env.sim.data.qpos.copy()
        phase, elapsed = env.gait_phase, env.sim.data.time
        changed = env.set_command((-.1, 0., 0.))
        np.testing.assert_array_equal(env.sim.data.qpos, qpos)
        self.assertEqual(env.sim.data.time, elapsed)
        self.assertEqual(env.gait_phase, phase)
        np.testing.assert_array_equal(changed[:-47], obs[:-47])
        np.testing.assert_allclose(changed[-47+36:-47+39], np.multiply([-.1, 0., 0.], COMMAND_SCALE))


if __name__ == "__main__":
    unittest.main()
