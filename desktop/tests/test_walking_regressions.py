"""Regression cases for collapsed policies and false walking success."""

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
from simulation.environment import (
    WalkingEnv,
    contact_states,
    foot_contact_speeds,
    gait_pattern_terms,
)
from simulation.model import LEGS
from simulation.policy import (
    FRAME_SIZE,
    PERIOD,
    ObservationHistory,
    advance_gait_phase,
    projected_gravity,
)
from simulation.policy_runner import PolicyRunner
from simulation.runtime import SimulationManager
from simulation.training_runtime import StopRequest, evaluate, selection_score

APP = QApplication.instance() or QApplication([])


class GaitRegressionTests(unittest.TestCase):
    def test_rotation_about_planted_toe_is_not_slip(self):
        def velocity(_model, _data, _kind, _geom, result, _local):
            result[:] = [0., 1., 0., -.1, 0., 0.]
        sim = SimpleNamespace(
            floor_id=0, model=None,
            mj=SimpleNamespace(mjtObj=SimpleNamespace(mjOBJ_GEOM=0), mj_objectVelocity=velocity),
            data=SimpleNamespace(ncon=1, geom_xpos=np.zeros((2, 3)), contact=[
                SimpleNamespace(geom1=0, geom2=1, pos=np.array([0., 0., .1]))]))
        self.assertAlmostEqual(foot_contact_speeds(sim, {"foot": np.array([1])})["foot"], 0.)

    def test_self_collision_does_not_count_as_ground_contact(self):
        sim = SimpleNamespace(floor_id=0, data=SimpleNamespace(ncon=2, contact=[
            SimpleNamespace(geom1=1, geom2=2), SimpleNamespace(geom1=0, geom2=3)]))
        contacts = contact_states(sim, {"a": np.array([1]), "b": np.array([3])})
        self.assertEqual(contacts, {"a": False, "b": True})

    def test_duty_cycle_uses_contact_history_and_static_pair_is_not_trot(self):
        contacts = {leg: leg in ("front_right", "back_left") for leg in LEGS}
        positions = {leg: np.array([0., 0., 0. if contacts[leg] else .04]) for leg in LEGS}
        _score, _slip, balanced = gait_pattern_terms(
            contacts, positions, positions, 40, .1,
            contact_counts=dict.fromkeys(LEGS, 20), alternations=4)
        self.assertEqual(balanced["duty_error"], 0.)
        _score, _slip, frozen = gait_pattern_terms(
            contacts, positions, positions, 40, .1,
            contact_counts={leg: 40*contacts[leg] for leg in LEGS})
        self.assertEqual(frozen["duty_error"], .5)
        self.assertEqual(frozen["diagonal_coherence"], 0.)

    def test_diagonal_pair_must_follow_alternating_phase(self):
        contacts = {leg: leg in ("front_right", "back_left") for leg in LEGS}
        positions = {leg: np.array([0., 0., 0. if contacts[leg] else .04]) for leg in LEGS}
        aligned = gait_pattern_terms(contacts, positions, positions, 40, .1,
                                    phase=np.pi/2, alternations=4)[0]
        wrong_phase = gait_pattern_terms(contacts, positions, positions, 40, .1,
                                        phase=3*np.pi/2, alternations=4)[0]
        self.assertGreater(aligned, wrong_phase)


class RewardRegressionTests(unittest.TestCase):
    def test_grounded_reset_and_survival_beat_immediate_collapse(self):
        env = WalkingEnv(randomize=False)
        self.addCleanup(env.close)
        env.reset(options={"command": (.1, 0., 0.)})
        self.assertGreater(env.sim.data.ncon, 0)
        self.assertLess(env.nominal_height, .14)
        initial = env.sim.data.qpos.copy()
        total = 0.
        for _ in range(env.max_steps):
            _, reward, fallen, _, _ = env.step(np.zeros(12))
            self.assertFalse(fallen)
            self.assertGreater(reward, 0.)
            total += reward
        env.reset(options={"command": (.1, 0., 0.)})
        np.testing.assert_array_equal(initial, env.sim.data.qpos)
        self.assertEqual(env.sim.data.time, 0.)
        with patch.object(env.sim, "metrics", return_value={"height": .04, "tilt": 0.}):
            _, collapse, fallen, _, _ = env.step(np.zeros(12))
        self.assertTrue(fallen)
        self.assertLess(collapse, 0.)
        self.assertGreater(total, collapse)

    def test_motion_tracking_pays_more_than_remaining_stationary(self):
        env = WalkingEnv(randomize=False)
        self.addCleanup(env.close)

        def reward(displacement):
            env.reset(options={"command": (.1, 0., 0.)})
            def move(_count):
                env.sim.data.body("base").xpos[:] += displacement
            with patch.object(env.sim, "step", side_effect=move):
                return env.step(np.zeros(12))[1]

        self.assertGreater(reward(np.array([.1*PERIOD, 0., 0.])), reward(np.zeros(3)))

    def test_clock_and_history_match_runtime_for_four_steps(self):
        env = WalkingEnv(randomize=False)
        self.addCleanup(env.close)
        expected, _ = env.reset(options={"command": (.1, 0., 0.)})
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
        for _ in range(4):
            manager.feedback()
            runner.tick()
            np.testing.assert_allclose(policy.predict.call_args.args[0], expected, atol=1e-6)
            runner.result("command", True, "applied")
            expected, *_ = env.step(np.zeros(12))
        np.testing.assert_allclose(expected[-2:],
                                   [np.sin(runner.gait_phase), np.cos(runner.gait_phase)], atol=1e-6)
        runner.imu[next(iter(runner.imu))] = (np.zeros(3), 0., 0)
        manager.feedback()  # Fresh samples replace old samples only at newer stamps.
        runner.imu[next(iter(runner.imu))] = (np.zeros(3), 0., 0)
        runner.tick()
        self.assertIsNone(runner.owner)

    def test_stale_joint_sample_does_not_freeze_command_action_or_clock(self):
        env = WalkingEnv(randomize=False)
        self.addCleanup(env.close)
        env.reset(options={"command": (0., 0., 0.)})
        env.randomize = True
        env.stale_probability = 1.
        env.command = np.array([.1, 0., 0.])
        env.gait_phase = advance_gait_phase(0., env.command)
        obs = env._observe(np.full(12, .2))
        np.testing.assert_allclose(obs[-FRAME_SIZE+24:-FRAME_SIZE+36], .2)
        np.testing.assert_allclose(obs[-FRAME_SIZE+36:-FRAME_SIZE+39], [.1, 0., 0.])
        np.testing.assert_allclose(obs[-2:], [np.sin(env.gait_phase), np.cos(env.gait_phase)])


class EvaluationRegressionTests(unittest.TestCase):
    def test_early_fall_still_owes_full_command_horizon(self):
        env = SimpleNamespace(commands=((.1, 0., 0.),), max_steps=200,
                              reset=Mock(return_value=(None, {})),
                              step=Mock(return_value=(None, -5., True, False,
                                                      {"progress": .005})))
        agent = SimpleNamespace(predict=Mock(return_value=(np.zeros(12), None)))
        result = evaluate(agent, env, StopRequest(), episodes=1)
        self.assertEqual(result["expected_progress"], 1.)
        self.assertLessEqual(result["progress_percent"], 1)
        self.assertEqual(result["fall_free_percent"], 0)

    def test_survival_cannot_be_outbid_by_unbounded_progress(self):
        falling = {"progress_percent": 100000, "fall_free_percent": 0}
        standing = {"progress_percent": 0, "fall_free_percent": 100}
        self.assertGreater(selection_score(standing), selection_score(falling))

    def test_ignored_yaw_fails_turning_gate(self):
        env = SimpleNamespace(commands=((0., 0., .4),), max_steps=1,
                              reset=Mock(return_value=(None, {})),
                              step=Mock(return_value=(None, 1., False, True,
                                                      {"yaw_progress": 0.})))
        agent = SimpleNamespace(predict=Mock(return_value=(np.zeros(12), None)))
        result = evaluate(agent, env, StopRequest(), episodes=1)
        self.assertEqual(result["per_command"][0]["yaw_progress_percent"], 0)
        self.assertFalse(result["gates"]["turning"])

    def test_turn_only_training_can_pass_progress_gates(self):
        env = SimpleNamespace(commands=((0., 0., .4),), max_steps=1,
                              reset=Mock(return_value=(None, {})),
                              step=Mock(return_value=(None, 1., False, True,
                                                      {"yaw_progress": .4*PERIOD})))
        agent = SimpleNamespace(predict=Mock(return_value=(np.zeros(12), None)))
        result = evaluate(agent, env, StopRequest(), episodes=1)
        self.assertTrue(result["gates"]["turning"])
        self.assertTrue(result["gates"]["directional_progress"])
        self.assertTrue(result["gates"]["every_direction"])

    def test_history_padding_and_gravity_ignore_world_heading(self):
        history = ObservationHistory()
        initial = history.append(np.zeros(FRAME_SIZE))
        np.testing.assert_array_equal(initial, np.zeros(4*FRAME_SIZE))
        following = history.append(np.ones(FRAME_SIZE))
        np.testing.assert_array_equal(following[:-FRAME_SIZE], np.zeros(3*FRAME_SIZE))
        np.testing.assert_array_equal(following[-FRAME_SIZE:], np.ones(FRAME_SIZE))
        np.testing.assert_allclose(projected_gravity([0, 0, np.sqrt(.5), np.sqrt(.5)]), [0, 0, -1])


if __name__ == "__main__":
    unittest.main()
