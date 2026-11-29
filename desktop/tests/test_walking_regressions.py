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
    STAND_HEIGHT,
    WalkingEnv,
    contact_states,
    foot_contact_speeds,
    gait_pattern_terms,
)
from simulation.model import LEGS
from simulation.policy import (
    COMMAND_SCALE,
    FRAME_SIZE,
    PERIOD,
    ObservationHistory,
    advance_gait_phase,
    projected_gravity,
)
from simulation.policy_runner import PolicyRunner
from simulation.policy_sweep import PolicySweep
from simulation.runtime import SimulationManager
from simulation.training import CommandSampler
from simulation.training_runtime import StopRequest, deployment_gates, evaluate, selection_score

APP = QApplication.instance() or QApplication([])

HEALTHY_GAIT = {"gait_percent": 90, "foot_slip": 0., "body_oscillation": 0.,
                "fall_free_percent": 100, "duty_error": 0., "cadence_error_fraction": 0.}
HEALTHY_TRANSITIONS = {"transitions": [{"pass": True}], "transitions_expected": 1}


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
    def test_phase_transition_uses_command_from_elapsed_interval(self):
        env = WalkingEnv(randomize=False, curriculum=True)
        self.addCleanup(env.close)
        env.reset(seed=1)
        old_command = env.command.copy()
        old_phase = env.gait_phase
        env.steps = env.command_segment_steps - 1
        env.command_sampler.stage = 1
        obs, *_ = env.step(np.zeros(12))
        expected = advance_gait_phase(old_phase, old_command)
        self.assertFalse(np.array_equal(env.command, old_command))
        self.assertAlmostEqual(env.gait_phase, expected)
        np.testing.assert_allclose(obs[-2:], [np.sin(expected), np.cos(expected)])

    def test_grounded_reset_and_survival_beat_immediate_collapse(self):
        env = WalkingEnv(randomize=False)
        self.addCleanup(env.close)
        env.reset(options={"command": (0., 0., 0.)})
        self.assertGreater(env.sim.data.ncon, 0)
        # Settled on the floor at the stand, not the airborne spawn height.
        self.assertAlmostEqual(env.nominal_height, STAND_HEIGHT, delta=.005)
        initial = env.sim.data.qpos.copy()
        total = 0.
        for _ in range(env.max_steps):
            _, reward, fallen, _, _ = env.step(np.zeros(12))
            self.assertFalse(fallen)
            self.assertGreater(reward, 0.)
            total += reward
        env.reset(options={"command": (0., 0., 0.)})
        np.testing.assert_array_equal(initial, env.sim.data.qpos)
        self.assertEqual(env.sim.data.time, 0.)
        with patch.object(env.sim, "metrics", return_value={"height": .04, "tilt": 0.}):
            _, collapse, fallen, _, _ = env.step(np.zeros(12))
        self.assertTrue(fallen)
        self.assertLess(collapse, 0.)
        self.assertGreater(total, collapse)

    def test_randomized_reset_starts_from_the_grounded_stand(self):
        # randomize_dynamics calls mj_setConst, which used to overwrite the state
        # with the airborne model default (~0.16 m) and a wrong reference height.
        grounded = WalkingEnv(randomize=False)
        self.addCleanup(grounded.close)
        grounded.reset(options={"command": (0., 0., 0.)})
        env = WalkingEnv(randomize=True)
        self.addCleanup(env.close)
        for seed in range(3):
            env.reset(seed=seed, options={"command": (0., 0., 0.)})
            self.assertAlmostEqual(env.nominal_height, grounded.nominal_height, delta=.003)
            self.assertGreater(env.sim.data.ncon, 0)

    def test_falling_never_beats_staying_up_under_exploration_noise(self):
        env = WalkingEnv(randomize=True)
        self.addCleanup(env.close)
        rng = np.random.default_rng(0)
        for command in ((0., 0., 0.), (.1, 0., 0.)):
            env.reset(seed=0, options={"command": command})
            for _ in range(40):
                _, reward, fallen, _, _ = env.step(rng.normal(0., .6, 12))
                if fallen:
                    self.assertLess(reward, 0.)
                    break
                # A surviving step must never be worth less than ending the episode.
                self.assertGreaterEqual(reward, 0., command)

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
        manager.control_boundary.disconnect(runner.tick)  # Drive this parity test explicitly.
        for _ in range(4):
            manager.feedback()
            runner.tick()
            np.testing.assert_allclose(policy.predict.call_args.args[0], expected, atol=1e-6)
            runner.result("command", True, "applied")
            expected, *_ = env.step(np.zeros(12))
        np.testing.assert_allclose(expected[-2:],
                                   [np.sin(runner.gait_phase), np.cos(runner.gait_phase)], atol=1e-6)
        # An IMU sample received a second before the runner's watchdog clock
        # (simulated time here) is stale and must stop the policy.
        runner.imu[next(iter(runner.imu))] = (np.zeros(3), runner._now()-1., 0)
        manager.feedback()  # Fresh samples replace old samples only at newer stamps.
        runner.imu[next(iter(runner.imu))] = (np.zeros(3), runner._now()-1., 0)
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
        np.testing.assert_allclose(obs[-FRAME_SIZE+36:-FRAME_SIZE+39],
                                   np.multiply([.1, 0., 0.], COMMAND_SCALE))
        np.testing.assert_allclose(obs[-2:], [np.sin(env.gait_phase), np.cos(env.gait_phase)])


class EvaluationRegressionTests(unittest.TestCase):
    def test_standstill_yaw_and_small_command_overspeed_fail_gates(self):
        moving = {**HEALTHY_GAIT, "command": [0., .05/6, 0.], "progress_percent": 100,
                  "translation_velocity_error": 0., "yaw_velocity_error": 0.,
                  "cross_track_velocity": 0.}
        stand = {"fall_free_percent": 100, "command": [0., 0., 0.], "progress_percent": None,
                 "translation_velocity_error": 0., "yaw_velocity_error": 0.}
        result = {**HEALTHY_TRANSITIONS, "commands_evaluated": 2, "per_command": [moving, stand],
                  "progress_percent": 100, "fall_free_percent": 100,
                  "standstill_drift": 0., "gait_percent": 90,
                  "foot_slip": 0., "body_oscillation": 0.}
        self.assertTrue(deployment_gates(result)["pass"])
        spinning = {**stand, "yaw_velocity_error": 1.}
        self.assertFalse(deployment_gates({**result, "per_command": [moving, spinning]})[
            "velocity_tracking"])
        triple_speed = {**moving, "progress_percent": 300,
                        "translation_velocity_error": .05/3}
        self.assertFalse(deployment_gates({**result, "per_command": [triple_speed, stand]})[
            "overspeed"])
        turn = {"command": [0., 0., .02], "progress_percent": None,
                "yaw_progress_percent": 300, "translation_velocity_error": 0.,
                "yaw_velocity_error": .04}
        self.assertFalse(deployment_gates({**result, "per_command": [moving, turn]})[
            "overspeed"])

    def test_velocity_gate_rejects_overspeed_sideways_drift_and_missing_data(self):
        row = {**HEALTHY_GAIT, "command": [.1, 0., 0.], "progress_percent": 100,
               "translation_velocity_error": .01, "yaw_velocity_error": .01,
               "cross_track_velocity": 0.}
        result = {**HEALTHY_TRANSITIONS, "commands_evaluated": 1,
                  "per_command": [row], "progress_percent": 100,
                  "fall_free_percent": 100, "standstill_drift": 0., "gait_percent": 90,
                  "foot_slip": 0., "body_oscillation": 0.}
        self.assertTrue(deployment_gates(result)["pass"])
        for change in ({"progress_percent": 500, "translation_velocity_error": .4},
                       {"translation_velocity_error": .08},
                       {"yaw_velocity_error": .2},
                       {"translation_velocity_error": None}):
            self.assertFalse(deployment_gates({**result, "per_command": [{**row, **change}]})[
                "velocity_tracking"])

    def test_curriculum_does_not_exceed_selected_slow_band(self):
        sampler = CommandSampler(speed_levels=("slow",), curriculum=True)
        rng = np.random.default_rng(42)
        for stage in (1, 2, 3, 4):
            sampler.stage = stage
            for _ in range(500):
                command = sampler.sample(rng)
                self.assertTrue(all(abs(value) <= limit + 1e-12
                                    for value, limit in zip(command, sampler.metadata()["limits"])))

    def test_slow_command_rejects_large_cross_track_drift(self):
        row = {"command": [.05/6, 0., 0.], "progress_percent": 100,
               "translation_velocity_error": .024, "yaw_velocity_error": 0.,
               "cross_track_velocity": .024}
        result = {"commands_evaluated": 1, "per_command": [row], "progress_percent": 100,
                  "fall_free_percent": 100, "standstill_drift": 0., "gait_percent": 90,
                  "foot_slip": 0., "body_oscillation": 0.}
        self.assertFalse(deployment_gates(result)["cross_track"])
        self.assertTrue(deployment_gates({**result, "per_command": [
            {**row, "cross_track_velocity": .002}]})["cross_track"])
        self.assertFalse(deployment_gates({**result, "per_command": [
            {**row, "cross_track_velocity": None}]})["cross_track"])

    def test_cross_track_metric_uses_fixed_world_direction_for_straight_command(self):
        env = WalkingEnv(randomize=False)
        self.addCleanup(env.close)
        env.reset(options={"command": (.05/6, 0., 0.)})
        direction = env.command_world/np.linalg.norm(env.command_world)
        side = np.array([-direction[1], direction[0]])
        displacement = np.array([*(side*.024*PERIOD), 0.])
        def move(_count):
            env.sim.data.body("base").xpos[:] += displacement
        with patch.object(env.sim, "step", side_effect=move):
            info = env.step(np.zeros(12))[-1]
        self.assertAlmostEqual(info["cross_track_velocity"], .024)

    def test_opposite_drift_between_episodes_does_not_cancel(self):
        samples = iter((.024, -.024))
        env = SimpleNamespace(commands=((.05/6, 0., 0.),), max_steps=1,
                              reset=Mock(return_value=(None, {})))
        env.step = Mock(side_effect=lambda _action: (None, 1., False, True,
                        {"cross_track_velocity": next(samples)}))
        agent = SimpleNamespace(predict=Mock(return_value=(np.zeros(12), None)))
        result = evaluate(agent, env, StopRequest(), episodes=2)
        self.assertAlmostEqual(result["per_command"][0]["cross_track_velocity"], .024)
        self.assertFalse(result["gates"]["cross_track"])

    def test_reset_during_published_command_discards_old_physics_budget(self):
        for at_boundary in (False, True):
            with self.subTest(at_boundary=at_boundary):
                env = WalkingEnv(randomize=False)
                self.addCleanup(env.close)
                manager = SimulationManager()
                manager.engine = env.sim
                manager._feedback_time = manager.clock()
                start = manager._last
                queued = []
                def enqueue_once():
                    if not queued:
                        queued.append(manager._queue(lambda: None, position=True))
                manager.position_published.connect(lambda _id, _stamp: manager.reset(grounded=True))
                if at_boundary:
                    manager.control_boundary.connect(enqueue_once)
                else:
                    enqueue_once()
                with patch("simulation.runtime.time.monotonic", return_value=start+.064):
                    manager.tick()
                self.assertEqual(manager.clock(), 0.)
                self.assertEqual(manager._remaining, 0.)

    def test_gui_tick_splits_physics_and_applies_commands_at_control_boundaries(self):
        manager = SimulationManager()
        data = SimpleNamespace(time=0.)
        applied = []
        def step(count):
            data.time += count*.001
        manager.engine = SimpleNamespace(data=data, model=SimpleNamespace(
            opt=SimpleNamespace(timestep=.001)), step=step)
        manager._last = manager._feedback_time = 0.
        boundaries = []
        def feedback():
            manager._feedback_time = manager.clock()
            boundaries.append(manager.clock())
            manager.control_boundary.emit()
        manager.feedback = feedback
        manager.control_boundary.connect(lambda: manager._queue(
            lambda: applied.append(manager.clock())))
        for tick in range(1, 25):
            with patch("simulation.runtime.time.monotonic", return_value=tick*.016):
                manager.tick()
        np.testing.assert_allclose(boundaries, np.arange(1, 8)*PERIOD, atol=1e-9)
        np.testing.assert_allclose(applied, boundaries, atol=1e-9)

    def test_runner_consumes_each_simulated_boundary_before_physics_continues(self):
        env = WalkingEnv(randomize=False)
        self.addCleanup(env.close)
        env.reset(options={"command": (.1, 0., 0.)})
        manager = SimulationManager()
        manager.engine = env.sim
        manager.servo_limits._bounds.update(env.sim.profile["servo_bounds"])
        manager._feedback_time = manager.clock()
        policy = SimpleNamespace(document={"schema_version": 3, "signature": env.sim.signature},
                                 nominal=env.sim.initial, bounds=env.sim.bounds,
                                 observation_size=188, bounded_command=np.asarray,
                                 predict=Mock(return_value=np.zeros(12)))
        runner = PolicyRunner(manager)
        self.addCleanup(runner.stop)
        with patch("simulation.policy_runner.Policy", return_value=policy):
            runner.start("test", "unused.json", command=(.1, 0., 0.))
        runner.timer.stop()
        applied = []
        manager.position_published.connect(lambda _id, stamp: applied.append(stamp/1e9))
        initial_time = manager._last
        for tick in range(1, 25):
            with patch("simulation.runtime.time.monotonic", return_value=initial_time+tick*.016):
                manager.tick()
        self.assertEqual(policy.predict.call_count, 7)
        np.testing.assert_allclose(applied, np.arange(1, 8)*PERIOD, atol=1e-9)
        self.assertEqual(runner.owner, "test")

    def test_visual_sweep_first_interval_matches_training_from_grounded_reset(self):
        training = WalkingEnv(randomize=False)
        self.addCleanup(training.close)
        expected_observation, _ = training.reset(options={"command": (.1, 0., 0.)})
        from simulation.engine import Simulation
        manager = SimulationManager()
        manager.engine = Simulation(height=.3)
        manager.servo_limits._bounds.update(manager.engine.profile["servo_bounds"])
        policy = SimpleNamespace(
            document={"schema_version": 3, "signature": manager.engine.signature,
                      "training_commands": [[.1, 0., 0.]]},
            nominal=manager.engine.initial, bounds=manager.engine.bounds,
            observation_size=188, bounded_command=np.asarray, gait_prior=True,
            predict=Mock(return_value=np.zeros(12)))
        sweep = PolicySweep(manager)
        self.addCleanup(sweep.stop)
        with patch("simulation.policy_sweep.Policy", return_value=policy), \
                patch("simulation.policy_runner.Policy", return_value=policy):
            sweep.start("test", "unused.json", seconds=1.)
            sweep.runner.timer.stop()
            self.assertEqual(manager.clock(), 0.)
            self.assertEqual(policy.predict.call_count, 1)
            np.testing.assert_allclose(policy.predict.call_args.args[0], expected_observation, atol=1e-6)
            self.assertIsNotNone(sweep.runner.pending)
            start = manager._last
            with patch("simulation.runtime.time.monotonic", return_value=start+PERIOD):
                manager.tick()
        training.step(np.zeros(12))
        self.assertAlmostEqual(manager.clock(), PERIOD)
        np.testing.assert_allclose(manager.engine.data.qpos, training.sim.data.qpos, atol=1e-8)
        np.testing.assert_allclose(manager.engine.data.qvel, training.sim.data.qvel, atol=1e-8)
        self.assertEqual(sweep.stats["steps"], 1)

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
