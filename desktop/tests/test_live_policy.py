"""Read-only live policy scoring: tracking, net directional progress and sweep repetition."""

import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from simulation.live_policy import LivePolicyEvaluation, command_tracking
from simulation.policy import PERIOD


class FakeBody:
    def __init__(self):
        self.xpos = np.zeros(3)
        self.xmat = np.eye(3).ravel()


class FakeEnv:
    """Minimal read-only environment with a constant body velocity per step."""

    def __init__(self, velocity, yaw=0., steps_per_episode=1, fall_at_step=None,
                 gait_info=None):
        body = FakeBody()
        self.sim = SimpleNamespace(data=SimpleNamespace(
            body=lambda name: body, qvel=np.zeros(6)))
        self.body = body
        self.command = np.zeros(3)
        self.velocity = np.asarray(velocity, dtype=float)
        self.yaw = yaw
        self.steps_per_episode = steps_per_episode
        self.max_steps = steps_per_episode
        self.fall_at_step = fall_at_step
        self.gait_info = dict(gait_info or {})
        self.steps = 0
        self.resets = []
        self.close = Mock()

    def reset(self, *, seed=None, options=None):
        self.resets.append((seed, tuple(options["command"])))
        self.command = np.asarray(options["command"], dtype=float)
        self.steps = 0
        return np.zeros(41), {}

    def step(self, action):
        self.body.xpos[:] += self.velocity * PERIOD
        self.sim.data.qvel[5] = self.yaw
        self.steps += 1
        terminated = self.fall_at_step == self.steps
        truncated = self.steps >= self.steps_per_episode
        return np.zeros(41), 1., terminated, truncated, dict(self.gait_info)


class FakePolicy:
    document = {"training_steps": 7}

    def predict(self, observation):
        return np.zeros(12)


class LivePolicyTests(unittest.TestCase):
    def evaluation(self, env, commands=((.1, 0., 0.),), episodes=1, seed=5):
        return LivePolicyEvaluation(FakePolicy(), env, commands, seed=seed, episodes=episodes)

    def test_exact_tracking_repeats_full_sweep_and_resets_to_nominal(self):
        env = FakeEnv((.1, 0., 0.), steps_per_episode=2)
        evaluation = self.evaluation(env, episodes=2)
        self.assertEqual(env.resets, [(5, (.1, 0., 0.))])
        self.assertEqual(evaluation.total_episodes, 2)
        for _ in range(3):
            self.assertIsNone(evaluation.advance())
        result = evaluation.advance()
        self.assertEqual(result["mean_return"], 2.)
        self.assertEqual(result["fall_free_percent"], 100)
        self.assertEqual(result["tracking_percent"], 100)
        self.assertEqual(result["speed_ratio_percent"], 100)
        self.assertEqual(result["progress_percent"], 100)
        self.assertAlmostEqual(result["net_progress"], .1 * PERIOD * 4)
        self.assertAlmostEqual(result["expected_progress"], .1 * PERIOD * 4)
        self.assertEqual(result["episodes"], 2)
        self.assertAlmostEqual(result["mean_speed"], .1)
        self.assertAlmostEqual(result["target_speed"], .1)
        self.assertEqual(env.resets, [(5, (.1, 0., 0.)), (6, (.1, 0., 0.)),
                                      (5, (.1, 0., 0.))])
        # The sweep restarts on its own until a newer checkpoint replaces it.
        self.assertIsNone(evaluation.advance())
        self.assertIsNone(evaluation.advance())
        self.assertIsNone(evaluation.advance())
        self.assertEqual(evaluation.advance()["tracking_percent"], 100)
        evaluation.close()
        env.close.assert_called_once_with()

    def test_partial_metrics_are_available_during_a_sweep(self):
        env = FakeEnv((.08, 0., 0.), steps_per_episode=2)
        evaluation = self.evaluation(env, ((.08, 0., 0.),), episodes=2)
        evaluation.advance()
        self.assertAlmostEqual(evaluation.partial_tracking, 100.)
        self.assertAlmostEqual(evaluation.partial_speed, .08)
        self.assertEqual(evaluation.partial_progress, 100)
        self.assertEqual(evaluation.completed_episodes, 0)

    def test_gait_metrics_are_aggregated_only_for_moving_commands(self):
        env = FakeEnv((.1, 0., 0.), gait_info={
            "diagonal_coherence": .75, "foot_slip": .02, "cadence_hz": 2.1,
            "body_oscillation": .2, "duty_error": .05})
        evaluation = self.evaluation(env, ((.1, 0., 0.), (0., 0., 0.)), episodes=1)
        self.assertIsNone(evaluation.advance())
        result = evaluation.advance()
        self.assertEqual(result["gait_percent"], 75)
        self.assertAlmostEqual(result["foot_slip"], .02)
        self.assertAlmostEqual(result["cadence_hz"], 2.1)
        self.assertAlmostEqual(result["body_oscillation"], .2)
        self.assertAlmostEqual(result["duty_error"], .05)
        self.assertEqual(result["per_command"][0]["gait_percent"], 75)
        self.assertIsNone(result["per_command"][1]["gait_percent"])
        evaluation.close()

    def test_per_command_breakdown_covers_every_direction(self):
        env = FakeEnv((.1, 0., 0.))
        evaluation = self.evaluation(env, ((.1, 0., 0.), (0., 0., 0.)), episodes=1)
        self.assertEqual([row["command"] for row in evaluation.per_command_rows()],
                         [[.1, 0., 0.], [0., 0., 0.]])
        self.assertEqual([row["episodes"] for row in evaluation.per_command_rows()], [0, 0])
        self.assertIsNone(evaluation.advance())
        partial = evaluation.per_command_rows()
        self.assertEqual([row["episodes"] for row in partial], [1, 0])
        self.assertEqual(partial[0]["tracking_percent"], 100)
        self.assertEqual(partial[0]["progress_percent"], 100)
        self.assertAlmostEqual(partial[0]["net_progress"], .1 * PERIOD)
        self.assertIsNone(partial[1]["progress_percent"])
        result = evaluation.advance()
        self.assertEqual([row["command"] for row in result["per_command"]],
                         [[.1, 0., 0.], [0., 0., 0.]])
        self.assertEqual([row["episodes"] for row in result["per_command"]], [1, 1])
        self.assertLess(result["per_command"][1]["tracking_percent"], 100)
        self.assertEqual(result["per_command"][0]["progress_percent"], 100)
        self.assertIsNone(result["per_command"][1]["progress_percent"])

    def test_slow_walking_reduces_tracking_and_speed_ratio(self):
        env = FakeEnv((.02, 0., 0.))
        result = self.evaluation(env).advance()
        self.assertAlmostEqual(result["tracking_percent"],
                           round(100 * math.exp(-.08**2 / .05**2)))
        self.assertEqual(result["speed_ratio_percent"], 20)
        self.assertEqual(result["progress_percent"], 20)
        self.assertAlmostEqual(result["net_progress"], .02 * PERIOD)
        self.assertAlmostEqual(result["mean_speed"], .02)
        self.assertAlmostEqual(result["target_speed"], .1)

    def test_moving_the_wrong_way_gives_negative_net_progress(self):
        env = FakeEnv((-.1, 0., 0.))
        result = self.evaluation(env).advance()
        self.assertEqual(result["speed_ratio_percent"], 100)  # magnitude only
        self.assertEqual(result["progress_percent"], -100)
        self.assertAlmostEqual(result["net_progress"], -.1 * PERIOD)

    def test_zero_command_has_no_speed_ratio_but_still_tracks(self):
        env = FakeEnv((0., 0., 0.))
        result = self.evaluation(env, ((0., 0., 0.),)).advance()
        self.assertEqual(result["tracking_percent"], 100)
        self.assertEqual(result["speed_ratio_percent"], None)
        self.assertIsNone(result["progress_percent"])
        self.assertEqual(result["net_progress"], 0.)
        self.assertEqual(result["standstill_drift"], 0.)
        self.assertEqual(result["mean_speed"], 0.)

    def test_yaw_error_is_included_in_tracking(self):
        env = FakeEnv((0., 0., 0.), yaw=.4)
        perfect = self.evaluation(env, ((0., 0., .4),)).advance()
        self.assertEqual(perfect["tracking_percent"], 100)
        env = FakeEnv((0., 0., 0.), yaw=0.)
        wrong_direction = self.evaluation(env, ((0., 0., .4),)).advance()
        self.assertAlmostEqual(wrong_direction["tracking_percent"],
                           round(100 * math.exp(-.4**2 / .2**2)))

    def test_falls_reduce_fall_free_percentage(self):
        env = FakeEnv((.1, 0., 0.), steps_per_episode=2, fall_at_step=1)
        evaluation = self.evaluation(
            env, ((.1, 0., 0.), (0., .05, 0.)), episodes=1)
        self.assertIsNone(evaluation.advance())
        result = evaluation.advance()
        self.assertEqual(result["fall_free_percent"], 0)
        self.assertEqual(result["episodes"], 2)
        self.assertEqual(env.resets[1][1], (0., .05, 0.))

    def test_invalid_commands_and_empty_episodes_are_rejected(self):
        env = FakeEnv((0., 0., 0.))
        with self.assertRaisesRegex(ValueError, "at least one episode"):
            self.evaluation(env, episodes=0)
        with self.assertRaisesRegex(ValueError, "invalid evaluation commands"):
            self.evaluation(env, ((float("nan"), 0., 0.),))

    def test_body_frame_helper_reads_only_simulation_state(self):
        env = FakeEnv((.1, .05, 0.), yaw=.4)
        env.command = np.asarray((.1, .05, .4))
        env.body.xpos[:] = np.asarray((.1, .05, 0.)) * PERIOD
        env.sim.data.qvel[5] = .4
        before = np.zeros(3)
        (tracking, speed, target, progress, expected,
         drift) = command_tracking(env.sim.data, env.command, before)
        self.assertAlmostEqual(tracking, 1.)
        self.assertAlmostEqual(speed, math.hypot(.1, .05))
        self.assertAlmostEqual(target, math.hypot(.1, .05))
        self.assertAlmostEqual(progress, math.hypot(.1, .05) * PERIOD)
        self.assertAlmostEqual(expected, math.hypot(.1, .05) * PERIOD)
        self.assertEqual(drift, 0.)

    def test_from_policy_requires_saved_evaluation_commands(self):
        with patch("simulation.policy.Policy") as policy:
            policy.return_value.document = {}
            with self.assertRaisesRegex(ValueError, "no saved evaluation commands"):
                LivePolicyEvaluation.from_policy("policy.json", None)


if __name__ == "__main__":
    unittest.main()
