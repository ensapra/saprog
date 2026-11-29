"""Reward movement on request and keep the base level at the nominal stand."""

import importlib.util
import math
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from simulation.environment import (  # noqa: E402
    SEGMENT_PROGRESS_WEIGHT,
    WalkingEnv,
    command_success_gate,
    directional_progress,
    movement_deficit,
    posture_terms,
    progress_from_step,
    ramp,
    speed_error_ratio,
    stability_terms,
    standstill_drift,
    standstill_pose_penalty,
    weighted_progress,
    world_command,
)
from simulation.policy import PERIOD, gait_frequency  # noqa: E402


class MovementDeficitTests(unittest.TestCase):
    def test_zero_command_has_no_deficit(self):
        self.assertEqual(movement_deficit((0., 0., 0.), (0., 0., 0.), 0.), 0.)

    def test_ignored_translation_is_fully_penalized(self):
        self.assertEqual(movement_deficit((.1, 0., 0.), (0., 0., 0.), 0.), 1.)
        self.assertEqual(movement_deficit((.1, 0., 0.), (-.1, 0., 0.), 0.), 1.)

    def test_partial_and_excess_translation(self):
        self.assertAlmostEqual(movement_deficit((.1, 0., 0.), (.05, 0., 0.), 0.), .5)
        self.assertEqual(movement_deficit((.1, 0., 0.), (.2, 0., 0.), 0.), 0.)

    def test_wrong_yaw_direction_is_penalized(self):
        self.assertEqual(movement_deficit((0., 0., .4), (0., 0., 0.), 0.), 1.)
        self.assertEqual(movement_deficit((0., 0., .4), (0., 0., 0.), -.4), 1.)
        self.assertEqual(movement_deficit((0., 0., .4), (0., 0., 0.), .4), 0.)

    def test_combined_command_adds_both_deficits(self):
        self.assertEqual(movement_deficit((.1, 0., .4), (0., 0., 0.), 0.), 2.)
        self.assertEqual(movement_deficit((.1, 0., .4), (.1, 0., 0.), .4), 0.)

    def test_diagonal_command_uses_projection_along_request(self):
        command = (.06, .08, 0.)  # magnitude 0.1
        aligned = (.12, .16, 0.)  # same direction, more speed
        self.assertEqual(movement_deficit(command, aligned, 0.), 0.)
        self.assertAlmostEqual(movement_deficit(command, (.03, .04, 0.), 0.), .5)


class CommandSuccessTests(unittest.TestCase):
    def test_success_gate_clamps_progress_and_disables_for_standstill(self):
        self.assertEqual(command_success_gate(-1.), 0.)
        self.assertAlmostEqual(command_success_gate(.4), .4)
        self.assertEqual(command_success_gate(2.), 1.)
        self.assertEqual(command_success_gate(2., moving=False), 0.)

    def test_speed_error_tracks_requested_magnitude_not_unbounded_speed(self):
        self.assertEqual(speed_error_ratio((0., 0., .4), (.2, 0., 0.)), 0.)
        self.assertEqual(speed_error_ratio((.1, 0., 0.), (.1, 0., 0.)), 0.)
        self.assertAlmostEqual(speed_error_ratio((.1, 0., 0.), (.05, 0., 0.)), .5)
        self.assertAlmostEqual(speed_error_ratio((.1, 0., 0.), (.2, 0., 0.)), 1.)

    def test_backward_progress_is_penalized_more_than_forward_is_rewarded(self):
        self.assertEqual(weighted_progress(.5), .5)
        self.assertEqual(weighted_progress(-.5), -.75)


class DirectionalProgressTests(unittest.TestCase):
    def test_progress_is_projection_onto_commanded_direction(self):
        progress, expected = directional_progress((.1, 0., .4), (.01, .04, 0.))
        self.assertAlmostEqual(progress, .01)
        self.assertAlmostEqual(expected, .1 * PERIOD)

    def test_progress_is_signed_and_diagonal_commands_use_unit_direction(self):
        command = (.06, .08, 0.)
        displacement = np.asarray(command) * 2 * PERIOD
        progress, expected = directional_progress(command, displacement)
        self.assertAlmostEqual(progress, .2 * PERIOD)
        self.assertAlmostEqual(expected, .1 * PERIOD)
        backward, _ = directional_progress(command, -displacement)
        self.assertAlmostEqual(backward, -.2 * PERIOD)

    def test_yaw_only_command_has_no_translation_progress(self):
        self.assertEqual(directional_progress((0., 0., .4), (.01, 0., 0.)), (0., 0.))

    def test_world_command_uses_pose_at_reset(self):
        yaw_90 = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
        np.testing.assert_allclose(world_command((.1, 0., 0.), yaw_90), (0., .1), atol=1e-9)
        np.testing.assert_allclose(world_command((.1, 0., 0.)), (.1, 0.))

    def test_pure_translation_uses_world_command_after_turning(self):
        yaw_90 = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
        heading = world_command((.1, 0., 0.), yaw_90)
        progress, expected = progress_from_step((.1, 0., 0.), yaw_90,
                                                np.array([0., .01, 0.]), heading)
        self.assertAlmostEqual(progress, .01)
        self.assertAlmostEqual(expected, .1 * PERIOD)

    def test_standstill_drift_applies_only_to_zero_command(self):
        self.assertAlmostEqual(standstill_drift((0., 0., 0.), (.03, .04, 0.)), .05)
        self.assertEqual(standstill_drift((.1, 0., 0.), (.03, .04, 0.)), 0.)


class StabilityTests(unittest.TestCase):
    def test_ramp_is_clipped(self):
        self.assertEqual(ramp(-1., 0., 1.), 0.)
        self.assertAlmostEqual(ramp(.5, 0., 1.), .5)
        self.assertEqual(ramp(2., 0., 1.), 1.)

    def test_stability_penalty_grows_before_the_hard_fall_threshold(self):
        safe, safe_near = stability_terms(.16, .16, .1, 0., np.zeros(2))
        risky, risky_near = stability_terms(.09, .16, .7, .2, np.full(2, 1.))
        self.assertGreater(risky, safe)
        self.assertGreater(risky_near, safe_near)

    def test_upright_bonus_can_be_gated_without_hiding_tilt_penalty(self):
        full = posture_terms(np.eye(3), .2, 0., upright_gate=1.)
        gated = posture_terms(np.eye(3), .2, 0., upright_gate=.5)
        self.assertLess(gated, full)
        self.assertGreater(gated, posture_terms(np.diag([1., 1., -1.]), .2, 0., upright_gate=.5))

    def test_turning_progress_uses_body_frame(self):
        yaw_90 = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
        command = (.1, 0., .4)
        progress, expected = progress_from_step(command, yaw_90,
                                                np.array([0., .01, 0.]))
        self.assertAlmostEqual(progress, .01)
        self.assertAlmostEqual(expected, .1 * PERIOD)


class PostureTests(unittest.TestCase):
    def test_level_base_scores_above_tilted_and_flipped(self):
        upright = posture_terms(np.eye(3), 0., 0.)
        tilted = posture_terms(np.eye(3), .5, 0.)
        flipped = posture_terms(np.diag([1., -1., -1.]), math.pi, 0.)
        self.assertGreater(upright, tilted)
        self.assertGreater(tilted, flipped)

    def test_roll_pitch_rate_is_penalized(self):
        self.assertGreater(posture_terms(np.eye(3), 0., 0.),
                           posture_terms(np.eye(3), 0., 2.))

    def test_nominal_stand_penalty_only_applies_to_zero_command(self):
        nominal = np.full(12, .55)
        self.assertEqual(standstill_pose_penalty((.1, 0., 0.), nominal + .3, nominal), 0.)
        self.assertEqual(standstill_pose_penalty((0., 0., 0.), nominal, nominal), 0.)
        self.assertGreater(standstill_pose_penalty((0., 0., 0.), nominal + .3, nominal), 0.)


@unittest.skipUnless(importlib.util.find_spec("mujoco"), "MuJoCo required")
class RewardSignTests(unittest.TestCase):
    def test_alive_stand_is_positive_but_pays_less_than_requested_stand(self):
        env = WalkingEnv(motions=("forward_backward",), speed_levels=("fast",))
        with patch.object(env.sim, "step", lambda count: None), \
                patch.object(env.sim, "metrics", return_value={"height": .16, "tilt": 0.}):
            env.reset(options={"command": (.1, 0., 0.)})
            _, moving, _, _, _ = env.step(np.zeros(12))
            env.reset(options={"command": (0., 0., 0.)})
            _, idle, _, _, _ = env.step(np.zeros(12))
        self.assertGreater(moving, 0., moving)
        self.assertGreater(idle, moving)

    def test_level_stand_is_rewarded_above_tilted_pose(self):
        env = WalkingEnv(motions=("forward_backward",), speed_levels=("fast",))
        with patch.object(env.sim, "step", lambda count: None), \
                patch.object(env.sim, "metrics", return_value={"height": .16, "tilt": 0.}):
            env.reset(options={"command": (0., 0., 0.)})
            _, upright, _, _, _ = env.step(np.zeros(12))
        with patch.object(env.sim, "step", lambda count: None), \
                patch.object(env.sim, "metrics", return_value={"height": .16, "tilt": .5}):
            env.reset(options={"command": (0., 0., 0.)})
            _, tilted, _, _, _ = env.step(np.zeros(12))
        self.assertGreater(upright, tilted)

    def _reward_for_displacement(self, env, displacement):
        def move(_count):
            body = env.sim.data.body("base")
            body.xpos[:] += displacement

        with patch.object(env.sim, "step", side_effect=move), \
                patch.object(env.sim, "metrics", return_value={"height": .16, "tilt": 0.}):
            env.reset(options={"command": (.1, 0., 0.)})
            return env.step(np.zeros(12))[1]

    def test_forward_displacement_scores_above_backward(self):
        env = WalkingEnv(motions=("forward_backward",), speed_levels=("fast",))
        forward = self._reward_for_displacement(env, np.array([.1 * PERIOD, 0., 0.]))
        backward = self._reward_for_displacement(env, np.array([-.1 * PERIOD, 0., 0.]))
        self.assertGreater(forward, backward)
        self.assertGreater(backward, -20.)

    def test_sustained_progress_beats_oscillation_at_same_speed(self):
        env = WalkingEnv(motions=("forward_backward",), speed_levels=("fast",),
                         episode_seconds=2 * PERIOD)
        step = .1 * PERIOD

        def episode(displacements):
            moves = iter(displacements)

            def move(_count):
                env.sim.data.body("base").xpos[:] += next(moves)

            with patch.object(env.sim, "step", side_effect=move), \
                    patch.object(env.sim, "metrics",
                                 return_value={"height": .16, "tilt": 0.}):
                env.reset(options={"command": (.1, 0., 0.)})
                return sum(env.step(np.zeros(12))[1] for _ in range(2))

        sustained = episode([np.array([step, 0., 0.]), np.array([step, 0., 0.])])
        oscillating = episode([np.array([step, 0., 0.]), np.array([-step, 0., 0.])])
        self.assertGreater(sustained, oscillating)

    def test_backward_progress_scores_below_standing_still(self):
        env = WalkingEnv(motions=("forward_backward",), speed_levels=("fast",))
        backward = self._reward_for_displacement(env, np.array([-.1 * PERIOD, 0., 0.]))
        idle = self._reward_for_displacement(env, np.zeros(3))
        self.assertLess(backward, idle)

    def test_rolling_window_penalizes_recent_backward_progress(self):
        env = WalkingEnv(motions=("forward_backward",), speed_levels=("fast",),
                         episode_seconds=21 * PERIOD)
        step = np.array([.1 * PERIOD, 0., 0.])

        def final_reward(displacements):
            moves = iter(displacements)

            def move(_count):
                env.sim.data.body("base").xpos[:] += next(moves)

            with patch.object(env.sim, "step", side_effect=move), \
                    patch.object(env.sim, "metrics",
                                 return_value={"height": .16, "tilt": 0.}):
                env.reset(options={"command": (.1, 0., 0.)})
                env.fixed_command = False  # Isolate the rolling term from the terminal bonus.
                rewards = [env.step(np.zeros(12))[1] for _ in displacements]
            return rewards[-1]

        forward = final_reward([step] * 21)
        reversed_recently = final_reward([-step] * 20 + [step])
        self.assertGreater(forward, reversed_recently)

    def test_near_fall_shaping_is_penalized_before_the_hard_fall_threshold(self):
        env = WalkingEnv(motions=("forward_backward",), speed_levels=("fast",))

        def reward(metrics):
            with patch.object(env.sim, "step", lambda count: None), \
                    patch.object(env.sim, "metrics", return_value=metrics):
                env.reset(options={"command": (0., 0., 0.)})
                return env.step(np.zeros(12))[1]

        safe = reward({"height": .16, "tilt": .1})
        risky = reward({"height": .09, "tilt": .7})
        self.assertGreater(safe, risky)

    def test_foot_collision_geometries_include_every_leg(self):
        env = WalkingEnv(randomize=False)
        try:
            for leg, ids in env.foot_geoms.items():
                self.assertGreater(len(ids), 0, leg)
        finally:
            env.close()

    def test_diagonal_support_and_clearance_score_above_same_side_support(self):
        env = WalkingEnv(randomize=False)
        env.reset()
        legs = tuple(env.foot_geoms)

        def score(contacts, lifted):
            lifted_positions = {leg: np.array([0., 0., .14 if leg in lifted else .1])
                                for leg in legs}
            env.contact_counts = {leg: 0 for leg in legs}
            env.steps = 0
            env.previous_foot_positions = lifted_positions
            full_contacts = {leg: leg in contacts for leg in legs}
            with patch.object(env, "_foot_positions", return_value=lifted_positions), \
                    patch.object(env, "_contacts", return_value=full_contacts):
                return env._gait_terms(.1)[0]

        diagonal = score({"front_right": True, "back_left": True},
                         {"front_left", "back_right"})
        same_side = score({"front_right": True, "back_right": True},
                          {"front_left", "back_left"})
        self.assertGreater(diagonal, same_side)
        self.assertGreater(diagonal, 0.)
        env.close()

    def test_contacting_foot_slip_is_penalized(self):
        env = WalkingEnv(randomize=False)
        env.reset()
        legs = tuple(env.foot_geoms)
        stationary = {leg: np.array([0., 0., .1]) for leg in legs}
        moved = {leg: value.copy() for leg, value in stationary.items()}
        moved["front_right"][0] = .05
        contacts = {leg: leg == "front_right" for leg in legs}

        def slip_penalty(positions):
            env.contact_counts = {leg: 0 for leg in legs}
            env.steps = 0
            env.previous_foot_positions = stationary
            with patch.object(env, "_foot_positions", return_value=positions), \
                    patch.object(env, "_contacts", return_value=contacts), \
                    patch("simulation.environment.foot_contact_speeds", return_value={
                        "front_right": np.linalg.norm(positions["front_right"]
                                                      - stationary["front_right"])/PERIOD}):
                return env._gait_terms(.1)[1]

        self.assertEqual(slip_penalty(stationary), 0.)
        self.assertGreater(slip_penalty(moved), 0.)
        env.close()

    def test_step_reports_gait_metrics_and_phase_observation(self):
        env = WalkingEnv(randomize=False, motions=("forward_backward",),
                         speed_levels=("fast",))
        try:
            with patch.object(env.sim, "step", lambda count: None), \
                    patch.object(env.sim, "metrics", return_value={"height": .16, "tilt": 0.}):
                env.reset(options={"command": (.1, 0., 0.)})
                obs, _reward, _terminated, _truncated, info = env.step(np.zeros(12))
            for key in ("gait_percent", "diagonal_coherence", "foot_slip", "cadence_hz",
                        "body_oscillation", "duty_error", "gait_phase",
                        "segment_progress_bonus"):
                self.assertIn(key, info)
            phase = info["gait_phase"]
            np.testing.assert_allclose(
                obs[-2:], [np.sin(phase), np.cos(phase)], atol=1e-6)
            self.assertEqual(info["cadence_hz"], 0.)
            self.assertGreater(info["target_cadence_hz"], gait_frequency((0., 0., 0.)))
        finally:
            env.close()

    def test_segment_progress_rewards_sustained_travel(self):
        env = WalkingEnv(randomize=False, motions=("forward_backward",),
                         speed_levels=("fast",), episode_seconds=41*PERIOD)
        step = np.array([.1 * PERIOD, 0., 0.])

        def final_bonus(displacements):
            moves = iter(displacements)

            def move(_count):
                env.sim.data.body("base").xpos[:] += next(moves)

            with patch.object(env.sim, "step", side_effect=move), \
                    patch.object(env.sim, "metrics",
                                 return_value={"height": .16, "tilt": 0.}):
                env.reset(options={"command": (.1, 0., 0.)})
                infos = [env.step(np.zeros(12))[4] for _ in displacements]
            return infos[-1]["segment_progress_bonus"]

        sustained = final_bonus([step] * env.command_segment_steps)
        oscillating = final_bonus([step, -step] * (env.command_segment_steps//2))
        # The settled base has a small yaw; the world projection preserves it.
        self.assertAlmostEqual(sustained, SEGMENT_PROGRESS_WEIGHT, places=3)
        self.assertEqual(oscillating, 0.)
        env.close()


if __name__ == "__main__":
    unittest.main()
