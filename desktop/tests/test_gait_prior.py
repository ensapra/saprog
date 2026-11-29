"""Open-loop trot prior shared by training, simulation preview and hardware."""

import math
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from simulation.environment import WalkingEnv  # noqa: E402
from simulation.policy import (  # noqa: E402
    GAIT_PRIOR_LIFT,
    GAIT_PRIOR_STANCE_OFFSET,
    GAIT_PRIOR_STRIDE,
    PERIOD,
    action_targets,
    gait_prior,
    gait_prior_contract,
)


class GaitPriorTests(unittest.TestCase):
    def test_standstill_has_no_prior(self):
        np.testing.assert_array_equal(gait_prior(math.pi/2, (0., 0., 0.)), np.zeros(12))

    def test_stance_offset_shifts_feet_forward_only_while_moving(self):
        # Standstill reward scores the pose against the initial stand, so the
        # offset must not leak into a zero command.
        for phase in (0., 1., math.pi):
            np.testing.assert_array_equal(gait_prior(phase, (0., 0., 0.)), np.zeros(12))
        stride = np.asarray(GAIT_PRIOR_STRIDE)
        offset = GAIT_PRIOR_STANCE_OFFSET*stride
        # Phase 0: both pairs between swings, so every foot carries the full
        # forward offset on top of a direction-mirrored stride.
        forward = gait_prior(0., (.1, 0., 0.)).reshape(4, 3) - offset
        backward = gait_prior(0., (-.1, 0., 0.)).reshape(4, 3) - offset
        np.testing.assert_allclose(forward, -backward)
        # Sideways (no stride): every foot is shifted forward by the offset,
        # the swing pair at the top of its arc additionally lifted.
        sideways = gait_prior(math.pi/2, (0., .05, 0.)).reshape(4, 3)
        np.testing.assert_allclose(sideways[[0, 3]], [offset]*2)
        np.testing.assert_allclose(sideways[[1, 2]], [np.asarray(GAIT_PRIOR_LIFT) + offset]*2)
        self.assertEqual(gait_prior_contract()["stance_offset"], GAIT_PRIOR_STANCE_OFFSET)

    def test_diagonal_pairs_swing_in_antiphase(self):
        # sin(phase) > 0: front_right/back_left stand, back_right/front_left swing.
        # A pure sideways command lifts without any fore/aft stride.
        # Every leg also carries the constant stance offset while moving.
        offset = GAIT_PRIOR_STANCE_OFFSET*np.asarray(GAIT_PRIOR_STRIDE)
        lifted = gait_prior(math.pi/2, (0., .05, 0.)).reshape(4, 3) - offset
        np.testing.assert_allclose(lifted[[1, 2]], [GAIT_PRIOR_LIFT]*2)
        np.testing.assert_allclose(lifted[[0, 3]], np.zeros((2, 3)), atol=1e-12)
        swapped = gait_prior(3*math.pi/2, (0., .05, 0.)).reshape(4, 3) - offset
        np.testing.assert_allclose(swapped[[0, 3]], [GAIT_PRIOR_LIFT]*2)
        np.testing.assert_allclose(swapped[[1, 2]], np.zeros((2, 3)), atol=1e-12)

    def test_stride_follows_commanded_direction_and_turn(self):
        stride = np.asarray(GAIT_PRIOR_STRIDE)
        offset = GAIT_PRIOR_STANCE_OFFSET*stride
        # phase 0: front_right/back_left mid-stance with feet forward for +x.
        # The constant stance offset is direction-independent; the rest mirrors.
        forward = gait_prior(0., (.1, 0., 0.)).reshape(4, 3) - offset
        backward = gait_prior(0., (-.1, 0., 0.)).reshape(4, 3) - offset
        np.testing.assert_allclose(forward, -backward)
        self.assertGreater(forward[0] @ stride, 0)  # FR foot ahead, pushes body forward
        self.assertLess(forward[1] @ stride, 0)  # BR (other pair) foot behind
        turn = gait_prior(0., (0., 0., .4)).reshape(4, 3) - offset
        # Counter-clockwise: right feet stride forward, left feet backward.
        self.assertGreater(turn[0] @ stride, 0)
        self.assertLess(turn[3] @ stride, 0)

    def test_prior_moves_body_in_commanded_direction_without_policy(self):
        env = WalkingEnv(randomize=False)
        self.addCleanup(env.close)
        for command in ((.1, 0., 0.), (-.1, 0., 0.)):
            env.reset(options={"command": command})
            for _ in range(round(6./PERIOD)):
                _, _, terminated, _, info = env.step(np.zeros(12))
                self.assertFalse(terminated)
            self.assertGreater(info["net_progress"], 0., command)

    def test_prior_shifts_targets_before_slew_and_bounds(self):
        bounds = np.tile([-1., 1.], (12, 1))
        prior = gait_prior(math.pi/2, (.1, 0., 0.))
        target = action_targets(np.zeros(12), np.zeros(12), bounds, np.zeros(12),
                                speed=1023, prior=prior)
        np.testing.assert_allclose(target, prior)

    def test_environment_and_export_agree_on_the_prior(self):
        env = WalkingEnv(randomize=False)
        self.addCleanup(env.close)
        self.assertTrue(env.gait_prior)
        self.assertFalse(WalkingEnv(randomize=False, gait_prior=False).gait_prior)
        self.assertEqual(gait_prior_contract()["lift"], list(GAIT_PRIOR_LIFT))

    def test_zero_action_steps_feet_under_a_moving_command(self):
        env = WalkingEnv(randomize=False)
        self.addCleanup(env.close)
        env.reset(options={"command": (.1, 0., 0.)})
        lifted = []
        for _ in range(round(2./PERIOD)):
            _, _, terminated, _, info = env.step(np.zeros(12))
            self.assertFalse(terminated)
            lifted.append(info["support_contacts"] < 4)
        # The forward stance offset trades open-loop swing clearance (~0.15
        # here, 0.33 without it) for not collapsing nose-down; the policy is
        # expected to add clearance. This only checks that the prior still steps.
        self.assertGreater(np.mean(lifted), .1)


class StandstillTrapTests(unittest.TestCase):
    def test_partial_progress_beats_standing_still(self):
        env = WalkingEnv(randomize=False, episode_seconds=4.)
        self.addCleanup(env.close)
        command = (.1, 0., 0.)

        def episode(fraction):
            env.reset(options={"command": command})
            direction = np.array([*env.command_world, 0.])

            def move(_):
                env.sim.data.body("base").xpos[:] += direction*PERIOD*fraction

            with patch.object(env.sim, "step", side_effect=move):
                return sum(env.step(np.zeros(12))[1] for _ in range(env.max_steps))

        idle, partial, full = episode(0.), episode(.3), episode(1.)
        self.assertLess(idle, partial)
        self.assertLess(partial, full)
        # Delivering 30% of the command must already be clearly worth more.
        self.assertGreater(partial - idle, .5*env.max_steps)

    def test_standstill_rewards_stillness_over_jitter(self):
        env = WalkingEnv(randomize=False, episode_seconds=4.)
        self.addCleanup(env.close)
        rng = np.random.default_rng(0)

        def episode(scale):
            env.reset(options={"command": (0., 0., 0.)})
            return sum(env.step(rng.normal(0., scale, 12))[1] for _ in range(env.max_steps))

        still, jitter = episode(0.), episode(.3)
        self.assertGreater(still - jitter, 1.*env.max_steps)


if __name__ == "__main__":
    unittest.main()
