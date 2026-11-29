"""Open-loop trot prior shared by training, simulation preview and hardware."""

import math
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from simulation.environment import NEAR_FALL_HEIGHT_DROP, WalkingEnv  # noqa: E402
from simulation.policy import (  # noqa: E402
    GAIT_PRIOR_LATERAL,
    GAIT_PRIOR_LIFT,
    GAIT_PRIOR_MAX_STRIDE,
    GAIT_PRIOR_STANCE_OFFSET,
    GAIT_PRIOR_STANCE_PUSH,
    GAIT_PRIOR_STRIDE,
    PERIOD,
    POLICY_SPEED,
    SPEED_UNIT,
    action_targets,
    gait_frequency,
    gait_prior,
    gait_prior_contract,
    gait_prior_stance,
)


class GaitPriorTests(unittest.TestCase):
    def test_policy_nominal_is_the_stand_snapshot(self):
        import json
        from simulation.engine import NOMINAL
        from simulation.model import SERVOS
        root = Path(__file__).resolve().parents[2]
        stand = json.loads((root / "snapshots/stand.json").read_text(encoding="utf-8"))
        np.testing.assert_allclose(NOMINAL, [stand["positions"][s] for s in SERVOS])

    def test_standstill_has_no_prior(self):
        np.testing.assert_array_equal(gait_prior(math.pi/2, (0., 0., 0.)), np.zeros(12))

    def test_stance_correction_applies_only_while_moving(self):
        # Standstill reward scores the pose against the initial stand, so the
        # correction must not leak into a zero command.
        for phase in (0., 1., math.pi):
            np.testing.assert_array_equal(gait_prior(phase, (0., 0., 0.)), np.zeros(12))
        stride = np.asarray(GAIT_PRIOR_STRIDE)
        lift = np.asarray(GAIT_PRIOR_LIFT)
        stance = gait_prior_stance().reshape(4, 3)
        # Every foot gets the same fore/aft offset; the weaker-held front legs
        # (FR, FL) are pushed straighter than the back ones, left/right alike.
        for leg, push in enumerate(GAIT_PRIOR_STANCE_PUSH):
            np.testing.assert_allclose(stance[leg],
                                       GAIT_PRIOR_STANCE_OFFSET*stride - push*lift)
        front, back = GAIT_PRIOR_STANCE_PUSH[0], GAIT_PRIOR_STANCE_PUSH[1]
        self.assertGreater(front, back)
        self.assertGreaterEqual(back, 0)
        self.assertEqual(GAIT_PRIOR_STANCE_PUSH[0], GAIT_PRIOR_STANCE_PUSH[2])
        self.assertEqual(GAIT_PRIOR_STANCE_PUSH[1], GAIT_PRIOR_STANCE_PUSH[3])
        # At phase pi/2 every stride (here sideways) passes through zero: standing
        # legs hold just the correction, the swing pair at the top of its arc is
        # lifted on top of it.
        sideways = gait_prior(math.pi/2, (0., .05, 0.)).reshape(4, 3)
        np.testing.assert_allclose(sideways[[0, 3]], stance[[0, 3]], atol=1e-12)
        np.testing.assert_allclose(sideways[[1, 2]], stance[[1, 2]] + lift, atol=1e-12)
        contract = gait_prior_contract()
        self.assertEqual(contract["stance_offset"], GAIT_PRIOR_STANCE_OFFSET)
        self.assertEqual(contract["stance_push"], list(GAIT_PRIOR_STANCE_PUSH))

    def test_constant_stance_keeps_prior_within_servo_slew(self):
        # A correction that changes within the cycle adds joint speed the
        # servos cannot follow; the constant one leaves the original margin.
        increment = POLICY_SPEED*SPEED_UNIT*PERIOD
        for command in ((.1, 0., 0.), (-.1, 0., 0.), (.05, 0., 0.), (0., 0., .4),
                        (0., .05, 0.), (0., -.05, 0.), (.1, 0., .4), (.07, .035, -.4)):
            step = 2*math.pi*gait_frequency(np.asarray(command))*PERIOD
            phases = np.linspace(0., 2*math.pi, 2001)
            values = np.array([gait_prior(p, command) for p in phases])
            rate = np.abs(np.diff(values, axis=0)).max()/(phases[1]-phases[0])*step
            self.assertLessEqual(rate, increment, command)

    def test_diagonal_pairs_swing_in_antiphase(self):
        # sin(phase) > 0: front_right/back_left stand, back_right/front_left swing.
        # At phase pi/2 and 3pi/2 the (here sideways) stride passes through zero.
        # Every leg also carries the constant stance correction while moving.
        offset = gait_prior_stance().reshape(4, 3)
        lifted = gait_prior(math.pi/2, (0., .05, 0.)).reshape(4, 3) - offset
        np.testing.assert_allclose(lifted[[1, 2]], [GAIT_PRIOR_LIFT]*2, atol=1e-12)
        np.testing.assert_allclose(lifted[[0, 3]], np.zeros((2, 3)), atol=1e-12)
        swapped = gait_prior(3*math.pi/2, (0., .05, 0.)).reshape(4, 3) - offset
        np.testing.assert_allclose(swapped[[0, 3]], [GAIT_PRIOR_LIFT]*2, atol=1e-12)
        np.testing.assert_allclose(swapped[[1, 2]], np.zeros((2, 3)), atol=1e-12)

    def test_stride_follows_commanded_direction_and_turn(self):
        stride = np.asarray(GAIT_PRIOR_STRIDE)
        offset = gait_prior_stance().reshape(4, 3)
        # phase 0: front_right/back_left mid-stance with feet forward for +x.
        # The constant stance correction is direction-independent; the rest mirrors.
        forward = gait_prior(0., (.1, 0., 0.)).reshape(4, 3) - offset
        backward = gait_prior(0., (-.1, 0., 0.)).reshape(4, 3) - offset
        np.testing.assert_allclose(forward, -backward)
        self.assertGreater(forward[0] @ stride, 0)  # FR foot ahead, pushes body forward
        self.assertLess(forward[1] @ stride, 0)  # BR (other pair) foot behind
        turn = gait_prior(0., (0., 0., .4)).reshape(4, 3) - offset
        # Counter-clockwise: right feet stride forward, left feet backward.
        self.assertGreater(turn[0] @ stride, 0)
        self.assertLess(turn[3] @ stride, 0)

    def stride_components(self, command):
        """Signed fore/aft and sideways toe reach per leg at phase 0 (m)."""
        offset = gait_prior_stance().reshape(4, 3)
        prior = gait_prior(0., command).reshape(4, 3) - offset
        right, left = (np.asarray(v) for v in GAIT_PRIOR_LATERAL)
        basis = [np.column_stack((GAIT_PRIOR_STRIDE, right if leg < 2 else left)) for leg in range(4)]
        return np.array([np.linalg.lstsq(basis[leg], prior[leg], rcond=None)[0] for leg in range(4)])

    def test_sideways_command_strides_sideways(self):
        left = self.stride_components((0., .05, 0.))
        np.testing.assert_allclose(left[:, 0], 0., atol=1e-9)
        # Mid-stance pair (FR, BL) pushes toward the right so the body moves left.
        self.assertGreater(left[0, 1], 0.)
        self.assertGreater(left[3, 1], 0.)
        np.testing.assert_allclose(self.stride_components((0., -.05, 0.)), -left, atol=1e-12)

    def test_walking_turn_keeps_its_curve_when_strides_are_capped(self):
        straight = self.stride_components((.1, 0., 0.))
        turning = self.stride_components((.1, 0., .4))
        # Walking alone already uses the full stride; the turn must still make
        # the right feet (FR) out-stride the left feet (BL's pair partner FL is
        # in the other pair, so compare legs at the same phase: FR vs BL).
        self.assertGreater(abs(turning[0, 0]), abs(turning[3, 0]))
        self.assertFalse(np.allclose(turning, straight))
        for command in ((.1, 0., .4), (0., .05, .4), (.07, .035, 0.)):
            reach = np.linalg.norm(self.stride_components(command), axis=1)
            self.assertLessEqual(reach.max(), GAIT_PRIOR_MAX_STRIDE + 1e-9)

    def test_prior_moves_body_in_commanded_direction_without_policy(self):
        env = WalkingEnv(randomize=False)
        self.addCleanup(env.close)
        for command in ((.1, 0., 0.), (-.1, 0., 0.)):
            env.reset(options={"command": command})
            heights = []
            for _ in range(round(6./PERIOD)):
                _, _, terminated, _, info = env.step(np.zeros(12))
                self.assertFalse(terminated)
                heights.append(env.sim.metrics()["height"])
            self.assertGreater(info["net_progress"], 0., command)
            # Settled gait stays out of the near-fall height band instead of
            # sinking onto the shins (the uncorrected prior sagged ~40 mm).
            settled = np.mean(heights[len(heights)//2:])
            self.assertLess(env.nominal_height - settled, NEAR_FALL_HEIGHT_DROP, command)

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
