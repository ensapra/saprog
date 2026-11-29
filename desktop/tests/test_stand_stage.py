"""Standing: curriculum gate on net drift, stillness shaping and calm exploration."""

import sys
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from simulation.environment import STAND_DRIFT_LIMIT, WalkingEnv  # noqa: E402


class StandGateTests(unittest.TestCase):
    def run_standstill_episode(self, seed, action):
        env = WalkingEnv(randomize=True, curriculum=True)
        self.addCleanup(env.close)
        self.assertEqual(env.command_sampler.stage, 0)
        outcomes = []
        with patch.object(env.command_sampler, "record_outcome",
                          side_effect=lambda *args: outcomes.append(args)):
            env.reset(seed=seed)
            for step in range(env.max_steps):
                _, _, fallen, truncated, _ = env.step(action(step))
                if fallen or truncated:
                    break
        self.assertEqual(len(outcomes), 1)
        return env, outcomes[0]

    def test_calm_randomized_stand_counts_as_standing(self):
        # Randomized latency and noise make even a calm stand jiggle in place;
        # only where it ends up counts, not the path it traced.
        for seed in range(3):
            env, (survived, standing, _gait) = self.run_standstill_episode(seed, lambda _: np.zeros(12))
            self.assertTrue(survived, seed)
            self.assertEqual(standing, 1., seed)

    def test_walking_away_during_standstill_is_not_standing(self):
        env = WalkingEnv(randomize=False, curriculum=True)
        self.addCleanup(env.close)
        outcomes = []
        with patch.object(env.command_sampler, "record_outcome",
                          side_effect=lambda *args: outcomes.append(args)):
            env.reset(seed=0)
            env.sim.data.qpos[0] += 2*STAND_DRIFT_LIMIT  # displaced since standstill began
            env.sim.mj.mj_forward(env.sim.model, env.sim.data)
            for _ in range(env.max_steps):
                _, _, fallen, truncated, _ = env.step(np.zeros(12))
                if fallen or truncated:
                    break
        self.assertEqual(outcomes[0][1], 0.)


class StillnessRewardTests(unittest.TestCase):
    def standstill_reward(self, amplitude):
        env = WalkingEnv(randomize=False)
        self.addCleanup(env.close)
        env.reset(options={"command": (0., 0., 0.)})
        rewards = []
        for step in range(60):
            _, reward, fallen, _, _ = env.step(np.full(12, amplitude*(-1)**step))
            self.assertFalse(fallen)
            rewards.append(reward)
        return float(np.mean(rewards[20:]))

    def test_less_shaking_always_scores_higher(self):
        # Alternating actions shake the joints; each reduction must pay, even
        # far above the narrow stillness term's range.
        calm, mild, hard = (self.standstill_reward(a) for a in (0., .15, .4))
        self.assertGreater(calm, mild)
        self.assertGreater(mild, hard)


class ExplorationTests(unittest.TestCase):
    def test_initial_exploration_is_smooth_and_small(self):
        import torch
        from stable_baselines3 import PPO
        from stable_baselines3.common.vec_env import DummyVecEnv

        from simulation import train

        self.assertTrue(train.USE_SDE)
        self.assertGreater(train.SDE_SAMPLE_FREQ, 1)
        env = DummyVecEnv([lambda: WalkingEnv(randomize=False)])
        self.addCleanup(env.close)
        observations = [env.reset()[0]]
        for _ in range(20):
            observations.append(env.step(np.zeros((1, 12)))[0][0])
        agent = PPO("MlpPolicy", env, seed=0, device="cpu", use_sde=train.USE_SDE,
                    sde_sample_freq=train.SDE_SAMPLE_FREQ,
                    policy_kwargs={"net_arch": {"pi": train.HIDDEN_LAYERS, "vf": train.HIDDEN_LAYERS},
                                   "log_std_init": train.LOG_STD_INIT})
        obs = torch.as_tensor(np.array(observations), dtype=torch.float32)
        deviations = []
        for _ in range(10):
            agent.policy.reset_noise(1)
            with torch.no_grad():
                distribution = agent.policy.get_distribution(obs)
                deviations.append((distribution.get_actions(deterministic=False)
                                   - distribution.get_actions(deterministic=True)).numpy())
        # A randomized stand stays upright under smooth noise up to ~0.07.
        self.assertLess(float(np.concatenate(deviations).std()), .07)


if __name__ == "__main__":
    unittest.main()


class HeadingHoldTests(unittest.TestCase):
    def test_heading_error_and_sideways_drift_cost_more(self):
        from simulation.environment import heading_hold_terms
        forward = np.array([.1, 0., 0.])
        straight = heading_hold_terms(forward, forward, np.array([.1, 0., 0.]), 0.)[0]
        turned = heading_hold_terms(forward, forward, np.array([.1, 0., 0.]), .2)[0]
        more_turned = heading_hold_terms(forward, forward, np.array([.1, 0., 0.]), .4)[0]
        crabbing = heading_hold_terms(forward, forward, np.array([.1, .04, 0.]), 0.)[0]
        self.assertEqual(straight, 0.)
        self.assertGreater(turned, straight)
        self.assertGreater(more_turned, turned)
        self.assertGreater(crabbing, straight)
        # Left and right errors cost the same; the angle wraps around.
        self.assertAlmostEqual(heading_hold_terms(forward, forward, forward, -.2)[0], turned)
        self.assertAlmostEqual(heading_hold_terms(forward, forward, forward, 2*np.pi+.2)[0], turned)

    def test_turn_commands_are_not_held_to_a_heading(self):
        from simulation.environment import heading_hold_terms
        turn = np.array([.1, 0., .4])
        self.assertEqual(heading_hold_terms(turn, turn, np.array([.1, .04, 0.]), 1.)[0], 0.)

    def test_spinning_gait_reports_heading_cost(self):
        env = WalkingEnv(randomize=False)
        self.addCleanup(env.close)
        env.reset(options={"command": (.1, 0., 0.)})
        for _ in range(120):
            _, _, _, _, info = env.step(np.zeros(12))
        self.assertGreater(abs(info["heading_error"]), .2)
        self.assertGreater(info["heading_cost"], .4)
