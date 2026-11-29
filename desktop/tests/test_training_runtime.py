"""Resource, recovery and evaluation tests, including real spawn subprocesses."""

import importlib.util
import json
import os
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock, patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from simulation.resources import limit_cpu_threads, select_device, worker_count
from simulation.train import argument_parser
from simulation.training_runtime import (
    BODY_OSCILLATION_GATE,
    DIRECTION_GATE_PERCENT,
    FALL_FREE_GATE_PERCENT,
    FOOT_SLIP_GATE_METRES_PER_SECOND,
    GAIT_GATE_PERCENT,
    PROGRESS_GATE_PERCENT,
    STAND_DRIFT_GATE_METRES,
    StopRequest,
    TrainingSession,
    atomic_checkpoint,
    deployment_gates,
    evaluate,
    evaluation_contract,
    selection_score,
    train_continuously,
)

HAS_RL = all(importlib.util.find_spec(name) for name in
             ("torch", "stable_baselines3", "mujoco"))

HEALTHY_GAIT = {"gait_percent": 90, "foot_slip": 0., "body_oscillation": 0.,
                "fall_free_percent": 100, "duty_error": 0., "cadence_error_fraction": 0.}
HEALTHY_TRANSITIONS = {"transitions": [{"pass": True}], "transitions_expected": 1}


class ResourceTests(unittest.TestCase):
    def test_worker_default_reserves_cpu_and_caps_fanout(self):
        for cpus, expected in ((1, 1), (2, 1), (4, 3), (64, 4)):
            with self.subTest(cpus=cpus), patch("simulation.resources.available_cpus", return_value=cpus):
                self.assertEqual(worker_count(), expected)
                self.assertEqual(worker_count(1), 1)
                with self.assertRaises(ValueError):
                    worker_count(cpus+1)
                with self.assertRaises(ValueError):
                    worker_count(-1)

    def test_cpu_fallback_and_explicit_cuda_failure(self):
        torch = Mock()
        torch.cuda.is_available.return_value = False
        self.assertEqual(select_device(torch)[0], "cpu")
        self.assertIn("fallback", select_device(torch)[1])
        with self.assertRaisesRegex(RuntimeError, "Requested CUDA"):
            select_device(torch, "cuda")
        torch.cuda.is_available.reset_mock()
        self.assertEqual(select_device(torch, "cpu")[0], "cpu")
        torch.cuda.is_available.assert_not_called()

    def test_cuda_probe_catches_incompatible_build(self):
        torch = Mock()
        torch.cuda.is_available.return_value = True
        torch.ones.side_effect = RuntimeError("no kernel image available")
        self.assertIn("no kernel image", select_device(torch)[1])
        torch.ones.side_effect = None
        torch.ones.return_value = MagicMock()
        self.assertEqual(select_device(torch)[0], "cuda")
        torch.cuda.synchronize.assert_called_once()

    def test_worker_library_threads_are_limited(self):
        with patch.dict(os.environ, {"OMP_NUM_THREADS": "32"}):
            limit_cpu_threads()
            self.assertEqual(os.environ["OMP_NUM_THREADS"], "1")
            self.assertEqual(os.environ["OPENBLAS_NUM_THREADS"], "1")

    def test_cli_defaults_to_unbounded(self):
        self.assertIsNone(argument_parser().parse_args([]).steps)
        self.assertEqual(argument_parser().parse_args(["--steps", "512"]).steps, 512)


class LifecycleTests(unittest.TestCase):
    def test_stop_file_and_signal_handlers_restore(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/"stop"
            stop = StopRequest(path)
            previous = signal.getsignal(signal.SIGINT)
            with stop.signals():
                self.assertFalse(stop.requested())
                signal.raise_signal(signal.SIGINT)
                self.assertTrue(stop.requested())
                self.assertEqual(stop.reason, "SIGINT")
            self.assertEqual(signal.getsignal(signal.SIGINT), previous)
            stop = StopRequest(path)
            path.touch()
            self.assertTrue(stop.requested())

    def test_continuous_loop_does_not_inherit_chunk_budget(self):
        agent = SimpleNamespace(num_timesteps=0, n_steps=2, n_envs=2)
        stop = StopRequest()
        calls = []

        def learn(**kwargs):
            calls.append(kwargs)
            agent.num_timesteps += 4
            if len(calls) == 3:
                stop.reason = "UI"

        agent.learn = learn
        session = Mock()
        session.evaluation_due.return_value = False
        session.checkpoint_due.return_value = True
        train_continuously(agent, session, stop, "callback", Mock())
        self.assertEqual(len(calls), 3)
        self.assertTrue(all(call["reset_num_timesteps"] is False for call in calls))
        self.assertEqual(session.save.call_count, 5)  # initial, each chunk, final

    def test_preexisting_stop_and_training_failure_both_save(self):
        agent = Mock(num_timesteps=0, n_steps=2, n_envs=1)
        stop = StopRequest()
        stop.reason = "stop file"
        session = Mock()
        train_continuously(agent, session, stop, Mock(), Mock())
        agent.learn.assert_not_called()
        self.assertEqual(session.save.call_count, 2)
        stop.reason = None
        agent.learn.side_effect = RuntimeError("worker crashed")
        with self.assertRaisesRegex(RuntimeError, "worker crashed"):
            train_continuously(agent, session, stop, Mock(), Mock())
        self.assertEqual(session.save.call_count, 4)

    @unittest.skipUnless(HAS_RL, "Optional RL dependencies required")
    def test_collapse_watchdog_needs_consecutive_immediate_falls(self):
        with tempfile.TemporaryDirectory() as folder, \
                patch("simulation.policy.export_policy"), \
                patch("simulation.training_runtime.atomic_checkpoint"):
            agent = SimpleNamespace(num_timesteps=100)
            session = TrainingSession(agent, None, Path(folder)/"policy.json",
                                      {"commands": [], "episode_steps": 200})
            collapsed = {"mean_return": -13, "fall_free_percent": 0, "mean_length": 6.3}
            # Falling late in the episode is a bad policy, not a collapsed run.
            session.record_evaluation({**collapsed, "mean_length": 150})
            session.record_evaluation(collapsed)
            self.assertIsNone(session.collapse_reason)
            # One surviving evaluation resets the streak.
            session.record_evaluation({**collapsed, "fall_free_percent": 10})
            session.record_evaluation(collapsed)
            self.assertIsNone(session.collapse_reason)
            session.record_evaluation(collapsed)
            self.assertIn("collapsed", session.collapse_reason)
            disabled = TrainingSession(agent, None, Path(folder)/"other.json",
                                       {"commands": [], "episode_steps": 200},
                                       collapse_evaluations=0)
            for _ in range(3):
                disabled.record_evaluation(collapsed)
            self.assertIsNone(disabled.collapse_reason)

    def test_collapsed_run_stops_the_continuous_loop(self):
        agent = SimpleNamespace(num_timesteps=0, n_steps=2, n_envs=1)

        def learn(**_kwargs):
            agent.num_timesteps += 2

        agent.learn = learn
        session = Mock(collapse_reason=None)
        session.evaluation_due.return_value = True
        session.checkpoint_due.return_value = False
        session.state = {"contract": {"seed": 0, "episodes_per_command": 1}}

        def record(_result):
            session.collapse_reason = "collapsed: test"

        session.record_evaluation.side_effect = record
        stop = StopRequest()
        with patch("simulation.training_runtime.evaluate", return_value={}):
            train_continuously(agent, session, stop, Mock(), Mock())
        self.assertEqual(stop.reason, "collapsed: test")
        self.assertEqual(agent.num_timesteps, 2)

    def test_failed_atomic_save_preserves_previous_checkpoint(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/"policy.ppo.zip"
            path.write_bytes(b"previous")

            def failing_save(temporary):
                temporary.write_bytes(b"incomplete")
                raise OSError("disk full")

            with self.assertRaisesRegex(OSError, "disk full"):
                atomic_checkpoint(SimpleNamespace(save=failing_save), path)
            self.assertEqual(path.read_bytes(), b"previous")

    def test_checkpoint_intervals_and_resume_contract(self):
        with tempfile.TemporaryDirectory() as folder:
            agent = SimpleNamespace(num_timesteps=100)
            path = Path(folder)/"policy.json"
            session = TrainingSession(agent, None, path, {"commands": [1]},
                                      checkpoint_steps=10, checkpoint_seconds=60)
            self.assertFalse(session.checkpoint_due())
            agent.num_timesteps = 110
            self.assertTrue(session.checkpoint_due())
            agent.num_timesteps = 100
            session.saved_at -= 61
            self.assertTrue(session.checkpoint_due())
            session.state["best_score"] = 12
            resumed = TrainingSession(agent, None, path, {"commands": [1]}, resume=True)
            self.assertEqual(resumed.state["best_score"], 12)
            with self.assertRaisesRegex(ValueError, "contract changed"):
                TrainingSession(agent, None, path, {"commands": [2]}, resume=True)


class EvaluationTests(unittest.TestCase):
    def environment(self):
        env = SimpleNamespace(commands=((1, 0, 0), (0, 1, 1)), max_steps=3)
        env.reset = Mock(return_value=("observation", {}))
        env.step = Mock(return_value=("observation", 2., True, False, {}))
        return env

    def test_exact_shared_coverage_reward_and_fixed_seeds(self):
        env = self.environment()
        agent = Mock()
        agent.predict.return_value = ("action", None)
        result = evaluate(agent, env, StopRequest(), seed=42, episodes=2)
        self.assertEqual(result["mean_return"], 2)
        self.assertEqual(result["termination_rate"], 1)
        self.assertEqual(result["commands_evaluated"], 2)
        self.assertEqual([call.kwargs for call in env.reset.call_args_list], [
            {"seed": seed, "options": {"command": command}}
            for command in env.commands for seed in (42, 43)])
        self.assertTrue(all(call.kwargs["deterministic"] for call in agent.predict.call_args_list))

    def test_evaluation_logs_progress_survival_and_stand_drift(self):
        stepping = iter([
            ("observation", 1., False, False, {"progress": .005, "expected_progress": .005,
                                               "body_speed": .1, "target_speed": .1,
                                               "standstill_drift": 0.}),
            ("observation", 1., False, True, {"progress": .005, "expected_progress": .005,
                                              "body_speed": .1, "target_speed": .1,
                                              "standstill_drift": 0.}),
            ("observation", 1., False, False, {"progress": 0., "expected_progress": 0.,
                                               "body_speed": 0., "target_speed": 0.,
                                               "standstill_drift": .001}),
            ("observation", 1., False, True, {"progress": 0., "expected_progress": 0.,
                                              "body_speed": 0., "target_speed": 0.,
                                              "standstill_drift": .001}),
        ])
        env = SimpleNamespace(commands=((.1, 0., 0.), (0., 0., 0.)), max_steps=2)
        env.reset = Mock(return_value=("observation", {}))
        env.step = Mock(side_effect=lambda action: next(stepping))
        agent = Mock()
        agent.predict.return_value = ("action", None)
        result = evaluate(agent, env, StopRequest(), episodes=1)
        self.assertEqual(result["progress_percent"], 100)
        self.assertEqual(result["fall_free_percent"], 100)
        self.assertEqual(result["per_command"][0]["net_progress"], .01)
        self.assertIsNone(result["per_command"][1]["progress_percent"])
        self.assertAlmostEqual(result["standstill_drift"], .002)

    def test_evaluation_aggregates_gait_metrics_from_moving_commands(self):
        gait_info = {"diagonal_coherence": .8, "foot_slip": .012,
                     "cadence_hz": 1., "target_cadence_hz": 1.,
                     "body_oscillation": .1, "duty_error": .05}
        moving = {**gait_info, "progress": .005, "expected_progress": .005,
                  "body_speed": .1, "target_speed": .1, "standstill_drift": 0.,
                  "translation_velocity_error": .012, "yaw_velocity_error": .03,
                  "cross_track_velocity": -.004}
        standing = {"progress": 0., "expected_progress": 0., "body_speed": 0.,
                    "target_speed": 0., "standstill_drift": .001}
        stepping = iter([("observation", 1., False, True, moving),
                         ("observation", 1., False, True, standing)])
        env = SimpleNamespace(commands=((.1, 0., 0.), (0., 0., 0.)), max_steps=1)
        env.reset = Mock(return_value=("observation", {}))
        env.step = Mock(side_effect=lambda action: next(stepping))
        agent = Mock()
        agent.predict.return_value = ("action", None)
        with patch("simulation.training_runtime.GAIT_WARMUP_SECONDS", 0.):
            result = evaluate(agent, env, StopRequest(), episodes=1)
        self.assertEqual(result["gait_percent"], 80)
        self.assertAlmostEqual(result["foot_slip"], .012)
        self.assertAlmostEqual(result["cadence_hz"], 1.)
        self.assertAlmostEqual(result["body_oscillation"], .1)
        self.assertAlmostEqual(result["duty_error"], .05)
        self.assertAlmostEqual(result["per_command"][0]["translation_velocity_error"], .012)
        self.assertAlmostEqual(result["per_command"][0]["yaw_velocity_error"], .03)
        self.assertAlmostEqual(result["per_command"][0]["cross_track_velocity"], .004)
        self.assertEqual(result["per_command"][1]["gait_percent"], None)
        self.assertTrue(result["gates"]["diagonal_gait"])

    def test_evaluation_contract_uses_version_eight(self):
        env = SimpleNamespace(commands=((0., 0., 0.),), max_steps=200, randomize=True,
                              sim=SimpleNamespace(bounds=np.zeros((12, 2)),
                                                  initial=np.zeros(12)))
        contract = evaluation_contract(env, 10000, 2)
        self.assertEqual(contract["evaluation_version"], 8)
        self.assertEqual(len(contract["task_sha256"]), 64)
        self.assertEqual(contract["episodes_per_command"], 2)

    def test_deployment_gates_check_every_acceptance_criterion(self):
        passing = {
            **HEALTHY_TRANSITIONS,
            "commands_evaluated": 2,
            "per_command": [{**HEALTHY_GAIT, "command": [.1, 0, 0], "progress_percent": 80,
                             "translation_velocity_error": .02, "yaw_velocity_error": .01,
                             "cross_track_velocity": 0.},
                            {**HEALTHY_GAIT, "command": [-.1, 0, 0], "progress_percent": 60,
                             "translation_velocity_error": .03, "yaw_velocity_error": .01,
                             "cross_track_velocity": 0.}],
            "progress_percent": 75, "fall_free_percent": 100,
            "standstill_drift": .001, "gait_percent": 70,
            "foot_slip": .01, "body_oscillation": .1,
        }
        self.assertTrue(all(deployment_gates(passing).values()))
        failures = (
            ({"commands_evaluated": 3}, "complete_sweep"),
            ({"progress_percent": PROGRESS_GATE_PERCENT-1}, "directional_progress"),
            ({"per_command": [{"progress_percent": DIRECTION_GATE_PERCENT-1},
                              {"progress_percent": 60}]}, "every_direction"),
            ({"fall_free_percent": FALL_FREE_GATE_PERCENT-1}, "fall_free"),
            ({"standstill_drift": STAND_DRIFT_GATE_METRES+.001}, "standstill"),
            ({"gait_percent": GAIT_GATE_PERCENT-1}, "diagonal_gait"),
            ({"foot_slip": FOOT_SLIP_GATE_METRES_PER_SECOND+.001}, "foot_slip"),
            ({"body_oscillation": BODY_OSCILLATION_GATE+.1}, "body_oscillation"),
        )
        for changes, gate in failures:
            with self.subTest(gate=gate):
                result = {**passing, **changes}
                gates = deployment_gates(result)
                self.assertFalse(gates[gate], gate)
                self.assertFalse(gates["pass"])

    def test_selection_score_prefers_progress_survival_and_stand(self):
        good = {"progress_percent": 90, "fall_free_percent": 100, "standstill_drift": 0.}
        poor = {"progress_percent": 10, "fall_free_percent": 40, "standstill_drift": .05}
        self.assertGreater(selection_score(good), selection_score(poor))
        self.assertAlmostEqual(selection_score(good), 1. + .001*(.6*.9 + .1))

    def test_partial_evaluation_is_not_eligible(self):
        stop = StopRequest()
        agent = Mock()
        agent.predict.return_value = ("action", None)
        env = self.environment()
        result = evaluate(agent, env, stop,
                          heartbeat=lambda: setattr(stop, "reason", "SIGINT"))
        self.assertIsNone(result)
        self.assertEqual(env.step.call_count, 1)

    @unittest.skipUnless(HAS_RL, "Optional RL dependencies required")
    def test_best_selection_and_resume_keep_latest_distinct(self):
        with tempfile.TemporaryDirectory() as folder, \
                patch("simulation.policy.export_policy") as export, \
                patch("simulation.training_runtime.atomic_checkpoint") as save:
            agent = SimpleNamespace(num_timesteps=100)
            output = Path(folder)/"policy.json"
            session = TrainingSession(agent, None, output, {"commands": []})
            self.assertTrue(session.record_evaluation(
                {"mean_return": 10, "progress_percent": 40, "fall_free_percent": 80}))
            # A higher return cannot outrank worse commanded progress and survival.
            self.assertFalse(session.record_evaluation(
                {"mean_return": 50, "progress_percent": 30, "fall_free_percent": 70}))
            self.assertFalse(session.record_evaluation(None))
            self.assertEqual(export.call_count, 1)
            self.assertEqual(export.call_args.args[2], session.best)
            session.save()
            self.assertEqual(export.call_args.args[2], output)
            self.assertEqual(save.call_args.args[1], session.checkpoint)
            resumed = TrainingSession(agent, None, output, {"commands": []}, resume=True)
            self.assertFalse(resumed.record_evaluation(
                {"mean_return": 10, "progress_percent": 40, "fall_free_percent": 80}))
            self.assertTrue(resumed.record_evaluation(
                {"mean_return": 11, "progress_percent": 50, "fall_free_percent": 90}))
            with self.assertRaises(ValueError):
                resumed.record_evaluation({"mean_return": float("nan")})
            save.side_effect = OSError("disk full")
            with self.assertRaisesRegex(OSError, "disk full"):
                resumed.record_evaluation(
                    {"mean_return": 12, "progress_percent": 60, "fall_free_percent": 100})
            self.assertEqual(resumed.state["best_score"], 11)

    @unittest.skipUnless(HAS_RL, "Optional RL dependencies required")
    def test_record_evaluation_persists_gates_and_contract(self):
        with tempfile.TemporaryDirectory() as folder, \
                patch("simulation.policy.export_policy"), \
                patch("simulation.training_runtime.atomic_checkpoint"):
            agent = SimpleNamespace(num_timesteps=100)
            output = Path(folder)/"policy.json"
            session = TrainingSession(
                agent, None, output, {"evaluation_version": 3, "commands": []})
            session.record_evaluation({
                **HEALTHY_TRANSITIONS,
                "mean_return": 10, "progress_percent": 75, "fall_free_percent": 100,
                "standstill_drift": .001, "commands_evaluated": 2,
                "per_command": [{**HEALTHY_GAIT, "command": [.1, 0, 0], "progress_percent": 80,
                                 "translation_velocity_error": .02, "yaw_velocity_error": .01,
                                 "cross_track_velocity": 0.},
                                {**HEALTHY_GAIT, "command": [-.1, 0, 0], "progress_percent": 60,
                                 "translation_velocity_error": .03, "yaw_velocity_error": .01,
                                 "cross_track_velocity": 0.}],
                "gait_percent": 70, "foot_slip": .01, "body_oscillation": .1,
            })
            best = json.loads(session.best_metrics.read_text(encoding="utf-8"))
            history = [json.loads(line) for line in
                       session.history.read_text(encoding="utf-8").splitlines()]
            self.assertTrue(best["gates"]["pass"])
            self.assertTrue(history[0]["gates"]["pass"])
            self.assertEqual(best["contract"]["evaluation_version"], 3)


def failing_factory():
    raise RuntimeError("intentional startup failure")


def failing_step_factory():
    import gymnasium as gym

    class BrokenEnv(gym.Wrapper):
        def step(self, action):
            raise RuntimeError("intentional step failure")

    return BrokenEnv(gym.make("CartPole-v1"))


@unittest.skipUnless(HAS_RL, "Optional RL dependencies required")
class SpawnIntegrationTests(unittest.TestCase):
    def test_startup_and_worker_failures_surface_and_cleanup(self):
        from simulation.rollouts import RolloutEnvs

        limit_cpu_threads()
        with self.assertRaisesRegex(RuntimeError, "Rollout worker 0"):
            RolloutEnvs([failing_factory], timeout=30)
        env = RolloutEnvs([failing_step_factory], timeout=30)
        try:
            env.reset()
            with self.assertRaisesRegex(RuntimeError, "Rollout worker 0"):
                env.step([0])
        finally:
            env.close()
        self.assertFalse(any(process.is_alive() for process in env.processes))

    def test_worker_timeout_is_explicit(self):
        from simulation.rollouts import CheckedConnection

        pipe = Mock()
        pipe.poll.return_value = False
        with self.assertRaisesRegex(RuntimeError, "worker 3 timed out"):
            CheckedConnection(pipe, 3, .01).recv()

    def test_real_parallel_periodic_save_evaluation_and_continuous_resume_stop(self):
        from simulation.resources import available_cpus
        from simulation.training import CommandSampler

        if available_cpus() < 3:
            self.skipTest("Two workers require three available CPUs")
        with tempfile.TemporaryDirectory() as folder:
            output = Path(folder)/"walk.json"
            stop = Path(folder)/"stop"
            environment = dict(os.environ, PYTHONPATH=str(Path(__file__).resolve().parents[1]))
            base = [sys.executable, "-m", "simulation.train", "--output", str(output),
                    "--device", "cpu", "--checkpoint-steps", "512", "--eval-steps", "1024",
                    "--eval-episodes", "1", "--motions", "forward_backward",
                    "--speed-levels", "fast", "--stop-file", str(stop)]
            result = subprocess.run(base + ["--workers", "2", "--steps", "2048"],
                                    env=environment, capture_output=True, text=True, timeout=150)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            self.assertIn("workers=2", result.stdout)
            history = output.with_name(output.name + ".evaluations.jsonl")
            rows = [json.loads(line) for line in history.read_text().splitlines()]
            self.assertEqual([row["training_steps"] for row in rows], [1024, 2048])
            probes = CommandSampler(("forward_backward",), ("fast",)).evaluation_commands()
            self.assertEqual(rows[0]["commands_evaluated"], len(probes))
            self.assertTrue(output.with_name("walk.best.json").exists())
            self.assertIn("at 1024 steps", result.stdout)
            with (Path(folder)/"resume.log").open("w+") as log:
                process = subprocess.Popen(base + ["--workers", "1", "--resume"],
                                           env=environment, stdout=log, stderr=subprocess.STDOUT)
                try:
                    deadline = time.monotonic() + 120
                    while time.monotonic() < deadline and process.poll() is None:
                        if json.loads(output.read_text())["training_steps"] >= 2560:
                            break
                        time.sleep(.1)
                    stop.touch()
                    process.wait(timeout=60)
                    log.seek(0)
                    logs = log.read()
                    self.assertEqual(process.returncode, 0, logs)
                    self.assertIn("Resuming latest PPO checkpoint", logs)
                    self.assertIn('"total": null', logs)
                    self.assertGreaterEqual(json.loads(output.read_text())["training_steps"], 2560)
                finally:
                    if process.poll() is None:
                        process.kill()
                        process.wait()
            from stable_baselines3 import PPO
            checkpoint = PPO.load(output.with_name(output.name + ".ppo.zip"), device="cpu")
            self.assertEqual(checkpoint.num_timesteps, json.loads(output.read_text())["training_steps"])
            best = json.loads(output.with_name(output.name + ".best-evaluation.json").read_text())
            rows = [json.loads(line) for line in history.read_text().splitlines()]
            self.assertEqual(best["selection_score"],
                             max(row["selection_score"] for row in rows))
            self.assertIn("progress_percent", rows[0])


if __name__ == "__main__":
    unittest.main()
