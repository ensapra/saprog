"""Continuous simulation training; use --steps only for an explicit bounded run."""

import argparse
import json
import math
import time
from functools import partial
from pathlib import Path

from .training import (
    CURRICULUM_STAGES,
    DEFAULT_TRAINING_SPEEDS,
    MOTION_GROUPS,
    SPEED_LEVELS,
    curriculum_summary,
    training_checkpoint_path,
    training_commands,
)
from .training_runtime import COLLAPSE_EVALUATIONS

PROGRESS_PREFIX = "SAPROG_TRAINING_PROGRESS "
HIDDEN_LAYERS = [128, 128]
# Exploration is state-dependent (gSDE): the noise is a function of the policy's
# features with weights resampled every SDE_SAMPLE_FREQ control steps, so it is
# smooth in time instead of independent per step. Independent per-step noise of
# 0.37 (the previous setting) toppled a calm stand in 10/10 randomized episodes
# and shook it ~0.3 m across the floor even at 0.1; the policy learned to vibrate
# to survive it and the stand curriculum never opened. With gSDE this initial
# log std gives ~0.05 action noise (~0.018 rad per joint), measured at reset.
# The stiff knee (knee_solref 0.0065) passes servo jitter straight to the body:
# smooth noise of 0.05-0.07 kept a randomized stand upright 24/24, 0.10 only
# 16/24. The noise scale is learned, so PPO can widen it where that pays.
LOG_STD_INIT = -4.4
USE_SDE = True
SDE_SAMPLE_FREQ = 4  # control steps (0.2 s) between noise resamples
# With noise this small, a slight shift of the action mean is a large change in
# likelihood, so 10 unchecked PPO epochs per batch moved the policy far past what
# the data supported: a 150k-step run fell from 98% to 8% fall-free while its
# return halved. Stop each batch's epochs once the policy has moved this far.
TARGET_KL = .02
ENTROPY_COEFFICIENT = .005
ROLLOUT_STEPS = 512  # per worker; 4 workers give 2048 transitions per update


def initialize_actor_from_policy(agent, policy, torch):
    if policy.document.get("schema_version") != 3:
        raise ValueError("Legacy policies lack balance/history inputs; start a new output run")
    actor_layers = [
        module for module in agent.policy.mlp_extractor.policy_net
        if isinstance(module, torch.nn.Linear)
    ] + [agent.policy.action_net]
    if len(actor_layers) != len(policy.layers):
        raise ValueError("Existing policy architecture does not match the PPO actor")
    with torch.no_grad():
        for layer, (weights, bias) in zip(actor_layers, policy.layers):
            layer.weight.copy_(torch.as_tensor(weights, dtype=layer.weight.dtype,
                                               device=layer.weight.device))
            layer.bias.copy_(torch.as_tensor(bias, dtype=layer.bias.dtype,
                                             device=layer.bias.device))
    steps = policy.document.get("training_steps", 0)
    if type(steps) is not int or steps < 0:
        raise ValueError("Existing policy has an invalid training-step count")
    return steps


def make_environment(options):
    # Top-level factory is serializable with Windows' spawn process model.
    from stable_baselines3.common.monitor import Monitor

    from .environment import WalkingEnv

    return Monitor(WalkingEnv(**options))


def argument_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--steps", type=int, default=None,
                        help="explicit bounded mode: additional transitions (default: run until stopped)")
    parser.add_argument("--workers", type=int, default=0, help="CPU rollout workers; 0 selects automatically")
    parser.add_argument("--worker-timeout", type=float, default=120)
    parser.add_argument("--checkpoint-steps", type=int, default=10000)
    parser.add_argument("--checkpoint-seconds", type=float, default=60)
    parser.add_argument("--eval-steps", type=int, default=25000)
    parser.add_argument("--eval-episodes", type=int, default=2, help="episodes per shared command")
    parser.add_argument("--eval-seed", type=int, default=10000)
    parser.add_argument("--collapse-evaluations", type=int, default=COLLAPSE_EVALUATIONS,
                        help="stop after this many consecutive evaluations where every episode "
                             "falls almost immediately; 0 disables")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--output", type=Path, default=Path("policies/walk-v3.json"))
    parser.add_argument("--bounds", type=Path)
    parser.add_argument("--stop-file", type=Path)
    parser.add_argument("--motions", nargs="+", choices=MOTION_GROUPS, default=MOTION_GROUPS)
    parser.add_argument("--speed-levels", nargs="+", choices=SPEED_LEVELS, default=SPEED_LEVELS)
    parser.add_argument("--forward-speed", type=float, default=DEFAULT_TRAINING_SPEEDS[0])
    parser.add_argument("--side-speed", type=float, default=DEFAULT_TRAINING_SPEEDS[1])
    parser.add_argument("--turn-speed", type=float, default=DEFAULT_TRAINING_SPEEDS[2])
    parser.add_argument("--no-gait-prior", action="store_true",
                        help="learn joint targets without the open-loop trot prior")
    parser.add_argument("--resume", action="store_true",
                        help="restore latest PPO checkpoint; if absent, warm-start JSON actor only")
    parser.add_argument("--init-from", type=Path,
                        help="start a new output run from this policy JSON, including one "
                             "trained with an older trot prior: its PPO checkpoint (actor, "
                             "critic, noise, optimizer, curriculum) when present, otherwise "
                             "the actor alone; evaluation history starts fresh")
    return parser


def main(argv=None):
    from .resources import limit_cpu_threads, worker_count
    from .training_runtime import (
        StopRequest,
        TrainingSession,
        evaluation_contract,
        train_continuously,
    )

    parser = argument_parser()
    args = parser.parse_args(argv)
    for name in ("steps", "worker_timeout", "checkpoint_steps", "checkpoint_seconds",
                 "eval_steps", "eval_episodes"):
        value = getattr(args, name)
        if value is not None and (not math.isfinite(value) or value <= 0):
            parser.error(f"--{name.replace('_', '-')} must be positive and finite")
    if args.collapse_evaluations < 0:
        parser.error("--collapse-evaluations must be zero (disabled) or positive")
    try:
        workers = worker_count(args.workers)
        training_commands(args.motions, args.speed_levels,
                          forward_speed=args.forward_speed, side_speed=args.side_speed,
                          turn_speed=args.turn_speed)
    except ValueError as error:
        parser.error(str(error))
    checkpoint = training_checkpoint_path(args.output)
    if not args.resume and (checkpoint.exists() or args.output.exists()):
        parser.error("output already exists; choose a new output path or resume a compatible run")
    if args.init_from is not None:
        if args.resume:
            parser.error("--init-from starts a new run; it cannot be combined with --resume")
        if not args.init_from.is_file():
            parser.error(f"no policy JSON found at {args.init_from}")
    if args.resume and not checkpoint.is_file() and not args.output.is_file():
        parser.error(f"no PPO checkpoint or policy JSON found for {args.output}")
    limit_cpu_threads()
    stop = StopRequest(args.stop_file)
    with stop.signals():
        import torch
        from stable_baselines3 import PPO
        from stable_baselines3.common.callbacks import BaseCallback
        from stable_baselines3.common.vec_env import DummyVecEnv

        from .environment import WalkingEnv
        from .model import bounds_profile
        from .policy import Policy
        from .rollouts import RolloutEnvs

        torch.set_num_threads(1)
        if args.resume and args.output.is_file() and Policy(args.output).document["schema_version"] < 3:
            parser.error("legacy policy lacks balance/history inputs; choose a new output path "
                         "and start without --resume")
        source = None
        if args.init_from is not None:
            try:
                source = Policy(args.init_from, any_gait_prior=True)
            except ValueError as error:
                parser.error(f"cannot warm-start from {args.init_from}: {error}")
            if source.document["schema_version"] < 3:
                parser.error("legacy policy lacks balance/history inputs; it cannot seed a new run")
            if source.gait_prior == args.no_gait_prior:
                parser.error("the warm-start policy and this run must both use the trot prior "
                             "or both learn without it")
        # This small MLP trains faster on CPU than with GPU transfer overhead.
        print(f"Device=cpu; workers={workers}; CPU simulation.", flush=True)
        options = dict(profile=bounds_profile(args.bounds) if args.bounds else None,
                       motions=args.motions, speed_levels=args.speed_levels,
                       forward_speed=args.forward_speed, side_speed=args.side_speed,
                       turn_speed=args.turn_speed, gait_prior=not args.no_gait_prior)
        # Only rollouts warm up through the curriculum; evaluation keeps full coverage.
        rollout_options = {**options, "curriculum": True}
        env = evaluation_env = None
        try:
            evaluation_env = WalkingEnv(**options)
            factory = partial(make_environment, rollout_options)
            env = (DummyVecEnv([factory]) if workers == 1 else
                   RolloutEnvs([factory] * workers, timeout=args.worker_timeout))
            env.seed(args.seed)
            # A warm start keeps the source run's critic with its actor when its PPO
            # checkpoint is available: a 400k-step check that copied only the actor
            # (random critic, so meaningless advantages) fell from 98% to 25%
            # fall-free within 200k steps and never left the stand stage.
            source_checkpoint = (training_checkpoint_path(args.init_from)
                                 if source is not None else None)
            if source_checkpoint is not None and not source_checkpoint.is_file():
                source_checkpoint = None
            loaded = (checkpoint if args.resume and checkpoint.is_file()
                      else source_checkpoint)
            if loaded is not None:
                agent = PPO.load(loaded, env=env, device="cpu")
                states = getattr(agent, "saprog_curriculum", None)
                if states:
                    for index in range(workers):
                        env.env_method("restore_curriculum_state", states[index % len(states)],
                                       indices=index)
                if loaded == checkpoint:
                    print(f"Resuming latest PPO checkpoint {checkpoint}; actor/critic and "
                          "optimizer restored; simulation episodes restart.", flush=True)
                else:
                    # The new output gets its own run id and evaluation history.
                    agent.saprog_training_state = None
                    print(f"Warm-starting a new run from the PPO checkpoint {loaded}; actor, "
                          "critic, exploration noise, optimizer and curriculum stage are "
                          "copied, evaluations start fresh", flush=True)
            else:
                hidden = HIDDEN_LAYERS
                if args.resume or source is not None:
                    # A warm start must reuse the saved actor's layer widths.
                    hidden = [len(bias) for _, bias in
                              (source or Policy(args.output)).layers[:2]]
                agent = PPO("MlpPolicy", env, seed=args.seed, device="cpu", n_steps=ROLLOUT_STEPS,
                            batch_size=128, ent_coef=ENTROPY_COEFFICIENT, verbose=0,
                            use_sde=USE_SDE, sde_sample_freq=SDE_SAMPLE_FREQ, target_kl=TARGET_KL,
                            policy_kwargs={"net_arch": {"pi": hidden, "vf": hidden},
                                           "log_std_init": LOG_STD_INIT})
                if args.resume:
                    agent.num_timesteps = initialize_actor_from_policy(agent, Policy(args.output), torch)
                    print(f"Warm-starting actor from {args.output}; critic and optimizer are new",
                          flush=True)
                elif source is not None:
                    agent.num_timesteps = initialize_actor_from_policy(agent, source, torch)
                    print(f"Warm-starting a new run from the actor in {args.init_from} (no PPO "
                          "checkpoint beside it); critic, optimizer, curriculum and evaluations "
                          "start fresh, so expect an early dip", flush=True)
            session = TrainingSession(
                agent, evaluation_env, args.output,
                evaluation_contract(evaluation_env, args.eval_seed, args.eval_episodes),
                resume=args.resume, checkpoint_steps=args.checkpoint_steps,
                checkpoint_seconds=args.checkpoint_seconds, evaluation_steps=args.eval_steps,
                collapse_evaluations=args.collapse_evaluations)
            run_start, started_at, last_progress = agent.num_timesteps, time.monotonic(), 0.
            rollout_size = agent.n_steps * workers
            total = None if args.steps is None else math.ceil(args.steps/rollout_size)*rollout_size

            def progress(phase="training", *, force=False):
                nonlocal last_progress
                now = time.monotonic()
                if not force and now-last_progress < .5:
                    return
                last_progress = now
                completed = agent.num_timesteps-run_start
                elapsed = now-started_at
                print(PROGRESS_PREFIX + json.dumps({
                    "completed": completed, "total": total, "phase": phase,
                    "lifetime_steps": agent.num_timesteps, "elapsed_seconds": round(elapsed, 1),
                    "steps_per_second": round(completed/max(elapsed, .001), 1),
                    "workers": workers, "best_return": session.state["best_score"],
                    "best_selection": session.state.get("best_selection_score"),
                    "curriculum": [CURRICULUM_STAGES[state["stage"]]
                                   for state in getattr(agent, "saprog_curriculum", [])],
                    "curriculum_summary": curriculum_summary(
                        getattr(agent, "saprog_curriculum", [])),
                }), flush=True)

            class TrainingCallback(BaseCallback):
                def _on_rollout_end(self):
                    self.model.saprog_curriculum = env.env_method("get_curriculum_state")

                def _on_step(self):
                    progress()
                    return not stop.requested()

            progress(force=True)
            train_continuously(agent, session, stop, TrainingCallback(), progress, steps=args.steps)
            print(f"Training stopped: {stop.reason or 'explicit step budget completed'}", flush=True)
        finally:
            if env is not None:
                env.close()
            if evaluation_env is not None:
                evaluation_env.close()


if __name__ == "__main__":
    main()
