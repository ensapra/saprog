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
    training_checkpoint_path,
    training_commands,
)
from .training_runtime import COLLAPSE_EVALUATIONS

PROGRESS_PREFIX = "SAPROG_TRAINING_PROGRESS "
HIDDEN_LAYERS = [128, 128]
# Initial exploration std ~0.37 of the action range (~0.13 rad per joint). The
# earlier ~0.6 (~0.21 rad) alone toppled most moving-command episodes, so early
# rollouts were dominated by falls. The survival offset already makes standing
# still a poor substitute for progress, and the entropy bonus keeps std from
# collapsing, so the narrower start no longer risks a stand-still optimum.
LOG_STD_INIT = -1.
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
    parser.add_argument("--device", choices=("auto", "cpu", "cuda"), default="auto")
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
    return parser


def main(argv=None):
    from .resources import limit_cpu_threads, select_device, worker_count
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
        device, reason = select_device(torch, args.device)
        print(f"Device={device}; workers={workers}; CPU simulation; {reason}. "
              "Small PPO networks may be faster with --device cpu; compare steps/s.", flush=True)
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
            if args.resume and checkpoint.is_file():
                agent = PPO.load(checkpoint, env=env, device=device)
                states = getattr(agent, "saprog_curriculum", None)
                if states:
                    for index in range(workers):
                        env.env_method("restore_curriculum_state", states[index % len(states)],
                                       indices=index)
                print(f"Resuming latest PPO checkpoint {checkpoint}; actor/critic and optimizer "
                      "restored; simulation episodes restart.", flush=True)
            else:
                hidden = HIDDEN_LAYERS
                if args.resume:
                    # A warm start must reuse the saved actor's layer widths.
                    hidden = [len(bias) for _, bias in Policy(args.output).layers[:2]]
                agent = PPO("MlpPolicy", env, seed=args.seed, device=device, n_steps=ROLLOUT_STEPS,
                            batch_size=128, ent_coef=ENTROPY_COEFFICIENT, verbose=0,
                            policy_kwargs={"net_arch": {"pi": hidden, "vf": hidden},
                                           "log_std_init": LOG_STD_INIT})
                if args.resume:
                    agent.num_timesteps = initialize_actor_from_policy(agent, Policy(args.output), torch)
                    print(f"Warm-starting actor from {args.output}; critic and optimizer are new",
                          flush=True)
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
                    "device": device, "workers": workers, "best_return": session.state["best_score"],
                    "best_selection": session.state.get("best_selection_score"),
                    "curriculum": [CURRICULUM_STAGES[state["stage"]]
                                   for state in getattr(agent, "saprog_curriculum", [])],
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
