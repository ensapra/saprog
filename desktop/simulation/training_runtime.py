"""Training lifecycle and evaluation; commands and rewards belong to WalkingEnv."""

import hashlib
import json
import math
import signal
import time
import uuid
from contextlib import contextmanager
from pathlib import Path


class StopRequest:
    def __init__(self, path=None):
        self.path = path
        self.reason = None

    def requested(self):
        if self.path is not None and self.path.exists():
            self.reason = "stop file"
        return self.reason is not None

    def handle_signal(self, number, _frame):
        self.reason = signal.Signals(number).name

    @contextmanager
    def signals(self):
        previous = {}
        try:
            for name in ("SIGINT", "SIGTERM", "SIGBREAK"):
                if hasattr(signal, name):
                    number = getattr(signal, name)
                    previous[number] = signal.signal(number, self.handle_signal)
            yield
        finally:
            for number, handler in previous.items():
                signal.signal(number, handler)


def evaluation_contract(env, seed, episodes):
    """Invalidate score comparisons/resume when the shared task or protocol changes."""
    from . import actuator, engine, environment, model, policy, training
    from .model import configuration_signature

    return {
        "signature": configuration_signature(),
        "task_sha256": hashlib.sha256("\n".join(
            Path(module.__file__).read_text(encoding="utf-8")
            for module in (actuator, engine, environment, model, policy, training)
        ).encode()).hexdigest(),
        "evaluation_version": 1,
        "commands": [list(command) for command in env.commands],
        "bounds": env.sim.bounds.tolist(), "nominal": env.sim.initial.tolist(),
        "episode_steps": env.max_steps, "seed": seed, "episodes_per_command": episodes,
        "randomize": env.randomize,
    }


def evaluate(agent, env, stop, *, seed=10000, episodes=2, heartbeat=lambda: None):
    """Equal coverage of the environment's command set, using its unmodified reward."""
    rows = []
    for command in env.commands:
        returns, lengths, failures = [], [], []
        for episode in range(episodes):
            if stop.requested():
                return None  # Partial coverage must never select a best policy.
            obs, _ = env.reset(seed=seed + episode, options={"command": command})
            total = 0.
            for length in range(1, env.max_steps + 1):
                if stop.requested():
                    return None
                action, _ = agent.predict(obs, deterministic=True)
                obs, reward, terminated, truncated, _ = env.step(action)
                total += float(reward)
                heartbeat()
                if terminated or truncated:
                    break
            if not math.isfinite(total):
                raise ValueError("Evaluation returned a non-finite reward; inspect the shared task")
            returns.append(total)
            lengths.append(length)
            failures.append(bool(terminated))
        rows.append({"command": list(command), "mean_return": sum(returns)/episodes,
                     "mean_length": sum(lengths)/episodes,
                     "termination_rate": sum(failures)/episodes})
    if not rows:
        raise ValueError("Shared environment provides no evaluation commands")
    return {"mean_return": sum(row["mean_return"] for row in rows)/len(rows),
            "termination_rate": sum(row["termination_rate"] for row in rows)/len(rows),
            "mean_length": sum(row["mean_length"] for row in rows)/len(rows),
            "commands_evaluated": len(rows), "episodes": len(rows)*episodes,
            "per_command": rows}


def atomic_json(path, value):
    temporary = path.with_name(path.name + ".tmp")
    temporary.write_text(json.dumps(value, allow_nan=False), encoding="utf-8")
    temporary.replace(path)


def atomic_checkpoint(agent, path):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + ".tmp.zip")
    agent.save(temporary)
    temporary.replace(path)


class TrainingSession:
    def __init__(self, agent, env, output, contract, *, resume=False,
                 checkpoint_steps=10000, checkpoint_seconds=60, evaluation_steps=25000):
        from .training import training_checkpoint_path

        self.agent, self.env, self.output = agent, env, output
        self.checkpoint = training_checkpoint_path(output)
        self.best = output.with_name(output.stem + ".best" + output.suffix)
        self.best_metrics = output.with_name(output.name + ".best-evaluation.json")
        self.history = output.with_name(output.name + ".evaluations.jsonl")
        self.checkpoint_steps, self.checkpoint_seconds = checkpoint_steps, checkpoint_seconds
        self.evaluation_steps = evaluation_steps
        old = getattr(agent, "saprog_training_state", None) if resume else None
        if old and old["contract"] != contract:
            raise ValueError("Checkpoint task/evaluation contract changed (commands, reward, model, "
                             "bounds or evaluation protocol). Review it and start a new output run.")
        self.state = old or {"contract": contract, "run_id": uuid.uuid4().hex,
                             "best_score": None, "last_evaluation": agent.num_timesteps}
        if resume and not old:
            print("Legacy checkpoint/JSON: no task metadata; review compatibility. "
                  "Starting a new evaluation baseline.", flush=True)
        self.agent.saprog_training_state = self.state
        # A best evaluation can have committed just before a crash of the latest save.
        if resume and self.best_metrics.exists():
            best = json.loads(self.best_metrics.read_text(encoding="utf-8"))
            if best.get("run_id") == self.state["run_id"]:
                self.state["best_score"] = best["mean_return"]
        self.last_save = agent.num_timesteps
        self.saved_at = time.monotonic()

    def save(self):
        from .policy import export_policy

        atomic_checkpoint(self.agent, self.checkpoint)
        export_policy(self.agent, self.env, self.output)
        self.last_save, self.saved_at = self.agent.num_timesteps, time.monotonic()
        print(f"Saved latest checkpoint and policy at {self.last_save} steps: {self.checkpoint}",
              flush=True)

    def checkpoint_due(self):
        return (self.agent.num_timesteps - self.last_save >= self.checkpoint_steps
                or time.monotonic() - self.saved_at >= self.checkpoint_seconds)

    def evaluation_due(self):
        return self.agent.num_timesteps - self.state["last_evaluation"] >= self.evaluation_steps

    def record_evaluation(self, result):
        from .policy import export_policy
        from .training import training_checkpoint_path

        if result is None:
            return False
        score = result["mean_return"]
        if not math.isfinite(score):
            raise ValueError("Cannot select a policy with a non-finite evaluation score")
        result = {**result, "training_steps": self.agent.num_timesteps,
                  "run_id": self.state["run_id"], "contract": self.state["contract"]}
        improved = self.state["best_score"] is None or score > self.state["best_score"]
        self.output.parent.mkdir(parents=True, exist_ok=True)
        if improved:
            previous_score = self.state["best_score"]
            self.state["best_score"] = score
            try:
                atomic_checkpoint(self.agent, training_checkpoint_path(self.best))
                export_policy(self.agent, self.env, self.best)
                atomic_json(self.best_metrics, result)
            except BaseException:
                # Do not persist a winning score for artifacts we failed to commit.
                self.state["best_score"] = previous_score
                raise
        self.state["last_evaluation"] = self.agent.num_timesteps
        with self.history.open("a", encoding="utf-8") as stream:
            stream.write(json.dumps({**result, "new_best": improved}, allow_nan=False) + "\n")
        print("Evaluation " + json.dumps({key: value for key, value in result.items()
                                        if key not in ("per_command", "contract")})
              + f"; new_best={improved}", flush=True)
        return improved


def train_continuously(agent, session, stop, callback, progress, *, steps=None):
    """No synthetic lifetime budget: each learn call advances one PPO rollout/update."""
    started = agent.num_timesteps
    session.save()  # Even a startup interruption has a recoverable initial state.
    try:
        while not stop.requested() and (steps is None or agent.num_timesteps-started < steps):
            agent.learn(total_timesteps=agent.n_steps * agent.n_envs,
                        callback=callback, reset_num_timesteps=False)
            if session.checkpoint_due():
                session.save()
            if not stop.requested() and session.evaluation_due():
                progress("evaluating", force=True)
                result = evaluate(agent, session.env, stop,
                                  seed=session.state["contract"]["seed"],
                                  episodes=session.state["contract"]["episodes_per_command"],
                                  heartbeat=lambda: progress("evaluating"))
                session.record_evaluation(result)
                session.save()
            progress("training", force=True)
    finally:
        progress("exporting", force=True)
        session.save()
