"""Training lifecycle and evaluation; commands and rewards belong to WalkingEnv."""

import hashlib
import json
import math
import signal
import time
import uuid
from contextlib import contextmanager
from pathlib import Path

# Explicit acceptance gates: progress/survival/stand are the original contract;
# gait gates make diagonal cadence and grounded-foot quality observable before
# anyone treats a simulation score as hardware-ready.
PROGRESS_GATE_PERCENT = 70
DIRECTION_GATE_PERCENT = 50
FALL_FREE_GATE_PERCENT = 95
STAND_DRIFT_GATE_METRES = .02
GAIT_GATE_PERCENT = 60
FOOT_SLIP_GATE_METRES_PER_SECOND = .03
BODY_OSCILLATION_GATE = .3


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
    from . import actuator, engine, environment, model, policy, train, training
    from .model import configuration_signature

    return {
        "signature": configuration_signature(),
        "task_sha256": hashlib.sha256("\n".join(
            Path(module.__file__).read_text(encoding="utf-8")
            for module in (actuator, engine, environment, model, policy, training, train)
        ).encode() + Path(__file__).read_bytes()).hexdigest(),
        "evaluation_version": 4,
        "commands": [list(command) for command in env.commands],
        "bounds": env.sim.bounds.tolist(), "nominal": env.sim.initial.tolist(),
        "episode_steps": env.max_steps, "seed": seed, "episodes_per_command": episodes,
        "randomize": env.randomize,
    }


def deployment_gates(result):
    """Return explicit, independently checkable simulation acceptance gates."""
    per_command = result.get("per_command", [])
    moving = [row for row in per_command if row.get("progress_percent") is not None]
    turning = [row for row in per_command if abs(row.get("command", [0, 0, 0])[2]) > 1e-3]
    gait = result.get("gait_percent")
    slip = result.get("foot_slip")
    oscillation = result.get("body_oscillation")
    gates = {
        "complete_sweep": bool(per_command)
                          and len(per_command) == result.get("commands_evaluated", 0),
        "directional_progress": ((result.get("progress_percent") or 0) >= PROGRESS_GATE_PERCENT
                                 if moving else bool(turning) and all(
                                     (row.get("yaw_progress_percent") or 0) >= PROGRESS_GATE_PERCENT
                                     for row in turning)),
        "every_direction": bool(moving or turning) and all(
            row["progress_percent"] >= DIRECTION_GATE_PERCENT for row in moving) and all(
                (row.get("yaw_progress_percent") or 0) >= DIRECTION_GATE_PERCENT for row in turning),
        "turning": all((row.get("yaw_progress_percent") or 0) >= DIRECTION_GATE_PERCENT
                       for row in per_command if abs(row.get("command", [0, 0, 0])[2]) > 1e-3),
        "fall_free": result.get("fall_free_percent", 0) >= FALL_FREE_GATE_PERCENT,
        "standstill": result.get("standstill_drift", 0.) <= STAND_DRIFT_GATE_METRES,
        "diagonal_gait": gait is not None and gait >= GAIT_GATE_PERCENT,
        "foot_slip": slip is not None and slip <= FOOT_SLIP_GATE_METRES_PER_SECOND,
        "body_oscillation": (oscillation is not None
                             and oscillation <= BODY_OSCILLATION_GATE),
    }
    gates["pass"] = all(gates.values())
    return gates


def evaluate(agent, env, stop, *, seed=10000, episodes=2, heartbeat=lambda: None):
    """Equal coverage of the command set, logging explicit directional results."""
    from .policy import PERIOD

    rows = []
    for command in env.commands:
        returns, lengths, failures = [], [], []
        progress_total = expected_total = drift_total = yaw_total = 0.
        speed_total = target_total = 0.
        gait_total = slip_total = oscillation_total = cadence_total = duty_total = 0.
        observed_steps = gait_steps = 0
        for episode in range(episodes):
            if stop.requested():
                return None  # Partial coverage must never select a best policy.
            obs, _ = env.reset(seed=seed + episode, options={"command": command})
            total = 0.
            for length in range(1, env.max_steps + 1):
                if stop.requested():
                    return None
                action, _ = agent.predict(obs, deterministic=True)
                obs, reward, terminated, truncated, info = env.step(action)
                total += float(reward)
                observed_steps += 1
                progress_total += float(info.get("progress", 0.))
                drift_total += float(info.get("standstill_drift", 0.))
                speed_total += float(info.get("body_speed", 0.))
                target_total += float(info.get("target_speed", 0.))
                yaw_total += float(info.get("yaw_progress", 0.))
                if any(abs(value) > 1e-3 for value in command):
                    gait_total += float(info.get("diagonal_coherence", 0.))
                    slip_total += float(info.get("foot_slip", 0.))
                    oscillation_total += float(info.get("body_oscillation", 0.))
                    cadence_total += float(info.get("cadence_hz", 0.))
                    duty_total += float(info.get("duty_error", 0.))
                    gait_steps += 1
                heartbeat()
                if terminated or truncated:
                    break
            if not math.isfinite(total):
                raise ValueError("Evaluation returned a non-finite reward; inspect the shared task")
            returns.append(total)
            lengths.append(length)
            failures.append(bool(terminated))
        expected_total = math.hypot(*command[:2])*env.max_steps*PERIOD*episodes
        expected_yaw = abs(command[2])*env.max_steps*PERIOD*episodes
        rows.append({
            "command": list(command), "mean_return": sum(returns)/episodes,
            "mean_length": sum(lengths)/episodes,
            "termination_rate": sum(failures)/episodes,
            "fall_free_percent": round(100*(episodes-sum(failures))/episodes),
            "progress_percent": (round(100*progress_total/expected_total)
                                 if expected_total > 0 else None),
            "net_progress": progress_total, "expected_progress": expected_total,
            "yaw_progress_percent": (round(100*yaw_total/expected_yaw)
                                     if expected_yaw > 0 else None),
            "mean_speed": speed_total/max(1, observed_steps),
            "target_speed": target_total/max(1, observed_steps),
            "standstill_drift": drift_total/episodes,
            "gait_steps": gait_steps,
            "diagonal_coherence": gait_total/gait_steps if gait_steps else None,
            "gait_percent": round(100*gait_total/gait_steps) if gait_steps else None,
            "foot_slip": slip_total/gait_steps if gait_steps else None,
            "body_oscillation": oscillation_total/gait_steps if gait_steps else None,
            "cadence_hz": cadence_total/gait_steps if gait_steps else None,
            "duty_error": duty_total/gait_steps if gait_steps else None,
        })
    if not rows:
        raise ValueError("Shared environment provides no evaluation commands")
    moving = [row for row in rows if row["progress_percent"] is not None]
    stand = [row for row in rows if not any(abs(value) > 1e-3 for value in row["command"])]
    expected_total = sum(row["expected_progress"] for row in moving)
    gait_steps = sum(row["gait_steps"] for row in rows)

    def gait_average(key):
        if not gait_steps:
            return None
        return sum((row[key] or 0.)*row["gait_steps"] for row in rows)/gait_steps

    gait = gait_average("diagonal_coherence")
    result = {
        "mean_return": sum(row["mean_return"] for row in rows)/len(rows),
        "termination_rate": sum(row["termination_rate"] for row in rows)/len(rows),
        "mean_length": sum(row["mean_length"] for row in rows)/len(rows),
        "fall_free_percent": round(sum(row["fall_free_percent"] for row in rows)/len(rows)),
        "progress_percent": (round(100*sum(row["net_progress"] for row in moving)/expected_total)
                             if expected_total > 0 else None),
        "net_progress": sum(row["net_progress"] for row in moving),
        "expected_progress": expected_total,
        "standstill_drift": (sum(row["standstill_drift"] for row in stand)/len(stand)
                             if stand else 0.),
        "gait_steps": gait_steps,
        "gait_percent": round(100*gait) if gait is not None else None,
        "foot_slip": gait_average("foot_slip"),
        "body_oscillation": gait_average("body_oscillation"),
        "cadence_hz": gait_average("cadence_hz"),
        "duty_error": gait_average("duty_error"),
        "commands_evaluated": len(rows), "episodes": len(rows)*episodes,
        "per_command": rows,
    }
    result["gates"] = deployment_gates(result)
    return result


def selection_score(result):
    """Rank passing gates first, survival second, then bounded task quality.

    One percentage point of survival beats every possible quality improvement.
    Overspeed cannot buy priority over survival.
    """
    progress = result.get("progress_percent")
    if progress is None:
        yaw = [row["yaw_progress_percent"] for row in result.get("per_command", [])
               if row.get("yaw_progress_percent") is not None]
        progress = sum(yaw)/len(yaw) if yaw else 0.
    progress = min(100., max(0., progress))
    fall_free = min(100., max(0., result.get("fall_free_percent", 0.)))
    stand_drift = max(0., float(result.get("standstill_drift", 0.)))
    stand_score = 1. / (1. + stand_drift/.02)
    gait = min(100., max(0., result.get("gait_percent") or 0.))/100.
    quality = .6*progress/100. + .3*gait + .1*stand_score
    return 2.*deployment_gates(result)["pass"] + fall_free/100. + .001*quality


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
                             "best_score": None, "best_selection_score": None,
                             "last_evaluation": agent.num_timesteps}
        if resume and not old:
            print("Legacy checkpoint/JSON: no task metadata; review compatibility. "
                  "Starting a new evaluation baseline.", flush=True)
        self.agent.saprog_training_state = self.state
        # A best evaluation can have committed just before a crash of the latest save.
        if resume and self.best_metrics.exists():
            best = json.loads(self.best_metrics.read_text(encoding="utf-8"))
            if best.get("run_id") == self.state["run_id"]:
                self.state["best_score"] = best["mean_return"]
                self.state["best_selection_score"] = best.get(
                    "selection_score", selection_score(best))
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
        mean_return = result["mean_return"]
        if not math.isfinite(mean_return):
            raise ValueError("Cannot select a policy with a non-finite evaluation score")
        score = selection_score(result)
        result = {**result, "gates": deployment_gates(result), "selection_score": score,
                  "training_steps": self.agent.num_timesteps,
                  "run_id": self.state["run_id"], "contract": self.state["contract"]}
        previous = self.state.get("best_selection_score")
        improved = previous is None or score > previous
        self.output.parent.mkdir(parents=True, exist_ok=True)
        if improved:
            previous_return = self.state["best_score"]
            self.state["best_score"] = mean_return
            self.state["best_selection_score"] = score
            try:
                atomic_checkpoint(self.agent, training_checkpoint_path(self.best))
                export_policy(self.agent, self.env, self.best)
                atomic_json(self.best_metrics, result)
            except BaseException:
                # Do not persist a winning score for artifacts we failed to commit.
                self.state["best_score"] = previous_return
                self.state["best_selection_score"] = previous
                raise
        self.state["last_evaluation"] = self.agent.num_timesteps
        with self.history.open("a", encoding="utf-8") as stream:
            stream.write(json.dumps({**result, "new_best": improved}, allow_nan=False) + "\n")
        print("Evaluation " + json.dumps({key: value for key, value in result.items()
                                        if key not in ("per_command", "contract", "gates")})
              + f"; gates={json.dumps(result['gates'])}; new_best={improved}", flush=True)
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
