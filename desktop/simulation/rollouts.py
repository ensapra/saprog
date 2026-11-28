"""Spawn-only SB3 rollout workers with bounded startup/IPC and cleanup."""

import multiprocessing as mp
import signal

from stable_baselines3.common.vec_env import SubprocVecEnv
from stable_baselines3.common.vec_env.base_vec_env import CloudpickleWrapper, VecEnv
from stable_baselines3.common.vec_env.subproc_vec_env import _worker


def rollout_worker(*args):
    # The parent handles console interrupts and asks workers to close safely.
    for name in ("SIGINT", "SIGBREAK"):
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), signal.SIG_IGN)
    import torch

    torch.set_num_threads(1)
    _worker(*args)  # Uncaught exceptions retain the worker's original traceback.


class CheckedConnection:
    def __init__(self, connection, index, timeout):
        self.connection, self.index, self.timeout = connection, index, timeout

    def send(self, value):
        try:
            self.connection.send(value)
        except (OSError, EOFError) as error:
            raise RuntimeError(f"Rollout worker {self.index} failed sending a request") from error

    def recv(self):
        try:
            if not self.connection.poll(self.timeout):
                raise RuntimeError(
                    f"Rollout worker {self.index} timed out after {self.timeout}s; "
                    "check worker startup/physics logs")
            return self.connection.recv()
        except (OSError, EOFError) as error:
            raise RuntimeError(
                f"Rollout worker {self.index} disconnected; see worker traceback above") from error

    def close(self):
        self.connection.close()


class RolloutEnvs(SubprocVecEnv):
    def __init__(self, factories, timeout=120):
        self.waiting, self.closed = False, False
        self.processes, self.remotes, self.work_remotes = [], [], []
        context = mp.get_context("spawn")
        try:
            for index, factory in enumerate(factories):
                parent, child = context.Pipe()
                self.remotes.append(CheckedConnection(parent, index, timeout))
                self.work_remotes.append(child)
                process = context.Process(target=rollout_worker,
                                          args=(child, parent, CloudpickleWrapper(factory)),
                                          daemon=True)
                process.start()
                self.processes.append(process)
                child.close()
            self.remotes[0].send(("get_spaces", None))
            observation_space, action_space = self.remotes[0].recv()
            VecEnv.__init__(self, len(factories), observation_space, action_space)
        except BaseException:
            self.close()
            raise

    def close(self):
        if self.closed:
            return
        for remote in self.remotes:
            try:
                remote.send(("close", None))
            except RuntimeError:
                pass
        for process in self.processes:
            process.join(timeout=1)
            if process.is_alive():
                process.terminate()
                process.join(timeout=1)
        for remote in [*self.remotes, *self.work_remotes]:
            remote.close()
        self.closed = True
