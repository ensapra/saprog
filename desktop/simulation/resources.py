"""Resource selection without importing the optional simulation/ML stack."""

import os


def available_cpus():
    counts = [getattr(os, "process_cpu_count", os.cpu_count)() or 1]
    if hasattr(os, "sched_getaffinity"):
        counts.append(len(os.sched_getaffinity(0)))
    return max(1, min(counts))


def worker_count(requested=0):
    """Reserve one logical CPU for the learner/UI, cap automatic fan-out at four."""
    capacity = max(1, available_cpus() - 1)
    if requested < 0 or requested > capacity:
        raise ValueError(f"workers must be 0 (automatic) or 1..{capacity} on this machine")
    return requested or min(4, capacity)


def limit_cpu_threads():
    # Inherited by spawn children before NumPy/PyTorch imports.
    for name in ("OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS",
                 "NUMEXPR_NUM_THREADS", "VECLIB_MAXIMUM_THREADS"):
        os.environ[name] = "1"


def select_device(torch, requested="auto"):
    if requested == "cpu":
        return "cpu", "CPU explicitly selected"
    try:
        if not torch.cuda.is_available():
            raise RuntimeError("PyTorch reports no compatible CUDA device")
        # Availability alone does not guarantee that this build can execute kernels.
        probe = torch.ones(1, device="cuda") + 1
        probe.cpu()
        torch.cuda.synchronize()
        return "cuda", f"CUDA: {torch.cuda.get_device_name(0)}"
    except (RuntimeError, AssertionError) as error:
        if requested == "cuda":
            raise RuntimeError(f"Requested CUDA device is unusable: {error}") from error
        return "cpu", f"CPU fallback: {error}"
