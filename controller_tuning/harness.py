"""Controller interface and deterministic closed-loop bench."""
from dataclasses import dataclass
import math
from statistics import fmean
from typing import Protocol


@dataclass(frozen=True)
class Step:
    time_s: float
    dt_s: float
    target_mps: float
    measured_mps: float


class Controller(Protocol):
    def step(self, sample: Step) -> float:
        """Return requested longitudinal acceleration in m/s²."""


class Proportional:
    def __init__(self, gain):
        self.gain = gain

    def step(self, sample):
        return self.gain * (sample.target_mps - sample.measured_mps)


def benchmark(controller: Controller, targets, dt_s, acceleration_limit=3.0):
    """Exercise a controller with an idealized one-dimensional simulated plant."""
    if not math.isfinite(dt_s) or dt_s <= 0:
        raise ValueError("dt must be finite and positive")
    if not math.isfinite(acceleration_limit) or acceleration_limit <= 0:
        raise ValueError("acceleration limit must be finite and positive")
    rows = []
    speed = 0.0
    for index, target in enumerate(targets):
        if not math.isfinite(target) or target < 0:
            raise ValueError("target speeds must be finite and non-negative")
        sample = Step(index * dt_s, dt_s, target, speed)
        requested = float(controller.step(sample))
        if not math.isfinite(requested):
            raise ValueError("controller returned non-finite acceleration")
        applied = min(acceleration_limit, max(-acceleration_limit, requested))
        rows.append({
            "time_s": sample.time_s, "target_mps": target, "measured_mps": speed,
            "requested_mps2": requested, "applied_mps2": applied,
        })
        speed = max(0.0, speed + applied * dt_s)
    if not rows:
        raise ValueError("provide at least one target")
    errors = [row["target_mps"] - row["measured_mps"] for row in rows]
    return rows, {
        "rmse_mps": math.sqrt(fmean(error ** 2 for error in errors)),
        "peak_absolute_error_mps": max(abs(error) for error in errors),
        "limited_steps": sum(row["requested_mps2"] != row["applied_mps2"] for row in rows),
    }
