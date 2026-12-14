"""P2P plans in world XY. The solve and the committed stop may have different epochs."""
from dataclasses import dataclass
import json

import numpy as np

from .origin import number


@dataclass
class StopPlan:
    states: np.ndarray
    controls: np.ndarray
    stamp: float


def encode_plan(name, stamp, dt, prediction, stop):
    backup = None if stop is None else dict(
        stamp=stop.stamp, states=stop.states.tolist(), controls=stop.controls.tolist())
    return json.dumps(dict(uav=name, stamp=stamp, dt=dt, prediction=prediction.tolist(),
                           stop_plan=backup), allow_nan=False, separators=(",", ":"))


def matrix(rows, shape):
    values = np.asarray(rows)
    if values.shape != shape or values.dtype.kind not in "fiu" or not np.isfinite(values).all():
        raise ValueError("invalid shared plan matrix")
    return values.astype(float, copy=False)


def decode_plan(text, name, cfg, now):
    """Reject partial, non-finite, expired or incompatible plans as a unit."""
    try:
        data = json.loads(text)
        stamp, dt = data["stamp"], cfg["TIMESTEP"]
        if (data["uav"] != name or data["dt"] != dt or not number(stamp)
                or not 0 <= now - stamp <= 3 * dt):
            return None
        horizon = cfg["HORIZON_LENGTH"]
        prediction = matrix(data["prediction"], (horizon + 1, 6))
        backup = data["stop_plan"]
        stop = None
        if backup is not None:
            h = cfg["BACKUP_HORIZON"] if cfg["CONTINGENCY"] else horizon
            if not number(backup["stamp"]) or not 0 <= backup["stamp"] <= stamp:
                return None
            stop = StopPlan(matrix(backup["states"], (h + 1, 6)),
                            matrix(backup["controls"], (h, 2)), backup["stamp"])
        return stamp, prediction, stop
    except (ValueError, KeyError, TypeError, OverflowError, RecursionError):
        return None
