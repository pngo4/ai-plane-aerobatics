"""Roll policy: plane state -> ACRO rate targets + throttle, as a small numpy MLP.

Pure logic (no MAVLink, no files beyond load/save), numpy only, so the same code
runs in SITL now and on the Pi later. Training: ml/train_bc.py.

    from policy import Policy, RollState
    policy = Policy.load("data/models/roll_bc.npz")
    roll_rate, pitch_rate, yaw_rate, throttle_pct = policy.act(state)

Inputs (RollState, body rates and SI units) and outputs match the columns in
data/README.md: outputs are the `*_cmd_lp_*` labels, rad/s and percent.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path

import numpy as np

ALL_FEATURES = ("sin_roll", "cos_roll", "pitch_rad", "roll_rate_rad_s", "pitch_rate_rad_s",
            "yaw_rate_rad_s", "airspeed_m_s", "alt_change_m", "t_s", "roll_turned_rad",
            "yaw_change_rad", "entry_roll_rad")
DEFAULT_FEATURES = ("sin_roll", "cos_roll", "pitch_rad", "roll_rate_rad_s", "pitch_rate_rad_s",
                    "yaw_rate_rad_s", "airspeed_m_s", "alt_change_m", "roll_turned_rad")
OUTPUTS = ("roll_rate_cmd_lp_rad_s", "pitch_rate_cmd_lp_rad_s", "yaw_rate_cmd_lp_rad_s",
           "throttle_cmd_lp_pct")


@dataclass(frozen=True)
class RollState:
    """What the policy sees at one step. Time, altitude and roll are counted from the roll start."""
    roll_rad: float
    pitch_rad: float
    roll_rate_rad_s: float
    pitch_rate_rad_s: float
    yaw_rate_rad_s: float
    airspeed_m_s: float
    alt_change_m: float       # altitude now minus at the roll start
    t_s: float                # time since the roll start
    roll_turned_rad: float    # unwrapped roll change since the roll start (+ = right)
    yaw_change_rad: float     # yaw now minus at the roll start, wrapped to +-pi
    entry_roll_rad: float     # bank at the roll start


def features(s: RollState) -> np.ndarray:
    """All features, in ALL_FEATURES order. sin/cos keep the roll angle continuous through 180 deg."""
    return np.array([math.sin(s.roll_rad), math.cos(s.roll_rad), s.pitch_rad,
                     s.roll_rate_rad_s, s.pitch_rate_rad_s, s.yaw_rate_rad_s,
                     s.airspeed_m_s, s.alt_change_m, s.t_s, s.roll_turned_rad,
                     s.yaw_change_rad, s.entry_roll_rad])


def init_weights(sizes: list[int], rng: np.random.Generator) -> list[np.ndarray]:
    """[W1, b1, W2, b2, ...] for a tanh MLP with these layer sizes (Xavier init)."""
    params = []
    for n_in, n_out in zip(sizes[:-1], sizes[1:]):
        params.append(rng.normal(0.0, math.sqrt(1.0 / n_in), (n_in, n_out)))
        params.append(np.zeros(n_out))
    return params


def forward(params: list[np.ndarray], x: np.ndarray) -> tuple[np.ndarray, list[np.ndarray]]:
    """Normalized inputs (N, in) -> normalized outputs (N, out), plus each layer's activations."""
    acts = [x]
    for i in range(0, len(params), 2):
        z = acts[-1] @ params[i] + params[i + 1]
        acts.append(z if i == len(params) - 2 else np.tanh(z))
    return acts[-1], acts


def backward(params: list[np.ndarray], acts: list[np.ndarray],
             grad_out: np.ndarray) -> list[np.ndarray]:
    """Gradients of the loss for each parameter, given d loss / d output."""
    grads = [np.empty(0)] * len(params)
    g = grad_out
    for i in range(len(params) - 2, -1, -2):
        grads[i] = acts[i // 2].T @ g
        grads[i + 1] = g.sum(axis=0)
        if i > 0:
            g = (g @ params[i].T) * (1.0 - acts[i // 2] ** 2)
    return grads


@dataclass
class Policy:
    """Trained MLP with its input features and the normalization it was trained with."""
    feature_names: tuple[str, ...]
    params: list[np.ndarray]
    x_mean: np.ndarray
    x_std: np.ndarray
    y_mean: np.ndarray
    y_std: np.ndarray

    def predict(self, x: np.ndarray) -> np.ndarray:
        """Rows of all features (N, len(ALL_FEATURES)) -> commands (N, len(OUTPUTS))."""
        x = x[:, [ALL_FEATURES.index(f) for f in self.feature_names]]
        y, _ = forward(self.params, (x - self.x_mean) / self.x_std)
        return y * self.y_std + self.y_mean

    def act(self, s: RollState) -> tuple[float, float, float, float]:
        """(roll, pitch, yaw rate in rad/s, throttle in %) for one state."""
        y = self.predict(features(s)[None, :])[0]
        return float(y[0]), float(y[1]), float(y[2]), float(y[3])

    def save(self, path: Path) -> None:
        path.parent.mkdir(parents=True, exist_ok=True)
        arrays = {f"p{i}": p for i, p in enumerate(self.params)}
        np.savez(path, x_mean=self.x_mean, x_std=self.x_std, y_mean=self.y_mean,
                 y_std=self.y_std, features=np.array(self.feature_names), outputs=np.array(OUTPUTS),
                 **arrays)

    @classmethod
    def load(cls, path: Path) -> "Policy":
        d = np.load(path)
        names = tuple(str(f) for f in d["features"])
        if not set(names) <= set(ALL_FEATURES) or tuple(d["outputs"]) != OUTPUTS:
            raise ValueError(f"{path} was trained with other features or outputs; retrain it")
        n = sum(1 for k in d.files if k.startswith("p"))
        return cls(names, [d[f"p{i}"] for i in range(n)], d["x_mean"], d["x_std"],
                   d["y_mean"], d["y_std"])
