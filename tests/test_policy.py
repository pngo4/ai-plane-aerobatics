"""Roll policy MLP: gradients, save/load and features (ml/policy.py)."""

import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ml"))
from policy import ALL_FEATURES, DEFAULT_FEATURES, OUTPUTS, Policy, RollState, backward, features, forward, init_weights  # noqa: E402


def test_backward_matches_numerical_gradient():
    rng = np.random.default_rng(0)
    params = init_weights([3, 5, 2], rng)
    x, y = rng.normal(size=(4, 3)), rng.normal(size=(4, 2))

    def loss(ps):
        return float(np.mean((forward(ps, x)[0] - y) ** 2))

    out, acts = forward(params, x)
    grads = backward(params, acts, 2 * (out - y) / out.size)
    for k, p in enumerate(params):
        idx = (0,) * p.ndim
        old = p[idx]
        p[idx] = old + 1e-6
        up = loss(params)
        p[idx] = old - 1e-6
        down = loss(params)
        p[idx] = old
        assert math.isclose(grads[k][idx], (up - down) / 2e-6, rel_tol=1e-4, abs_tol=1e-8)


def test_save_load_round_trip(tmp_path):
    rng = np.random.default_rng(1)
    n_in, n_out = len(DEFAULT_FEATURES), len(OUTPUTS)
    policy = Policy(DEFAULT_FEATURES, init_weights([n_in, 8, n_out], rng), rng.normal(size=n_in),
                    np.ones(n_in), rng.normal(size=n_out), np.full(n_out, 2.0))
    path = tmp_path / "p.npz"
    policy.save(path)
    x = rng.normal(size=(3, len(ALL_FEATURES)))
    assert np.allclose(Policy.load(path).predict(x), policy.predict(x))


def test_features_keep_roll_continuous_through_180():
    a = features(RollState(math.pi - 1e-3, 0, 0, 0, 0, 12, 0, 1, 3, 0, 0))
    b = features(RollState(-math.pi + 1e-3, 0, 0, 0, 0, 12, 0, 1, 3, 0, 0))
    assert np.allclose(a[:2], b[:2], atol=1e-2)
    assert len(a) == len(ALL_FEATURES)
