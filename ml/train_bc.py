#!/usr/bin/env python3
"""Behavior cloning: train the roll policy (ml/policy.py) on the Lua roll dataset.

Reads the clean rolls of a `./aero dataset` run (manifest.csv + axial_roll_NNN.csv,
columns in data/README.md), trains a tanh MLP from the plane state to the
low-passed Lua commands, and reports the error on a separate test run. Rolls,
not rows, are split into train and validation, so the validation rolls are unseen.

    python3 ml/train_bc.py --train data/processed/roll_dataset_train \\
        --test data/processed/roll_dataset_test --out data/models/roll_bc.npz

Writes the policy (.npz) and a .json beside it with the seed, settings, data
sources and errors.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from policy import ALL_FEATURES, DEFAULT_FEATURES, OUTPUTS, Policy, backward, forward, init_weights  # noqa: E402

REPO = Path(__file__).resolve().parents[1]
OUT_UNITS = ("deg/s", "deg/s", "deg/s", "%")


def roll_rows(path: Path) -> tuple[np.ndarray, np.ndarray]:
    """All features (ALL_FEATURES order) and labels for the rows of one roll CSV where the Lua script commands.

    Time, altitude and roll turned are counted from the first row with trick = 1.
    """
    with path.open(newline="") as f:
        rows = [r for r in csv.DictReader(f) if r["trick"] == "1"]
    if not rows:
        raise ValueError(f"{path}: no rows with trick = 1")
    t0 = float(rows[0]["t_s"])
    alt0 = float(rows[0]["alt_rel_home_m"])
    yaw0 = float(rows[0]["yaw_rad"])
    roll0 = roll_prev = float(rows[0]["roll_rad"])
    turned = 0.0
    x, y = [], []
    for r in rows:
        roll = float(r["roll_rad"])
        turned += math.remainder(roll - roll_prev, math.tau)
        roll_prev = roll
        if r[OUTPUTS[0]] == "":
            continue   # before the script's first command
        x.append([math.sin(roll), math.cos(roll), float(r["pitch_rad"]),
                  float(r["roll_rate_rad_s"]), float(r["pitch_rate_rad_s"]),
                  float(r["yaw_rate_rad_s"]), float(r["airspeed_m_s"]),
                  float(r["alt_rel_home_m"]) - alt0, float(r["t_s"]) - t0, turned,
                  math.remainder(float(r["yaw_rad"]) - yaw0, math.tau), roll0])
        y.append([float(r[k]) for k in OUTPUTS])
    if not x:
        raise ValueError(f"{path}: no labelled rows")
    return np.array(x), np.array(y)


def load_dataset(folder: Path) -> list[tuple[np.ndarray, np.ndarray]]:
    """One (features, labels) pair per clean roll listed in folder/manifest.csv."""
    manifest = folder / "manifest.csv"
    if not manifest.exists():
        sys.exit(f"{manifest} not found. Point --train/--test at a ./aero dataset output folder.")
    with manifest.open(newline="") as f:
        names = [r["csv"] for r in csv.DictReader(f) if r["status"] == "clean" and r["csv"]]
    if not names:
        sys.exit(f"{manifest} lists no clean rolls")
    return [roll_rows(folder / n) for n in names]


def stack(rolls: list[tuple[np.ndarray, np.ndarray]]) -> tuple[np.ndarray, np.ndarray]:
    return np.concatenate([r[0] for r in rolls]), np.concatenate([r[1] for r in rolls])


def rmse(policy: Policy, x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """RMS error per output, in OUT_UNITS."""
    err = np.sqrt(np.mean((policy.predict(x) - y) ** 2, axis=0))
    return err * np.array([180 / math.pi] * 3 + [1.0])


def train(x: np.ndarray, y: np.ndarray, x_val: np.ndarray, y_val: np.ndarray,
          names: tuple[str, ...], hidden: list[int], epochs: int, lr: float, batch: int,
          seed: int) -> Policy:
    """Adam on mean squared error of normalized outputs; keeps the best validation epoch.

    x, x_val hold all features; only those in names are used.
    """
    rng = np.random.default_rng(seed)
    cols = [ALL_FEATURES.index(f) for f in names]
    x, x_val = x[:, cols], x_val[:, cols]
    x_mean, x_std = x.mean(axis=0), x.std(axis=0) + 1e-6
    y_mean, y_std = y.mean(axis=0), y.std(axis=0) + 1e-6
    xn, yn = (x - x_mean) / x_std, (y - y_mean) / y_std
    xv, yv = (x_val - x_mean) / x_std, (y_val - y_mean) / y_std
    params = init_weights([x.shape[1], *hidden, y.shape[1]], rng)
    m = [np.zeros_like(p) for p in params]
    v = [np.zeros_like(p) for p in params]
    b1, b2, step = 0.9, 0.999, 0
    best, best_params = math.inf, [p.copy() for p in params]
    for epoch in range(epochs):
        order = rng.permutation(len(xn))
        for i in range(0, len(order), batch):
            idx = order[i:i + batch]
            out, acts = forward(params, xn[idx])
            grads = backward(params, acts, 2 * (out - yn[idx]) / out.size)
            step += 1
            for k, g in enumerate(grads):
                m[k] = b1 * m[k] + (1 - b1) * g
                v[k] = b2 * v[k] + (1 - b2) * g * g
                params[k] -= lr * (m[k] / (1 - b1 ** step)) / (np.sqrt(v[k] / (1 - b2 ** step)) + 1e-8)
        val = float(np.mean((forward(params, xv)[0] - yv) ** 2))
        if val < best:
            best, best_params = val, [p.copy() for p in params]
        if epoch % 25 == 0 or epoch == epochs - 1:
            print(f"  epoch {epoch:4d}  val mse {val:.4f}  (best {best:.4f})")
    return Policy(names, best_params, x_mean, x_std, y_mean, y_std)


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--train", type=Path, nargs="+", required=True,
                   help="training dataset folders (e.g. a Lua run and a --dart-rate run)")
    p.add_argument("--test", type=Path, required=True, help="test dataset folder (other seed)")
    p.add_argument("--out", type=Path, default=REPO / "data" / "models" / "roll_bc.npz")
    p.add_argument("--features", nargs="+", default=list(DEFAULT_FEATURES), choices=ALL_FEATURES,
                   help="policy inputs (default: all but t_s, so the roll is paced by the roll angle)")
    p.add_argument("--hidden", type=int, nargs="+", default=[64, 64], help="hidden layer sizes")
    p.add_argument("--epochs", type=int, default=300)
    p.add_argument("--lr", type=float, default=1e-3)
    p.add_argument("--batch", type=int, default=256)
    p.add_argument("--val-frac", type=float, default=0.1, help="training rolls held out")
    p.add_argument("--seed", type=int, default=0)
    args = p.parse_args()

    rolls = [roll for folder in args.train for roll in load_dataset(folder)]
    test = load_dataset(args.test)
    rng = np.random.default_rng(args.seed)
    order = rng.permutation(len(rolls))
    n_val = max(1, round(args.val_frac * len(rolls)))
    val = [rolls[i] for i in order[:n_val]]
    fit = [rolls[i] for i in order[n_val:]]
    x, y = stack(fit)
    x_val, y_val = stack(val)
    x_test, y_test = stack(test)
    print(f"Rolls: {len(fit)} train, {len(val)} validation, {len(test)} test "
          f"({len(x)}, {len(x_val)}, {len(x_test)} rows)")

    names = tuple(args.features)
    policy = train(x, y, x_val, y_val, names, args.hidden, args.epochs, args.lr, args.batch, args.seed)
    mean_only = Policy(names, [np.zeros((len(names), len(OUTPUTS))), np.zeros(len(OUTPUTS))],
                       policy.x_mean, policy.x_std, policy.y_mean, policy.y_std)
    errors = {"policy": rmse(policy, x_test, y_test), "mean_label": rmse(mean_only, x_test, y_test)}
    print("Test RMS error:")
    for k, unit in zip(range(len(OUTPUTS)), OUT_UNITS):
        print(f"  {OUTPUTS[k]:26s} {errors['policy'][k]:7.1f} {unit}"
              f"   (constant mean label: {errors['mean_label'][k]:.1f})")

    policy.save(args.out)
    info = {
        "seed": args.seed, "hidden": args.hidden, "epochs": args.epochs, "lr": args.lr,
        "batch": args.batch, "val_frac": args.val_frac, "features": names, "outputs": OUTPUTS,
        "train": {"folders": [{"folder": str(f), "manifest_sha256": sha256(f / "manifest.csv")}
                              for f in args.train],
                  "rolls": len(fit), "val_rolls": len(val)},
        "test": {"folder": str(args.test), "manifest_sha256": sha256(args.test / "manifest.csv"),
                 "rolls": len(test)},
        "test_rmse": {k: dict(zip(OUTPUTS, map(float, e))) for k, e in errors.items()},
    }
    for entry in info["train"]["folders"]:
        run = Path(entry["folder"]) / "run.json"
        if run.exists():
            entry["run"] = json.loads(run.read_text())
    run = args.test / "run.json"
    if run.exists():
        info["test"]["run"] = json.loads(run.read_text())
    args.out.with_suffix(".json").write_text(json.dumps(info, indent=2))
    print(f"Wrote {args.out} and {args.out.with_suffix('.json').name}")


if __name__ == "__main__":
    main()
