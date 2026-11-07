#!/usr/bin/env python3
"""Plot roll and pitch through one trick CSV from log_to_csv.py; the Lua trick is shaded.

    python3 sim/tools/plot_trick.py data/processed/00000002/axial_roll_01.csv \
        --out docs/figures/roll_baseline.png
"""

import argparse
import csv
from pathlib import Path

import numpy as np

SURFACE, INK, MUTED, GRID, BAND = "#fcfcfb", "#0b0b0b", "#52514e", "#e4e3df", "#efeeea"
SERIES = ("#2a78d6", "#eb6834")   # categorical slots 1 and 2


def read_angles_deg(path: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Time from Lua trick start (s), unwrapped roll (deg), pitch (deg), trick flag."""
    with path.open(newline="", encoding="utf-8") as handle:
        rows = list(csv.DictReader(handle))
    if not rows:
        raise SystemExit(f"{path}: no rows")
    t_s = np.array([float(r["t_s"]) for r in rows])
    roll_deg = np.degrees(np.unwrap([float(r["roll_rad"]) for r in rows]))
    pitch_deg = np.degrees([float(r["pitch_rad"]) for r in rows])
    trick = np.array([r["trick"] == "1" for r in rows])
    if not trick.any():
        raise SystemExit(f"{path}: no rows with trick = 1")
    return t_s - t_s[trick][0], roll_deg, pitch_deg, trick


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("csv", type=Path)
    p.add_argument("--out", type=Path, required=True, help="output .png")
    args = p.parse_args()

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.ticker import MultipleLocator

    t_s, roll_deg, pitch_deg, trick = read_angles_deg(args.csv)
    fig, axes = plt.subplots(2, 1, sharex=True, figsize=(7, 4.5), facecolor=SURFACE)
    for ax, y, color, title in zip(axes, (roll_deg, pitch_deg), SERIES,
                                   ("Roll (deg)", "Pitch (deg)")):
        ax.set_facecolor(SURFACE)
        ax.axvspan(t_s[trick][0], t_s[trick][-1], color=BAND, linewidth=0)
        ax.plot(t_s, y, color=color, linewidth=2)
        ax.set_title(title, loc="left", color=INK, fontsize=11)
        ax.grid(axis="y", color=GRID, linewidth=0.8)
        ax.tick_params(colors=MUTED, labelsize=9, length=0)
        for side in ("top", "right", "left"):
            ax.spines[side].set_visible(False)
        ax.spines["bottom"].set_color(GRID)
    axes[0].yaxis.set_major_locator(MultipleLocator(90))
    axes[0].text(t_s[trick][0], 1.02, " Lua trick", transform=axes[0].get_xaxis_transform(),
                 color=MUTED, fontsize=9, va="bottom")
    axes[1].set_xlabel("Time from Lua trick start (s)", color=MUTED, fontsize=9)
    fig.suptitle(args.csv.stem, x=0.02, ha="left", color=INK, fontsize=12)
    fig.tight_layout()
    fig.savefig(args.out, dpi=150, facecolor=SURFACE)
    print(f"Wrote {args.out}")


if __name__ == "__main__":
    main()
