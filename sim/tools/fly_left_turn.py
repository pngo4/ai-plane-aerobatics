#!/usr/bin/env python3
"""Fly one guarded 90-degree left turn in SITL.

Usage: python3 sim/tools/fly_left_turn.py --help
Or: ./aero left-turn
"""

from fly_trick import main


if __name__ == "__main__":
    raise SystemExit(main("left-turn"))
