#!/usr/bin/env python3
"""Fly one guarded upright-entry inside loop in SITL.

Usage: python3 sim/tools/fly_loop.py --help
Or: ./aero loop
"""

from fly_trick import main


if __name__ == "__main__":
    raise SystemExit(main("loop"))
