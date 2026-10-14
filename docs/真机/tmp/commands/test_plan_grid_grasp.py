#!/usr/bin/env python3
"""Regression test for read-only unified grid planner gates."""
import json
import subprocess
import sys
from pathlib import Path

PLANNER = Path(__file__).with_name("plan_grid_grasp.py")
CASES = [
    ("A", ["--forward-mm", "160", "--right-mm", "70"], 0, True),
    ("C-R20", ["--forward-mm", "130", "--right-mm", "20"], 0, True),
    ("L20", ["--forward-mm", "130", "--left-mm", "20"], 0, True),
    ("D", ["--forward-mm", "120", "--left-mm", "80"], 0, True),
    ("E", ["--forward-mm", "175", "--right-mm", "120"], 0, True),
]
for name, args, expected_rc, expected_best in CASES:
    command = [sys.executable, str(PLANNER), *args]
    result = subprocess.run(command, capture_output=True, text=True, check=False)
    if result.returncode != expected_rc:
        print(f"{name}: returncode={result.returncode}, expected={expected_rc}")
        print(result.stderr)
        raise SystemExit(1)
    marker = result.stdout.find("{\n")
    if marker < 0:
        print(f"{name}: no JSON output")
        raise SystemExit(1)
    report = json.loads(result.stdout[marker:])
    has_best = report["best"] is not None
    if has_best != expected_best:
        print(f"{name}: best={has_best}, expected={expected_best}")
        raise SystemExit(1)
    print(f"{name}: PASS returncode={result.returncode} best={has_best}")
print("unified planner regression: PASS")
