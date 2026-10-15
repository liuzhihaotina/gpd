#!/usr/bin/env python3
"""Offline regression for narrowly scoped trial-13 pitch-66 strategy."""
from __future__ import annotations

import copy
import json
import subprocess
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
DATA = HERE.parent / "data"
sys.path.insert(0, str(HERE))
import plan_grid_grasp as planner


def run(center: list[float]):
    command = [
        sys.executable, str(HERE / "plan_grid_grasp.py"),
        "--base-x-m", str(center[0]), "--base-y-m", str(center[1]), "--no-ik",
    ]
    result = subprocess.run(command, capture_output=True, text=True, timeout=10, check=True)
    report = json.loads(result.stdout)
    assert report["servo_command_sent"] is False
    return report


def main():
    before = json.loads((DATA / "grasp_trial_13_pitch66_fresh_base.json").read_text())
    after = json.loads((DATA / "trial13_pitch66_post_base.json").read_text())
    trial12 = json.loads((DATA / "grasp_trial_12_base.json").read_text())
    reference = np.array(before["center_base_corrected_m"][:2])
    assert np.allclose(reference, planner.NEAR_BASE_CENTER_M, atol=1e-9)

    reference_plan = run(reference.tolist())
    near_base = [c for c in reference_plan["candidates"] if c["local_strategy"]]
    assert len(near_base) == 1
    selected = near_base[0]
    assert selected["pitch_deg"] == 66.0
    assert selected["height_profile"] == {"high": .080, "near": .040,
                                            "grasp": .020, "lift": .040}
    assert selected["grasp_height_strategy"]["reference_position_match"]
    assert not selected["grasp_height_strategy"]["physically_validated_at_requested_configuration"]
    assert selected["automatic_safety_reasons"] == [
        "pitch66 near-base grasp requires supervised confirmation"]
    assert selected["id2_pulse"] == 530

    post_center = np.array(after["center_base_corrected_m"][:2])
    moved_mm = float(np.linalg.norm(post_center - reference) * 1000)
    assert 3 < moved_mm < 5, moved_mm
    post_plan = run(post_center.tolist())
    post_candidates = [c for c in post_plan["candidates"] if c["local_strategy"]]
    assert len(post_candidates) == 1
    assert not post_candidates[0]["grasp_height_strategy"]["physically_validated_at_requested_configuration"]
    assert "pitch66 near-base grasp requires supervised confirmation" in post_candidates[0]["automatic_safety_reasons"]

    distant = run(trial12["center_base_corrected_m"][:2])
    assert all(c["pitch_deg"] != 66.0 for c in distant["candidates"])
    from execute_perceived_grasp_staged import validate_plan

    perceived = json.loads((DATA / "trial13_pitch66_post_perceived_plan_v2.json").read_text())
    for kwargs in ({}, {"supervised_near_base": True}):
        try:
            validate_plan(perceived, **kwargs)
        except SystemExit:
            pass
        else:
            raise AssertionError("unconfirmed trial13 plan accepted")
    selected = validate_plan(
        perceived, supervised_near_base=True,
        confirm_current_reference_orientation=True,
    )
    assert selected["pitch_deg"] == 66.0 and selected["all_stages_strict_ik_ok"]
    bad = copy.deepcopy(perceived)
    bad["plan"]["candidates"][0]["stages"]["grasp"]["ik"]["strict_ok"] = False
    try:
        validate_plan(bad, supervised_near_base=True,
                      confirm_current_reference_orientation=True)
    except SystemExit:
        pass
    else:
        raise AssertionError("invalid strict-IK stage accepted")
    print(f"trial13 reference: PASS; post-move {moved_mm:.2f}mm: supervised only; trial12: no pitch66")


if __name__ == "__main__":
    main()
