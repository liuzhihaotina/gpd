#!/usr/bin/env python3
"""Offline regression for validated perception-plane correction artifacts.

No ROS import, SSH, IK service, or servo command. Existing strict-IK reports
are treated as test fixtures.
"""
from __future__ import annotations

import importlib.util
import json
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
DATA = HERE.parent / "data"
CONVERTER = HERE / "perception_to_base.py"
PREPARE = HERE / "prepare_perception_high_stage.py"
CONFIG = DATA / "perception_plane_correction_v1.json"


def load(path: Path):
    return json.loads(path.read_text(encoding="utf-8"))


def check(condition: bool, message: str):
    if not condition:
        raise AssertionError(message)


def import_converter():
    spec = importlib.util.spec_from_file_location("perception_to_base", CONVERTER)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def test_model_artifact():
    config = load(CONFIG)
    check(config["schema"] == "perception-plane-correction-v1", "bad schema")
    check(config["validation_accepted"] is True, "validation not accepted")
    check(config["validation_stats"]["max_mm"] <= 5.0, "hold-out exceeds 5mm")
    check(config["scope"]["position_only"] is True, "position-only scope missing")
    check(config["scope"]["direction_verified"] is False, "direction incorrectly verified")
    check(config["overwrites_hand_eye"] is False, "hand-eye overwrite flag wrong")
    check(config["servo_command_sent"] is False, "servo flag wrong")


def test_endpoint_binding():
    module = import_converter()
    config = load(CONFIG)
    expected = config["scope"]["endpoint_pose_xyz_quaternion_wxyz"]
    x, y, z, qw, qx, qy, qz = expected
    endpoint = module.quaternion_matrix(qx, qy, qz, qw)
    endpoint[:3, 3] = [x, y, z]
    result = module.validate_correction_endpoint(endpoint, config)
    check(result["position_error_m"] < 1e-10, "exact endpoint position failed")
    check(result["orientation_error_deg"] < 1e-4, "exact endpoint orientation failed")

    shifted = endpoint.copy()
    shifted[0, 3] += 0.001
    try:
        module.validate_correction_endpoint(shifted, config)
    except ValueError:
        pass
    else:
        raise AssertionError("1mm endpoint shift was accepted")

    angle = np.radians(1.0)
    extra_y = np.array([
        [np.cos(angle), 0.0, np.sin(angle)],
        [0.0, 1.0, 0.0],
        [-np.sin(angle), 0.0, np.cos(angle)],
    ])
    rotated = endpoint.copy()
    rotated[:3, :3] = endpoint[:3, :3] @ extra_y
    try:
        module.validate_correction_endpoint(rotated, config)
    except ValueError:
        pass
    else:
        raise AssertionError("1deg endpoint rotation was accepted")


def test_corrected_reports():
    expected_norms = {"a": 1.8362, "c2": 2.4298, "d": 0.4875, "e": 1.3491}
    fixed = np.array([0.04542548833, 0.03617133410])
    grid = {
        "a": np.array([0.160, -0.070]),
        "c2": np.array([0.130, 0.020]),
        "d": np.array([0.120, 0.080]),
        "e": np.array([0.175, -0.120]),
    }
    report_files = {
        "a": "online_a_base_corrected_v1.json",
        "c2": "online_c2_base_v2.json",
        "d": "online_d_base_corrected_v1.json",
        "e": "online_e_base_corrected_v1.json",
    }
    for name, expected_norm in expected_norms.items():
        report = load(DATA / report_files[name])
        check(report["servo_command_sent"] is False, f"{name}: servo flag")
        check(report["frame_verified"] is True, f"{name}: frame unverified")
        check(report["plane_correction"]["validation_accepted"] is True,
              f"{name}: correction unvalidated")
        center = np.asarray(report["center_base_corrected_m"][:2])
        norm_mm = float(np.linalg.norm(center - fixed - grid[name]) * 1000.0)
        check(abs(norm_mm - expected_norm) < 0.01,
              f"{name}: unexpected corrected error {norm_mm:.4f}mm")


def test_high_manifest_gates():
    # Current historical A/E plans used an explicit endpoint constant, so they
    # remain planning evidence only and must not produce motion preparation.
    expected = {"a": False, "c2": False, "d": False, "e": False}
    with tempfile.TemporaryDirectory() as directory:
        directory = Path(directory)
        for name, should_pass in expected.items():
            source = DATA / f"online_{name}_perceived_grasp_plan_v1.json"
            output = directory / f"{name}.json"
            result = subprocess.run(
                [sys.executable, str(PREPARE), "--plan", str(source),
                 "--output", str(output)],
                capture_output=True, text=True, check=False,
            )
            check((result.returncode == 0) == should_pass,
                  f"{name}: manifest gate rc={result.returncode}")

        # Synthetic positive fixture tests gate mechanics only. It is never
        # saved under data/ and is not physical execution evidence.
        fixture = load(DATA / "online_a_perceived_grasp_plan_v1.json")
        fixture["perception"]["endpoint_captured_with_stable_home"] = True
        fixture["perception"]["endpoint_source"] = "input_report.arm_state captured FK"
        source = directory / "synthetic_positive.json"
        output = directory / "synthetic_positive_manifest.json"
        source.write_text(json.dumps(fixture), encoding="utf-8")
        result = subprocess.run(
            [sys.executable, str(PREPARE), "--plan", str(source),
             "--output", str(output)],
            capture_output=True, text=True, check=False,
        )
        check(result.returncode == 0, "synthetic positive manifest rejected")
        manifest = load(output)
        check(manifest["execution_enabled"] is False,
              "execution unexpectedly enabled")
        check(manifest["motion_command_available"] is False,
              "motion unexpectedly available")
        check(manifest["servo_command_sent"] is False, "servo flag")


def main() -> int:
    tests = [
        test_model_artifact,
        test_endpoint_binding,
        test_corrected_reports,
        test_high_manifest_gates,
    ]
    for test in tests:
        test()
        print(f"{test.__name__}: PASS")
    print("perception plane pipeline offline regression: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
