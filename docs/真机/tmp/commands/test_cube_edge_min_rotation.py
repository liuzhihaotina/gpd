#!/usr/bin/env python3
"""Offline regression tests; never access ROS or SSH."""
import contextlib
import copy
import io
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

from select_cube_edge_min_rotation import angle_error, select_candidates, validate_proposal
import plan_grid_grasp as planner
import execute_perceived_grasp_staged as executor
import plan_perceived_grasp as bridge


class EdgeSelectionTests(unittest.TestCase):
    def row(self, pulse, angle, z=0.0):
        return {"id2": pulse, "direction_deg": angle, "opening_z": z}

    def test_square_symmetry(self):
        self.assertEqual(angle_error(181, 1), 0)
        self.assertEqual(angle_error(179, 1), 2)

    def test_other_edge_avoids_extreme_wrist(self):
        result = select_candidates([self.row(880, 30), self.row(500, 121)], [30, 120])
        self.assertEqual(result["selected"]["id2"], 500)
        self.assertEqual(result["selected"]["edge_index"], 1)
        self.assertFalse(result["execution_allowed"])

    def test_travel_before_error_once_within_tolerance(self):
        result = select_candidates([self.row(500, 121.2), self.row(505, 120.01)], [30, 120])
        self.assertEqual(result["selected"]["id2"], 500)

    def test_configurable_reference(self):
        result = select_candidates([self.row(500, 120), self.row(600, 120)], [30, 120], reference=595)
        self.assertEqual(result["selected"]["id2"], 600)

    def test_unsafe_range_is_not_fallback(self):
        result = select_candidates([self.row(880, 30), self.row(130, 30)], [30, 120])
        self.assertIsNone(result["selected"])

    def test_height_screen(self):
        result = select_candidates([self.row(500, 120, .4), self.row(510, 120, .01)], [30, 120])
        self.assertEqual(result["selected"]["id2"], 510)

    def test_no_direction_match(self):
        result = select_candidates([self.row(500, 70)], [30, 120])
        self.assertIsNone(result["selected"])

    def test_invalid_input(self):
        for edges in ([math.nan, 90], [10, 20], [0, math.inf]):
            with self.subTest(edges=edges), self.assertRaises(ValueError):
                select_candidates([], edges)
        with self.assertRaises(ValueError):
            select_candidates([self.row(500, math.nan)], [30, 120])

    def proposal(self):
        rows = [self.row(500, 120.5), self.row(505, 120.01)]
        report = select_candidates(rows, [30, 120])
        report["fk_rows"] = rows
        report["base_pulses_id6_to_id3"] = [628, 519, 940, 271]
        return report

    def test_proposal_validation(self):
        report = self.proposal()
        self.assertEqual(validate_proposal(report)["id2"], 500)
        report["selected"]["id2"] = 625
        with self.assertRaises(ValueError):
            validate_proposal(report)

    def test_no_execution_authorization_from_fk(self):
        report = self.proposal()
        report["execution_allowed"] = True
        with self.assertRaises(ValueError):
            validate_proposal(report)

    def test_replanning_checks_exact_pose_binding(self):
        for changed in (False, True):
            with self.subTest(changed=changed), tempfile.TemporaryDirectory() as directory:
                proposal = self.proposal()
                source = Path(directory) / "proposal.json"
                source.write_text(json.dumps(proposal))
                output = Path(directory) / "plan.json"
                arm = [628, 519, 940, 271] if not changed else [628, 520, 940, 271]
                fake_ik = {"strict_ok": True, "raw_pulse_id6_to_id2": arm + [500],
                           "rpy_deg": [0, 66, 30], "returncode": 0}
                argv = ["planner", "--base-x-m", ".094", "--base-y-m", ".070",
                        "--cube-edge-selection", str(source), "--pitches", "66",
                        "--allow-experimental-pitch66", "--output", str(output)]
                with patch.object(sys, "argv", argv), patch.object(planner, "remote_ik", return_value=fake_ik), \
                        contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                    self.assertEqual(planner.main(), 3)
                result = json.loads(output.read_text())
                candidate = result["candidates"][0]
                self.assertEqual(candidate["cube_edge_selection_binding_matches"], not changed)
                self.assertFalse(candidate["automatic_execution_allowed"])
                self.assertIsNone(result["input"]["validated_id2_pulse"])
                self.assertEqual(result["input"]["proposed_id2_pulse"], 500)

    def test_executor_rejects_fk_proposal_even_with_supervised_flag(self):
        report = {
            "schema": "perception-grasp-plan-v1", "servo_command_sent": False,
            "perception": {"unverified": False,
                           "endpoint_captured_with_stable_home": True,
                           "endpoint_source": "input_report.arm_state captured FK",
                           "plane_correction": {"validation_accepted": True}},
            "direction_gate": {"mapping_scope": "FK proposal only; physical inspection required"},
        }
        with self.assertRaises(SystemExit) as raised:
            executor.validate_plan(report, supervised_experimental_pitch66=True)
        self.assertIn("review-only", str(raised.exception))

    def test_bridge_passes_proposal_without_claiming_validation(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "base.json"
            source.write_text(json.dumps({"unverified": False,
                "center_base_corrected_m": [.094, .070, .092],
                "plane_correction": {"validation_accepted": True},
                "object_yaw_base_deg": 30}))
            proposal = Path(directory) / "proposal.json"
            proposal.write_text(json.dumps(self.proposal()))
            output = Path(directory) / "output.json"
            argv = ["bridge", "--base-report", str(source),
                    "--reference-orientation-confirmed", "--cube-edge-selection", str(proposal),
                    "--no-ik", "--output", str(output)]
            from subprocess import CompletedProcess
            mock_result = CompletedProcess([], 3, json.dumps({"best": None}), "")
            with patch.object(sys, "argv", argv), patch.object(bridge.subprocess, "run", return_value=mock_result) as run, \
                    contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(bridge.main(), 3)
            command = run.call_args.args[0]
            self.assertIn("--cube-edge-selection", command)
            self.assertNotIn("--validated-id2-pulse", command)
            gate = json.loads(output.read_text())["direction_gate"]
            self.assertFalse(gate["accepted"])
            self.assertIsNone(gate["validated_id2_pulse"])
            self.assertEqual(gate["proposed_id2_pulse"], 500)

    def test_old_offset_rejected(self):
        argv = ["planner", "--base-x-m", ".1", "--base-y-m", "0",
                "--object-direction-offset-deg", "30", "--no-ik"]
        with patch.object(sys, "argv", argv), contextlib.redirect_stderr(io.StringIO()), \
                self.assertRaises(SystemExit) as raised:
            planner.main()
        self.assertEqual(raised.exception.code, 2)


if __name__ == "__main__":
    unittest.main()
