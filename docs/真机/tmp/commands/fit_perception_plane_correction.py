#!/usr/bin/env python3
"""Fit a versioned 2-D similarity correction for perception base XY.

Read-only regarding robot. It consumes measured grid centers and existing
perception_to_base reports. Training and validation sets remain separate.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np


def resolve(path: str, dataset_path: Path) -> Path:
    value = Path(path)
    return value if value.is_absolute() else dataset_path.parent / value


def load_points(entries: list[dict], fixed: np.ndarray, dataset_path: Path):
    raw, truth, names = [], [], []
    for entry in entries:
        report_path = resolve(entry["base_report"], dataset_path)
        report = json.loads(report_path.read_text(encoding="utf-8"))
        if report.get("unverified", True):
            raise ValueError(f"{entry['name']}: base report is unverified")
        measured = np.asarray(report["center_base_m"], dtype=float)[:2]
        grid = np.asarray(entry["grid_center_mm"], dtype=float) / 1000.0
        raw.append(measured)
        truth.append(fixed + grid)
        names.append(entry["name"])
    return np.asarray(raw), np.asarray(truth), names


def fit_similarity(source: np.ndarray, target: np.ndarray):
    if len(source) < 2:
        raise ValueError("at least two training points required")
    source_center = source.mean(axis=0)
    target_center = target.mean(axis=0)
    u, singular, vt = np.linalg.svd(
        (source - source_center).T @ (target - target_center)
    )
    rotation = vt.T @ u.T
    if np.linalg.det(rotation) < 0:
        vt[-1] *= -1
        rotation = vt.T @ u.T
    denominator = float(np.sum((source - source_center) ** 2))
    if denominator < 1e-12:
        raise ValueError("degenerate training geometry")
    scale = float(singular.sum() / denominator)
    translation = target_center - scale * rotation @ source_center
    return scale, rotation, translation


def evaluate(source, target, names, scale, rotation, translation):
    predicted = (scale * rotation @ source.T).T + translation
    residual = predicted - target
    rows = []
    for name, measured, truth, estimate, error in zip(
            names, source, target, predicted, residual):
        rows.append({
            "name": name,
            "raw_base_xy_m": measured.tolist(),
            "truth_base_xy_m": truth.tolist(),
            "corrected_base_xy_m": estimate.tolist(),
            "error_mm": (error * 1000.0).tolist(),
            "error_norm_mm": float(np.linalg.norm(error) * 1000.0),
        })
    norms = np.linalg.norm(residual, axis=1) * 1000.0
    return rows, {
        "count": int(len(rows)),
        "rms_mm": float(np.sqrt(np.mean(norms ** 2))),
        "max_mm": float(norms.max()) if len(norms) else None,
        "median_mm": float(np.median(norms)) if len(norms) else None,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--dataset", required=True, type=Path)
    ap.add_argument("--output", required=True, type=Path)
    ap.add_argument("--max-validation-error-mm", type=float, default=5.0)
    args = ap.parse_args()

    dataset = json.loads(args.dataset.read_text(encoding="utf-8"))
    fixed = np.asarray(dataset["context"]["fixed_point_base_xy_m"], dtype=float)
    training_x, training_y, training_names = load_points(
        dataset["training"], fixed, args.dataset
    )
    validation_x, validation_y, validation_names = load_points(
        dataset.get("validation", []), fixed, args.dataset
    )
    scale, rotation, translation = fit_similarity(training_x, training_y)
    training_rows, training_stats = evaluate(
        training_x, training_y, training_names, scale, rotation, translation
    )
    validation_rows, validation_stats = evaluate(
        validation_x, validation_y, validation_names, scale, rotation, translation
    ) if len(validation_x) else ([], {"count": 0, "rms_mm": None, "max_mm": None, "median_mm": None})
    validation_accepted = (
        bool(validation_rows)
        and validation_stats["max_mm"] <= args.max_validation_error_mm
    )
    angle_deg = math.degrees(math.atan2(rotation[1, 0], rotation[0, 0]))
    output = {
        "schema": "perception-plane-correction-v1",
        "model": "base_xy_similarity",
        "scale": scale,
        "rotation": rotation.tolist(),
        "rotation_deg": angle_deg,
        "translation_m": translation.tolist(),
        "training": training_rows,
        "training_stats": training_stats,
        "validation": validation_rows,
        "validation_stats": validation_stats,
        "max_validation_error_mm": args.max_validation_error_mm,
        "validation_accepted": validation_accepted,
        "scope": dataset["context"],
        "source_dataset": str(args.dataset),
        "overwrites_hand_eye": False,
        "servo_command_sent": False,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(output, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(output, ensure_ascii=False, indent=2))
    return 0 if validation_accepted else 2


if __name__ == "__main__":
    raise SystemExit(main())
