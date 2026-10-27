"""Read-only loader for archived ``visual_move_*`` records.

Each archive directory holds one commanded arm move with a matched
before/after RGB capture and before/after bus-servo readback::

    data/tmp/visual_move_<ts>_<tag>/
        summary.json     # red-block features, arm hardware, status
        move.json        # commanded argv, elapsed_s, closed-loop status
        arm_before.json  # raw probe output
        arm_after.json
        before/raw_rgb.png
        after/raw_rgb.png

This module turns those directories into ``Sample`` rows:

    pose  (hardware pulses before, ID1..ID6)
    dq    (hardware pulse delta per ID, actual readback difference)
    du,dv (red-silhouette centroid displacement, px)
    ds    (sqrt(red pixel count) difference, px)

The loader is deliberately strict: a record is used only when both captures
report a detected red block with enough pixels and the pixel displacement is
physically plausible. Rejections are counted and reported, never silently
dropped.

No robot IO, no ROS, no cv2. numpy is not even required here.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path

ARM_IDS = (1, 2, 3, 4, 5, 6)
CONTROL_AXES = (3, 4, 5, 6)
GRIPPER_AND_WRIST_ROLL = (1, 2)

FEATURE_MIN_PIXELS = 200
MAX_PIXEL_JUMP = 160.0
SINGLE_AXIS_MIN_PULSE = 5
SINGLE_AXIS_MAX_OTHER = 4


@dataclass(frozen=True)
class Sample:
    run_id: str
    started_utc: str
    pose: dict
    dq: dict
    u0: float
    v0: float
    s0: float
    u1: float
    v1: float
    s1: float

    @property
    def du(self) -> float:
        return self.u1 - self.u0

    @property
    def dv(self) -> float:
        return self.v1 - self.v0

    @property
    def ds(self) -> float:
        return self.s1 - self.s0

    def delta(self, feature: str) -> float:
        if feature == 'u':
            return self.du
        if feature == 'v':
            return self.dv
        if feature == 's':
            return self.ds
        raise ValueError(feature)

    def single_axis(self) -> int | None:
        """Return the controlled joint that actually moved, else None."""
        moving = [i for i in CONTROL_AXES if abs(self.dq[i]) >= SINGLE_AXIS_MIN_PULSE]
        if len(moving) != 1:
            return None
        if any(abs(self.dq[i]) > SINGLE_AXIS_MAX_OTHER for i in GRIPPER_AND_WRIST_ROLL):
            return None
        return moving[0]

    @property
    def pulse(self) -> int | None:
        axis = self.single_axis()
        return None if axis is None else self.dq[axis]


def _features(block: dict) -> tuple[float, float, float] | None:
    if not isinstance(block, dict):
        return None
    if not str(block.get('status', '')).startswith('DETECTED'):
        return None
    center = block.get('center_xy_px')
    pixels = block.get('pixels')
    if not center or len(center) != 2 or not isinstance(pixels, int):
        return None
    if pixels < FEATURE_MIN_PIXELS:
        return None
    return float(center[0]), float(center[1]), math.sqrt(float(pixels))


def _hardware(doc: dict) -> dict | None:
    result = doc.get('result') if isinstance(doc, dict) else None
    hw = result.get('hardware') if isinstance(result, dict) else None
    if not isinstance(hw, dict) or any(str(i) not in hw for i in ARM_IDS):
        return None
    return {i: int(hw[str(i)]) for i in ARM_IDS}


def load_sample(run_dir: Path) -> tuple[Sample | None, str]:
    """Return (sample, '') or (None, reason)."""
    try:
        summary = json.loads((run_dir / 'summary.json').read_text(encoding='utf-8'))
    except (OSError, ValueError) as exc:
        return None, f'unreadable_summary:{type(exc).__name__}'
    if summary.get('movement') != 'commanded':
        return None, f"skipped:{summary.get('movement')}"

    red = summary.get('red_block') or {}
    before = _features(red.get('before'))
    after = _features(red.get('after'))
    if before is None:
        return None, 'before_not_detected'
    if after is None:
        return None, 'after_not_detected'

    pose = summary.get('arm_hardware_before')
    if not isinstance(pose, dict) or any(str(i) not in pose for i in ARM_IDS):
        try:
            pose = _hardware(json.loads((run_dir / 'arm_before.json').read_text(encoding='utf-8')))
        except (OSError, ValueError):
            pose = None
    if pose is None:
        return None, 'no_hardware_before'

    try:
        dq_doc = summary.get('arm_hardware_delta')
        if not isinstance(dq_doc, dict) or any(str(i) not in dq_doc for i in ARM_IDS):
            after_hw = _hardware(json.loads((run_dir / 'arm_after.json').read_text(encoding='utf-8')))
            if after_hw is None:
                return None, 'no_hardware_after'
            dq_doc = {str(i): after_hw[i] - int(pose[str(i)]) for i in ARM_IDS}
        dq = {i: int(dq_doc[str(i)]) for i in ARM_IDS}
    except (OSError, ValueError):
        return None, 'no_hardware_after'

    u0, v0, s0 = before
    u1, v1, s1 = after
    if abs(u1 - u0) > MAX_PIXEL_JUMP or abs(v1 - v0) > MAX_PIXEL_JUMP:
        return None, 'implausible_pixel_jump'

    sample = Sample(
        run_id=run_dir.name,
        started_utc=str(summary.get('started_utc', '')),
        pose={i: int(pose[str(i)]) for i in ARM_IDS},
        dq=dq,
        u0=u0, v0=v0, s0=s0,
        u1=u1, v1=v1, s1=s1,
    )
    return sample, ''


def collect(root: Path) -> tuple[list[Sample], dict]:
    """Load every ``visual_move_*`` directory under ``root``.

    Returns (samples, stats) where stats records totals and rejection reasons.
    """
    root = Path(root)
    dirs = sorted(p for p in root.glob('visual_move_*') if p.is_dir())
    samples: list[Sample] = []
    reasons: dict[str, int] = {}
    for run_dir in dirs:
        sample, reason = load_sample(run_dir)
        if sample is None:
            reasons[reason] = reasons.get(reason, 0) + 1
            continue
        samples.append(sample)

    singles = [s for s in samples if s.single_axis() is not None]
    stats = {
        'root': str(root),
        'directories': len(dirs),
        'commanded_usable': len(samples),
        'single_axis': len(singles),
        'multi_axis_or_unusable': len(samples) - len(singles),
        'rejected': reasons,
        'single_axis_per_joint': {
            str(j): sum(1 for s in singles if s.single_axis() == j) for j in CONTROL_AXES
        },
    }
    return samples, stats
