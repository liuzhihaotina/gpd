"""Single 5-DOF arm + gripper policy for the diffusion_grasp dataset.

Piper's policy assumes two 6-joint arms (14 dims, three cameras). This one reads the
6-dim layout written by scripts/to_lerobot.py:

    state / action = [ID2, ID3, ID4, ID5, ID6, ID1]   (pulses / 1000, ID1 larger = closed)

All three camera slots receive the same wrist frame (the converter writes the same mp4
to cam_high / cam_left_wrist / cam_right_wrist), so the model keeps its 3-view interface
without code changes deeper in π0.5.

Copy to: SLA/src/openpi/policies/single_arm_policy.py
"""
from __future__ import annotations

import dataclasses

import einops
import numpy as np

from openpi import transforms

DIMS = 6


def _parse_image(image) -> np.ndarray:
    image = np.asarray(image)
    if np.issubdtype(image.dtype, np.floating):
        image = (255 * image).astype(np.uint8)
    if image.shape[0] == 3:
        image = einops.rearrange(image, "c h w -> h w c")
    return image


@dataclasses.dataclass(frozen=True)
class SingleArmInputs(transforms.DataTransformFn):
    """Maps a single-arm LeRobot frame to the π0.5 input dict."""

    def __call__(self, data: dict) -> dict:
        images = {
            "base_0_rgb": _parse_image(data["images"]["cam_high"]),
            "left_wrist_0_rgb": _parse_image(data["images"]["cam_left_wrist"]),
            "right_wrist_0_rgb": _parse_image(data["images"]["cam_right_wrist"]),
        }
        # A black base_0_rgb means the episode was recorded without the third-person camera
        # (to_lerobot writes zeros there). Tell pi0.5 to ignore that slot instead of feeding it
        # a blank image, which would otherwise pull the scene tokens toward "nothing here".
        def _alive(arr) -> bool:
            a = np.asarray(arr, dtype=np.float32)
            if a.max() <= 1.5:          # 0..1 float image -> same threshold in 0..255
                a = a * 255.0
            return bool(a.mean() > 4.0)

        mask = {k: np.bool_(_alive(v)) for k, v in images.items()}
        inputs = {
            "image": images,
            "image_mask": mask,
            "state": np.asarray(data["joint_state"], dtype=np.float32)[:DIMS],
        }
        if "joint_actions" in data:
            inputs["actions"] = np.asarray(data["joint_actions"], dtype=np.float32)[..., :DIMS]
        if "prompt" in data:
            inputs["prompt"] = data["prompt"]
        return inputs


@dataclasses.dataclass(frozen=True)
class SingleArmOutputs(transforms.DataTransformFn):
    """Actions back to 6-dim joint pulses (the AbsoluteActions transform runs before this)."""

    def __call__(self, data: dict) -> dict:
        return {"actions": np.asarray(data["actions"])[:, :DIMS]}
