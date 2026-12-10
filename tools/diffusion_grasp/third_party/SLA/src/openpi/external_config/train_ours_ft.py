"""SLA (π0.5 + spatial alignment) config for the 5-DOF diffusion_grasp arm.

Differences from train_real_world_handover_vegetable.py:
  * single arm, 6 dims (5 joints + gripper) instead of bimanual Piper 14
  * one wrist camera written into all three slots
  * delta actions for the 5 joints, absolute gripper
  * alignment teacher off in the first run (align_enabled=False); turn on after the
    plain LoRA baseline trains, since OmniVGGT needs checkpoints/omnivggt and adds
    a second forward pass per batch

Copy to: SLA/src/openpi/external_config/train_ours.py
"""
import dataclasses
import os

from openpi import transforms as _transforms
from openpi.models import pi0_config
from openpi.policies import single_arm_policy
from openpi.training import optimizer as _opt
from openpi.training import weight_loaders
from openpi.training.config import (
    AssetsConfig,
    DataConfig,
    DataConfigFactory,
    ModelTransformFactory,
    TrainConfig,
)


@dataclasses.dataclass(frozen=True)
class LeRobotSingleArmDataConfig(DataConfigFactory):
    repack_transforms: object = dataclasses.field(
        default_factory=lambda: _transforms.Group(
            inputs=[
                _transforms.RepackTransform({
                    "images": {
                        "cam_high": "observation.images.cam_high",
                        "cam_left_wrist": "observation.images.cam_left_wrist",
                        "cam_right_wrist": "observation.images.cam_right_wrist",
                    },
                    "joint_state": "observation.state",
                    "joint_actions": "action",
                    "prompt": "prompt",
                })
            ]
        )
    )
    action_sequence_keys: tuple[str, ...] = ("action",)
    use_delta_actions: bool = True

    def create(self, assets_dirs, model_config):
        transforms = _transforms.Group(
            inputs=[single_arm_policy.SingleArmInputs()],
            outputs=[single_arm_policy.SingleArmOutputs()],
        )
        if self.use_delta_actions:
            mask = _transforms.make_bool_mask(5, -1)      # 5 joints delta, gripper absolute
            transforms = transforms.push(
                inputs=[_transforms.DeltaActions(mask)],
                outputs=[_transforms.AbsoluteActions(mask)],
            )
        model_transforms = ModelTransformFactory()(model_config)
        return dataclasses.replace(
            self.create_base_config(assets_dirs, model_config),
            repack_transforms=self.repack_transforms,
            data_transforms=transforms,
            model_transforms=model_transforms,
            action_sequence_keys=self.action_sequence_keys,
        )


# B': VLM keeps its LoRA (rank 16, cheap) while the action expert is FULLY trainable.
# pi0_config.get_freeze_filter() detects this combination (VLM has lora, expert does not)
# and freezes the VLM trunk while leaving the expert open -- the recipe that scored
# 130/200 against 4/110 for all-LoRA on a real SO-101 (arXiv 2610.37170).
# Do NOT set paligemma_variant='gemma_2b' here: nothing would be frozen and 3.35B
# trainable params need ~54 GB (the 2026-11-08 OOM).
MODEL = pi0_config.Pi0Config(pi05=True, paligemma_variant="gemma_2b_lora",
                            action_expert_variant="gemma_300m")


def make_config(use_alignment: bool) -> TrainConfig:
    peak = float(os.environ.get("SLA_PEAK_LR", "2.5e-5"))
    decay = int(os.environ.get("SLA_DECAY_STEPS", "30000"))
    keep = int(os.environ.get("SLA_SAVE_EVERY", "5000"))
    return TrainConfig(
        name="train_ours_ft",
        # keep the pretrained horizon (50): changing it reshapes the action head and the
        # SLA_base / pi05 weights no longer load. Dataset fps is declared so 50 steps fit.
        # LoRA variants; the freeze filter MUST come from the same config object, otherwise it
        # is built from the default gemma_2b and freezes nothing (all 3.35B trainable,
        # AdamW states ~27 GB -> RESOURCE_EXHAUSTED on a 32 GB card).
        model=MODEL,
        data=LeRobotSingleArmDataConfig(
            repo_id="/root/autodl-tmp/sla/data/ours_lerobot",
            assets=AssetsConfig(
                assets_dir="/root/autodl-tmp/sla/assets",
                asset_id="ours",
            ),
            use_quantile_norm=True,
            base_config=DataConfig(prompt_from_task=True),
        ),
        state_dropout_prob=0.25,
        freeze_filter=MODEL.get_freeze_filter(),
        weight_loader=weight_loaders.CheckpointWeightLoader(
            "/root/autodl-tmp/sla/checkpoints/SLA_base/params"),
        num_train_steps=int(os.environ.get("SLA_FT_STEPS", 20_000)),
        save_interval=keep,
        batch_size=8,
        num_workers=4,
        fsdp_devices=1,
        ema_decay=None,   # EMA doubles the parameter memory; 32 GB needs every byte
        # spatial forcing / SLA
        lr_schedule=_opt.CosineDecaySchedule(peak_lr=peak, decay_steps=decay,
                                            decay_lr=peak / 10.0),
        align_enabled=use_alignment,
        align_target_model="auto",
        vggt_weight_path="/root/autodl-tmp/sla/checkpoints/component/omnivggt",
        vla_layers_align=12,
        vla_adapt_layers_align=False,
        vggt_layers_align=-1,
        vggt_adapt_layers_align=False,
        pooling_func="bilinear",
        use_vggt_pe=True,
        use_vlm_norm=True,
        align_loss_coeff=0.5,
        ignore_img_padding_area=True,
        use_camera_params=False,
        align_device_mode="shared",
        align_vggt_devices=1,
        align_feature_batch_size=8,
    )


def make_smoke_config() -> TrainConfig:
    """Random-init, 20 steps: checks the data pipeline without the 12.5 GB checkpoint."""
    cfg = make_config(use_alignment=False)
    return dataclasses.replace(
        cfg,
        name="train_ours_ft",
        weight_loader=weight_loaders.NoOpWeightLoader(),
        num_train_steps=20,
        batch_size=2,
        save_interval=20,
    )


if os.environ.get("SLA_SMOKE") == "1":
    my_config = make_smoke_config()
elif os.environ.get("SLA_ALIGN") == "1":
    my_config = make_config(use_alignment=True)
else:
    my_config = make_config(use_alignment=False)
