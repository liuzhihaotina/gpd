"""Serving/finetune config for place1 (SLA_base + place1 LoRA, 6-DOF state/action)."""
import dataclasses
from openpi import transforms as _transforms
from openpi.models import pi0_config
from openpi.policies import single_arm_policy
from openpi.training.config import AssetsConfig, DataConfig, DataConfigFactory, ModelTransformFactory, TrainConfig
from openpi.training import weight_loaders


@dataclasses.dataclass(frozen=True)
class Place1DataConfig(DataConfigFactory):
    repack_transforms: object = dataclasses.field(default_factory=lambda: _transforms.Group(
        inputs=[_transforms.RepackTransform({
            "images": {"cam_high": "observation.images.cam_high",
                       "cam_left_wrist": "observation.images.cam_left_wrist",
                       "cam_right_wrist": "observation.images.cam_right_wrist"},
            "joint_state": "observation.state",
            "joint_actions": "action",
            "prompt": "prompt"})]))
    action_sequence_keys: tuple[str, ...] = ("action",)
    use_delta_actions: bool = True

    def create(self, assets_dirs, model_config):
        transforms = _transforms.Group(inputs=[single_arm_policy.SingleArmInputs()],
                                       outputs=[single_arm_policy.SingleArmOutputs()])
        if self.use_delta_actions:
            mask = _transforms.make_bool_mask(5, -1)
            transforms = transforms.push(inputs=[_transforms.DeltaActions(mask)],
                                         outputs=[_transforms.AbsoluteActions(mask)])
        model_transforms = ModelTransformFactory()(model_config)
        return dataclasses.replace(
            self.create_base_config(assets_dirs, model_config),
            repack_transforms=self.repack_transforms, data_transforms=transforms,
            model_transforms=model_transforms, action_sequence_keys=self.action_sequence_keys)


MODEL = pi0_config.Pi0Config(pi05=True, paligemma_variant="gemma_2b_lora",
                             action_expert_variant="gemma_300m_lora")


def make_config() -> TrainConfig:
    return TrainConfig(
        name="train_ours_place", model=MODEL,
        data=Place1DataConfig(
            repo_id="/home/dir/models/place1_2000",
            assets=AssetsConfig(assets_dir="/home/dir/models/place1_2000/assets", asset_id="place1"),
            use_quantile_norm=True, base_config=DataConfig(prompt_from_task=False)),
        state_dropout_prob=0.25, freeze_filter=MODEL.get_freeze_filter(),
        weight_loader=weight_loaders.CheckpointWeightLoader("/home/dir/models/place1_2000/params"),
        num_train_steps=0, save_interval=1, batch_size=8, num_workers=0, fsdp_devices=1, ema_decay=None)


my_config = make_config()
