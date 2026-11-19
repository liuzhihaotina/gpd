"""v2 grasp policy: wrist image + current pose -> next H moves (ID1..ID6).

Plain torch, no torchvision, so it runs on the local CPU (torch 2.13, no pip).
The encoder layout equals torchvision resnet18 minus fc, so ImageNet weights load
directly on a machine that has torchvision (see train_v2.py).

Preprocessing (training and robot must match):
    RGB -> resize 224x224 (PIL default filter) -> uint8 -> /255 -> ImageNet mean/std
Pose input: (axis - 500) / 200 for ID1..ID6. ID1 is scaled the same way (500=halfway).
Targets are pulse deltas normalised per axis with the training-set mean/std stored
in the checkpoint; ``predict`` returns pulses.
"""
from __future__ import annotations

import numpy as np
import torch
import torch.nn as nn
from PIL import Image

from bc_model import _layer

AXES = ('1', '2', '3', '4', '5', '6')
IMAGE_SIZE = (224, 224)
_MEAN = torch.tensor([0.485, 0.456, 0.406]).view(1, 3, 1, 1)
_STD = torch.tensor([0.229, 0.224, 0.225]).view(1, 3, 1, 1)


def resnet18_trunk():
    return nn.Sequential(
        nn.Conv2d(3, 64, 7, 2, 3, bias=False), nn.BatchNorm2d(64), nn.ReLU(inplace=True),
        nn.MaxPool2d(3, 2, 1),
        _layer(64, 64, 1), _layer(64, 128, 2), _layer(128, 256, 2), _layer(256, 512, 2),
        nn.AdaptiveAvgPool2d(1))


class PolicyV2(nn.Module):
    def __init__(self, horizon=4):
        super().__init__()
        self.horizon = horizon
        self.encoder = resnet18_trunk()
        self.pose = nn.Sequential(nn.Linear(len(AXES), 64), nn.ReLU())
        self.head = nn.Sequential(
            nn.Linear(512 + 64, 256), nn.ReLU(), nn.Dropout(0.1),
            nn.Linear(256, 256), nn.ReLU(),
            nn.Linear(256, horizon * len(AXES)))

    def forward(self, image, pose):
        x = torch.cat([self.encoder(image).flatten(1), self.pose(pose)], 1)
        out = self.head(x).view(-1, self.horizon, len(AXES))
        return out                # normalised deltas ID1..ID6 (ID1 +ve=close, -ve=open)


def image_uint8(image: Image.Image) -> np.ndarray:
    """HWC RGB -> CHW uint8 at 224x224."""
    return np.asarray(image.convert('RGB').resize(IMAGE_SIZE), dtype=np.uint8).transpose(2, 0, 1).copy()


def normalise(batch_uint8: torch.Tensor) -> torch.Tensor:
    return (batch_uint8.float() / 255.0 - _MEAN.to(batch_uint8.device)) / _STD.to(batch_uint8.device)


def pose_vector(axes: dict) -> np.ndarray:
    return np.array([(float(axes[k]) - 500.0) / 200.0 for k in AXES], dtype=np.float32)


def load(path):
    blob = torch.load(path, map_location='cpu', weights_only=False)
    model = PolicyV2(horizon=blob['horizon'])
    model.load_state_dict(blob['state_dict'], strict=True)
    model.eval()
    return model, blob


@torch.no_grad()
def predict(model, blob, image: Image.Image, axes: dict):
    """Return deltas (H, 6) in pulses, ID1..ID6 order. ID1 +ve=close, -ve=open."""
    img = normalise(torch.from_numpy(image_uint8(image))[None])
    pose = torch.from_numpy(pose_vector(axes))[None]
    d = model(img, pose)
    mean = torch.tensor(blob['delta_mean']); std = torch.tensor(blob['delta_std'])
    return (d[0] * std + mean).numpy()
