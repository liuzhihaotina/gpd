"""SimpleBCPolicy rebuilt with plain torch, so inference needs no torchvision.

The local machine has torch 2.13 but no torchvision and no pip to install it.
This module reproduces torchvision's resnet18 layer layout exactly, so the
cloud checkpoint (models/bc_v1_20261101/best_model.pth) loads with strict=True.
Preprocessing must match models/bc_v1_20261101/dataset.py: RGB, resize to
224x224 with PIL's default filter, scale to [0, 1], no mean/std normalisation.
"""
from __future__ import annotations

import numpy as np
import torch
import torch.nn as nn
from PIL import Image

ACTION_AXES = ('3', '5', '6', '1')   # output column order used in training
IMAGE_SIZE = (224, 224)


class BasicBlock(nn.Module):
    def __init__(self, inplanes, planes, stride=1):
        super().__init__()
        self.conv1 = nn.Conv2d(inplanes, planes, 3, stride, 1, bias=False)
        self.bn1 = nn.BatchNorm2d(planes)
        self.relu = nn.ReLU(inplace=True)
        self.conv2 = nn.Conv2d(planes, planes, 3, 1, 1, bias=False)
        self.bn2 = nn.BatchNorm2d(planes)
        self.downsample = None
        if stride != 1 or inplanes != planes:
            self.downsample = nn.Sequential(
                nn.Conv2d(inplanes, planes, 1, stride, bias=False),
                nn.BatchNorm2d(planes))

    def forward(self, x):
        identity = x if self.downsample is None else self.downsample(x)
        out = self.relu(self.bn1(self.conv1(x)))
        out = self.bn2(self.conv2(out))
        return self.relu(out + identity)


def _layer(inplanes, planes, stride):
    return nn.Sequential(BasicBlock(inplanes, planes, stride), BasicBlock(planes, planes))


class SimpleBCPolicy(nn.Module):
    def __init__(self, action_dim=4, horizon=8, hidden_dim=256):
        super().__init__()
        self.action_dim, self.horizon = action_dim, horizon
        # Same order as list(resnet18().children())[:-1]: conv, bn, relu, pool, 4 layers, avgpool
        self.encoder = nn.Sequential(
            nn.Conv2d(3, 64, 7, 2, 3, bias=False), nn.BatchNorm2d(64), nn.ReLU(inplace=True),
            nn.MaxPool2d(3, 2, 1),
            _layer(64, 64, 1), _layer(64, 128, 2), _layer(128, 256, 2), _layer(256, 512, 2),
            nn.AdaptiveAvgPool2d(1))
        self.action_head = nn.Sequential(
            nn.Linear(512, hidden_dim), nn.ReLU(), nn.Dropout(0.1),
            nn.Linear(hidden_dim, hidden_dim), nn.ReLU(), nn.Dropout(0.1),
            nn.Linear(hidden_dim, action_dim * horizon))

    def forward(self, obs):
        x = self.encoder(obs['image']).flatten(1)
        return self.action_head(x).view(-1, self.horizon, self.action_dim)


def load(path):
    model = SimpleBCPolicy()
    blob = torch.load(path, map_location='cpu', weights_only=False)
    model.load_state_dict(blob['model_state_dict'], strict=True)
    model.eval()
    return model


def preprocess(image: Image.Image) -> torch.Tensor:
    array = np.asarray(image.convert('RGB').resize(IMAGE_SIZE), dtype=np.float32) / 255.0
    return torch.from_numpy(array.transpose(2, 0, 1).copy())[None]


@torch.no_grad()
def predict(model, image: Image.Image) -> np.ndarray:
    """Return an (8, 4) array of pulse deltas, columns in ACTION_AXES order."""
    return model({'image': preprocess(image)})[0].numpy()
