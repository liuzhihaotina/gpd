"""Open-vocabulary object box for the probe expert, replacing the red threshold.

``detect(image, prompt)`` returns the same geometry the resident server derives
from the red mask (pure_vision_grasp resident_step_server.py, command
``features``): u, v = box centre, w = box width, y_top / y_bot = box top / bottom,
in pixels of the full wrist frame. The fingertip midpoint (mu, mv) does not depend
on the object and still comes from the server.

Runs on the local CPU through HuggingFace transformers (already installed; no
torchvision needed), or on the cloud GPU through detect_server.py.

Measured 2026-11-01 on 36 training frames, prompt "a red block", against the
recorded red-mask features (median |error| px, far / mid / near):
    OWLv2 base/16, full 960 input: u 1/5/5, w 1/8/12, v 0/21/12, y_top 0/3/2;
        36/36 found; 9.1 s per frame on the local i5-8265U.
    OWLv2 at 640 input: w 27/48/60, 3.7 s.  OWL-ViT v1 base/32: 7/36 found.
So only full-resolution OWLv2 is usable. Weights download once into
~/.cache/huggingface.
"""
from __future__ import annotations

import time

import torch
from PIL import Image

MODELS = {
    'owlvit': 'google/owlvit-base-patch32',
    'owlv2': 'google/owlv2-base-patch16-ensemble',
}
_cache = {}


def _load(name):
    if name not in _cache:
        from transformers import AutoProcessor, Owlv2ForObjectDetection, OwlViTForObjectDetection
        cls = Owlv2ForObjectDetection if name == 'owlv2' else OwlViTForObjectDetection
        repo = MODELS[name]
        _cache[name] = (AutoProcessor.from_pretrained(repo), cls.from_pretrained(repo).eval())
    return _cache[name]


@torch.no_grad()
def detect(image: Image.Image, prompt: str, model: str = 'owlv2', min_score: float = 0.1):
    """Best box for ``prompt``; None fields when nothing scores above ``min_score``."""
    processor, net = _load(model)
    image = image.convert('RGB')
    started = time.monotonic()
    inputs = processor(text=[[prompt]], images=image, return_tensors='pt')
    outputs = net(**inputs)
    # OWLv2 pads the image to a square before resizing, so boxes are relative to the
    # padded square; target size must be that square for the boxes to map back.
    side = max(image.size)
    size = (side, side) if model == 'owlv2' else (image.height, image.width)
    result = processor.post_process_grounded_object_detection(
        outputs, threshold=min_score, target_sizes=torch.tensor([size]))[0]
    return box_to_features(result, image, round(time.monotonic() - started, 3))


def box_to_features(result, image, seconds):
    if len(result['scores']) == 0:
        return {'u': None, 'v': None, 'w': None, 'y_top': None, 'y_bot': None,
                'score': None, 'box': None, 'seconds': seconds}
    best = int(result['scores'].argmax())
    x0, y0, x1, y1 = (float(t) for t in result['boxes'][best])
    x0, x1 = max(0.0, x0), min(float(image.width - 1), x1)
    y0, y1 = max(0.0, y0), min(float(image.height - 1), y1)
    return {'u': round((x0 + x1) / 2, 2), 'v': round((y0 + y1) / 2, 2), 'w': round(x1 - x0),
            'y_top': round(y0), 'y_bot': round(y1), 'score': round(float(result['scores'][best]), 3),
            'box': [round(x0), round(y0), round(x1), round(y1)], 'seconds': seconds}
