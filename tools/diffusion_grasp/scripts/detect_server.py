#!/usr/bin/env python3
"""Line-delimited JSON detection server, run on the cloud GPU over one SSH session.

stdin:  {"jpeg_b64": ..., "prompt": "a red block", "model": "owlv2"}   one per line
        {"cmd": "segment", "jpeg_b64": ..., "box": [x0, y0, x1, y1]}    SAM mask of the box
stdout: the dict from detector.detect, plus "ok"; for segment the outer contour of the
        best mask {"contour": [[x, y], ...], "area", "iou"}; one line per request
The first line printed is {"ready": true, "device": ...} once the model is loaded.
Started by detect_client.RemoteDetector; not meant to be run by hand.
"""
import base64
import io
import json
import sys
import time

import torch
from PIL import Image

import detector

device = 'cuda' if torch.cuda.is_available() else 'cpu'
_orig_load = detector._load


def _load_on_device(name):
    processor, net = _orig_load(name)
    return processor, net.to(device)


detector._load = _load_on_device


@torch.no_grad()
def detect_on_device(image, prompt, model='owlv2', min_score=0.1):
    processor, net = detector._load(model)
    image = image.convert('RGB')
    started = time.monotonic()
    inputs = processor(text=[[prompt]], images=image, return_tensors='pt').to(device)
    outputs = net(**inputs)
    side = max(image.size)
    size = (side, side) if model == 'owlv2' else (image.height, image.width)
    result = processor.post_process_grounded_object_detection(
        outputs, threshold=min_score, target_sizes=torch.tensor([size], device=device))[0]
    return detector.box_to_features(result, image, round(time.monotonic() - started, 3))


_sam = {}


@torch.no_grad()
def segment(image, box):
    """SAM ViT-B with the detection box as prompt; outer contour of the best mask.
    0.1 s per frame on the RTX 4080 SUPER (2026-11-01)."""
    import cv2
    import numpy as np
    if not _sam:
        from transformers import SamModel, SamProcessor
        _sam['p'] = SamProcessor.from_pretrained('facebook/sam-vit-base')
        _sam['m'] = SamModel.from_pretrained('facebook/sam-vit-base').to(device).eval()
    proc, net = _sam['p'], _sam['m']
    image = image.convert('RGB')
    inputs = proc(image, input_boxes=[[list(map(float, box))]], return_tensors='pt').to(device)
    out = net(**inputs)
    masks = proc.image_processor.post_process_masks(out.pred_masks.cpu(), inputs['original_sizes'].cpu(),
                                                    inputs['reshaped_input_sizes'].cpu())[0][0]
    iou = out.iou_scores[0, 0].cpu().numpy()
    k = int(iou.argmax())
    mask = masks[k].numpy().astype(np.uint8)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not contours:
        return {'contour': None, 'area': 0, 'iou': float(iou[k])}
    c = max(contours, key=cv2.contourArea)
    # subsample to <= 256 points (CHAIN_APPROX_NONE may return 1000+ points)
    if len(c) > 256:
        step = len(c) // 256
        c = c[::step]
    return {'contour': c.reshape(-1, 2).tolist(), 'area': int(mask.sum()), 'iou': round(float(iou[k]), 3)}


detector._load('owlv2')
segment(Image.new('RGB', (64, 64)), [8, 8, 56, 56])        # load SAM before reporting ready
print(json.dumps({'ready': True, 'device': device}), flush=True)
for line in sys.stdin:
    try:
        req = json.loads(line)
        image = Image.open(io.BytesIO(base64.b64decode(req['jpeg_b64'])))
        if req.get('cmd') == 'segment':
            out = segment(image, req['box'])
        else:
            out = detect_on_device(image, req['prompt'], req.get('model', 'owlv2'), req.get('min_score', 0.1))
        out['ok'] = True
    except Exception as exc:  # report and keep serving
        out = {'ok': False, 'error': f'{type(exc).__name__}: {exc}'}
    print(json.dumps(out), flush=True)
