# bc_v1_20261101

ResNet18 (ImageNet pretrained) + MLP behaviour cloning. Not a diffusion policy.

- Input: one wrist RGB frame, resized to 224x224, scaled to [0,1] (no ImageNet mean/std normalisation)
- Output: 8 future steps x 4 axes, raw pulse deltas in order `[ID3, ID5, ID6, ID1]`
- Trained on 2026-11-01, cloud RTX 4080 SUPER, ~10 min for 200 epochs
- Data: `data/converted`, 91 episodes labelled successful, 840 windows, random 90/10 split by window
- Weights: `best_model.pth` (131 MB, includes optimizer state), sha256 `4638b7290e991e59ee3a2e8167263e3d6957e8555bc4597775cbaee18d3e43b6`. Not tracked by git.

## Result

| | MSE (pulse^2) | RMSE per axis-step |
|---|---|---|
| Predict all zeros | 163.6 | 12.8 |
| Predict dataset mean | 109.7 | 10.5 |
| **This model (epoch 45, best val)** | **87.8** | **9.4** |
| Epoch 200 (final) | 141.8 | 11.9 |

Train loss kept falling to 56 while val loss rose after epoch 45: overfitting. The best model beats the
mean-action baseline by 20%. That is about 1 pulse of RMSE per step, smaller than the servo deadband (15-25 pulse on ID5).

## Known problems

1. **Validation leaks.** The split is random over overlapping 8-step windows, so neighbouring windows of the
   same episode land in both train and val. Real held-out error is likely worse than 87.8. Split by episode or by position next time.
2. **Stale frames in the converted data.** The old recorder took one snapshot per pose, then several action
   steps. `convert_old_data.py` gives every action step the frame of the preceding snapshot, so up to five
   different targets share one image. Image-to-action is partly unlearnable on those steps.
3. **Red block only, three positions.** Nothing here tests other objects, backgrounds or lighting.
4. **ID4 and ID2 are dropped.** `dataset.py` keeps only ID3/ID5/ID6/ID1, though the labels contain 246 ID4
   and 21 ID2 actions. Position 3 episodes move ID4 +37 net on average.

## What it learned (checked 2026-11-01 on training frames)

- **Sequence phase, yes.** First-step prediction at episode start: ID5 about -15 (reach). Mid-episode:
  ID3 about +17 (raise wrist). Across phases the prediction std is 7.5 / 6.1 pulse for ID3 / ID5.
- **Lateral offset, no.** Predicted ID6 is about -3 at all three positions (std 1.5). The demos need net
  ID6 0 / -33 / -36 at positions 1 / 2 / 3.
- Positions 1 and 2 are replays of one hand-tuned sequence each: net displacement varies by 2-11 pulse
  between episodes. Position 3 includes DAgger and lateral episodes and varies more.

So the model recognises where in the demo script the arm is and outputs the average next move of that
script. It does not steer toward the block.

## Load

Needs `torch` and `torchvision`. The local machine has torch 2.13 but no torchvision, so this was only checked
with `torch.load` (keys, epoch, parameter count match the cloud run). Not yet run on the robot.

```python
import torch
from train_simple_bc import SimpleBCPolicy
m = SimpleBCPolicy(action_dim=4, horizon=8, hidden_dim=256)
m.load_state_dict(torch.load('best_model.pth', map_location='cpu', weights_only=False)['model_state_dict'])
m.eval()
```
