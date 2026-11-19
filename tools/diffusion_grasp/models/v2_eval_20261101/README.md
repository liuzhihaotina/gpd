# v2_eval_20261101

Evaluation run of `scripts/train_v2.py` (default args, seed 0). Same network as `v2_all_20261101`, trained without
the val and holdout episodes so they can be scored. Do not deploy this one; it has seen less data.

- Input: wrist RGB 224x224 (ImageNet-normalised) + current ID2..ID6. Output: next 4 moves of ID2..ID6 + close logit.
- Data: data/episodes as of commit 3586094 (87 episodes). Split by episode: train 72, val 8 (u 350-450),
  holdout 7 (start u outside 350-450: 173, 190, 259, 347, 464, 539, 549).
- Best val loss at epoch 75 of 150. ImageNet-pretrained encoder. 157 s on an RTX 4080 SUPER.

## Results

| Net ID6 over an episode, MAE (pulse) | val (in range) | holdout (out of range) |
|---|---|---|
| model | 3.5 | 70.3 |
| predict training mean | 10.8 | 79.8 |
| linear law 710 - 0.590 u | — | 5.7 (in-sample: the law was fitted on these episodes) |

Holdout per episode, net ID6 true vs model: u 464 -69/-27, 259 +58/+28, 347 0/+27, 173 +107/-20, 190 +91/-2,
539 -93/-17, 549 -117/-20. Right sign in 4 of 7, magnitude 20-50 %. Predictions stay within the -27..+28 range,
roughly what the training data covers.

Close: on val, p(close) at the last move 0.85-1.00 and at most 0.28 before it. On holdout 0.01-0.35 at the last
move: out of range it does not know when to close.

Conclusion: fits the two dense clusters (u ~ 360, ~ 410), does not extrapolate laterally. Gate (holdout net-ID6 MAE
below the mean baseline) passes by a small margin.
