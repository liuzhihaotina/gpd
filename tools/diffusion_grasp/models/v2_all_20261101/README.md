# v2_all_20261101

The robot model: `scripts/train_v2.py --all --epochs 75`, all 87 episodes, epoch count taken from
`v2_eval_20261101` (read that README for what the network can and cannot do). Run with `scripts/run_v2.py`.
Not yet run on the arm. Weights `model.pth` (44 MB) are not in git.

## Real arm (2026-11-01, `scripts/run_v2.py`, operator supervising every step)

| Run | Start | Frames until close | Close ID1 | Lift test |
|---|---|---|---|---|
| `data/real_runs/v2_20261101_073050` | mid-reach pose (ID3 165, ID5 469), u 394 | 3 | 506 | block came up |
| `data/real_runs/v2_20261101_073229` | HOME, u 351 | 4 | 508 | block came up |

Executed as 4-move chunks (`--chunk 4`). Two earlier runs with single-move execution stalled below the
servo deadband and were deleted. In the HOME run the model's own close probability passed 0.5 on the frame
where the operator closed. Both starts are inside the trained u range; untested away from u ~ 360 / ~ 410.
