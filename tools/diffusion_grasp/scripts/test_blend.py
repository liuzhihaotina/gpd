#!/usr/bin/env python3
"""Unit test for ChunkBlender (run_v2 --blend): no bias on identical plans, ramp preserved,
a re-plan is damped, clear() drops history.

    python3 scripts/test_blend.py
"""
from __future__ import annotations
import sys, numpy as np
sys.path.insert(0, '/ws/tools/diffusion_grasp/scripts')
import run_v2 as R

AX = R.AXES
def axes(v):  return {a: v for a in AX}

# 1) identical predictions -> blended target equals the prediction (no bias)
b = R.ChunkBlender(tau=1.0, max_age=4)
base = axes(500)
same = np.zeros((10, len(AX)), float); same[:, 0] = 10.0     # constant +10/step on axis '2'
for s in range(1, 5):
    b.add(s, base, same)
tgt = b.target(4)
print('1) identical plans ->', np.round(tgt[:3], 2), '(expect ~ [510, 500, 500] only if one step; varies with age)')

# 2) consistent ramp: every call at step s predicts 500 + 10*(t-s) -> all agree on t=4 => 500+10*(4-s)
b2 = R.ChunkBlender(tau=1.0, max_age=4)
ramp = np.zeros((10, len(AX)), float)
for s in range(1, 5):
    ramp[:, 0] = 10.0                     # +10 per step from the state at s
    b2.add(s, axes(500), ramp)
print('2) ramp target(4) =', round(b2.target(4)[0], 2), '(each call says 510 for t=4 -> expect 510)')

# 3) a jump in the newest call pulls the target, but old calls damp it
b3 = R.ChunkBlender(tau=1.0, max_age=4)
for s in range(1, 4):
    b3.add(s, axes(500), np.zeros((10, len(AX))))
jump = np.zeros((10, len(AX))); jump[:, 0] = 100.0
b3.add(4, axes(500), jump)
print('3) jump -> target(4)[0] =', round(b3.target(4)[0], 1), '(between 500 and 510: weighted)')

# 4) clear drops everything
b3.clear()
print('4) after clear ->', b3.target(4))
