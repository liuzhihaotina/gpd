"""ArmPi ↔ DROID(pi05_droid) 映射。零样本跨本体对照用，非生产标定。

关节对应（假设，零样本只看方向）:
  DROID j1 底座偏航 ↔ ID6:  rad = (p6-500)*D
  DROID j2 肩       ↔ ID5:  rad = (500-p5)*D   (ID5 变小=向前)
  DROID j3 肘       ↔ ID4:  rad = (p4-500)*D   (ID4 变大=向前)
  DROID j4 腕俯仰   ↔ ID3:  rad = (500-p3)*D   (ID3 变小=向前)
  DROID j5 腕滚转   ↔ ID2:  rad = (p2-500)*D   (符号假设+，文档未给 ID2 方向，待标定)
  DROID j6/j7       ↔ 无对应，置 0
  夹爪: DROID 0..1 ↔ pulse 225..631 (onnx_v6 norm_stats grip min/max *1000)

来源: scripts/arm_kinematics.py (D=0.24deg/pulse, 500=中位), 舵机值变化参考.md
输出顺序 ORDER=('2','3','4','5','6','1') 与 eval_three_way.py 一致（ID1 夹爪最后）。
"""
import math
import numpy as np

D = 0.24 * math.pi / 180.0
ORDER = ('2', '3', '4', '5', '6', '1')
GRIP_LO, GRIP_HI = 225.0, 631.0


def axes_to_droid_state(axes: dict) -> tuple[np.ndarray, np.ndarray]:
    p = {k: float(axes[k]) for k in ORDER}
    joints = np.array([
        (p['6'] - 500) * D,
        (500 - p['5']) * D,
        (p['4'] - 500) * D,
        (500 - p['3']) * D,
        (p['2'] - 500) * D,
        0.0, 0.0,
    ], np.float32)
    grip = np.array([np.clip((p['1'] - GRIP_LO) / (GRIP_HI - GRIP_LO), 0, 1)], np.float32)
    return joints, grip


def droid_action_to_pulses(a8: np.ndarray) -> np.ndarray:
    """a8: DROID 前 8 维绝对关节弧度+夹爪(0..1) -> ORDER 顺序脉冲绝对目标."""
    a = np.asarray(a8, np.float64)
    p2 = 500 + a[4] / D
    p3 = 500 - a[3] / D
    p4 = 500 + a[2] / D
    p5 = 500 - a[1] / D
    p6 = 500 + a[0] / D
    p1 = np.clip(a[7], 0, 1) * (GRIP_HI - GRIP_LO) + GRIP_LO
    return np.array([p2, p3, p4, p5, p6, p1], np.float32)
