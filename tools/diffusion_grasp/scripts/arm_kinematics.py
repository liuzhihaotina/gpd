"""Forward / inverse kinematics of the ArmPi Ultra arm in servo pulses.

Used to (1) fit the expert's approach point in Cartesian space instead of per
servo, because ID3/ID4/ID5 are redundant and hand alignments pick different
combinations for the same point (10 pairs on 2026-11-01: ID4 790-899), and
(2) refuse commands that put the gripper into the table, which per-axis limits
cannot do (ID4 1000 is allowed, but not with every ID3/ID5).

Sources:
    link lengths  /ws/docs/真机/tmp/data/aurora_chain_sources_v1/reference_armpi_ultra.urdf
                  (joint2..joint5 origins; small lateral offsets ignored)
    servo -> joint  container servo_controller.yaml: joint1 = ID6 (base yaw),
                  joint2 = ID5 (shoulder), joint3 = ID4 (elbow), joint4 = ID3 (wrist pitch)
    direction/scale  /ws/docs/舵机值变化参考.md: 500 = link straight up, ~375 pulse = 90 deg
                  (0.24 deg/pulse); ID5 and ID3 smaller = forward, ID4 larger = forward,
                  ID6 larger = left.
Frame: base_link, x forward, y left, z up, metres. The grasp point is TIP beyond
the wrist-roll joint along the gripper axis; TIP is not in the URDF (finger mesh),
0.089 m is a guess, so absolute z is uncertain by ~1 cm. Hand alignments of the
27 mm block came out at z 25-45 mm (std 6 mm) despite very different joint mixes.
Pitch: angle of the gripper axis from straight up; 180 = pointing straight down.
"""
from __future__ import annotations

import math

D = 0.24 * math.pi / 180.0            # rad per pulse
P0 = (0.0670 + 0.0091, 0.0710 + 0.0159)   # shoulder pivot (r, z)
L1, L2, LW = 0.10056, 0.094708, 0.056107  # shoulder->elbow, elbow->wrist, wrist->roll joint
TIP = 0.089
TABLE_Z_MIN = 0.015   # refuse a grasp point below this. Grips of the 27 mm block: z 22-35 mm; the
                      # 'ID5 < 420 presses the table' pose (ID3 273, ID4 856) is z 22 mm, so the
                      # fingertips touch the table somewhere around z 5-15 mm. 0 let the deepest
                      # probe below a 28 mm closing height reach z 4 mm.


def fk(axes):
    """axes: dict with '3','4','5','6' pulses -> (x, y, z, reach, pitch_deg) of the grasp point."""
    p5, p4, p3, p6 = (float(axes[k]) for k in ('5', '4', '3', '6'))
    f1 = (500 - p5) * D
    f2 = f1 + (p4 - 500) * D
    f3 = f2 + (500 - p3) * D
    r = P0[0] + L1 * math.sin(f1) + L2 * math.sin(f2) + (LW + TIP) * math.sin(f3)
    z = P0[1] + L1 * math.cos(f1) + L2 * math.cos(f2) + (LW + TIP) * math.cos(f3)
    yaw = (p6 - 500) * D
    return r * math.cos(yaw), r * math.sin(yaw), z, r, math.degrees(f3)


def ik(x, y, z, pitch_deg):
    """Grasp point + gripper pitch -> pulses {'3','4','5','6'} (elbow forward branch), or None."""
    yaw = math.atan2(y, x)
    r = math.hypot(x, y)
    f3 = math.radians(pitch_deg)
    wr = r - (LW + TIP) * math.sin(f3) - P0[0]
    wz = z - (LW + TIP) * math.cos(f3) - P0[1]
    d = math.hypot(wr, wz)
    if not abs(L1 - L2) < d < L1 + L2:
        return None
    alpha = math.atan2(wr, wz)
    beta = math.acos((L1 * L1 + d * d - L2 * L2) / (2 * L1 * d))
    f1 = alpha - beta                              # elbow bends forward (ID4 > 500), as in all hand alignments
    e_r, e_z = L1 * math.sin(f1), L1 * math.cos(f1)
    f2 = math.atan2(wr - e_r, wz - e_z)
    return {'5': round(500 - f1 / D), '4': round(500 + (f2 - f1) / D),
            '3': round(500 - (f3 - f2) / D), '6': round(500 + yaw / D)}


def table_ok(axes, z_min=TABLE_Z_MIN):
    """True if the grasp point stays above z_min (coarse: TIP is a guess)."""
    return fk(axes)[2] >= z_min
