#!/usr/bin/env python3
"""make_global_diagram.py — 单张全局图：采集 → 训练 → 推理（matplotlib 手绘，精确控制）。

用法: python3 src/make_global_diagram.py
输出: docs/plan/40_多样任务采集/assets/00_global.png
"""
from __future__ import annotations
import pathlib
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch
from matplotlib import font_manager as fm

FONT_PATH = '/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc'
fm.fontManager.addfont(FONT_PATH)
CJK = fm.FontProperties(fname=FONT_PATH).get_name()
plt.rcParams['font.family'] = CJK
plt.rcParams['axes.unicode_minus'] = False

OUT = pathlib.Path(__file__).resolve().parents[1] / 'docs/plan/40_多样任务采集/assets'
OUT.mkdir(parents=True, exist_ok=True)

COL = {
    'collect_bg': '#FFF7EC', 'collect_edge': '#E8A33D',
    'train_bg':   '#FFFBE6', 'train_edge':   '#C9A227',
    'infer_bg':   '#EFF8FF', 'infer_edge':   '#3D7EA6',
    'data':       '#F3E8FF', 'data_edge':    '#8E6BBF',
    'gate':       '#FFE4E1', 'gate_edge':    '#C0392B',
    'robot':      '#E7F7E3', 'robot_edge':   '#4C9A5A',
    'script':     '#E6F0FF', 'script_edge':  '#4A6FA5',
    'note':       '#F4F4F4', 'note_edge':    '#999999',
    'text':       '#25303B',
}


def box(ax, x, y, w, h, text, fc, ec, fs=10.5, weight='normal', ls='-'):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle='round,pad=0.012,rounding_size=0.018',
                                linewidth=1.4, facecolor=fc, edgecolor=ec, linestyle=ls, zorder=3))
    ax.text(x + w / 2, y + h / 2, text, ha='center', va='center', fontsize=fs,
            color=COL['text'], weight=weight, zorder=4, linespacing=1.45)


def arrow(ax, p1, p2, color='#5A6472', ls='-', lw=1.4, rad=0.0, label=None, lfs=9, lcolor=None):
    ax.add_patch(FancyArrowPatch(p1, p2, arrowstyle='-|>', mutation_scale=13,
                                 linewidth=lw, color=color, linestyle=ls, zorder=2,
                                 connectionstyle=f'arc3,rad={rad}', shrinkA=3, shrinkB=3))
    if label:
        mx, my = (p1[0] + p2[0]) / 2, (p1[1] + p2[1]) / 2
        ax.text(mx, my, label, fontsize=lfs, color=lcolor or color, ha='center', va='center',
                zorder=5, bbox=dict(boxstyle='round,pad=0.15', fc='white', ec='none', alpha=0.9))


fig, ax = plt.subplots(figsize=(19.5, 11.2))
ax.set_xlim(0, 1); ax.set_ylim(0, 1); ax.axis('off')

ax.text(0.5, 0.975, '多样任务采集 → 训练 → 推理  全局图', ha='center', va='center',
        fontsize=22, weight='bold', color='#1B2733')
ax.text(0.5, 0.940, 'ArmPi 5-DOF + 腕滚(ID2) · 3 路视觉(外视角/腕/深度编码) · 6 维动作(脉冲/1000，前 5 delta + 夹爪绝对)',
        ha='center', va='center', fontsize=11.5, color='#5A6472')

# ── 三个面板 ────────────────────────────────────────────────────
panels = [
    (0.015, '① 采集（真机，操作员在场）', 'collect'),
    (0.345, '② 数据与训练（云 5090）', 'train'),
    (0.675, '③ 推理与执行（230 出算力）', 'infer'),
]
for x0, title, kind in panels:
    ax.add_patch(FancyBboxPatch((x0, 0.075), 0.305, 0.835,
                                boxstyle='round,pad=0.008,rounding_size=0.02',
                                facecolor=COL[f'{kind}_bg'], edgecolor=COL[f'{kind}_edge'],
                                linewidth=1.6, zorder=1))
    ax.text(x0 + 0.1525, 0.885, title, ha='center', va='center', fontsize=13.5,
            weight='bold', color=COL[f'{kind}_edge'], zorder=4)

# ── ① 采集列 ────────────────────────────────────────────────────
X = 0.035; W = 0.265
box(ax, X, 0.780, W, 0.072, '操作员：摆物体 → 回车放行 → y/n 判成败', COL['collect_bg'], COL['collect_edge'], 10.5)
box(ax, X, 0.672, W, 0.072, '21_collect_task.sh\n(task, A, B, 集数) → 批次元数据', COL['script'], COL['script_edge'])
box(ax, X, 0.564, W, 0.072, 'collect_manual.py\n每步读舵机 + 存帧（未改动）', COL['script'], COL['script_edge'])
box(ax, X, 0.456, W, 0.072, '机械臂 + D435i\n腕图 / 外视角 / 深度编码', COL['robot'], COL['robot_edge'])
box(ax, X, 0.348, W, 0.072, 'data/collect/<date>/\nepisodes/   rejected/', COL['data'], COL['data_edge'])
box(ax, X, 0.240, W, 0.072, 'build_dataset.py\n→ data/episodes/<id>/ + index.csv', COL['script'], COL['script_edge'])
box(ax, X, 0.132, W, 0.072, '★ annotation.json\n阶段 + grasp_xy / target_xy（ID1+FK 反推）', COL['data'], COL['data_edge'], 9.8)

for y1, y2 in [(0.780, 0.744), (0.672, 0.636), (0.564, 0.528), (0.456, 0.420), (0.348, 0.312), (0.240, 0.204)]:
    arrow(ax, (X + W / 2, y1), (X + W / 2, y2))

# 验收门（跨列，放在采集列右侧）
GBX, GBW = 0.040, 0.255
box(ax, GBX, 0.090, GBW, 0.030, '', COL['gate'], COL['gate_edge'])
ax.text(GBX + GBW / 2, 0.105, '验收门：每任务 ≥35 集合格（阶段齐全 + success）',
        ha='center', va='center', fontsize=9.5, color='#8C2C22', weight='bold', zorder=4)

# ── ② 训练列 ────────────────────────────────────────────────────
X2 = 0.365; W2 = 0.265
box(ax, X2, 0.780, W2, 0.072, 'general_vla/data/lerobot_tasks/\nmeta + parquet + videos（每集自己的任务串）', COL['data'], COL['data_edge'], 9.8)
box(ax, X2, 0.672, W2, 0.072, '旧 857 集直接并入\ntask=grasp（不转换，缺标注走默认串）', COL['note'], COL['note_edge'], 10)
box(ax, X2, 0.564, W2, 0.072, '混采 grasp : 新任务 ≈ 3 : 7\n--duplicate-ids 过采样防遗忘', COL['note'], COL['note_edge'], 10)
box(ax, X2, 0.456, W2, 0.072, 'scp → 云 /root/autodl-tmp/sla/\ndata/ours_tasks/  + compute_norm_stats', COL['data'], COL['data_edge'], 9.8)
box(ax, X2, 0.348, W2, 0.072, 'train_ours_task.py（复制 train_ours 改 3 处）\nSLA_base + LoRA gemma_2b/300m，horizon 50', COL['train_bg'], COL['train_edge'], 9.6)
box(ax, X2, 0.240, W2, 0.072, '10k 步 ≈ 2.7 h（30.1/32 GB，1.0 it/s）\nsave 5k → ckpt/train_ours_task/task1/', COL['train_bg'], COL['train_edge'], 9.6)
box(ax, X2, 0.132, W2, 0.072, '验收：真机每任务 10 次\nT4 留出零演示 → 测任务级泛化', COL['gate'], COL['gate_edge'], 9.8)

for y1, y2 in [(0.780, 0.744), (0.672, 0.636), (0.564, 0.528), (0.456, 0.420), (0.348, 0.312), (0.240, 0.204)]:
    arrow(ax, (X2 + W2 / 2, y1), (X2 + W2 / 2, y2))

# ── ③ 推理列 ────────────────────────────────────────────────────
X3 = 0.695; W3 = 0.265
box(ax, X3, 0.780, W3, 0.072, '指令（与训练模板同族）\n"put the red block on the left side of …"', COL['collect_bg'], COL['collect_edge'], 9.6)
box(ax, X3, 0.672, W3, 0.072, '3 路 224×224（外视角/腕/深度编码）\n+ state 6 维（脉冲/1000）', COL['robot'], COL['robot_edge'], 9.6)
box(ax, X3, 0.564, W3, 0.072, 'serve_policy :18000\nSLA_base+LoRA  →  150 ms → (50,6) 动作块', COL['train_bg'], COL['train_edge'], 9.6)
box(ax, X3, 0.456, W3, 0.072, 'run_v2 chunk=2\n反归一化 → 脉冲', COL['script'], COL['script_edge'])
box(ax, X3, 0.348, W3, 0.072, '6 道护栏\n包络 / 单步 delta / ID5 地板 / FK z / 限速 / 门停止', COL['gate'], COL['gate_edge'], 9.6)
box(ax, X3, 0.240, W3, 0.072, '真机动作\n闭爪 / 张爪 / 抬离', COL['robot'], COL['robot_edge'])
box(ax, X3, 0.132, W3, 0.072, 'result.json\nsuccess / id1_closed / served_model', COL['data'], COL['data_edge'], 9.8)

for y1, y2 in [(0.780, 0.744), (0.672, 0.636), (0.564, 0.528), (0.456, 0.420), (0.348, 0.312), (0.240, 0.204)]:
    arrow(ax, (X3 + W3 / 2, y1), (X3 + W3 / 2, y2))
arrow(ax, (X3 + 0.075, 0.744), (X3 + 0.075, 0.780), color=COL['collect_edge'], ls='--', lw=1.2)

# ── 跨列箭头 ────────────────────────────────────────────────────
arrow(ax, (0.300, 0.168), (0.365, 0.816), color='#8E6BBF', lw=1.8, rad=-0.18,
      label='LeRobot 导出（--lerobot）', lcolor='#6B4E9E', lfs=9.5)
arrow(ax, (0.630, 0.276), (0.695, 0.708), color='#3D7EA6', lw=1.8, rad=-0.16,
      label='ckpt → 服务', lcolor='#2C5F7E', lfs=9.5)

# 失败回流
arrow(ax, (0.960, 0.240), (0.960, 0.348), color='#C0392B', ls=':', lw=1.3)
ax.text(0.958, 0.300, '失败集\n回流补采', fontsize=9, color='#C0392B', ha='right', va='center', zorder=5)
arrow(ax, (0.695, 0.276), (0.300, 0.132), color='#C0392B', ls=':', lw=1.3, rad=0.20)
ax.text(0.50, 0.064, '结果回流：失败集留在 rejected/（不删、只做失败分析）；成功的前提是阶段齐全',
        fontsize=9.5, color='#8C2C22', ha='center', va='center')

# ── 图例 ────────────────────────────────────────────────────────
lx, ly = 0.030, 0.020
items = [('#FFF7EC', '#E8A33D', '操作员/指令'), ('#E6F0FF', '#4A6FA5', '脚本'),
         ('#E7F7E3', '#4C9A5A', '硬件/真机'), ('#F3E8FF', '#8E6BBF', '数据'),
         ('#FFFBE6', '#C9A227', '训练/推理服务'), ('#FFE4E1', '#C0392B', '判据/护栏')]
for i, (fc, ec, label) in enumerate(items):
    xx = lx + i * 0.152
    ax.add_patch(FancyBboxPatch((xx, ly), 0.018, 0.016, boxstyle='round,pad=0.003,rounding_size=0.006',
                                facecolor=fc, edgecolor=ec, linewidth=1.3, zorder=3))
    ax.text(xx + 0.024, ly + 0.008, label, fontsize=9.5, va='center', color='#5A6472')

p = OUT / '00_global.png'
fig.savefig(p, dpi=125, bbox_inches='tight', facecolor='white')
print('saved', p, f'{p.stat().st_size/1024:.0f} KB')
