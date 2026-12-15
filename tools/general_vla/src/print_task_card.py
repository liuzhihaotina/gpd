#!/usr/bin/env python3
"""print_task_card.py — 采集前把「这一批到底要做什么」清楚地打出来。

用法: python3 src/print_task_card.py <task> <A物体名> <B参照物|->

内容：训练用英文指令、A/B 身份、摆场要求、本集按键顺序、成功判据。
由 21_collect_task.sh 调用，操作员不必再去翻文档。
"""
from __future__ import annotations
import sys

NOUN = {
    'red_block_30mm': 'red block', 'wooden_block_40mm': 'wooden block',
    'blue_cuboid_30mm': 'blue cuboid', 'red_cylinder_30mm': 'red cylinder',
    'orange_55mm': 'orange', 'little_orange_45mm': 'little orange',
    'yellow_screwdriver_13mm': 'yellow screwdriver', 'scissors_18mm': 'scissors',
    'yellow_eraser_20mm': 'yellow eraser', 'pen_10mm': 'pen',
    'black_yarn_32mm': 'black yarn', 'hand_cream_30mm': 'hand cream',
    'medicine_bottle_26mm': 'medicine bottle', 'eye_cream_15mm': 'eye cream',
    'lip_balm_20mm': 'lip balm', 'lip_balm_18mm': 'lip balm', 'green_block_30mm': 'green block',
    'small_box': 'small box',
}
SPEC = {
    'place_side': dict(
        instr='put the {a} on the left side of the {b}',
        setup='B={B}（{b}）放桌面（位置随意，左右/前后都能换）；'
              'A={A}（{a}）放 B 的右边（右上/右中/右下都行，起点前后越杂越好）；两块间距 ~60 mm',
        keys=['对准 A：x±10 y±5 z±8 毫米微调（要大改姿态用 3=280 4=+20）',
              'c    闭爪（夹住会停，ID1 到 ~500 以上；不够紧可 c+15）',
              'l    抬起 30 mm',
              '搬运（按毫米一步步走，每步都存帧）：y+30 → y+30 → x-20 …，走到 B 左侧',
              'z-20 → z-10 → z-5 逐步降到接近桌面',
              '1=400  手动松爪（轻放；比夹持值低 60 以上即算松开，拿不准再敲 r 声明）',
              '5=269 / l  抬起离开，确认不会碰到已放下的物体',
              'y    判成功 → 直接回 HOME（不会再"放回"一次）'],
        ok='物体被搬起、稳落在 B 左侧（{b} 的左边），松爪后不倒、不压到 B'),
    'place_in': dict(
        instr='put the {a} in the {b}',
        setup='B={B}（{b}）摆成容器、口朝上；A={A}（{a}）放容器旁 ~60 mm',
        keys=['对准 A', 'c 闭爪', 'l 抬起', '移到容器口上方',
              'z-… 降到口沿上方约 10 mm', '1=400 松爪（或 o/ r 声明已松开）', 'y 判成功'],
        ok='物体落进容器内（在口沿 +10 mm 处松爪，没掉到外面）'),
    'push_side': dict(
        instr='push the {a} to the left',
        setup='A={A}（{a}）放工作区中间；B 不参与（可填 -）',
        keys=['不闭爪：直接降到物体侧面（略低于顶面）',
              'x/y 横推 ≥30 mm（一次不够可多次）', 'l 抬起离开', 'y 判成功'],
        ok='物体被推到目标线以左，全程没有夹起来（ID1 始终未闭合）'),
    'stack': dict(
        instr='stack the {a} on the {b}',
        setup='B={B}（{b}）放中心格当底座；A={A}（{a}）放旁边 ~60 mm',
        keys=['对准 A', 'c 闭爪', 'l 抬起', '移到 B 正上方',
              'z-… 降到 B 顶面上方约 5 mm', '1=400 松爪（或 o/ r 声明已松开）', 'y 判成功'],
        ok='A 叠在 B 上且不滑落（松爪后 A 仍坐在 B 顶面）'),
    'handover_static': dict(
        instr='take the {a} from the hand',
        setup='人手【静止】持 A={A}（{a}），高度约 100 mm，全程不移动；没有 B',
        keys=['对准空中的物体', 'c 闭爪（闭合时指尖应 >60 mm 高 = 空中抓）',
              'l 抬起', '移到桌面上方', 'z-… 下降', '1=400 松爪（或 o/ r 声明已松开）', 'y 判成功'],
        ok='从静止的手中取出并放到桌面（动态交接不在范围内）'),
}


def main() -> int:
    if len(sys.argv) < 3:
        print('用法: print_task_card.py <task> <A> <B|->')
        return 2
    task, A, B = sys.argv[1], sys.argv[2], (sys.argv[3] if len(sys.argv) > 3 else '-')
    b_at = sys.argv[4] if len(sys.argv) > 4 else ''
    d = SPEC.get(task)
    if not d:
        print(f'未知任务 {task}；可选：{", ".join(SPEC)}')
        return 2
    a, b = NOUN.get(A, A.replace('_', ' ')), NOUN.get(B, B.replace('_', ' '))
    keys = '\n'.join(f'│    {i+1}) {k}' for i, k in enumerate(d['keys']))
    print('┌── 任务卡 ────────────────────────────────────────────────────')
    print(f'│ 任务：{task}')
    print(f'│ 训练用指令（英文，数据集里存这一句）：{d["instr"].format(a=a, b=b)}')
    print(f'│ A（要操作的物体）= {A}（{a}）')
    print(f'│ B（参照物）   = {B}（{b}）' if B != '-' else '│ B（参照物）   = 无')
    print(f'│ 摆场：{d["setup"].format(A=A, B=B, a=a, b=b)}')
    if b_at:
        print(f'│ B 本次放在【{b_at}】格')
    else:
        print('│ B 的位置不用你填：事后从这集的 HOME 腕图自动测（绿块质心 → 标定 → 机器人坐标）')
    if task == 'place_side':
        print('│ 【开跑前必检】A 必须在 B 的右边（或前右），两块间距 ≥60 mm，都完整可见；')
        print('│   A 已经在 B 左边时不要开这一集：先把 A 挪到右边再回车（按 q 会丢弃整集）')
    print('│ 本集按键顺序：')
    print(keys)
    print(f'│ 成功判据：{d["ok"].format(a=a, b=b)}')
    print('│ 注意：pl=左 只是脚本直送的快捷方式，运输/放置过程中不存帧，')
    print('│       训练集里就没有"搬运和放置"这段——正式采集请手动走位 + 手动松爪')
    print('│ 失败按 n（照样进 rejected/，不重试、不挪物体凑成功率）')
    print('└──────────────────────────────────────────────────────────────')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
