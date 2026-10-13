#!/usr/bin/env python3
"""Generate standalone interactive 3D HTML for grasp target inspection."""
import csv
import json
from pathlib import Path

import numpy as np

ROOT = Path("/ws")
PCD = ROOT / "docs/真机/tmp/data/aurora930_1790821974_406000000.pcd"
GRASPS = ROOT / "docs/真机/tmp/commands/current_grasps_for_visualization.csv"
OUT = ROOT / "docs/真机/tmp/check_imgs/tool_frame_targets_interactive.html"

# Camera-frame object bbox from segment_object metadata.
BBOX_MIN = np.array([-0.034273114055395126, -0.04245980829000473, 0.18700002133846283])
BBOX_MAX = np.array([-0.0069584110751748085, -0.017425937578082085, 0.1979999989271164])

# Camera->base transform used by current offline conversion.
ENDPOINT = np.array([
    [0.5403023059, 0.0, 0.8414709848, 0.13112335668766778],
    [0.0, 1.0, 0.0, 0.0],
    [-0.8414709848, 0.0, 0.5403023059, 0.10164082547783326],
    [0.0, 0.0, 0.0, 1.0],
], dtype=float)
HAND2CAM = np.array([
    [-0.05562848879263549, 0.11988811773435987, 0.9912276784174057, -0.10559407179331687],
    [-0.9912190165384509, -0.1259076443150744, -0.04039958360645368, 0.007343837365054893],
    [0.119959711933606, -0.9847710923504716, 0.12583943413598653, 0.03498082170764597],
    [0.0, 0.0, 0.0, 1.0],
], dtype=float)
T_BASE_CAM = ENDPOINT @ HAND2CAM
T_CAM_BASE = np.linalg.inv(T_BASE_CAM)

# Tool-frame candidates shown in previous scan.
TARGET_SPECS = [
    {"index": 0, "label": "C0", "color": "#e53935", "depth": 0.030, "lateral": 0.000, "height": -0.020},
    {"index": 2, "label": "C2", "color": "#1e88e5", "depth": 0.030, "lateral": 0.000, "height": -0.020},
    {"index": 4, "label": "C4", "color": "#8e24aa", "depth": 0.030, "lateral": 0.000, "height": -0.020},
]


def load_binary_pcd(path):
    with open(path, "rb") as f:
        fields = sizes = types = counts = None
        points = None
        while True:
            line = f.readline()
            if not line:
                raise ValueError("PCD header missing DATA")
            text = line.decode("ascii", "replace").strip()
            if text.startswith("FIELDS "):
                fields = text.split()[1:]
            elif text.startswith("SIZE "):
                sizes = [int(x) for x in text.split()[1:]]
            elif text.startswith("TYPE "):
                types = text.split()[1:]
            elif text.startswith("COUNT "):
                counts = [int(x) for x in text.split()[1:]]
            elif text.startswith("POINTS "):
                points = int(text.split()[1])
            elif text.startswith("DATA "):
                if text.split()[1] != "binary":
                    raise ValueError("only binary PCD supported")
                break
        counts = counts or [1] * len(fields)
        stride = sum(size * count for size, count in zip(sizes, counts))
        raw = f.read(points * stride)
    buf = np.frombuffer(raw, dtype=np.uint8).reshape(points, stride)
    xyz = np.empty((points, 3), dtype=np.float32)
    offset = 0
    for i, name in enumerate(fields):
        width = sizes[i] * counts[i]
        if name in ("x", "y", "z"):
            xyz[:, "xyz".index(name)] = buf[:, offset:offset + 4].copy().view("<f4").ravel()
        offset += width
    xyz = xyz.astype(float)
    return xyz[np.isfinite(xyz).all(axis=1)]


def read_grasps(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def grasp_frame(row):
    p = np.array([float(row[k]) for k in ("px", "py", "pz")])
    a = np.array([float(row[k]) for k in ("approach_x", "approach_y", "approach_z")])
    b = np.array([float(row[k]) for k in ("binormal_x", "binormal_y", "binormal_z")])
    h = np.array([float(row[k]) for k in ("axis_x", "axis_y", "axis_z")])
    return p, a, b, h


def target_camera(row, spec):
    p_cam, a_cam, b_cam, h_cam = grasp_frame(row)
    raw_base = (T_BASE_CAM @ np.r_[p_cam, 1.0])[:3]
    frame_base = T_BASE_CAM[:3, :3] @ np.column_stack((a_cam, b_cam, h_cam))
    target_base = raw_base + spec["depth"] * frame_base[:, 0] + spec["lateral"] * frame_base[:, 1] + spec["height"] * frame_base[:, 2]
    target_cam = (T_CAM_BASE @ np.r_[target_base, 1.0])[:3]
    return p_cam, target_cam, a_cam, b_cam, h_cam


def js(obj):
    return json.dumps(obj, ensure_ascii=False, separators=(",", ":"))


def main():
    cloud = load_binary_pcd(PCD)
    # Exact segmented object points, not broad diagnostic crop.
    keep = np.all((cloud >= BBOX_MIN) & (cloud <= BBOX_MAX), axis=1)
    object_points = cloud[keep]
    grasps = read_grasps(GRASPS)
    if len(grasps) < 5:
        raise SystemExit(f"need 5 grasps, got {len(grasps)}")

    items = []
    for spec in TARGET_SPECS:
        raw, target, approach, binormal, axis = target_camera(grasps[spec["index"]], spec)
        items.append({
            **spec,
            "raw": raw.tolist(),
            "target": target.tolist(),
            "gpd_pitch": float(grasp_frame(grasps[spec["index"]])[0][2]),
            "width_mm": float(grasps[spec["index"]]["grasp_width"]) * 1000,
            "roll_lost": {0: 36.97, 2: 52.97, 4: 37.29}[spec["index"]],
        })

    payload = {
        "points": object_points.tolist(),
        "bboxMin": BBOX_MIN.tolist(),
        "bboxMax": BBOX_MAX.tolist(),
        "center": ((BBOX_MIN + BBOX_MAX) / 2).tolist(),
        "targets": items,
    }

    html = r'''<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8"><title>木块抓取目标 3D 交互查看</title>
<style>
html,body{margin:0;height:100%;background:#111;color:#eee;font-family:system-ui, sans-serif;overflow:hidden}
#bar{height:78px;background:#20242a;padding:10px 16px;box-sizing:border-box;display:flex;gap:8px;align-items:center;flex-wrap:wrap}
button{background:#39424d;color:white;border:1px solid #657383;border-radius:5px;padding:6px 11px;cursor:pointer}button:hover{background:#526273}button.active{background:#c0392b}
#wrap{height:calc(100% - 78px);position:relative}canvas{display:block;width:100%;height:100%}
#info{position:absolute;right:14px;top:14px;width:290px;background:rgba(20,24,28,.90);padding:12px;border-radius:7px;line-height:1.5;font-size:13px}
.legend{display:inline-block;width:11px;height:11px;border-radius:50%;margin-right:4px}.muted{color:#aab4bf}.warn{color:#ffcc66}
</style></head><body><div id="bar">
<b>木块抓取 3D 查看</b><span class="muted">拖动旋转 · 滚轮缩放 · 右键平移</span>
<button data-mode="all">全部候选</button><button data-mode="0">C0</button><button data-mode="2">C2</button><button data-mode="4">C4</button><button id="reset">复位</button><button id="axes">坐标轴</button>
</div><div id="wrap"><canvas id="view"></canvas><div id="info"></div></div>
<script>
const D=__DATA__;
const canvas=document.getElementById('view'),ctx=canvas.getContext('2d'),info=document.getElementById('info');
let W,H,mode='all',showAxes=true,scale=1,rotX=-0.55,rotY=0.75,panX=0,panY=0,drag=null;
const colors={"C0":"#e53935","C2":"#1e88e5","C4":"#8e24aa"};
function resize(){W=canvas.clientWidth;H=canvas.clientHeight;canvas.width=W*devicePixelRatio;canvas.height=H*devicePixelRatio;ctx.setTransform(devicePixelRatio,0,0,devicePixelRatio,0,0);draw()}
window.addEventListener('resize',resize);
function vsub(a,b){return a.map((x,i)=>x-b[i])}function vadd(a,b){return a.map((x,i)=>x+b[i])}
function rotate(p){let q=vsub(p,D.center), cy=Math.cos(rotY),sy=Math.sin(rotY),cx=Math.cos(rotX),sx=Math.sin(rotX);let x=cy*q[0]+sy*q[2],z=-sy*q[0]+cy*q[2],y=cx*q[1]-sx*z;z=sx*q[1]+cx*z;return [x,y,z]}
function proj(p){let q=rotate(p), S=Math.min(W,H)*3.0*scale;return [W/2+q[0]*S+panX,H/2-q[1]*S+panY,q[2]]}
function dot(p,c,r=3){let q=proj(p);ctx.fillStyle=c;ctx.beginPath();ctx.arc(q[0],q[1],r,0,Math.PI*2);ctx.fill()}
function line(a,b,c,w=2){let p=proj(a),q=proj(b);ctx.strokeStyle=c;ctx.lineWidth=w;ctx.beginPath();ctx.moveTo(p[0],p[1]);ctx.lineTo(q[0],q[1]);ctx.stroke()}
function cross(p,c,label){let q=proj(p),r=8;ctx.strokeStyle=c;ctx.lineWidth=3;ctx.beginPath();ctx.moveTo(q[0]-r,q[1]);ctx.lineTo(q[0]+r,q[1]);ctx.moveTo(q[0],q[1]-r);ctx.lineTo(q[0],q[1]+r);ctx.stroke();ctx.fillStyle=c;ctx.font='bold 14px system-ui';ctx.fillText(label,q[0]+10,q[1]-8)}
function box(){let lo=D.bboxMin,hi=D.bboxMax;let c=[[lo[0],lo[1],lo[2]],[hi[0],lo[1],lo[2]],[hi[0],hi[1],lo[2]],[lo[0],hi[1],lo[2]],[lo[0],lo[1],hi[2]],[hi[0],lo[1],hi[2]],[hi[0],hi[1],hi[2]],[lo[0],hi[1],hi[2]]];[[0,1],[1,2],[2,3],[3,0],[4,5],[5,6],[6,7],[7,4],[0,4],[1,5],[2,6],[3,7]].forEach(e=>line(c[e[0]],c[e[1]],'#222',2))}
function drawAxes(){let o=D.center,L=.035;line(o,[o[0]+L,o[1],o[2]],'#e33',2);line(o,[o[0],o[1]+L,o[2]],'#3c6',2);line(o,[o[0],o[1],o[2]+L],'#48f',2);let q=proj(o);ctx.fillStyle='#111';ctx.font='12px system-ui';ctx.fillText('X',q[0]+35,q[1]);ctx.fillText('Y',q[0],q[1]-35);ctx.fillText('Z',q[0]-20,q[1])}
function draw(){ctx.clearRect(0,0,W,H);ctx.fillStyle='#f7f8fa';ctx.fillRect(0,0,W,H);let pts=D.points.map(p=>[p,rotate(p)[2]]).sort((a,b)=>a[1]-b[1]);for(const [p] of pts)dot(p,'#5c91a8',3);box();if(showAxes)drawAxes();let active=D.targets.filter(t=>mode==='all'||String(t.index)===mode);for(const t of active){let col=colors[t.label];line(t.raw,t.target,col,2);dot(t.raw,'#333',4);cross(t.target,col,t.label);}
let t=active.length===1?active[0]:null;info.innerHTML=`<b>怎么看</b><br><span class="legend" style="background:#5c91a8"></span>蓝点：红木块分割点<br><span class="legend" style="background:#222"></span>黑框：木块包围盒<br>彩色十字：候选 ArmPi 目标点<br>彩线：GPD 原始点 → 工具偏移目标<br><br>${t?`<b>${t.label}</b><br>width: ${t.width_mm.toFixed(1)} mm<br>roll_lost: ${t.roll_lost.toFixed(1)}°<br>depth: 30 mm<br>height: -20 mm<br><span class="warn">这里只看位置，不代表可直接抓取。</span>`:`<b>全部候选</b><br>单击 C0/C2/C4 查看详情。<br><span class="warn">pitch 50/54 共用同一位置。</span>`}`}
canvas.addEventListener('mousedown',e=>{drag={x:e.clientX,y:e.clientY,button:e.button};canvas.setPointerCapture(e.pointerId)});canvas.addEventListener('mouseup',()=>drag=null);canvas.addEventListener('mousemove',e=>{if(!drag)return;let dx=e.clientX-drag.x,dy=e.clientY-drag.y;drag.x=e.clientX;drag.y=e.clientY;if(drag.button===2){panX+=dx;panY+=dy}else{rotY+=dx*.01;rotX+=dy*.01}draw()});canvas.addEventListener('contextmenu',e=>e.preventDefault());canvas.addEventListener('wheel',e=>{e.preventDefault();scale*=e.deltaY<0?1.1:.9;scale=Math.max(.3,Math.min(8,scale));draw()},{passive:false});
document.querySelectorAll('button[data-mode]').forEach(b=>b.onclick=()=>{mode=b.dataset.mode;document.querySelectorAll('button[data-mode]').forEach(x=>x.classList.toggle('active',x===b));draw()});document.getElementById('reset').onclick=()=>{scale=1;rotX=-.55;rotY=.75;panX=panY=0;draw()};document.getElementById('axes').onclick=()=>{showAxes=!showAxes;draw()};document.querySelector('button[data-mode=all]').classList.add('active');resize();
</script></body></html>'''
    html = html.replace("__DATA__", js(payload))
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(html, encoding="utf-8")
    print(f"object points={len(object_points)}")
    print(f"saved {OUT}")
    for item in items:
        print(item["label"], "raw", item["raw"], "target", item["target"])


if __name__ == "__main__":
    main()
