#!/usr/bin/env python3
"""Capture one aligned D435i RGB-D frame and build a self-contained
interactive WebGL point cloud. Read-only: no arm, servo, GPD, or PCL filter calls.

Display frame (viewer only): X forward, Y left, Z up, derived from the camera
optical frame by (x,y,z) -> (z,-x,-y). Raw optical coordinates are preserved in
the NPZ/CSV files.
"""
import argparse
import base64
import hashlib
import json
import time
from datetime import datetime
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image


HTML = r'''<!doctype html>
<html lang="zh">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>D435i 原始点云 · 3D</title>
<style>
  :root{color-scheme:dark;--ink:#e8eef7;--muted:#93a4b8;--panel:rgba(13,22,34,.86);--line:rgba(140,170,205,.24);--accent:#65d6ff;--warn:#ffd166}
  *{box-sizing:border-box}
  html,body{margin:0;height:100%;overflow:hidden;background:#08111c;color:var(--ink);font:13px/1.45 ui-sans-serif,system-ui,-apple-system,"Segoe UI","Noto Sans SC",sans-serif}
  #stage{position:fixed;inset:0}
  canvas{display:block;width:100%;height:100%;cursor:grab;touch-action:none}
  canvas:active{cursor:grabbing}
  .vignette{position:fixed;inset:0;pointer-events:none;background:radial-gradient(ellipse at 50% 45%,transparent 45%,rgba(0,0,0,.38) 100%)}
  #panel{position:fixed;left:16px;top:16px;width:min(360px,calc(100vw - 32px));padding:14px 15px 13px;background:var(--panel);border:1px solid var(--line);border-radius:14px;backdrop-filter:blur(14px);box-shadow:0 12px 40px rgba(0,0,0,.35)}
  h1{margin:0 0 4px;font-size:16px;letter-spacing:.03em;font-weight:650}
  .sub{color:var(--muted);font-size:11.5px;word-break:break-all}
  .badges{display:flex;gap:6px;flex-wrap:wrap;margin:9px 0 10px}
  .badge{font-size:10.5px;line-height:1;padding:5px 7px;border:1px solid var(--line);border-radius:999px;color:#b8e9ff;background:rgba(41,126,165,.16)}
  .badge.warn{color:#ffe1a0;background:rgba(160,117,31,.16);border-color:rgba(255,209,102,.28)}
  .row{display:flex;gap:7px;align-items:center;flex-wrap:wrap;margin:8px 0}
  button{appearance:none;border:1px solid var(--line);background:rgba(34,52,72,.65);color:var(--ink);padding:6px 9px;border-radius:8px;font:inherit;font-size:11.5px;cursor:pointer}
  button:hover{border-color:rgba(101,214,255,.6);background:rgba(43,82,110,.7)}
  button.primary{background:rgba(22,139,184,.28);border-color:rgba(101,214,255,.42)}
  label.check{display:flex;gap:6px;align-items:center;color:var(--muted);font-size:11.5px;cursor:pointer}
  input[type=range]{width:100%;accent-color:#65d6ff}
  .ctl{display:grid;grid-template-columns:80px 1fr 54px;gap:7px;align-items:center;margin:7px 0;color:var(--muted);font-size:11.5px}
  .ctl output{text-align:right;color:var(--ink);font-variant-numeric:tabular-nums}
  .rule{height:1px;background:var(--line);margin:10px 0}
  #stats{font-size:11.5px;color:var(--muted);display:flex;justify-content:space-between;gap:10px}
  #stats b{color:var(--ink);font-weight:600;font-variant-numeric:tabular-nums}
  #hint{position:fixed;left:16px;bottom:14px;color:#a9bacd;background:rgba(8,17,28,.72);border:1px solid var(--line);border-radius:9px;padding:7px 10px;font-size:11.5px;backdrop-filter:blur(8px)}
  #legend{position:fixed;right:16px;bottom:14px;display:flex;gap:12px;background:rgba(8,17,28,.72);border:1px solid var(--line);border-radius:9px;padding:7px 10px;font-size:11.5px;color:#b9c8d9;backdrop-filter:blur(8px)}
  .dot{display:inline-block;width:7px;height:7px;border-radius:50%;margin-right:4px;vertical-align:1px}
  #error{position:fixed;inset:0;display:none;place-content:center;text-align:center;padding:30px;background:#08111c;color:#ffb3b3;white-space:pre-wrap;font-size:14px}
  a{color:#8bd2ff}
  @media (max-width:720px){#panel{left:10px;top:10px;width:calc(100vw - 20px);max-height:58vh;overflow:auto}.ctl{grid-template-columns:68px 1fr 48px}#hint{display:none}#legend{left:10px;right:auto;bottom:10px}}
</style>
</head>
<body>
<div id="stage"><canvas id="gl"></canvas></div>
<div class="vignette"></div>
<section id="panel">
  <h1>D435i 原始点云 · 3D</h1>
  <div class="sub">__SUBTITLE__</div>
  <div class="badges">
    <span class="badge">RAW · 无 PCL/GPD 滤波</span>
    <span class="badge">RGB 点色</span>
    <span class="badge warn">默认视图裁剪 ≤ __DEFAULT_DEPTH__ m，数据文件保留全部点</span>
  </div>
  <div class="row">
    <button id="v-iso" class="primary">3D</button>
    <button id="v-top">俯视 XY</button>
    <button id="v-front">前视 XZ</button>
    <button id="v-side">侧视 YZ</button>
    <button id="v-fit">拟合当前点</button>
    <button id="v-reset">复位</button>
  </div>
  <div class="ctl"><span>显示深度</span><input id="depth" type="range" min="0.15" max="5" step="0.05" value="__DEFAULT_DEPTH__"><output id="depthOut"></output></div>
  <label class="check"><input id="all" type="checkbox"> 显示全部（含远距背景/无效点）</label>
  <div class="ctl"><span>点大小</span><input id="size" type="range" min="1" max="7" step="0.25" value="2.25"><output id="sizeOut"></output></div>
  <label class="check"><input id="grid" type="checkbox"> 显示相机 XY 参考网格（z=0）</label>
  <div class="rule"></div>
  <div id="stats"><span>显示 <b id="shown">—</b> / <b id="total">—</b> 点</span><span><b id="fps">—</b> fps</span></div>
  <div class="sub" style="margin-top:7px">显示系：相机光学系旋转为 X 前 / Y 左 / Z 上，不是世界或机器人坐标。原始光学坐标见 NPZ/CSV。</div>
</section>
<div id="hint">拖动旋转 · 滚轮缩放 · Shift/右键拖动平移 · 双击复位</div>
<div id="legend"><span><i class="dot" style="background:#ff6b6b"></i>X 前</span><span><i class="dot" style="background:#71e88c"></i>Y 左</span><span><i class="dot" style="background:#72b7ff"></i>Z 上</span><span>单位 m</span></div>
<div id="error"></div>

<script>
(() => {
'use strict';
const POS_B64 = "__POS_B64__";
const COL_B64 = "__COL_B64__";
const META = __META__;
const DEFAULT_DEPTH = Number("__DEFAULT_DEPTH__");
const $ = id => document.getElementById(id);
const canvas = $('gl');

function bytesFromB64(s) {
  const bin = atob(s);
  const out = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i);
  return out;
}
const posBytes = bytesFromB64(POS_B64);
const colBytes = bytesFromB64(COL_B64);
const positions = new Float32Array(posBytes.buffer, posBytes.byteOffset, posBytes.byteLength / 4);
const colors = new Uint8Array(colBytes.buffer, colBytes.byteOffset, colBytes.byteLength);
const N = positions.length / 3;
const depths = new Float32Array(N);
for (let i = 0; i < N; i++) depths[i] = positions[i * 3]; // X display = camera Z
$('total').textContent = N.toLocaleString();

const gl = canvas.getContext('webgl', {antialias: true, alpha: false, powerPreference: 'high-performance'});
if (!gl) {
  $('error').style.display = 'grid';
  $('error').textContent = '浏览器不支持 WebGL。\n请用 Chrome / Edge / Firefox 打开。';
  return;
}

const VS = `
attribute vec3 aPos;
attribute vec3 aColor;
uniform mat4 uMVP;
uniform float uPointSize;
uniform float uDpr;
varying vec3 vColor;
void main() {
  gl_Position = uMVP * vec4(aPos, 1.0);
  gl_PointSize = uPointSize * uDpr;
  vColor = aColor;
}`;
const FS = `
precision mediump float;
varying vec3 vColor;
void main() {
  vec2 d = gl_PointCoord - vec2(0.5);
  if (dot(d, d) > 0.25) discard;
  gl_FragColor = vec4(vColor, 1.0);
}`;
function shader(type, source) {
  const s = gl.createShader(type);
  gl.shaderSource(s, source);
  gl.compileShader(s);
  if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s));
  return s;
}
const prog = gl.createProgram();
gl.attachShader(prog, shader(gl.VERTEX_SHADER, VS));
gl.attachShader(prog, shader(gl.FRAGMENT_SHADER, FS));
gl.linkProgram(prog);
if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(prog));
gl.useProgram(prog);

const aPos = gl.getAttribLocation(prog, 'aPos');
const aColor = gl.getAttribLocation(prog, 'aColor');
const uMVP = gl.getUniformLocation(prog, 'uMVP');
const uPointSize = gl.getUniformLocation(prog, 'uPointSize');
const uDpr = gl.getUniformLocation(prog, 'uDpr');

const posBuf = gl.createBuffer();
gl.bindBuffer(gl.ARRAY_BUFFER, posBuf);
gl.bufferData(gl.ARRAY_BUFFER, positions, gl.STATIC_DRAW);
const colBuf = gl.createBuffer();
gl.bindBuffer(gl.ARRAY_BUFFER, colBuf);
gl.bufferData(gl.ARRAY_BUFFER, colors, gl.STATIC_DRAW);

// --- minimal mat4 (column-major, same convention as WebGL) ---
function perspective(fovy, aspect, near, far) {
  const f = 1 / Math.tan(fovy / 2), nf = 1 / (near - far);
  return new Float32Array([
    f / aspect, 0, 0, 0,
    0, f, 0, 0,
    0, 0, (far + near) * nf, -1,
    0, 0, 2 * far * near * nf, 0
  ]);
}
function normalize(v) { const l = Math.hypot(v[0], v[1], v[2]) || 1; return [v[0] / l, v[1] / l, v[2] / l]; }
function cross(a, b) { return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]; }
function dot(a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
function sub(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }
function lookAt(eye, target, up) {
  const z = normalize(sub(eye, target));
  const x = normalize(cross(up, z));
  const y = cross(z, x);
  return new Float32Array([
    x[0], y[0], z[0], 0,
    x[1], y[1], z[1], 0,
    x[2], y[2], z[2], 0,
    -dot(x, eye), -dot(y, eye), -dot(z, eye), 1
  ]);
}
function mul(a, b) {
  const o = new Float32Array(16);
  for (let c = 0; c < 4; c++) for (let r = 0; r < 4; r++) {
    let s = 0;
    for (let k = 0; k < 4; k++) s += a[k * 4 + r] * b[c * 4 + k];
    o[c * 4 + r] = s;
  }
  return o;
}

const state = {
  yaw: -0.95, pitch: 0.42, dist: 1.2,
  target: [0.45, 0, -0.15],
  defaultTarget: [0.45, 0, -0.15], defaultDist: 1.2,
  pointSize: 2.25, showAll: false, depth: DEFAULT_DEPTH, grid: false,
  dragging: null, moved: false
};
const FOV = 50 * Math.PI / 180;

function eye() {
  const cp = Math.cos(state.pitch), sp = Math.sin(state.pitch);
  return [
    state.target[0] + state.dist * cp * Math.cos(state.yaw),
    state.target[1] + state.dist * cp * Math.sin(state.yaw),
    state.target[2] + state.dist * sp
  ];
}
function visibleCount() {
  if (state.showAll) return N;
  const lim = state.depth;
  let lo = 0, hi = N;
  while (lo < hi) {
    const mid = (lo + hi) >> 1;
    if (depths[mid] <= lim) lo = mid + 1; else hi = mid;
  }
  return lo;
}
function updateStats() {
  const c = visibleCount();
  $('shown').textContent = c.toLocaleString();
  $('depthOut').textContent = state.showAll ? '全部' : ('≤ ' + state.depth.toFixed(2) + ' m');
  $('sizeOut').textContent = state.pointSize.toFixed(2);
}
function fitCurrent() {
  const n = visibleCount();
  if (!n) return;
  const stride = Math.max(1, Math.floor(n / 12000));
  const xs = [], ys = [], zs = [];
  for (let i = 0; i < n; i += stride) {
    xs.push(positions[i * 3]);
    ys.push(positions[i * 3 + 1]);
    zs.push(positions[i * 3 + 2]);
  }
  const q = (arr, p) => { arr.sort((a, b) => a - b); return arr[Math.min(arr.length - 1, Math.max(0, Math.floor((arr.length - 1) * p)))]; };
  const x0 = q(xs, 0.01), x1 = q(xs, 0.99);
  const y0 = q(ys, 0.01), y1 = q(ys, 0.99);
  const z0 = q(zs, 0.01), z1 = q(zs, 0.99);
  const center = [(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2];
  const radius = Math.max(0.08, 0.5 * Math.hypot(x1 - x0, y1 - y0, z1 - z0));
  state.target = center;
  state.dist = radius / Math.sin(FOV / 2) * 0.85;
  state.internalScale = radius;
}
function applyDefaults() {
  fitCurrent();
  state.defaultTarget = state.target.slice();
  state.defaultDist = state.dist;
  state.yaw = -0.95;
  state.pitch = 0.42;
}

// axes + grid: separate line buffer rebuilt when fit/scale changes
let lineBuf = gl.createBuffer(), lineCount = 0, lineVertCount = 0;
function rebuildGuides() {
  const n = visibleCount();
  if (!n) { lineCount = 0; return; }
  let maxAbs = 0;
  const stride = Math.max(1, Math.floor(n / 4000));
  for (let i = 0; i < n; i += stride) {
    maxAbs = Math.max(maxAbs, Math.abs(positions[i * 3]), Math.abs(positions[i * 3 + 1]), Math.abs(positions[i * 3 + 2]));
  }
  const s = Math.min(10, Math.max(0.25, maxAbs * 0.16));
  const data = [];
  const push = (a, b, c) => data.push(...a, ...c, ...b, ...c);
  const RED = [1, .42, .42], GREEN = [.44, .91, .55], BLUE = [.45, .72, 1];
  push([0, 0, 0], [s, 0, 0], RED);
  push([0, 0, 0], [0, s, 0], GREEN);
  push([0, 0, 0], [0, 0, s], BLUE);
  // faint 3-axis cross at each axis tip
  push([s, 0, 0], [s * 1.06, 0, 0], RED);
  push([0, s, 0], [0, s * 1.06, 0], GREEN);
  push([0, 0, s], [0, 0, s * 1.06], BLUE);
  if (state.grid) {
    const g = Math.max(0.5, s * 1.15);
    const step = g / 10;
    for (let k = -10; k <= 10; k++) {
      const v = k * step;
      const col = k === 0 ? [.32, .42, .53] : [.16, .24, .33];
      push([v, -g, 0], [v, g, 0], col);
      push([-g, v, 0], [g, v, 0], col);
    }
  }
  const arr = new Float32Array(data);
  gl.bindBuffer(gl.ARRAY_BUFFER, lineBuf);
  gl.bufferData(gl.ARRAY_BUFFER, arr, gl.DYNAMIC_DRAW);
  lineVertCount = arr.length / 6;
}

function resize() {
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const w = Math.floor(canvas.clientWidth * dpr), h = Math.floor(canvas.clientHeight * dpr);
  if (canvas.width !== w || canvas.height !== h) {
    canvas.width = w; canvas.height = h;
    gl.viewport(0, 0, w, h);
  }
  state.dpr = dpr;
}

let last = performance.now(), fpsAccum = 0, fpsFrames = 0;
function draw(now) {
  resize();
  const count = visibleCount();
  const ext = state.internalScale || 1;
  const near = Math.max(0.005, state.dist * 0.0005);
  const far = Math.max(200, state.dist * 30 + ext * 100);
  const p = perspective(FOV, canvas.width / Math.max(1, canvas.height), near, far);
  const v = lookAt(eye(), state.target, [0, 0, 1]);
  const mvp = mul(p, v);

  gl.viewport(0, 0, canvas.width, canvas.height);
  gl.clearColor(0.025, 0.055, 0.095, 1);
  gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
  gl.enable(gl.DEPTH_TEST);
  gl.depthFunc(gl.LEQUAL);
  gl.useProgram(prog);
  gl.uniformMatrix4fv(uMVP, false, mvp);
  gl.uniform1f(uPointSize, state.pointSize);
  gl.uniform1f(uDpr, state.dpr);

  gl.bindBuffer(gl.ARRAY_BUFFER, posBuf);
  gl.enableVertexAttribArray(aPos);
  gl.vertexAttribPointer(aPos, 3, gl.FLOAT, false, 0, 0);
  gl.bindBuffer(gl.ARRAY_BUFFER, colBuf);
  gl.enableVertexAttribArray(aColor);
  gl.vertexAttribPointer(aColor, 3, gl.UNSIGNED_BYTE, true, 0, 0);
  gl.drawArrays(gl.POINTS, 0, count);

  if (lineVertCount) {
    gl.bindBuffer(gl.ARRAY_BUFFER, lineBuf);
    gl.enableVertexAttribArray(aPos);
    gl.vertexAttribPointer(aPos, 3, gl.FLOAT, false, 24, 0);
    gl.enableVertexAttribArray(aColor);
    gl.vertexAttribPointer(aColor, 3, gl.FLOAT, false, 24, 12);
    gl.drawArrays(gl.LINES, 0, lineVertCount);
  }

  const t = now || performance.now();
  fpsAccum += t - last; last = t; fpsFrames++;
  if (fpsAccum > 450) {
    $('fps').textContent = (fpsFrames * 1000 / fpsAccum).toFixed(0);
    fpsAccum = 0; fpsFrames = 0;
  }
  requestAnimationFrame(draw);
}

function applyView() {
  state.yaw = -0.95; state.pitch = 0.42; drawOnce();
}
function drawOnce() { /* animation loop is continuous; state changes picked up next frame */ }

canvas.addEventListener('pointerdown', e => {
  canvas.setPointerCapture(e.pointerId);
  state.dragging = {x: e.clientX, y: e.clientY, pan: e.shiftKey || e.button === 2 || e.button === 1};
  state.moved = false;
});
canvas.addEventListener('pointermove', e => {
  if (!state.dragging) return;
  const dx = e.clientX - state.dragging.x, dy = e.clientY - state.dragging.y;
  state.dragging.x = e.clientX; state.dragging.y = e.clientY;
  if (Math.abs(dx) + Math.abs(dy) > 1) state.moved = true;
  if (state.dragging.pan) {
    const e0 = eye();
    const f = normalize(sub(state.target, e0));
    const r = normalize(cross(f, [0, 0, 1]));
    const u = cross(r, f);
    const k = state.dist * 0.0016;
    state.target = [
      state.target[0] - r[0] * dx * k + u[0] * dy * k,
      state.target[1] - r[1] * dx * k + u[1] * dy * k,
      state.target[2] - r[2] * dx * k + u[2] * dy * k
    ];
  } else {
    state.yaw -= dx * 0.006;
    state.pitch = Math.max(-1.55, Math.min(1.56, state.pitch + dy * 0.006));
  }
});
function endDrag() { state.dragging = null; }
canvas.addEventListener('pointerup', endDrag);
canvas.addEventListener('pointercancel', endDrag);
canvas.addEventListener('contextmenu', e => e.preventDefault());
canvas.addEventListener('dblclick', () => {
  state.target = state.defaultTarget.slice();
  state.dist = state.defaultDist;
  state.yaw = -0.95; state.pitch = 0.42;
});
canvas.addEventListener('wheel', e => {
  e.preventDefault();
  state.dist *= Math.exp(e.deltaY * 0.0012);
  state.dist = Math.max(0.02, Math.min(1000, state.dist));
}, {passive: false});

$('depth').addEventListener('input', e => {
  state.depth = Number(e.target.value);
  state.showAll = false;
  $('all').checked = false;
  updateStats();
  rebuildGuides();
});
$('all').addEventListener('change', e => {
  state.showAll = e.target.checked;
  updateStats();
  rebuildGuides();
});
$('size').addEventListener('input', e => {
  state.pointSize = Number(e.target.value);
  updateStats();
});
$('grid').addEventListener('change', e => {
  state.grid = e.target.checked;
  rebuildGuides();
});
$('v-iso').addEventListener('click', () => { state.yaw = -0.95; state.pitch = 0.42; });
$('v-top').addEventListener('click', () => { state.yaw = -Math.PI / 2; state.pitch = 1.555; });
$('v-front').addEventListener('click', () => { state.yaw = -Math.PI / 2; state.pitch = 0.0; });
$('v-side').addEventListener('click', () => { state.yaw = 0.0; state.pitch = 0.0; });
$('v-fit').addEventListener('click', fitCurrent);
$('v-reset').addEventListener('click', () => {
  state.target = state.defaultTarget.slice();
  state.dist = state.defaultDist;
  state.yaw = -0.95; state.pitch = 0.42;
  $('depth').value = String(DEFAULT_DEPTH);
  $('all').checked = false;
  state.showAll = false; state.depth = DEFAULT_DEPTH;
  $('size').value = '2.25'; state.pointSize = 2.25;
  $('grid').checked = false; state.grid = false;
  updateStats(); rebuildGuides();
});

// initial fit
updateStats();
applyDefaults();
rebuildGuides();
requestAnimationFrame(draw);

window.addEventListener('resize', () => { resize(); });
})();
</script>
</body>
</html>'''


def b64(data: bytes) -> str:
    return base64.b64encode(data).decode('ascii')


def stamp_ns(msg) -> int:
    return int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)


def image_rgb(msg: Image) -> np.ndarray:
    if msg.encoding not in ('rgb8', 'bgr8'):
        raise ValueError(f'unsupported color encoding: {msg.encoding}')
    image = np.ndarray((msg.height, msg.width, 3), np.uint8,
                       buffer=msg.data, strides=(msg.step, 3, 1)).copy()
    return image[:, :, ::-1] if msg.encoding == 'bgr8' else image


def image_depth(msg: Image) -> np.ndarray:
    if msg.encoding in ('16UC1', 'mono16'):
        raw = np.ndarray((msg.height, msg.width), np.uint16,
                         buffer=msg.data, strides=(msg.step, 2)).copy()
        return raw, raw.astype(np.float32) * 0.001, 0.001
    if msg.encoding == '32FC1':
        raw = np.ndarray((msg.height, msg.width), np.float32,
                         buffer=msg.data, strides=(msg.step, 4)).copy()
        return raw, raw, 1.0
    raise ValueError(f'unsupported depth encoding: {msg.encoding}')


def capture_rgbd(depth_topic: str, color_topic: str, info_topic: str, timeout: float):
    rclpy.init()
    node = Node('capture_d435i_raw_cloud')
    depth_frames, color_frames, info_box = {}, {}, {}

    def dcb(msg: Image) -> None:
        depth_frames[stamp_ns(msg)] = msg
        while len(depth_frames) > 8:
            del depth_frames[min(depth_frames)]

    def ccb(msg: Image) -> None:
        color_frames[stamp_ns(msg)] = msg
        while len(color_frames) > 8:
            del color_frames[min(color_frames)]

    def icb(msg: CameraInfo) -> None:
        info_box['msg'] = msg

    node.create_subscription(Image, depth_topic, dcb, qos_profile_sensor_data)
    node.create_subscription(Image, color_topic, ccb, qos_profile_sensor_data)
    node.create_subscription(CameraInfo, info_topic, icb, qos_profile_sensor_data)
    deadline = time.monotonic() + timeout
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        if depth_frames and color_frames and 'msg' in info_box:
            break
    node.destroy_node()
    rclpy.shutdown()
    if not depth_frames or not color_frames or 'msg' not in info_box:
        raise RuntimeError('missing depth, color, or camera_info frame within timeout')
    common = set(depth_frames).intersection(color_frames)
    if common:
        stamp = max(common)
        depth_msg, color_msg = depth_frames[stamp], color_frames[stamp]
    else:
        depth_msg = max(depth_frames.values(), key=stamp_ns)
        color_msg = min(color_frames.values(),
                        key=lambda m: abs(stamp_ns(m) - stamp_ns(depth_msg)))
    return depth_msg, color_msg, info_box['msg']


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--depth-topic', default='/camera/camera/aligned_depth_to_color/image_raw')
    parser.add_argument('--color-topic', default='/camera/camera/color/image_raw')
    parser.add_argument('--info-topic', default='/camera/camera/aligned_depth_to_color/camera_info')
    parser.add_argument('--output-dir', type=Path, default=Path('/ws/docs/真机/tmp/data'))
    parser.add_argument('--timeout', type=float, default=20.0)
    parser.add_argument('--default-depth', type=float, default=1.2)
    args = parser.parse_args()

    depth_msg, color_msg, info_msg = capture_rgbd(
        args.depth_topic, args.color_topic, args.info_topic, args.timeout)
    depth_raw, depth_m, depth_scale = image_depth(depth_msg)
    color_img = image_rgb(color_msg)
    if depth_m.shape != color_img.shape[:2]:
        raise ValueError(f'depth/color size mismatch: {depth_m.shape} vs {color_img.shape}')
    K = list(info_msg.k)
    fx, fy, cx, cy = K[0], K[4], K[2], K[5]
    if not all(np.isfinite([fx, fy, cx, cy])) or fx <= 0 or fy <= 0:
        raise ValueError('invalid camera intrinsics')

    valid = np.isfinite(depth_m) & (depth_m > 0)
    vv, uu = np.indices(depth_m.shape)
    z = depth_m[valid]
    x = (uu[valid] - cx) * z / fx
    y = (vv[valid] - cy) * z / fy
    xyz = np.column_stack((x, y, z)).astype(np.float32)
    colors = color_img[valid].astype(np.uint8)
    if len(xyz) == 0:
        raise RuntimeError('no valid depth pixels')

    depth_stamp = stamp_ns(depth_msg)
    color_stamp = stamp_ns(color_msg)
    captured = datetime.now().astimezone()
    run_id = captured.strftime('d435i_raw_cloud_%Y%m%d_%H%M%S')
    outdir = args.output_dir
    outdir.mkdir(parents=True, exist_ok=True)
    data_dir = outdir / run_id
    data_dir.mkdir(parents=True, exist_ok=True)

    # Display-only right-handed frame: camera optical (X right, Y down, Z fwd)
    # -> (X fwd, Y left, Z up). Sort by depth so a display cutoff is a prefix.
    display = np.column_stack((xyz[:, 2], -xyz[:, 0], -xyz[:, 1])).astype(np.float32)
    order = np.argsort(display[:, 0], kind='stable')
    display = np.ascontiguousarray(display[order])
    colors = np.ascontiguousarray(colors[order])
    raw_sorted = np.ascontiguousarray(xyz[order])

    np.savez_compressed(
        data_dir / 'd435i_raw_cloud.npz',
        points_optical_m=raw_sorted,
        points_display_m=display,
        colors_rgb=colors,
        aligned_depth=depth_raw,
        color_image=color_img,
        camera_info_k=np.asarray(K, dtype=np.float64),
        source_depth_stamp_ns=np.int64(depth_stamp),
        source_color_stamp_ns=np.int64(color_stamp),
    )
    header = 'x_right_m,y_down_m,z_forward_m,R,G,B'
    np.savetxt(
        data_dir / 'd435i_raw_cloud.csv',
        np.column_stack((raw_sorted, colors)),
        delimiter=',', header=header, comments='',
        fmt=['%.6f', '%.6f', '%.6f', '%d', '%d', '%d'],
    )

    depth = raw_sorted[:, 2]
    meta = {
        'schema': 'd435i-raw-rgbd-pointcloud-viewer-v2',
        'source_depth_topic': args.depth_topic,
        'source_color_topic': args.color_topic,
        'source_camera_info_topic': args.info_topic,
        'source_depth_frame_id': depth_msg.header.frame_id,
        'source_color_frame_id': color_msg.header.frame_id,
        'source_depth_stamp_ns': depth_stamp,
        'source_color_stamp_ns': color_stamp,
        'stamp_delta_ms': (color_stamp - depth_stamp) / 1e6,
        'captured_at': captured.isoformat(timespec='seconds'),
        'image': {
            'width': int(depth_msg.width), 'height': int(depth_msg.height),
            'depth_encoding': depth_msg.encoding, 'color_encoding': color_msg.encoding,
            'depth_scale_m_per_unit': depth_scale,
        },
        'camera_info': {
            'width': int(info_msg.width), 'height': int(info_msg.height),
            'k': K, 'd': list(info_msg.d), 'distortion_model': info_msg.distortion_model,
        },
        'point_count': int(len(xyz)),
        'valid_depth_pixel_count': int(valid.sum()),
        'invalid_or_zero_depth_pixel_count': int((~valid).sum()),
        'depth_m': {
            'min': float(depth.min()),
            'p01': float(np.percentile(depth, 1)),
            'p50': float(np.percentile(depth, 50)),
            'p99': float(np.percentile(depth, 99)),
            'max': float(depth.max()),
        },
        'raw_optical_frame': '+X right, +Y down, +Z forward',
        'display_frame': '+X forward, +Y left, +Z up',
        'display_transform': 'display=(z,-x,-y)',
        'cloud_construction': 'one point per valid aligned-depth pixel; x=(u-cx)z/fx, y=(v-cy)z/fy, RGB sampled at same pixel',
        'filters_applied': 'none; only invalid/zero depth pixels omitted; PCL/GPD/Open3D filters not applied',
        'driver_context': {
            'align_depth_enable': True,
            'pointcloud_enable': True,
            'depth_profile': '848x480x30',
            'color_profile': '848x480x30',
            'spatial': False, 'temporal': False, 'hole_filling': False, 'decimation': False,
        },
        'viewer_display_cutoff_m': args.default_depth,
        'viewer_data_is_full_cloud': True,
        'robot_commands_sent': False,
        'servo_or_gpd_called': False,
        'coordinate_transform_refitted': False,
        'hole_filling': False,
        'files': {},
    }

    positions_b64 = b64(display.astype('<f4').tobytes(order='C'))
    colors_b64 = b64(colors.astype(np.uint8).tobytes(order='C'))
    subtitle = (
        f"{meta['captured_at']} · {meta['source_depth_frame_id']} · "
        f"{len(xyz):,} 点 · 深度 {depth.min():.2f}–{depth.max():.2f} m"
    )
    html = (HTML
            .replace('__SUBTITLE__', subtitle)
            .replace('__DEFAULT_DEPTH__', f'{args.default_depth:.2f}')
            .replace('__POS_B64__', positions_b64)
            .replace('__COL_B64__', colors_b64)
            .replace('__META__', json.dumps(meta, ensure_ascii=False, separators=(',', ':'))))
    html_path = outdir / f'{run_id}.html'
    html_path.write_text(html, encoding='utf-8')
    (data_dir / 'pointcloud_3d.html').write_text(html, encoding='utf-8')

    meta['files'] = {
        'html': str(html_path),
        'html_copy': str(data_dir / 'pointcloud_3d.html'),
        'npz': str(data_dir / 'd435i_raw_cloud.npz'),
        'csv': str(data_dir / 'd435i_raw_cloud.csv'),
        'metadata': str(data_dir / 'metadata.json'),
    }
    meta['sha256'] = {
        'html': hashlib.sha256(html_path.read_bytes()).hexdigest(),
        'npz': hashlib.sha256((data_dir / 'd435i_raw_cloud.npz').read_bytes()).hexdigest(),
        'csv': hashlib.sha256((data_dir / 'd435i_raw_cloud.csv').read_bytes()).hexdigest(),
    }
    (data_dir / 'metadata.json').write_text(json.dumps(meta, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    print(json.dumps({'html': str(html_path), 'data_dir': str(data_dir), 'points': len(xyz),
                      'depth_m': meta['depth_m']}, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
