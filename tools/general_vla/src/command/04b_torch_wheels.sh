#!/usr/bin/env bash
# 04b_torch_wheels.sh — 逐 wheel 断点续传下载 torch 2.10.0+cu128 全套（uv 直下大 wheel 频繁 TLS 断流的替代方案）
# 下载目录 /home/dir/models/wheels；尺寸校验后本地安装
set -euo pipefail
cd "$(dirname "$0")/../.."
mkdir -p log
LOG="log/04b_torch_wheels_$(date +%Y%m%d_%H%M%S).log"
exec > >(tee "$LOG") 2>&1
source .venv/bin/activate
WHEELS=/home/dir/models/wheels
mkdir -p "$WHEELS"

python3 - "$WHEELS" <<'PY'
import json, os, re, subprocess, sys, urllib.request
wdir = sys.argv[1]
PKGS = {  # name==version (torch 2.10.0+cu128 依赖，uv pip compile 解析)
 "cuda-bindings":"12.9.4","cuda-pathfinder":"1.6.0",
 "nvidia-cublas-cu12":"12.8.4.1","nvidia-cuda-cupti-cu12":"12.8.90",
 "nvidia-cuda-nvrtc-cu12":"12.8.93","nvidia-cuda-runtime-cu12":"12.8.90",
 "nvidia-cudnn-cu12":"9.10.2.21","nvidia-cufft-cu12":"11.3.3.83",
 "nvidia-cufile-cu12":"1.13.1.3","nvidia-curand-cu12":"10.3.9.90",
 "nvidia-cusolver-cu12":"11.7.3.90","nvidia-cusparse-cu12":"12.5.8.93",
 "nvidia-cusparselt-cu12":"0.7.1","nvidia-nccl-cu12":"2.27.5",
 "nvidia-nvjitlink-cu12":"12.8.93","nvidia-nvshmem-cu12":"3.4.5",
 "nvidia-nvtx-cu12":"12.8.90","triton":"3.6.0",
}
def get_json(url):
    for op in (urllib.request.build_opener(urllib.request.ProxyHandler({})),
               urllib.request.build_opener(urllib.request.ProxyHandler({"https":"http://127.0.0.1:7890"}))):
        try: return json.load(op.open(url, timeout=60))
        except Exception as e: print("meta fail:", e, file=sys.stderr)
    raise RuntimeError("metadata fetch failed: "+url)

def pick_wheel(urls, name):
    cands = [u for u in urls if u["filename"].endswith(".whl")]
    for pat in (r"cp311-cp311-manylinux.*x86_64", r"py3-none-manylinux.*x86_64", r"py3-none-any"):
        m = [u for u in cands if re.search(pat, u["filename"])]
        if m: return m[0]
    raise RuntimeError("no wheel for "+name)

def download(url, path, size):
    for attempt in range(40):
        if os.path.exists(path) and os.path.getsize(path) == size: return
        for cmd in (["curl","-sfL","--noproxy","*","-m","3600","--speed-limit","10240","--speed-time","60","-C","-","-o",path,url],
                    ["curl","-sfL","-x","http://127.0.0.1:7890","-m","3600","--speed-limit","10240","--speed-time","60","-C","-","-o",path,url]):
            r = subprocess.run(cmd)
            if r.returncode == 0 and os.path.exists(path) and os.path.getsize(path) == size: return
            # -C - 续传时若服务器回 200 全量会报错 33/22，删掉重来
            if r.returncode in (33, 22, 23):
                if os.path.exists(path): os.remove(path)
        print(f"{os.path.basename(path)} attempt{attempt} size={os.path.getsize(path) if os.path.exists(path) else 0}/{size}", flush=True)
        import time; time.sleep(5)
    raise RuntimeError("download failed: "+url)

paths = []
for name, ver in PKGS.items():
    d = get_json(f"https://pypi.org/pypi/{name}/{ver}/json")
    u = pick_wheel(d["urls"], name)
    u["url"] = u["url"].replace("https://files.pythonhosted.org", "https://pypi.tuna.tsinghua.edu.cn")  # tuna 直连 1.5MB/s，pythonhosted 直连仅 9KB/s
    path = os.path.join(wdir, u["filename"])
    print(f"== {name} {ver} {u['size']/2**20:.0f}MiB", flush=True)
    download(u["url"], path, u["size"])
    paths.append(path)
# torch 本体走 pytorch.org
tname = "torch-2.10.0+cu128-cp311-cp311-manylinux_2_28_x86_64.whl"
turl = "https://mirrors.aliyun.com/pytorch-wheels/cu128/" + tname.replace("+","%2B")  # aliyun 镜像有 cu128 本地版
tpath = os.path.join(wdir, tname)
# 尺寸：HEAD 取 content-length
sz = None
for cmd in (["curl","-sI","--noproxy","*","-m","60",turl], ["curl","-sI","-x","http://127.0.0.1:7890","-m","60",turl]):
    out = subprocess.run(cmd, capture_output=True, text=True).stdout
    m = re.search(r"content-length:\s*(\d+)", out, re.I)
    if m: sz = int(m.group(1)); break
assert sz, "cannot get torch wheel size"
print(f"== torch 2.10.0+cu128 {sz/2**20:.0f}MiB", flush=True)
download(turl, tpath, sz)
paths.append(tpath)
open(os.path.join(wdir,"wheel_list.txt"),"w").write("\n".join(paths))
print("ALL WHEELS OK", len(paths))
PY

echo "== local install =="
uv pip install $(cat "$WHEELS/wheel_list.txt")
python - <<'PY'
import torch
assert torch.cuda.is_available()
x = torch.randn(256,256,device="cuda"); (x@x).sum().item(); torch.cuda.synchronize()
print("torch", torch.__version__, "cap", torch.cuda.get_device_capability(0), "smoke OK")
PY
echo "== DONE =="
