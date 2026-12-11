#!/usr/bin/env bash
# 03_fetch_pi05.sh — P1 下 pi05 权重（GCS 公开桶 HTTPS，直连优先/代理兜底，断点续传+md5校验）
# 用法: bash src/command/03_fetch_pi05.sh [model ...]   # 默认 pi05_droid pi05_base
# 落盘: /home/dir/models/<model>/{params,assets}   （宿主机 /home/lenovo/work/models）
set -euo pipefail
cd "$(dirname "$0")/../.."
mkdir -p log
exec 9>log/.03_fetch.lock
flock -n 9 || { echo "another 03 instance running, exit"; exit 1; }
LOG="log/03_fetch_pi05_$(date +%Y%m%d_%H%M%S).log"
exec > >(tee "$LOG") 2>&1

MODELS=("${@:-pi05_droid pi05_base}")
[ $# -eq 0 ] && MODELS=(pi05_droid pi05_base)
DEST_ROOT=/home/dir/models
BUCKET=openpi-assets
PROXY="http://127.0.0.1:7890"

fetch() { # fetch <url> <dest>  — direct first, proxy fallback, resume, 5 retries
  local url=$1 dest=$2 i
  for i in 1 2 3 4 5; do
    if curl -sfL --noproxy '*' -m 1800 -C - -o "$dest" "$url"; then return 0; fi
    echo "direct try $i failed, proxy fallback: $url" >&2
    if curl -sfL -x "$PROXY" -m 1800 -C - -o "$dest" "$url"; then return 0; fi
    echo "retry $i/5 failed, sleep 10s" >&2; sleep 10
  done
  return 1
}

for M in "${MODELS[@]}"; do
  echo "==== $M ===="
  DEST="$DEST_ROOT/$M"
  mkdir -p "$DEST"
  MANIFEST="$DEST/gcs_manifest.json"
  # 1) list all objects (paginated)
  python3 - "$M" "$MANIFEST" <<'PY'
import json, sys, urllib.request, os
model, out = sys.argv[1], sys.argv[2]
prefix = f"checkpoints/{model}/"
items, token = [], None
proxies = {"https": "http://127.0.0.1:7890"}
while True:
    url = f"https://storage.googleapis.com/storage/v1/b/openpi-assets/o?prefix={prefix}&maxResults=1000"
    if token: url += f"&pageToken={token}"
    req = urllib.request.Request(url)
    data = None
    for opener in (urllib.request.build_opener(urllib.request.ProxyHandler({})),
                   urllib.request.build_opener(urllib.request.ProxyHandler(proxies))):
        try:
            data = json.load(opener.open(req, timeout=60)); break
        except Exception as e:
            print("list attempt failed:", e, file=sys.stderr)
    if data is None: sys.exit("FATAL: cannot list bucket")
    items += data.get("items", [])
    token = data.get("nextPageToken")
    if not token: break
json.dump(items, open(out, "w"), indent=1)
print(f"listed {len(items)} objects, total {sum(int(i.get('size',0)) for i in items)/2**30:.2f} GiB")
PY
  # 2) download + verify each object
  python3 - "$M" "$MANIFEST" "$DEST" <<'PY'
import base64, hashlib, json, os, subprocess, sys
model, manifest, dest = sys.argv[1], sys.argv[2], sys.argv[3]
items = json.load(open(manifest))
def md5_b64(path):
    h = hashlib.md5()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(2**24), b""): h.update(chunk)
    return base64.b64encode(h.digest()).decode()
ok = skip = 0
for it in items:
    name, size = it["name"], int(it.get("size", 0))
    rel = name[len(f"checkpoints/{model}/"):]
    path = os.path.join(dest, rel)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    if os.path.exists(path) and os.path.getsize(path) == size:
        if not it.get("md5Hash") or md5_b64(path) == it["md5Hash"]:
            skip += 1; continue
        print("md5 mismatch, re-download:", rel)
    url = f"https://storage.googleapis.com/openpi-assets/{name}"
    r = subprocess.run(["bash", "-c", f'''
      for i in 1 2 3 4 5; do
        curl -sfL --noproxy '*' -m 3600 -C - -o "{path}" "{url}" && exit 0
        curl -sfL -x http://127.0.0.1:7890 -m 3600 -C - -o "{path}" "{url}" && exit 0
        sleep 10
      done; exit 1'''])
    if r.returncode != 0: sys.exit(f"FATAL download: {rel}")
    if os.path.getsize(path) != size: sys.exit(f"FATAL size: {rel}")
    if it.get("md5Hash") and md5_b64(path) != it["md5Hash"]: sys.exit(f"FATAL md5: {rel}")
    ok += 1
    print(f"ok {rel} ({size/2**20:.1f} MiB)")
print(f"== {model}: downloaded {ok}, skipped {skip}, total {len(items)} ==")
PY
done
echo "== ALL DONE =="
du -sh "$DEST_ROOT"/pi05_* 2>/dev/null || true
