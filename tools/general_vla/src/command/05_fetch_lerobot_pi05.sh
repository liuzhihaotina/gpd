#!/usr/bin/env bash
# 05_fetch_lerobot_pi05.sh — 并行下载 lerobot/pi05_droid（fp32 safetensors，HF CDN 走代理，8 线程分段+续传+sha256）
# 来源: https://huggingface.co/lerobot/pi05_droid  (LeRobot 官方 openpi pi05_droid 移植, chunk15/gemma2b+300m)
set -euo pipefail
cd "$(dirname "$0")/../.."
mkdir -p log
LOG="log/05_fetch_lerobot_pi05_$(date +%Y%m%d_%H%M%S).log"
exec > >(tee "$LOG") 2>&1

DEST=/home/dir/models/lerobot_pi05_droid
mkdir -p "$DEST"
export https_proxy=http://127.0.0.1:7890 http_proxy=http://127.0.0.1:7890

# 小文件
for f in config.json policy_preprocessor.json policy_postprocessor.json; do
  if [ ! -s "$DEST/$f" ]; then
    for i in 1 2 3 4 5; do
      curl -sfL -m 60 -o "$DEST/$f" "https://hf-mirror.com/lerobot/pi05_droid/raw/main/$f" && break
      echo "small file $f try $i failed, retry 5s" >&2; sleep 5
    done
    [ -s "$DEST/$f" ] || { echo "FATAL: $f"; exit 1; }
  fi
done

python3 - "$DEST" <<'PY'
import concurrent.futures as cf, hashlib, os, subprocess, sys, time
dest = sys.argv[1]
URL = "https://hf-mirror.com/lerobot/pi05_droid/resolve/main/model.safetensors"
URL_PROXY = "https://huggingface.co/lerobot/pi05_droid/resolve/main/model.safetensors"
SIZE = 16573760032
SHA256 = "684c8b2033dcfacee9c6a83f38810ecc77df2c81aeb171bb87319da01fafcfaa"
N = 8
out = os.path.join(dest, "model.safetensors")

if os.path.exists(out) and os.path.getsize(out) == SIZE:
    print("already complete, verify sha256...")
else:
    chunk = (SIZE + N - 1) // N
    ranges = [(i*chunk, min((i+1)*chunk, SIZE)-1) for i in range(N)]
    def worker(i):
        start, end = ranges[i]
        part = f"{out}.part{i}"
        want = end - start + 1
        for attempt in range(30):
            have = os.path.getsize(part) if os.path.exists(part) else 0
            if have >= want: return i, want
            r = subprocess.run(["curl", "-sfL", "--noproxy", "*",
                                "-m", "3600", "--speed-limit", "10240", "--speed-time", "60",
                                "-r", f"{start+have}-{end}", "-a", "-o", part, URL])
            if r.returncode != 0:
                r = subprocess.run(["curl", "-sfL", "-x", "http://127.0.0.1:7890",
                                    "-m", "3600", "--speed-limit", "10240", "--speed-time", "60",
                                    "-r", f"{start+have}-{end}", "-a", "-o", part, URL_PROXY])
            if r.returncode != 0:
                print(f"part{i} attempt{attempt} rc={r.returncode} have={have}/{want}, retry 10s", flush=True)
                time.sleep(10)
        raise RuntimeError(f"part{i} failed after 30 attempts")
    t0 = time.time()
    with cf.ThreadPoolExecutor(N) as ex:
        futs = {ex.submit(worker, i): i for i in range(N)}
        done = 0
        for f in cf.as_completed(futs):
            i, n = f.result(); done += 1
            print(f"part{i} done ({done}/{N})", flush=True)
    print(f"all parts done in {(time.time()-t0)/60:.1f} min, merging...", flush=True)
    with open(out, "wb") as o:
        for i in range(N):
            part = f"{out}.part{i}"
            with open(part, "rb") as p:
                while True:
                    b = p.read(2**24)
                    if not b: break
                    o.write(b)
            os.remove(part)
assert os.path.getsize(out) == SIZE, "size mismatch"
h = hashlib.sha256()
with open(out, "rb") as f:
    for b in iter(lambda: f.read(2**24), b""): h.update(b)
assert h.hexdigest() == SHA256, f"sha256 mismatch: {h.hexdigest()}"
print("sha256 OK:", SHA256)
PY
echo "== DONE =="
ls -la "$DEST"
