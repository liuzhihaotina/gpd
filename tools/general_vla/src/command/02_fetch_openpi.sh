#!/usr/bin/env bash
# 02_fetch_openpi.sh — P1 拉官方 openpi 源码 tarball（pin commit + sha256，vendored 无 .git）
# 用法: bash src/command/02_fetch_openpi.sh [commit_sha]   # 不传则取 main 最新
set -euo pipefail
cd "$(dirname "$0")/../.."
mkdir -p log third_party
LOG="log/02_fetch_openpi_$(date +%Y%m%d_%H%M%S).log"
exec > >(tee "$LOG") 2>&1

PROXY="http://127.0.0.1:7890"
REPO="Physical-Intelligence/openpi"
export https_proxy="$PROXY" http_proxy="$PROXY"

retry() { # retry <n> <cmd...>
  local n=$1; shift
  local i=1
  until "$@"; do
    if [ "$i" -ge "$n" ]; then echo "FAIL after $n tries: $*" >&2; return 1; fi
    echo "retry $i/$n failed, sleep 5s: $*" >&2; sleep 5; i=$((i+1))
  done
}

SHA="${1:-}"
if [ -z "$SHA" ]; then
  echo "== resolve main commit =="
  SHA=$(retry 5 curl -sf -m 20 "https://api.github.com/repos/$REPO/commits/main" | python3 -c "import json,sys;print(json.load(sys.stdin)['sha'])")
fi
echo "pinned commit: $SHA"

TARBALL="third_party/openpi_${SHA}.tar.gz"
if [ ! -s "$TARBALL" ]; then
  echo "== download tarball =="
  retry 5 curl -sfL -m 300 -C - -o "$TARBALL" "https://codeload.github.com/$REPO/tar.gz/$SHA"
fi
SHA256=$(sha256sum "$TARBALL" | awk '{print $1}')
echo "tarball sha256: $SHA256"

echo "== extract (vendor, no .git) =="
rm -rf third_party/openpi
mkdir -p third_party/openpi
tar -xzf "$TARBALL" -C third_party/openpi --strip-components=1
[ -f third_party/openpi/scripts/serve_policy.py ] || { echo "FATAL: serve_policy.py missing"; exit 1; }

cat > third_party/openpi.UPSTREAM.json <<EOF
{
  "repo": "https://github.com/$REPO",
  "commit": "$SHA",
  "tarball_sha256": "$SHA256",
  "fetched_at": "$(date -Iseconds)",
  "note": "vendored source, no .git; single-repo workspace rule"
}
EOF
echo "== verify PyTorch support present =="
ls third_party/openpi/examples/convert_jax_model_to_pytorch.py
grep -c -i pytorch third_party/openpi/scripts/serve_policy.py || true
echo "== DONE =="
