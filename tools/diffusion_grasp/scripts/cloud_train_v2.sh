#!/bin/bash
# Train v2 policies on the cloud GPU and fetch the results.
#
#   bash scripts/cloud_train_v2.sh v3              # eval run, then all-data run
#   bash scripts/cloud_train_v2.sh v3 eval         # eval only
#   bash scripts/cloud_train_v2.sh v3 all 60       # all-data only, 60 epochs
#
# Steps: rsync data/episodes (with frames) + scripts to ~/dg on the server, run
# train_v2.py there in the 'diffusion' env (torch + torchvision: ImageNet weights),
# copy models/<tag>_eval and models/<tag>_all back to models/<tag>_{eval,all}_<date>.
# The server login is the ssh line in docs/服务器登录.md (same as detect_client).
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/.." && pwd)
TAG=${1:?usage: cloud_train_v2.sh <tag> [eval|all|both] [all_epochs]}
WHAT=${2:-both}
ALL_EPOCHS=${3:-}
SSH_LINE=$(grep -m1 -E '^\s*ssh\s' "$ROOT/docs/服务器登录.md")
PORT=$(sed -nE 's/.*-p\s*([0-9]+).*/\1/p' <<< "$SSH_LINE")
HOST=$(awk '{print $NF}' <<< "$SSH_LINE")
SSH="ssh -p $PORT $HOST"
PY='~/miniconda3/envs/diffusion/bin/python'
DATE=$(date +%Y%m%d)

echo "server $HOST:$PORT  tag $TAG  run $WHAT"
$SSH 'nvidia-smi --query-gpu=name,memory.used,memory.total --format=csv,noheader'
rsync -a --delete -e "ssh -p $PORT" "$ROOT/data/episodes/" "$HOST:~/dg/data/episodes/"
rsync -a -e "ssh -p $PORT" "$HERE/train_v2.py" "$HERE/policy_v2.py" "$HERE/bc_model.py" "$HOST:~/dg/scripts/"
echo "uploaded $(find "$ROOT/data/episodes" -name '*.jpg' | wc -l) frames"

run() {   # name, extra args
    local name=$1; shift
    echo "=== $name: train_v2.py $*"
    $SSH "cd ~/dg && $PY -u scripts/train_v2.py --data data/episodes --out models/$name --device cuda $* 2>&1 | tee $name.log | grep -v '^{'"
    mkdir -p "$ROOT/models/${name}_$DATE"
    rsync -a -e "ssh -p $PORT" "$HOST:~/dg/models/$name/" "$ROOT/models/${name}_$DATE/"
    rsync -a -e "ssh -p $PORT" "$HOST:~/dg/$name.log" "$ROOT/models/${name}_$DATE/train.log"
    echo "fetched models/${name}_$DATE"
}

if [ "$WHAT" = eval ] || [ "$WHAT" = both ]; then
    run "${TAG}_eval"
fi
if [ "$WHAT" = all ] || [ "$WHAT" = both ]; then
    if [ -z "$ALL_EPOCHS" ]; then
        ALL_EPOCHS=$(python3 -c "import json; print(json.load(open('$ROOT/models/${TAG}_eval_$DATE/report.json'))['chosen_epoch'])")
        echo "all-data epochs = best eval epoch = $ALL_EPOCHS"
    fi
    run "${TAG}_all" --all --epochs "$ALL_EPOCHS"
fi
