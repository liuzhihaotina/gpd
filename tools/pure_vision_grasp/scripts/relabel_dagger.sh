#!/bin/bash
# 快速改一集的标签
#   bash scripts/relabel_dagger.sh 位置3 dagger_20261030_121942 false
#   bash scripts/relabel_dagger.sh 位置3 dagger_20261030_121942 true top_edge
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT="$HERE/.."
POS="${1:?位置N}"; NAME="${2:?目录名}"; SUCCESS="${3:?true|false}"; QUALITY="${4:-}"
SESSION=$(ls -dt "$ROOT/data/抓取红木块序列集合/${POS}"/采集_* | head -1)
DIR=$(ls -d "$SESSION/$NAME" "$SESSION"/*/"$NAME"* 2>/dev/null | head -1)
[ -d "${DIR:-}" ] || { echo "找不到 $NAME"; exit 2; }
python3 - "$DIR" "$SUCCESS" "$QUALITY" <<'PY'
import json, sys, time
from pathlib import Path
d = Path(sys.argv[1]); success = sys.argv[2].lower() == 'true'; quality = sys.argv[3] or None
p = d/'label.json'
lab = json.loads(p.read_text()) if p.exists() else {'kind': 'dagger_episode'}
lab['success'] = success
lab['label_source'] = 'user_report'
lab['relabelled_at'] = time.strftime('%Y-%m-%d %H:%M:%S')
if quality:
    lab['grasp_quality'] = quality
elif not success:
    lab.setdefault('grasp_quality', 'failed')
p.write_text(json.dumps(lab, ensure_ascii=False, indent=1))
print(f'{d.name}: success={success} quality={lab.get("grasp_quality")}')
PY
