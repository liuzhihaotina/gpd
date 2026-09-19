#!/usr/bin/env bash
# 跨环境真机抓取入口。
# 开发机：SSH 到机械臂，再进入 ArmPiUltra 容器。
# 机械臂宿主机：直接进入 ArmPiUltra 容器。
# ArmPiUltra 容器：直接执行 zsh 核心。

set -euo pipefail

ROBOT_HOST="${ROBOT_HOST:-192.168.1.119}"
ROBOT_USER="${ROBOT_USER:-pi}"
ROBOT_CONTAINER="${ROBOT_CONTAINER:-ArmPiUltra}"
ROBOT_REPO="${ROBOT_REPO:-/home/ubuntu/gpd}"
CORE="scripts/real_grasp.zsh"

usage() {
  sed -n '2,6p' "$0" | sed 's/^# //'
  cat <<'EOF'

环境变量：
  ROBOT_HOST       机械臂 IP，默认 192.168.1.119
  ROBOT_USER       SSH 用户，默认 pi
  ROBOT_CONTAINER  容器名，默认 ArmPiUltra
  ROBOT_REPO       容器内仓库路径，默认 /home/ubuntu/gpd

核心参数会原样转发，例如：
  --dry-run --no-capture --pcd /home/ubuntu/gpd/...

默认会在机械臂容器内执行 git pull --ff-only。
使用 --no-pull 跳过更新。
EOF
}

if [[ "${1:-}" == "--help" || "${1:-}" == "-h" ]]; then
  usage
  exit 0
fi

NO_PULL=0
FORWARD_ARGS=()
for arg in "$@"; do
  if [[ "$arg" == "--no-pull" ]]; then
    NO_PULL=1
  else
    FORWARD_ARGS+=("$arg")
  fi
done

# 更新由入口负责；核心始终跳过第二次 pull。
FORWARD_ARGS+=("--no-pull")

quote_args() {
  printf '%q ' "$@"
}

run_core_in_container() {
  local command="cd $(printf '%q' "$ROBOT_REPO") &&"
  if (( NO_PULL == 0 )); then
    command+=" test -z \"\$(git status --porcelain)\" && git pull --ff-only &&"
  fi
  command+=" exec /bin/zsh $(printf '%q' "$ROBOT_REPO/$CORE")"
  if ((${#FORWARD_ARGS[@]} > 0)); then
    command+=" $(quote_args "${FORWARD_ARGS[@]}")"
  fi

  docker exec -it \
    -u ubuntu \
    -w "$ROBOT_REPO" \
    "$ROBOT_CONTAINER" \
    /bin/zsh -lc "$command"
}

run_core_in_current_container() {
  local command="cd $(printf '%q' "$ROBOT_REPO") &&"
  if (( NO_PULL == 0 )); then
    command+=" test -z \"\$(git status --porcelain)\" && git pull --ff-only &&"
  fi
  command+=" exec /bin/zsh $(printf '%q' "$ROBOT_REPO/$CORE")"
  if ((${#FORWARD_ARGS[@]} > 0)); then
    command+=" $(quote_args "${FORWARD_ARGS[@]}")"
  fi
  exec /bin/zsh -lc "$command"
}

# 已经在 ArmPiUltra 容器内：跳过 SSH 和 docker exec。
if [[ -f /.dockerenv || "${container:-}" == "docker" ]]; then
  [[ -x /bin/zsh ]] || { echo "错误：容器内未找到 /bin/zsh" >&2; exit 1; }
  [[ -d "$ROBOT_REPO/.git" ]] || {
    echo "错误：容器内仓库不存在：$ROBOT_REPO" >&2
    exit 1
  }
  run_core_in_current_container
fi

# 已经在机械臂宿主机：跳过 SSH，直接 docker exec。
if command -v docker >/dev/null 2>&1 && \
   docker inspect "$ROBOT_CONTAINER" >/dev/null 2>&1; then
  run_core_in_container
  exit $?
fi

# 开发环境：SSH 到机械臂宿主机，由远端 docker exec 进入容器。
command -v ssh >/dev/null 2>&1 || {
  echo "错误：开发环境未找到 ssh" >&2
  exit 1
}

REMOTE_SCRIPT=''
if (( NO_PULL == 0 )); then
  REMOTE_SCRIPT+='test -z "\$(git status --porcelain)" && git pull --ff-only && '
fi
REMOTE_SCRIPT+='exec /bin/zsh '
REMOTE_SCRIPT+="$(printf '%q' "$ROBOT_REPO/$CORE")"
if ((${#FORWARD_ARGS[@]} > 0)); then
  REMOTE_SCRIPT+=" $(quote_args "${FORWARD_ARGS[@]}")"
fi

printf '连接机械臂 %s@%s，容器：%s\n' "$ROBOT_USER" "$ROBOT_HOST" "$ROBOT_CONTAINER"
printf '容器内仓库将执行：%s\n' "$([[ $NO_PULL -eq 0 ]] && echo 'git pull --ff-only && ' || true)${ROBOT_REPO}/${CORE}"

ssh -tt "$ROBOT_USER@$ROBOT_HOST" \
  "docker exec -it -u ubuntu -w $(printf '%q' "$ROBOT_REPO") \
   $(printf '%q' "$ROBOT_CONTAINER") /bin/zsh -lc \
   $(printf '%q' "cd $(printf '%q' "$ROBOT_REPO") && $REMOTE_SCRIPT")"
