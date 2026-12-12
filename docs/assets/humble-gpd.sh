#!/usr/bin/env bash
# humble_gpd 容器管理（Lenovo 230）
#   up     创建/启动容器（后台常驻）
#   shell  进交互 shell（默认，工作目录 /home/dir/ws）
#   exec   在容器里执行命令：humble-gpd.sh exec colcon build
#   down   停止容器（保留）
#   rm     删除容器
#   status 查看状态
# 关键：宿主机 /home/lenovo/work 整体挂到容器 /home/dir，同级子目录自动可见
#      /ws 是指向 /home/dir/ws 的符号链接（老代码/venv/CMakeCache 都写死 /ws，靠链接兜住）
#      —— 不再对 /ws 单独 bind 挂载：同一目录出现两个挂载点会导致 du/find/索引重复遍历、
#          rm -rf /ws/* 直接清空宿主机，且 VS Code 会把它当两个不同文件夹
#
# 凭据（务必遵守，细节见 2026-12-09 实测结论）
#   唯一一份在宿主：/home/lenovo/.ssh（600）、/home/lenovo/.config/gh（600）
#   镜像 humble_ros2_custom:slim 内已剥离：/root/.ssh 只有 config+known_hosts（无 id_ed25519），
#     /root/.config/gh 只有 config.yml（无 hosts.yml）
#   → 裸跑镜像得到的容器默认没有 GitHub 能力（gh auth status 显示 not logged in），
#     这是「没注入」，不是「凭据失效」，不要据此判断 token 坏掉
#   接法（本脚本已内置，create/up/shell 都会执行）：
#     -v /home/lenovo/.ssh:/root/.ssh-host:ro        只读挂载，不覆盖容器内已有文件
#     -v /home/lenovo/.config/gh:/root/.config/gh:rw gh 直接读写宿主那份
#     sync_ssh()  启动时 cp 到 /root/.ssh + chown root:root + chmod 700/600/644
#                 （必须拷贝：直接挂 /root/.ssh 会因宿主属主 1000 报 Bad owner or permissions）
#   禁止 docker commit / export 本容器：/root/.ssh/id_ed25519 是容器层里的拷贝，
#     commit 会把私钥与 gh token 重新烘进镜像（当初 strip-image-creds.sh 就是为去这个）
#   禁用 -e GH_TOKEN=...：会进 docker inspect 可见的环境变量，比挂载更不安全
#   token 权限极大（admin:org / delete_repo / workflow / admin:enterprise…），勿外传勿落盘
#
# 构建约定（2026-12-09 实测）
#   本项目正规构建是平铺 cmake（非 ROS2 工作区，不要用 colcon）：
#     cd /home/dir/ws/build && cmake .. && make -j$(nproc)     # 全量约 60 秒（20 核）
#   产物在 /home/dir/ws/build/ 平铺：libgpd.so、detect_grasps、cem_detect_grasps、generate_candidates
#   （run_grasp.sh 写死 $REPO/build/detect_grasps；colcon 会另建 build/<包名>/ + install/，脚本永远用不到）
#   一律用 /home/dir/ws 构建；/ws 只是兼容别名（软链接）
#   实测：两种路径去 cmake configure 都不会报 cache/source 不匹配，缓存里的 CMAKE_HOME_DIRECTORY
#     永远是首次 configure 的值，不自动改写；当前已统一为 /home/dir/ws
#
# 验收（重建或换机器后跑一遍，全过才算通）
#   humble-gpd.sh status                       # mounts 里应无 /ws，且 /ws -> /home/dir/ws
#   humble-gpd.sh exec sh -c 'stat -Lc %i /ws /home/dir/ws; grep -c " /ws " /proc/mounts'   # 同 inode，计数 0
#   humble-gpd.sh exec sh -c 'ssh -T git@github.com; ssh -G seetacloud | grep ^hostname; gh auth status'
#   humble-gpd.sh exec sh -c 'nvidia-smi -L; echo $ROS_DISTRO'
set -euo pipefail

IMG="${IMG:-humble_ros2_custom:slim}"
NAME="${NAME:-humble_gpd}"
DIR="${DIR:-/home/lenovo/work}"               # 宿主机项目空间（内含 ws/、bags/、other_dir/ ...）
CDIR="${CDIR:-/home/dir}"                    # 容器内挂载点
WS="${WS:-$CDIR/ws}"
PROXY="${PROXY:-http://127.0.0.1:7890}"      # 宿主机 mihomo（--network=host 下即 127.0.0.1）
GPU="${GPU:-1}"                              # 默认带 --gpus all（CUDA 可用）
SOFTGL="${SOFTGL:-1}"                        # 1=llvmpipe 软件 OpenGL（本机 X 跑在 Intel iGPU 上，容器 Mesa 23.2 不认 Arrow Lake-U）
NO_PROXY_VAL="${NO_PROXY_VAL:-localhost,127.0.0.1,::1,.local,.ros,100.64.0.0/10}"

gpu_args=()
[ "$GPU" = "1" ] && gpu_args=(--gpus all)

xhost_setup() { command -v xhost >/dev/null && xhost +SI:localuser:root >/dev/null 2>&1 || true; }

# 宿主 ~/.ssh 只读挂到 /root/.ssh-host，启动时同步到 root 私有 /root/.ssh
# （ssh 要求 config 属主为 root，直接挂载会因为宿主属主 1000 报 Bad owner or permissions）
sync_ssh() {
  docker exec humble_gpd sh -c '
    if [ -d /root/.ssh-host ]; then
      mkdir -p /root/.ssh
      cp -a /root/.ssh-host/. /root/.ssh/ 2>/dev/null || true
      chown -R root:root /root/.ssh
      chmod 700 /root/.ssh
      chmod 600 /root/.ssh/config /root/.ssh/known_hosts /root/.ssh/id_ed25519 2>/dev/null || true
      chmod 644 /root/.ssh/*.pub 2>/dev/null || true
    fi' >/dev/null 2>&1 || true
}

exists() { docker inspect -f '{{.Name}}' "$NAME" >/dev/null 2>&1; }

# /ws -> /home/dir/ws 符号链接（幂等）
# 镜像里 /ws 是个空的真实目录，rmdir 只会在它为空时成功；非空则报错退出，绝不 rm -rf
ensure_ws_link() {
  docker exec "$NAME" sh -c '
    if [ -L /ws ] && [ "$(readlink /ws)" = "/home/dir/ws" ]; then exit 0; fi
    if grep -q " /ws " /proc/mounts; then
      echo "警告: /ws 仍是 bind 挂载（旧容器布局），重建容器后才会变成符号链接" >&2
      exit 0
    fi
    if [ -e /ws ]; then
      rmdir /ws 2>/dev/null || { echo "/ws 是非空目录，拒绝删除，请人工检查" >&2; exit 1; }
    fi
    ln -sfn /home/dir/ws /ws'
}

create() {
  mkdir -p "$DIR" "$DIR/ws" "$DIR/bags" "$DIR/models" "$DIR/data" "$DIR/log"
  xhost_setup
  docker run -d --init --name "$NAME" \
    --network=host \
    --ipc=host \
    --privileged \
    --restart=unless-stopped \
    "${gpu_args[@]}" \
    -v /dev:/dev \
    -v /run/udev:/run/udev:ro \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    -v /home/lenovo/.ssh:/root/.ssh-host:ro \
    -v /home/lenovo/.config/gh:/root/.config/gh:rw \
    -v /etc/localtime:/etc/localtime:ro \
    -v "$DIR":"$CDIR" \
    -w "$WS" \
    -e DISPLAY="${DISPLAY:-:1}" \
    -e QT_X11_NO_MITSHM=1 \
    -e LIBGL_ALWAYS_SOFTWARE="${SOFTGL:-1}" \
    -e NVIDIA_DRIVER_CAPABILITIES=all \
    -e http_proxy="$PROXY" -e https_proxy="$PROXY" -e all_proxy="$PROXY" \
    -e HTTP_PROXY="$PROXY" -e HTTPS_PROXY="$PROXY" -e ALL_PROXY="$PROXY" \
    -e no_proxy="$NO_PROXY_VAL" -e NO_PROXY="$NO_PROXY_VAL" \
    "$IMG" sleep infinity
}

case "${1:-shell}" in
  up)
    if exists; then docker start "$NAME" >/dev/null; else create >/dev/null; echo "已创建 $NAME"; fi
    xhost_setup; sync_ssh; ensure_ws_link
    docker ps --filter "name=$NAME" --format '{{.Names}}  {{.Status}}'
    ;;
  shell)
    exists || create >/dev/null
    docker start "$NAME" >/dev/null 2>&1 || true
    xhost_setup; sync_ssh; ensure_ws_link
    shift || true
    docker exec -it -w "$WS" -e DISPLAY="${DISPLAY:-:1}" "$NAME" bash -lc 'cd /home/dir/ws 2>/dev/null; exec bash'
    ;;
  exec)
    shift
    exists && ensure_ws_link || true
    # 有 TTY 才给 -it，否则脚本/CI/agent 里调用会报 "stdin is not a terminal"
    if [ -t 0 ]; then tty=(-it); else tty=(); fi
    docker exec "${tty[@]}" -w "$WS" "$NAME" "$@"
    ;;
  down)
    docker stop "$NAME"
    ;;
  rm)
    docker rm -f "$NAME"
    ;;
  status)
    docker ps -a --filter "name=$NAME" --format '{{.Names}}\t{{.Image}}\t{{.Status}}'
    docker inspect "$NAME" --format 'mounts: {{range .Mounts}}{{.Source}}:{{.Destination}} {{end}}' 2>/dev/null || true
    docker exec "$NAME" sh -c 'printf "/ws -> %s  (目标 inode %s)\n" "$(readlink /ws 2>/dev/null)" "$(stat -Lc %i /ws 2>/dev/null)"' 2>/dev/null || true
    ;;
  *)
    echo "用法: $0 {up|shell|exec <cmd>|down|rm|status}"; exit 1
    ;;
esac