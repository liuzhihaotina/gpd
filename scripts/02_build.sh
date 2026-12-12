#!/usr/bin/env bash
# 构建工作区：colcon build
set -o pipefail
source "$(dirname "${BASH_SOURCE[0]}")/common.sh"
init_log 02_build
source_env
cd "$ROOT"

# 注意：本机 /usr/local 下 setuptools 为 80.x（pip 安装），会令 --symlink-install
# 调用 setup.py develop --editable 时报 "option --editable not recognized"，
# 故这里使用普通构建。
colcon build --event-handlers console_direct+
rc=$?
echo
if [ $rc -eq 0 ]; then
  echo "构建成功。ROS overlay: $ROOT/install/setup.bash"
else
  echo "构建失败（exit $rc），见 $LOG_FILE"
fi
exit $rc
