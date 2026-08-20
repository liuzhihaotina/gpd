#!/bin/bash
# D435i 点云驱动停止脚本

echo "正在查找 D435i 驱动进程..."

# 查找所有相关进程
PIDS=$(pgrep -f "rs_launch.py")

if [ -z "$PIDS" ]; then
    echo "未找到运行中的 D435i 驱动进程"
    exit 0
fi

echo "找到以下进程:"
ps aux | grep "rs_launch.py" | grep -v grep

# 终止进程
for PID in $PIDS; do
    echo "正在终止进程 $PID..."
    kill $PID
done

# 等待2秒检查是否成功终止
sleep 2

# 检查是否还有残留进程
REMAINING=$(pgrep -f "rs_launch.py")
if [ -n "$REMAINING" ]; then
    echo "部分进程未能正常终止，强制终止..."
    for PID in $REMAINING; do
        kill -9 $PID
    done
    echo "已强制终止"
else
    echo "D435i 驱动已成功关闭"
fi

# 清理日志提示
if [ -f /tmp/d435i.log ]; then
    echo "日志文件位于: /tmp/d435i.log"
    echo "如需清理，运行: rm /tmp/d435i.log"
fi
