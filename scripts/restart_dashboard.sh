#!/bin/bash
# 点云工作台重启脚本
# 使用方法: bash /home/neardi/restart_dashboard.sh

echo "========== 点云工作台重启脚本 =========="
echo "时间: $(date)"

# 查找并停止旧的dashboard进程
OLD_PID=$(ps aux | grep "mid360_dashboard/lib/mid360_dashboard/dashboard" | grep -v grep | awk '{print $2}')

if [ -n "$OLD_PID" ]; then
    echo "发现旧进程 PID: $OLD_PID，正在停止..."
    kill $OLD_PID
    sleep 5

    # 如果进程还在，强制终止
    if ps -p $OLD_PID > /dev/null 2>&1; then
        echo "强制终止进程 $OLD_PID"
        kill -9 $OLD_PID
        sleep 2
    fi
    echo "旧进程已停止"
else
    echo "未发现运行中的dashboard进程"
fi

# 启动新的dashboard服务
echo "正在启动新的dashboard服务..."
cd /home/neardi/ws_livox
source install/setup.bash

nohup /home/neardi/ws_livox/install/mid360_dashboard/lib/mid360_dashboard/dashboard \
  --port 8090 \
  --cloud-topic /livox/lidar \
  --lidar-url http://127.0.0.1:8080 \
  > /tmp/dashboard_$(date +%Y%m%d_%H%M%S).log 2>&1 &

NEW_PID=$!
echo "新进程已启动，PID: $NEW_PID"

# 等待服务启动
sleep 3

# 验证服务状态
if ps -p $NEW_PID > /dev/null 2>&1; then
    echo "✓ Dashboard服务启动成功"
    echo "✓ 访问地址: http://192.168.20.199:8090"

    # 显示端口监听状态
    if netstat -tlnp 2>/dev/null | grep -q ":8090"; then
        echo "✓ 端口8090正在监听"
    else
        echo "⚠ 警告: 端口8090未监听"
    fi

    # 显示系统状态
    echo ""
    echo "系统状态:"
    uptime
    echo ""
    echo "连接统计:"
    ss -tan | grep -E ":(8090|8080)" | awk '{print $1}' | sort | uniq -c
else
    echo "✗ Dashboard服务启动失败"
    echo "请查看日志: tail -50 /tmp/dashboard_*.log"
    exit 1
fi

echo ""
echo "========== 重启完成 =========="
