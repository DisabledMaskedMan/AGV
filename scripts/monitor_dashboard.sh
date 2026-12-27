#!/bin/bash
# 点云工作台性能监控脚本
# 使用方法: bash /home/neardi/monitor_dashboard.sh

echo "点云工作台性能监控"
echo "按 Ctrl+C 停止监控"
echo ""

while true; do
    clear
    echo "=========================================="
    echo "       点云工作台性能监控"
    echo "       时间: $(date '+%Y-%m-%d %H:%M:%S')"
    echo "=========================================="
    echo ""

    echo "【系统负载】"
    uptime
    echo ""

    echo "【Dashboard进程状态】"
    DASHBOARD_PID=$(ps aux | grep "mid360_dashboard/lib/mid360_dashboard/dashboard" | grep -v grep | awk '{print $2}')
    if [ -n "$DASHBOARD_PID" ]; then
        ps aux | grep "$DASHBOARD_PID" | grep -v grep | awk '{printf "  PID: %s\n  CPU: %s%%\n  内存: %s%%\n  运行时间: %s\n", $2, $3, $4, $10}'
        echo "  ✓ 服务运行正常"
    else
        echo "  ✗ Dashboard服务未运行！"
    fi
    echo ""

    echo "【网络连接统计】"
    CONN_8090=$(ss -tan | grep :8090 | wc -l)
    echo "  8090端口总连接: $CONN_8090"
    ss -tan | grep :8090 | awk '{print $1}' | sort | uniq -c | awk '{printf "    %s: %d\n", $2, $1}'
    echo ""

    echo "【TIME-WAIT连接】"
    TIME_WAIT=$(ss -tan | grep TIME-WAIT | wc -l)
    echo "  总数: $TIME_WAIT"
    if [ $TIME_WAIT -lt 50 ]; then
        echo "  ✓ 状态良好"
    elif [ $TIME_WAIT -lt 100 ]; then
        echo "  ⚠ 偏高，继续观察"
    else
        echo "  ✗ 过高，可能需要优化"
    fi
    echo ""

    echo "【性能指标】"
    LOAD_AVG=$(uptime | awk -F'load average:' '{print $2}' | awk -F',' '{print $1}' | tr -d ' ')
    echo "  1分钟负载: $LOAD_AVG"
    if [ $(echo "$LOAD_AVG < 5" | bc -l) -eq 1 ]; then
        echo "  ✓ 负载正常"
    elif [ $(echo "$LOAD_AVG < 10" | bc -l) -eq 1 ]; then
        echo "  ⚠ 负载偏高"
    else
        echo "  ✗ 负载过高"
    fi
    echo ""

    echo "【修复效果评估】"
    if [ $TIME_WAIT -lt 70 ] && [ $(echo "$LOAD_AVG < 8" | bc -l) -eq 1 ]; then
        echo "  ✓✓✓ 修复效果显著"
    elif [ $TIME_WAIT -lt 100 ]; then
        echo "  ✓✓ 修复有效，持续改善中"
    else
        echo "  ⚠ 需要进一步观察"
    fi
    echo ""

    echo "=========================================="
    echo "下次更新: 5秒后  |  访问: http://192.168.20.199:8090"
    echo "=========================================="

    sleep 5
done
