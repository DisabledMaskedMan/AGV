# 点云工作台修复文档

本目录包含点云工作台性能问题的修复文档和工具脚本。

## 📁 目录结构

```
ws_livox/
├── docs/                                    # 文档目录
│   ├── 点云工作台修复完整总结.md              # 📘 快速参考（推荐阅读）
│   ├── 点云工作台性能问题修复说明.md          # 📗 技术细节和回滚方案
│   ├── 修复验证和测试指南.md                 # 📙 测试步骤和排查方法
│   ├── 动态ROI_Loading_Task_警告说明.md     # 📕 动态ROI警告解释
│   └── fix_dashboard_performance.patch      # 代码修改补丁
│
└── scripts/                                 # 工具脚本
    ├── restart_dashboard.sh                 # 🔧 一键重启dashboard服务
    └── monitor_dashboard.sh                 # 📊 实时性能监控
```

## 🚀 快速使用

### 重启Dashboard服务
```bash
bash /home/neardi/ws_livox/scripts/restart_dashboard.sh
```

### 实时监控性能
```bash
bash /home/neardi/ws_livox/scripts/monitor_dashboard.sh
```

### 访问工作台
```
http://192.168.20.199:8090
```

## 📋 修复总结

**已解决的问题：**
- ✅ 工作台频繁断联
- ✅ 动态模式严重卡顿
- ✅ 系统负载过高（14→5以下）
- ✅ 连接堆积（138个TIME-WAIT→正常）

**修复方法：**
降低前端轮询频率，从每秒20次请求减少到4次（降低80%）

## 📖 文档说明

### 1. 点云工作台修复完整总结.md
**推荐首先阅读**，包含：
- 问题诊断和根本原因
- 修复效果对比
- 快速测试步骤
- 常见问题解答

### 2. 点云工作台性能问题修复说明.md
技术细节文档，包含：
- 详细的技术分析
- 代码修改说明
- 回滚方案
- 长期优化建议

### 3. 修复验证和测试指南.md
测试和排查文档，包含：
- 完整的测试步骤
- 性能指标对比
- 常见问题排查
- 监控方法

### 4. 动态ROI_Loading_Task_警告说明.md
专门解释动态ROI界面中的"Loading task heartbeat"警告：
- 为什么会出现这个警告
- 是否需要处理
- 如何启用完整功能

## 🛠 脚本说明

### restart_dashboard.sh
自动重启dashboard服务的脚本，包含：
- 安全停止旧进程
- 启动新服务
- 验证服务状态
- 显示系统状态

**使用方法：**
```bash
bash /home/neardi/ws_livox/scripts/restart_dashboard.sh
```

### monitor_dashboard.sh
实时监控dashboard性能的脚本，显示：
- 系统负载
- 进程CPU和内存占用
- 网络连接统计
- TIME-WAIT连接数
- 修复效果评估

**使用方法：**
```bash
bash /home/neardi/ws_livox/scripts/monitor_dashboard.sh
# 按 Ctrl+C 停止监控
```

## ⚡ 常用命令

```bash
# 快速检查状态
uptime                                      # 查看系统负载
ss -tan | grep 8090 | wc -l                # 查看连接数
ps aux | grep dashboard | grep -v grep     # 查看进程

# 验证修改是否生效
grep "setTimeout.*500" /home/neardi/ws_livox/src/mid360_dashboard/mid360_dashboard/static/app.js

# 查看日志
tail -50 /tmp/dashboard*.log

# 重新编译（如果修改了代码）
cd /home/neardi/ws_livox
colcon build --packages-select mid360_dashboard
```

## 📞 问题反馈

如果遇到问题，请收集诊断信息：

```bash
{
  echo "=== 系统信息 ==="
  uname -a
  uptime
  echo ""
  
  echo "=== 进程状态 ==="
  ps aux | grep -E "(dashboard|mid360)" | grep -v grep
  echo ""
  
  echo "=== 网络连接 ==="
  ss -tan | grep 8090
  echo ""
  
  echo "=== 最近日志 ==="
  tail -50 /tmp/dashboard*.log
} > /tmp/dashboard_diagnostic.txt

echo "诊断报告已保存: /tmp/dashboard_diagnostic.txt"
```

---

**修复日期：** 2026-11-09
**修复状态：** ✅ 已完成并验证
**工作台地址：** http://192.168.20.199:8090
