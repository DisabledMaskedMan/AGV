# 统一点云工作台验收 · 2026-10-30

已部署至 RK3576 `/home/neardi/ws_livox/src/mid360_dashboard`，本机通过 SSH 单端口转发访问 `http://127.0.0.1:8090`。

## 实际运行

- 复用已有三维服务，统一 launch 启动板卡 C++ 二维服务与网关。运行信息：板卡 `/home/neardi/.local/state/mid360_dashboard/run.json`，PID 文件 `launch.pid`，日志 `launch.log`；本机转发 PID 记录于原工作目录 `tmp/dashboard_work/tunnel.pid`。
- 三维 `/livox/lidar` 有效点云正常，最终采样为 18221 点；二维 `/scan4_link` 正常接收，采样时为无候选状态。检测启停状态保持 `false`，未发送现场启停指令。
- 两个原 HTTP 入口仍返回 200。板卡源码及安装目录前端一致；两套现场源码 YAML 哈希保持一致。详细数据见 `board-check.json`。
- 统一页默认三维，支持二维、左右双屏、窄窗口上下双屏；视图按需加载，切换不重建已有页面。

## 验证结果

- 本机及板卡网关 unittest 均 5/5 通过：大于 4 MiB 的点云原样传输及 ACK、gzip SSE 首帧即时到达、同源配置提交、跨源拒绝、单路服务真实关闭和恢复、前缀及重定向。
- 临时配置与独立 ROS 域内，使用真实 C++ 检测节点及原 Web 后端验证三维 ROI/算法参数保存、二维配置独立保存、非法写入拒绝、重启保留；所有现场源码及安装 YAML 保持原哈希。统一 launch 使用自定义三路端口、关闭测试驱动启动，完整流程通过。
- Chrome + Playwright 实际访问 8090：两路数据、宽屏/窄屏布局、默认及记忆模式、未提交表单和同一页面文档保留均通过；页面 JavaScript 错误为 0。
- 最后一次浏览器检查接收 109 帧二进制点云并发送 109 条 ACK；隐藏三维视图超过原 10 秒 ACK 超时窗口仍保持连接。统计中的第二次连接来自脚本主动刷新统一页。
- 浏览器健康提示模拟单路不可用后恢复，另一画面继续可用；网关级中断恢复使用实际测试后端关闭/重启。详见 `browser-check.json` 及截图。

## 交付与回退

源码备份：`/home/neardi/mid360_backups/dashboard-20261030T035748Z.tar.gz`。

安装副本备份：`/home/neardi/mid360_backups/dashboard-installed-assets.tar.gz`。

停止前先用 `ps` 核对 `launch.pid` 对应本次统一 launch，再发送 SIGINT；它会停止本次新增的二维服务和网关，复用的三维服务继续运行。需要回退页面时，分别向工作空间 `src` 与 `install` 恢复对应归档，重启二维服务以重新加载静态资源。没有新增开机自启。

此验收确认数据传输、页面交互与配置保存；不包含现场摆放障碍物后的算法检出率或两路物理雷达坐标标定。
