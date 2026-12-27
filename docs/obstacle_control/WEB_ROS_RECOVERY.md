# 悬空检测网页 ROS 接收恢复

As of 2026-11-12，工程 `/home/neardi/ws_livox`。

## 现场证据

- 8082 网页 HTTP/WebSocket 正常，但点云序号固定在 204917，源时间为
  2026-11-12 08:59:42 UTC（北京时间 16:59:42），检测状态同样停在旧值。
- 新建只读订阅能收到 `/suspended_110/pointcloud` 和 `/suspended_110/status`
  的实时消息，8081 正常；不是整个驱动或检测节点停止发布。
- 8082 的 ROS 线程停在 FastDDS WaitSet 等待中，未卡在框计算、点云解码或网页锁内。
- `/proc/2343/maps` 中本进程接收端口 `/dev/shm/fastrtps_port7429`
  映射 inode 为 6022；同名文件和检测发布进程的映射已是新 inode
  （检查时为 2522525，随后又变为 2533870）。接收者仍读旧共享内存，
  发送者已使用新共享内存。这是本次断收的直接证据。
- 最初为什么发生端口替换尚未证明；没有据此认定硬件损坏、CPU 满载或
  OOM 是直接触发因素，也没有删除共享内存文件或修改系统中间件配置。

## 修改范围与行为

- `mid360_web_editor.py` 增加只读参数 `web_ros_recovery`，默认关闭。
  仅 `suspended_dual.launch.py` 的 8081/8082 实例开启。
- 每个网页进程只记录自己持有 `_el` 文件描述符的 FastDDS 接收端口及
  实际映射 inode；正常每 2 秒仅检查这些少量文件的 inode。
- 发现替换后重新读取映射；连续两次确认仍持有旧映射，网页进程记录
  `WEB_ROS_RECOVERY` 并退出 75，由 launch 在 2 秒后重新启动该网页实例。
  不清理 `/dev/shm`，不重启检测节点或雷达驱动，不发送检测开关和车辆指令。
- ROS executor 使用 0.2 秒有限等待；正常没有数据、检测暂停、网页隐藏
  都不会因为时间过去而触发重启。executor 异常退出时也让该网页重新启动。
- 网页重连后先等待新 ROS 数据，不伪造原始接收时间。
- launch 的 respawn 仅用于两个网页子进程。首次部署为了加载 launch 配置，
  在测试退出、监控关闭且检测均关闭后重启了 suspended-dual-detection.service；
  后续发现接收端口替换只恢复对应网页子进程。

坐标读取、第二箱缩框公式、检测阈值、点云频率、软急停、建图、插点、
路线和 `table_api.py` 未修改。货箱 8080 实例保持原默认行为。

## 验证

- 19 项网页按需解码、显示和传输单元测试通过；随后包含故障注入的
  10 项网页/传输测试通过。新版本故障注入另经 CTest 再次通过。
- 新测试在独立 ROS domain 219、私有临时文件中模拟端口替换，
  验证 launch 自动恢复，恢复前后真实 ROS 状态与点云均能通过 WebSocket 到达；
  没有触碰生产共享内存或向生产控制话题发布消息。
- CTest 缩框数学、运动数学、聚类及 ROI 编辑四项通过。
- 部署后 8081、8082 及 8090/suspended110 的状态和点云序号持续增长，
  本次采样最新状态延迟为数毫秒至数十毫秒。
- 单页面各约 20 秒短采样：8081 单核 CPU 为修改前约 31.75%、
  修改后约 30.60%；两次均接收 180 帧。该短采样仅用于检查明显回退，
  不作为稳定 CPU 降幅或长期性能结论。
- 正常 inode 检查单次约 12.5 微秒，每两秒一次；这是检查函数的
  CPU 时间，不包含整个网页进程和 executor 的 CPU。
- 上线后双网页状态订阅连续检查 60.18 秒：各收到 288 次完整状态，
  序号持续增长；点云接收年龄最大值分别 131 毫秒、146 毫秒，
  状态年龄最大值分别 124 毫秒、116 毫秒，没有重新冻结。
  这是一次一分钟检查，不代表已证明长期偶发问题彻底消失。
- 校验了 101 个既有文件，只有网页脚本、悬空 launch 和测试注册
  CMakeLists 三个发生预期变化，其余 98 个文件保持一致。
- 采样明细见同目录 `web_ros_recovery_metrics.json`。
- 本次没有开车或开启生产检测验证实际制动。长期偶发问题仍需运行观察。

## 检查与回退

查看恢复原因：

```bash
journalctl -u suspended-dual-detection.service --no-pager | rg WEB_ROS_RECOVERY
```

备份位于 `backups/web_shm_recovery_20261112_110713`，包含修改前网页脚本、
launch、CMakeLists 和受保护文件的校验清单。需要回退时，在检测退出后
恢复该备份中的网页脚本与 launch，重新启动 suspended-dual-detection.service。
CMakeLists 的变化仅注册新增测试，可一并恢复。

构建明确限定源码路径，避免扫描历史备份中的重名 ROS 包：

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1 colcon build \
  --base-paths src/mid360_obstacle_avoidance \
  --packages-select mid360_obstacle_avoidance \
  --allow-overriding mid360_obstacle_avoidance \
  --executor sequential --symlink-install
```
