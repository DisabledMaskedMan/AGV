# 货箱网页与二维退役部署

工程：/home/neardi/ws_livox。两个配置文件由本机systemd的30-roi-performance.conf符号链接引用，只覆盖货箱网页命令及工作台旧二维依赖。旧二维源码、配置、service本体均保留，服务已disabled/inactive。

## 当前部署与启动

服务已经切换，不要重复启动同端口或同ROS域的驱动、检测和坐标服务。后续修改需要部署时，先只读查看：

    curl -fsS http://127.0.0.1:8777/state

必须确认test_active=false、armed=false、selected.2d=false；如有任务，等待任务退出，不由部署脚本自动清任务或关闭监控。下面命令不发车辆运动指令，但重启检测服务仍须在空闲时进行。

    cd /home/neardi/ws_livox
    source /opt/ros/jazzy/setup.bash
    source install/setup.bash
    colcon build --base-paths src --packages-select mid360_obstacle_avoidance mid360_dashboard --symlink-install --executor sequential --parallel-workers 1
    sudo systemctl daemon-reload
    sudo systemctl restart mid360-live-input.service mid360-live-detector.service
    sudo systemctl restart mid360-live-web3d.service mid360-live-workbench.service
    curl -fsS http://127.0.0.1:8090/api/readiness
    systemctl is-enabled mid360-live-scan2d.service
    systemctl is-active mid360-live-scan2d.service

最后两项预期为disabled与inactive（systemctl可能返回非零退出码）。不要重启nav6、BlueSea、Livox驱动、建图服务或控制器。旧二维服务只有在空闲且二维未选择时才执行stop／disable；本轮已执行。

web-lazy.conf让主货箱web_lazy_cloud:=true。通用launch默认false，其他实例保持原行为。workbench-retired.conf清除旧二维启动顺序依赖和旧参数。原systemd文件不直接覆盖，两个链接目标均在本目录。

## 独立回退网页优化

保留新代码与工作台退役状态，将本目录web-lazy.conf中的web_lazy_cloud:=true改为false，然后在空闲时执行：

    sudo systemctl daemon-reload
    sudo systemctl restart mid360-live-web3d.service

恢复true使用相同步骤。严格恢复旧版本时，从backups/roi_perf_current.txt指向的备份恢复mid360_web_editor.py及其launch，重建相关包后重启主网页。不要用整工程备份覆盖建图或agv_base_driver。

## 独立回退二维退役

从同一备份恢复src/mid360_dashboard、scripts/preflight_second_box_dynamic.py、scripts/restart_dashboard.sh，删除/etc/systemd/system/mid360-live-workbench.service.d/30-roi-performance.conf链接，重建mid360_dashboard并daemon-reload。空闲时才恢复mid360-live-scan2d.service的enable／start并重启工作台。此操作不要求回退网页优化；不要自动启用监控或发路线。

## 输入与检测回退、诊断

备份含原脚本、C++源码及mid360_obstacle_node.before。需回退时还原相应源码，重建，在任务与监控关闭后切换。dynamic_roi.hpp、second_box_motion.hpp、现场obstacle.yaml本轮未改。

可选timing_enabled默认false。只在诊断需要时为输入、检测或网页相应实例启动参数设true；订阅其timing话题，采样结束关闭。生产不逐帧打印；不要把状态重发当新点云，也不要把解码完成时间当接收时间。

只读性能复测：

    /usr/bin/python3 scripts/benchmark_direct_pose_web.py --warmup 20 --seconds 60 --clients 0 1 3 --output backups/roi_perf_manual.json
    /usr/bin/python3 scripts/stability_dynamic_web.py --seconds 600 --output backups/web_stability_manual.json

以上为服务端WebSocket负载，客户端会读状态并ACK点云，不保存参数、不启用检测、不发车辆命令。链路诊断使用scripts/profile_dynamic_pipeline.py --help；不要与CPU验收同时运行构建、浏览器渲染或其他诊断。

交付报告见src/mid360_obstacle_avoidance/docs/ROI_PERFORMANCE_20261112.md；CPU目标未达标及坐标超时不能当作已修复。
