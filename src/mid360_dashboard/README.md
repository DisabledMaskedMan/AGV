# MID360 货箱与悬空三维工作台

工程目录 /home/neardi/ws_livox。8090提供货箱、悬空及双屏页面；悬空页保留双雷达合并和两个单雷达视图。

程序调用货箱/悬空检测的统一Python接口：`agv_base_driver.obstacle_control.ObstacleClient`。接口说明、第二箱入口及回退见工程根目录`docs/obstacle_control/README.md`。网页控制保留且手动关闭优先。

2026-11-12起，旧二维避障 mid360-live-scan2d.service／8765退役。建图使用的控制器getLaser、6060 /scan、table_api.py及插点流程不受此次变更影响。工程外nav6二维预热及BlueSea驱动不在修改范围。

## 构建和启动

    cd /home/neardi/ws_livox
    source /opt/ros/jazzy/setup.bash
    source install/setup.bash
    colcon build --base-paths src --packages-select mid360_dashboard mid360_obstacle_avoidance --symlink-install --executor sequential
    source install/setup.bash

现有systemd部署已运行时，不要重复启动同端口或同ROS域的驱动、检测和坐标服务。
手动统一启动使用 ros2 launch mid360_dashboard dashboard.launch.py；已有驱动时传start_driver:=false，已有货箱检测与网页时传start_3d:=false。悬空检测服务按原部署提供8081／8082。

start_2d默认false；显式true会在启动其他节点前报“旧二维避障已退役”。旧scan-url等参数仅保留解析兼容，不再连接二维后端。

货箱launch启用web_lazy_cloud；通用mid360_obstacle.launch.py的该参数默认false，供其他实例保持原行为。可选start_dynamic_input:=true只启动只读0x100输入，不自动开启检测或发送车辆路线。

## 接口

- /lidar3d/：货箱；/suspended143/、/suspended110/：悬空三维；/combined.html：合并视图。
- /api/health：旧scan2d键返回enabled:false，不发送旧后端请求；/api/readiness只检查启用后端及原有监控依赖。
- /scan2d/*：HTTP410退役提示。接口仍兼容监控配置2d:false，启用二维返回HTTP400且不改变监控状态。
- 关闭全部检测只联系三个三维后端。工作台监控操作继续走原有协调器；代理保留同源检查和点云ACK背压。

## 验证

    PYTHONPATH=src/mid360_dashboard:$PYTHONPATH /usr/bin/python3 -m pytest -q src/mid360_dashboard/tests
    PYTHONPATH=src/mid360_dashboard:$PYTHONPATH /usr/bin/python3 src/mid360_dashboard/tests/board_acceptance.py
    /usr/bin/python3 scripts/check_workbench_retired.py --display :0

板卡验收使用独立ROS域、临时配置和端口，不启动驱动、不写现场标定、不发车辆运动指令。浏览器验收检查退役入口、三维视图、隐藏恢复和重连；在板卡软件渲染环境中，首帧后测试会暂停其临时页面的requestAnimationFrame，避免同时四个三维画面占满CPU，这不修改生产页面代码。

部署和分项回退见 mid360_obstacle_avoidance/docs/ROI_PERFORMANCE_20261112.md。
## 六箱进库的延后开启接口

新增SDK `open(..., start_enabled=False)`，建立会话时所选检测保持关闭；
`prepare_task(box_index, point18, point20, map_id)` 停车预绑定六箱目标，
`switch_loading(enabled, generation, timeout_s=1.0)` 在16/17附近开启、20点关闭。
检测实际开关仍经原Bool话题执行，并联动原停车协调器；旧SDK的默认立即开启行为保持兼容。
新SDK先查询接口能力，旧服务不会误启动检测，部署后需让工作台进程加载新版模块。
此接口保留1/3/5固定、2/4/6动态的原算法，任务准备不启动检测或停车监控。

