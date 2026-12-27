# FirstAutoTestV8 配置索引

现场改参数请先查下表。改完后重启相应入口。

| 要调的功能 | 文件 | 常用参数与单位 |
| --- | --- | --- |
| 启动模式、取货、日志 | [operation.py](operation.py) | batch_start.use_local_map 切换全局图／局部图；point_4_confirmation_mode 切换握手／人工确认 |
| 底盘激光防撞区域 0x480 | [safety.py](safety.py) | laser_switch_distances 中 global_map 为全局图，batch_map 为局部图。entry_m 为进库 0→1、exit_m 为退库 1→0 的门外距离（米） |
| 货箱、悬空和视觉检测 | [safety.py](safety.py) | loading_safety 内有三个独立开关；door_inside_m、door_outside_m 是离门槛的垂直距离（米），视觉使用门外距离 |
| 车厢扫描与角点 | [scan.py](scan.py) | carriage_model 的长宽、扫描范围（米）；拟合算法、墙线、坡面补偿 |
| 首箱位置和六箱布局 | [layout.py](layout.py) | point20_base、box_layouts、turnaround_box_geometry_by_box；距离为米，point20_base 的 yaw 偏移为度 |
| 运动、回库和货叉 | [motion.py](motion.py) | 各阶段速度（米/秒）；全局退回点 (x, y, yaw)（米、米、弧度）；货叉高度（米） |
| 原地调头 | [rotation.py](rotation.py) | ROTATION_CONFIG 的调头速度、角度和容差；按字段后缀区分度和弧度 |
| 独立定点六箱 | [fixed.py](fixed.py) | 定点取货位、各阶段速度及放货基准；用于 fixed_main，仍复用扫描和布局参数 |
| 建图路线点、动态单箱和旧入口 | [experimental.py](experimental.py) | SAS／SASC 的 A/C 参数、动态单箱、旧相机等兼容参数 |

_assemble.py 为组装层，保存协议常量、运行时雷达初值和派生键。旧路径 config.py、
fixed_config.py、route_positions_config.py 和 profiles/rotation.py 只供程序兼容导入。

## 全局图和局部图的检测开关

地图模式在 [operation.py](operation.py) 的 batch_start.use_local_map 中选择。两种模式
共用 [safety.py](safety.py) 的 loading_safety。交付配置为货箱开启，悬空和视觉关闭。

- 货箱：第2～4箱靠近16点、第5～6箱靠近17点时开，到20点停稳确认关闭后降叉。
- 悬空：第2～6箱进退库进入门槛内外检测区时开，从另一端离开时关。
- 视觉：第1～6箱进库到门外边界发True，放货期间保持，退到边界以外发False。
  先启动订阅 /person_detect（std_msgs/msg/Bool）的视觉节点。

门槛由本批扫描推算。全局图用开局扫，局部默认用切图后复扫，其他两种局部规划模式
使用已转换到最终局部图的扫描。建图和恢复全局图时不自动开启悬空或视觉。

## 常用运行命令

先在板卡终端执行：

```bash
cd /home/neardi/ws_livox/src/agv_base_driver/agv_base_driver
source /opt/ros/jazzy/setup.bash
```

| 要做什么 | 执行命令 |
| --- | --- |
| 启动正式六箱，按终端提示扫描和开始作业 | `/usr/bin/python3 -B -u -m FirstAutoTestV8.main` |
| 独立原地调头 180° | `/usr/bin/python3 rotate_in_place_test.py --angle 180` |
| 原地转到地图绝对航向 0° | `/usr/bin/python3 rotate_in_place_test.py --target-yaw 0` |

`--angle` 是相对当前航向的角度，正数逆时针，负数顺时针。独立调头会直接控制车辆，六箱运行期间不要并行执行。正式六箱扫描后如果只看结果，在确认行驶前按 Ctrl+C。

## Ctrl+C 停车

正式六箱按 Ctrl+C 请求软急停。等车停稳后，回车核对并解除本程序这次发出的软停；
原路线仍保留时只续走原路线。等待取货时保留已经发出的 ok。状态无法核对时程序
保持停车，输入 q 结束。程序不开局解除上一次的软急停。

## 独立工程的配置

- 头顶雷达独立建图配置在 DynamicMapping3D/head_lidar/。其中 config.sasc_test.json
  是局部六箱引用的建图配置；该流程用到的 A/C 距离参数在本目录 experimental.py。
- 货箱检测框和聚类参数在工作空间的 src/mid360_obstacle_avoidance/config/obstacle.yaml。
  独立悬空检测节点参数在 src/mid360_suspended_object_detection/config/。
  本目录的 safety.py 管的是六箱程序在何时启停这些检测。
