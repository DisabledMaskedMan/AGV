# 货箱与悬空检测统一接口

实现日期：2026-11-12。接口用于后续相机模式或其他路线代码集成；未接入现有正式相机、建图、插点、六箱流程。调用方负责路线和车辆运动。

## 使用

```python
from agv_base_driver.obstacle_control import ObstacleClient

client = ObstacleClient(mode='camera_loading')
session = client.open(channels=['cargo'], monitor=True)
session.bind_task(2, actual_point18, actual_point20, actual_map_id, phase='loading')
# 此处运行你自己的路线，直至停稳。
session.end_task()
session.finish()
```

`channels`必须明确选择非空子集：`cargo`、`suspended143`、`suspended110`。未列出的通道保持现状。`monitor=True`开启所选检测及其避障停车；`False`只开启所选检测，不将其加入停车监控。悬空两路分别控制，不按内部距离自动关闭。

| 方法 | 行为 |
| --- | --- |
| `open(channels=..., monitor=True)` | 创建唯一程序会话，确认所选检测及监控后返回 |
| `set_channels({'suspended143': True})` | 部分修改；其余通道不变 |
| `bind_task(box_index, point18, point20, map_id, phase='loading')` | 绑定最终路线点；支持2/4/6箱；须开启cargo、车辆停稳、动态模式原先关闭且无其他任务发布者 |
| `set_phase(phase)` | 显式切换idle/pickup/loading/unloading/return/complete，须停稳 |
| `status()` | 内存快照和接收年龄；不请求控制器 |
| `resume(channels=[...])` | 网页暂停后的显式恢复，仅恢复明确列出的通道 |
| `end_task()` | 停稳后结束动态任务，恢复当前固定框，保留通道选择 |
| `finish()` | 正常结束；只恢复仍由程序持有的设置；保留网页期间修改 |
| `abort(reason)` | 异常停车一次，不解除软急停，不按正常结束恢复 |
| `close()` | 断开连接，活动会话在服务端按异常退出处理 |

动态任务使用现有ROS消息和服务，独立上下文按需创建。第二箱direct_pose开启；第4/6箱沿用原公式。必须传控制器完整地图身份，如`6:11009_1`，点位单位米/弧度，必须来自最终路线。新任务等待新坐标，不复用旧任务框。动态切换期间暂时取消货箱监控选择，确认新框的有效点云后恢复，车辆须停稳；其他通道继续按原监控工作。

`status()['dynamic']`是最近ROS状态，包含坐标算出的`effective_max_x`及最近点云`detection.max_x`；两者独立。`dynamic.age_s`为动态状态年龄，`dynamic.pose.age_s`由引擎原始pose_age加状态接收后的时间得到；`dynamic.detection.age_s`不会被状态定时重发刷新。`status().age_s`仅表示控制接口接收年龄，不能当作检测新鲜度。坐标偶发读取失败保持上次框，原始输入和检测策略不变。

## 网页优先

工作台8090、货箱8080、悬空8081/8082保留。程序使用`ws://127.0.0.1:8090/api/obstacle-control/ws`；网页和程序经过同一控制锁及后端控制函数。网页关闭检测/监控后会话进入paused，普通程序调用返回`WebPaused`，只有显式`resume(channels=...)`可恢复。网页增加通道或改参数不会被finish覆盖；网页关闭的通道不会被finish重新开启。工作台显示程序来源、mode和暂停状态。直接后端开关变更由共享紧凑状态观察，最高5Hz确认。

只有一个程序会话；第二个返回`TaskConflict`，不影响网页或原会话。不自动重连恢复任务。重连须重新open及绑定新任务；旧连接、服务重启、未正常退出不继承任务。异常断开会请求一次停车，保留已有底盘急停和原监控保护，不发送解除指令。现场确认后按原工作台处理异常状态。正常障碍停车/清除仍由原全局监控负责。

异常类型：`NotReady`、`WebPaused`、`TaskConflict`、`CommunicationError`、基类`ObstacleControlError`；异常携带`state`。超时、部分执行或未收到确认不会当成功返回；必须检查实际状态。普通参数错误在修改状态前拒绝。不要吞掉异常后继续发送路线。使用with时正常退出finish，异常退出abort。

## 资源约束

- SDK一条WS、一个接收线程；只有最新状态，不缓存历史消息。关闭后回收线程。
- 新控制层不读取TABLE、不增加轮式输入、不订阅原始点云、不解码/抽样点云。
- 动态任务期间一个ROS executor线程，深度1的输出观察最高5Hz，任务有效性10Hz由服务端发布；调用方无需第二箱test_heartbeat，也不使用旧测试令牌。控制层不订阅24/50Hz原始坐标话题，坐标计算仍由原节点独立执行。
- 紧凑状态最高5Hz，多连接共用一次采样/序列化，不包含障碍点样本或完整诊断。慢连接超时关闭，不积压发送队列。无接口连接时停止紧凑轮询。
- 原坐标24Hz/可配50Hz、地图2Hz、缩框公式、点数/聚类/对角线阈值、点云检测与网页渲染频率不改。

## 第二箱试用

```bash
cd /home/neardi/ws_livox
./scripts/test_second_box_dynamic.sh
# 或指定最终点位：
./scripts/test_second_box_dynamic.sh --point18 X18 Y18 YAW18 --point20 X20 Y20 YAW20 --map-id 地图名
```

沿用原预检：先在8090选择货箱三维、确保驱动和点云正常。脚本没有给定点20时提示输入；没给点18则保留原脚本按点20朝向推算参考点18的行为。实际集成应明确传最终18/20点。脚本通过统一接口只开启cargo，其他网页通道维持原状态；保留独立测试0.10m/s参数准备，**通用SDK不写速度参数、不发送路线**。提示就绪后你另行发送路线。到目标且停稳输入`finish`；网页暂停后输入`resume`显式恢复cargo。旧补偿参数仍解析，但启用时明确报停用。历史`--cleanup`走原恢复记录流程；新接口不创建旧测试令牌。日志在`~/.local/state/second_box_dynamic/facade_logs/`。

示例见`examples/obstacle_control/`；示例定义了接口调用位置，正式路线回调由集成方提供，本次不运行车辆路线。

## 构建、检查、回退

```bash
source /opt/ros/jazzy/setup.bash
source /home/neardi/ws_livox/install/setup.bash
colcon build --base-paths src --packages-select agv_base_driver mid360_dashboard --symlink-install
PYTHONPATH=src/mid360_dashboard:src/agv_base_driver:src/agv_base_driver/agv_base_driver /usr/bin/python3 -m pytest -q src/mid360_dashboard/tests/test_obstacle_control.py src/mid360_dashboard/tests/test_obstacle_sdk.py src/mid360_dashboard/tests/test_gateway.py src/agv_base_driver/test/test_obstacle_sdk_contract.py src/agv_base_driver/test/test_global_obstacle_guard.py
```

真实ROS测试`src/mid360_dashboard/tests/test_obstacle_ros.py`通过已有测试夹具使用独立ROS域、临时YAML、合成坐标/点云；设置`MID360_NODE_EXECUTABLE=$PWD/install/mid360_obstacle_avoidance/lib/mid360_obstacle_avoidance/mid360_obstacle_node`运行。

部署/回退脚本：`deploy/obstacle_control/switch.py apply|rollback`。仅在车辆停稳、监控关闭、无测试时执行。备份`backups/obstacle_api_20261112/`；回退恢复入口和工作台文件并重新构建两个Python包，不改原算法、地图、驱动和正式流程。
