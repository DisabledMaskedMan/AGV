# FirstAutoTestV8 模块说明

## 配置从哪里改

现场改参数先查 [配置目录和中文索引](configs/README.md)。正式六箱、独立定点和原地调头的启动命令照旧。

## 六箱安全检测开关

在 [configs/safety.py](configs/safety.py) 的 loading_safety 中分别配置货箱、悬空和视觉。
当前货箱开启、悬空和视觉关闭。第一箱跳过货箱和悬空检测。视觉启用时六箱都在
进库进入门外范围时发布开启，退库离开该范围后发布关闭。
悬空和视觉的门口触发支持正式全局图和局部图六箱，两种模式共用同一组开关。

## 正式入口：全局／局部六箱开关

`configs/operation.py` 的 batch_start.use_local_map 当前为 False，使用全局图。设为 True 则先建局部图再跑六箱。
启用局部模式后，重新启动同一条命令，默认执行 **全局扫描 → 对正 → S→A→C→S 建图 → 保存并结束建图 → 按S点关系切入最终局部图并确认定位稳定 → 静止复扫 → 局部六箱规划 → 2→首箱29交接 → 六箱 → 57点恢复全局图**。
通过 `batch_start.local_plan_mode` 选择，失败均停止本批，不自动切换：
- `"saved_map_scan"`（默认）：回记录的S、按S点关系切入最终局部图后复扫，不执行地图配准；车厢墙线及16/17/18/20直接在最终局部坐标系生成。
- `"saved_map_registration"`：保持原S→A→C，第一次全局扫描规划经最终地图配准转换，C处首箱直接交接，不增加复扫。
- `"mapping_scan"`：保持原建图启动后、首段运动前的复扫，保留作显式对照；不等同于最终地图定位后复扫。

默认模式变更只影响重新启动的新批次，不改写已有会话或冻结规划。
建图配置由同组 `local_mapping_config` 指向 `DynamicMapping3D/head_lidar/config.sasc_test.json`；
SASC 的 A/C 与建图运动参数仍在[configs/experimental.py](configs/experimental.py)。
原 `map_preparation` 已删除，不再维护第二个模式开关；定点入口不受此开关控制。

```bash
cd /home/neardi/ws_livox/src/agv_base_driver/agv_base_driver
source /opt/ros/jazzy/setup.bash
/usr/bin/python3 -B -u -m FirstAutoTestV8.main
```

局部模式只用于命令行、非定点、平地 `fixed_model` 六箱。默认不逐段暂停；需要调试时显式加
`--mapping-confirm-segments`。不增加定位回车；保留建图前允许开始和局部六箱路线确认。
新默认模式复扫并确认规划后，从实时动态点2走到转换后的首个奇数29，停稳、确认11厘米叉高后交接；两个旧模式保持C处直接交接。
第一次全局扫描截面的位置与方向独立保存，不被复扫或交接覆盖；末箱仍退出到该截面的57点，然后自动恢复原图；没有人工挪车或恢复回车步骤。
本批原始／转换规划和所选模式位于 `DynamicMapping3D/runs/integrated/<本批目录>/six_box_plan.json`，
与同目录 `session.json` 绑定；新复扫在 `saved_map_scan/`，栅格叠加拟合图、整图及指标在 `review/`。局部图与投影默认保留。
详细坐标规则、快照字段、故障边界和现场验收见 [局部六箱接入说明](LOCAL_MAP_SIX.md)。

## 取货握手时导航激光丢失

等待外部取货 `ok` 时（含握手发送前检查），单独出现 `10050 导航激光丢失`
只记录提示，保留本箱握手并继续等待，不重发取货请求、不因此退出整批。
日志事件 `pickup_navigation_laser_missing/recovered` 记录报警出现与消失及控制器状态。
其他故障、急停、软暂停、定位失效或地图变化仍进入原故障处理。
此例外仅适用于外部取货握手；取货结束后的停车确认、调头及进退库行驶仍严格检查，
激光报警未恢复不能继续由本程序下发运动。修改对重新启动的进程生效。

## 左前角提取方式

`configs/scan.py` 的 `carriage_corner_source` 当前默认是 `"two_wall"`；切换为 `"three_wall"` 可使用原三墙模型角点。
使用 `"two_wall"` 时，先按原算法识别和验收三墙，再用本次有效点云中的前墙、左墙
独立 TLS 拟合求交点，不使用任何旧参考扫描，也不强制两墙严格垂直。
该选项要求 `carriage_detection_mode="fixed_model"`、`carriage_yaw_source="left_wall"`；
修改后重新启动原入口。平地 Python、C++ 扫描及头顶雷达启动扫描共用此选项。

两墙模式同步更新左前角、左墙航向、POINT_20 和墙距基准，右墙继续参与原三墙识别验收。
两墙求交的点数、覆盖、残差、夹角或计算失败时，打印失败原因并使用本次已验证的
三墙角点、原航向和墙距基准继续；日志 `corner_fit.fallback` 为 true，记录失败原因。
三墙识别本身失败、原墙距基准缺失、配置错误或扫描中断时仍按原流程停止。
C++ 模式复用现有 native TLS；不重复运行 RANSAC，不需要重编译扩展。
扫描记录 `config.carriage_corner_source` 和 `diagnostics.yaw_selection.corner_fit`，
后者含原模型角点、新角点、改变量、墙线质量及新增步骤 `elapsed_ms`。
原有三墙 RMS、覆盖和帧稳定性仍表示原识别阶段；两墙质量须查看 `corner_fit`。
现有 after-fit 轮廓图仍为三墙模型示意，不应作为两墙独立拟合线的验收依据。

2026-11-15 板卡离线计时：三组真实点云，各重复150次；C++模式新增步骤中位数
约3.6～4.2毫秒，P95约5.3～5.9毫秒。历史完整扫描为2.53～2.85秒；这是
新增几何步骤的测量，不是实车整流程A/B计时，也不代表绝对角点精度已通过验收。

## 常用运行指令（原地掉头、定点、非定点）

每个新终端先执行下面两行，再选择一种启动指令。使用系统 Python；默认控制器地址
已经是 `ws://192.168.31.7:6060`，不需要重复填写。

```bash
cd /home/neardi/ws_livox/src/agv_base_driver/agv_base_driver
source /opt/ros/jazzy/setup.bash
```

| 用途 | 在上述目录执行 |
|---|---|
| 独立原地掉头180° | `/usr/bin/python3 rotate_in_place_test.py --angle 180` |
| 定点六箱 | `/usr/bin/python3 -m FirstAutoTestV8.fixed_main` |
| 非定点六箱（双向ok调头，先配置退回点） | `/usr/bin/python3 -m FirstAutoTestV8.main` |

`-m` 表示按模块启动，不能省略后写成 `/usr/bin/python3 FirstAutoTestV8.main`。
非定点也可使用兼容脚本 `/usr/bin/python3 FirstAutoTestV8.py`。
不要设置 `PYTHONPATH=.`，否则会覆盖刚加载的 ROS 路径，导致找不到 `rclpy`。
平地 `fixed_model` 车厢扫描默认使用 `DynamicMapping3D.head_lidar` 的 C++ 计算后端，
扫描开始前显示后端和构建版本，详细信息也写入扫描诊断。C++ 不可用或版本不匹配时停止，
不会自动降级。需要显式使用原 Python 计算时，在同一终端启动前执行：

```bash
export AGV_SCAN_BACKEND=python
```

使用 `unset AGV_SCAN_BACKEND` 恢复默认 C++。旧 `legacy_corners` 仍使用原 Python 算法；
坡面 `fixed_model_slope` 的正式扫描尚未完成 C++ 等价验证，须显式选择 Python，且原有
`slope_compensation_verified` 验收门槛不变。切换后端不改变路线、货叉或安全确认步骤。

### 独立边走边抬叉测试与六箱升叉

新增模块 FirstAutoTestV8.moving_fork_test。先进入本文顶部目录并加载ROS环境，执行：

~~~bash
# 仅离线查看参数；不连接车辆，不需要填写odd/even
/usr/bin/python3 -m FirstAutoTestV8.moving_fork_test

# 连接实车，显示实际起终点，回车确认后才下发动作
/usr/bin/python3 -m FirstAutoTestV8.moving_fork_test --execute
~~~

启动先读取并显示TABLE 0x100坐标，再检查底盘定位：statuCode=2为二维定位、6为三维定位，
同时要求有效pos.mapname；三维定位时innavmap=false不再误判为未定位。
仅未返回statuCode的旧固件回退到innavmap=true判断；建图或其他状态码仍拒绝运动。

路线固定：当前实际全局(x,y,yaw) → (x+5.0,y,yaw)，不是沿车头方向换算5米；
Y和yaw保持不变，前进还是倒退取决于现场朝向。全套使用config.py中
fixed_route_parameters.pickup，当前最大速度参数为1m/s，并非固定0.1m/s测试。
可选节点速度同样读取pickup；缺失时不写2F0。不会修改配置文件。

确认前不调整货叉；确认后先调至0.03m并等待到位，再启动路线。
全局X实际增加0.50m且车辆/路线仍在运行时，仅发送一次配置的交接高度升叉命令（当前0.11m）。
写入应答后继续轮询，不等待叉到位，因此行驶和升叉可由控制器并行执行；
Python使用同线程顺序通信，复用on_poll，不创建争用同一WebSocket的线程。
请求轮询间隔0.1秒，实际采样周期取决于控制器响应，不保证10Hz。

必须观测到相邻运行样本中位置和实际叉高均增加，才报告边走边抬验证通过；
仅命令发送成功、停车后才升叉或未采集到重叠证据均不算通过。
到终点检查实际位置、停车和11厘米叉高（最多等待10秒），不自动返回/降叉。
异常、Ctrl+C或日志失败时尝试软急停、清任务并检查实际停车；不会自动解除急停或重跑。
脚本与六箱共用互斥锁；本测试不扫描、不发ok、不调头、不建图或切图。

JSONL日志位于logs/moving_fork，包含pickup参数、起终点、每次位置/叉高/运行状态、
发送意图、写入确认、重叠观测及结果；可用--log-dir指定目录，--timeout-s指定路线等待秒数。
2026-11-12 11:48 UTC的现场独立测试通过，日志为
logs/moving_fork/moving_fork_20261112_114851_749979.jsonl：
全局X实际增加约0.593m时下发升叉，观测到行驶与实际升叉重叠，停车叉高0.10275049m。
末行passed=true表示独立测试通过；stage_two_enabled=false仅表示该脚本未启动六箱任务。
这次历史实车测试验证的是10厘米目标，不能作为当前11厘米目标已通过实车验证的依据。

正式六箱现已接入第二阶段，自动ok与人工回车共用：
- 初始化直接调整到11厘米并确认，不先降至3厘米。配置turnaround_handoff_fork_height_m=0.11。
- 师弟取货后读取并保持实际叉高，重载调头后第1～4箱经16、17、18进库，第5、6箱经17、18进库，不主动抬到8厘米。
- 20点放货仍降到3厘米并确认；第1～4箱沿20→18→17→16退回下一箱交接点，第5箱沿20→18→17→30退出。
- 第1～4箱行驶中进入16点、第五箱进入17点的指定范围（turnaround_return_lift_trigger_radius_m，当前0.30m）时，一次下发11厘米目标，只等写入回执。
- 交接点停车并确认11厘米叉高后发送下一箱ok；收到师弟回复并确认停车后对齐本次扫描车厢yaw。
- 第六箱保持3厘米执行20→57；整批有六次交接和六次收到确认后的目标yaw对齐，后五箱交接前保留正式执行器的空载调头。
- 位姿/叉高不可读、错过对应触发点升叉、回执失败、叉高到位超时、调头或路线异常均中止，尝试软急停/清任务并回读停车；不自动重发路线或ok。

第二阶段六箱尚未完成11厘米目标的实车验证。独立脚本仍先到3厘米，再行驶中升到11厘米，便于验证当前目标。

### 1. 独立原地掉头 / 旋转指定角度

默认相对旋转180°；正角度为逆时针，负角度为顺时针。此入口仅执行旋转测试，不执行六箱取放货。

```bash
# 原地掉头180°
/usr/bin/python3 rotate_in_place_test.py --angle 180

# 逆时针90° / 顺时针90°
/usr/bin/python3 rotate_in_place_test.py --angle 90
/usr/bin/python3 rotate_in_place_test.py --angle -90

# 转到地图绝对航向0°
/usr/bin/python3 rotate_in_place_test.py --target-yaw 0
```

此测试命令的角度参数单位为度；路线点位中的yaw单位仍为弧度。转后位置修正默认读取
`configs/rotation.py` 的 `ROTATION_CONFIG["position_hold_enabled"]`，当前为 `False`；
可用 `--hold-position` 开启，或用 `--no-hold-position` 关闭。

### 2. 定点六箱模式（configs/fixed.py）

```bash
# 只检查配置、打印路线，不连接车辆
/usr/bin/python3 -m FirstAutoTestV8.fixed_main --dry-run

# 实际执行定点六箱
/usr/bin/python3 -m FirstAutoTestV8.fixed_main
```

取货点、前置点、节点5、首箱20点偏移和各阶段速度读取 `configs/fixed.py`；六箱布局读取 `configs/layout.py` 的 `box_layouts`，16/17/18几何参数读取 `turnaround_box_geometry_by_box`。修改配置后重新启动入口才能加载。

### 3. 全局地图六箱（双向 OK / 人工确认）

在本文顶部的目录和 ROS 环境中运行 `/usr/bin/python3 -m FirstAutoTestV8.main`。
该入口连接控制器；启动提示回车后检查并确认扫描，调整货叉到交接高度后扫描车厢，
生成六箱点位并再次等待回车。再次确认后车辆会实际行驶；只查看扫描结果可在此之前 Ctrl+C。
`camera_turnaround` 不属于此正式入口。当前地图、定位、路线和车辆周围环境应由现场确认。

`configs/motion.py` 的 `turnaround_return_points` 是全局地图坐标 `(x, y, yaw)`，单位为米、米、弧度：
`odd` 对应奇数箱交接点 ID 29，`even` 对应偶数箱交接点 ID 30；`row_x_step_m` 为每排全局 X 偏移。
当前程序校验该步长为 -1.35 m。先查看现场配置，不以本文历史坐标替代现场点位。

| 箱号 | 交接目标 | 全局X相对基础点偏移 |
|---|---|---:|
| 1 | 29（odd） | 0 m |
| 2 | 30（even） | 0 m |
| 3 | 29（odd） | -1.35 m |
| 4 | 30（even） | -1.35 m |
| 5 | 29（odd） | -2.70 m |
| 6 | 30（even） | -2.70 m |

1. 扫描后确认开始，从重新读取的实际位置以点2沿直线到首箱29，使用 `approach` 参数。
2. 停稳后向 `/agv/pickup_status` 发布小写 `ok`，等待师弟在 `/agv/navigation_status` 回复小写 `ok`。两个话题均为 `std_msgs/msg/String`，名称从配置读取。
3. 收到有效回复后确认停车，按本次扫描得到的车厢 yaw 对齐；读取实际位姿作为点2。第1～4箱走 `2→16→17→18→20`，第5、6箱走 `2→17→18→20`，到20降叉放货。
4. 第1～4箱走 `20→18→17→16→下一箱29/30` 并在16点附近触发升叉；第5箱走 `20→18→17→30` 并在17点附近触发升叉。交接点停车、确认叉高，完成现有空载调头并停稳后发送下一次请求。
5. 第六箱放货后走 `20→57` 到扫描截面并停车结束。

正式握手每箱发送一次并持续等待，不按 `turnaround_confirmation_timeout` 超时；只接受等待窗口内确认来自外部的小写 `ok`，过滤本节点回环等消息。协议没有箱号，迟到的上一箱外部回复可能被误认作本箱回复，双方应一发一回串行交接。
调头使用目标车厢 yaw，角度接口转换为度；调头失败、停车或位姿读取失败会中止，不自动重发路线或握手。六次确认对应六次目标 yaw 对齐，若已经接近目标，实际转角不一定是180°。

主 `configs/layout.py` 中 `point20_base` 和 `box_layouts` 决定六箱放货布局，
`turnaround_box_geometry_by_box` 决定16/17/18点。路线速度组 `fixed_route_parameters` 中
`approach` 用于2→29、`loading_route2` 用于进库、`return` 用于前五箱退出、`final_return` 用于末箱20→57；
具体数值查看板卡当前配置。节点速度可选，缺失时不写2F0；实际速度受控制器及现场条件影响。
独立定点入口读取 `configs/fixed.py` 的点位及速度，并复用主配置的扫描和布局参数。

整批入口由 batch_start.trigger="cli" 控制；全局／局部选择为
batch_start.use_local_map=False/True。它们与每箱确认方式独立。
预留的 batch_start.button.enabled=False、global_mapping_start_pose=None 保持默认即可；
当前流程不打开呼叫器串口；关闭局部开关时只检查当前地图身份，不调用创建、切图、恢复或删图API。
遗留的 `dm3d_` 局部图不能作为全局图继续运行。按钮派车尚未启用，改trigger或开启button会在连接前报错。

扫描业务已提取为 main.scan_and_execute_six(...)，显式传入
SixBoxMapContext、SixBoxReturnGoals 和 confirmation_mode；外层统一拥有
WebSocket、ROS、RunRecorder和扫描遥测。五个退回目标在入口一次性生成并绑定地图上下文，
首箱29的X/Y从当前全局配置读取；仅扫描后首次2→29的目标yaw固定为0rad，后续29/30继续使用配置yaw。运行前交接点配置必须有效。扫描至最终57点使用线程和进程整批互斥。
每箱发送前持久记录pickup_request_intent，确认后记录pickup_acknowledged；
异常直接向外抛出并结束，不从历史日志自动重发ok或重跑整批。
局部模式以 `local_map_batch.execute_local_six` 接收已冻结并转换的规划，再复用同一个正式执行器，
不调用扫描入口、不重新生成箱位。整批互斥持续至全局恢复完成，定点入口也参与同一互斥。
未来按钮入口约束见 [按钮建图入口预留](BUTTON_BATCH_ENTRY.md)。

人工确认使用point_4_confirmation_mode="manual_turnaround"，其余动作完全一致；
每箱用终端回车确认取货完成，无需ROS。自动模式设置为"handshake_turnaround"。
填写退回点后，两个模式均使用原启动命令：

    /usr/bin/python3 -m FirstAutoTestV8.main

离线查看扫描布局、五个退回点及第六箱57收尾（不连接车辆）：

    /usr/bin/python3 -m FirstAutoTestV8.turnaround_preview

退回点没填时，预览仍显示六箱放货布局和最终57点，五条返回路线明确标为未配置，
不会用虚构坐标代替。动态建图的--stage与局部定位实验代码独立保留。


## 独立定点入口的急停暂停

`fixed_main` 在路线启动确认、行驶等待和货叉等待时检测急停。按下急停后保持程序运行，暂停期间不计入等待超时；解除急停后自动继续等待原任务，不要求回车。

程序不会清除急停、重发整条路线或把急停停车判作到达终点。车辆自动续行依赖控制器保留并恢复原任务；控制器未恢复运行时不会推进至下一阶段。非急停的启动失败和其他故障仍按原逻辑报错。正式入口默认不开启此暂停策略。

定点路线启动和到站统一使用TABLE `0x211`：下发启动位后必须观察到运行状态，再等待其回到0。启动阶段已观察到的运行状态会传给到站等待器，避免漏掉两阶段之间的完成信号；`movement=0`本身不再阻止定点路线启动确认。明确控制器错误仍会阻止执行。

## 独立定点入口的参数与到点核对

运行命令：

```bash
cd /home/neardi/ws_livox/src/agv_base_driver/agv_base_driver
source /opt/ros/jazzy/setup.bash
/usr/bin/python3 -m FirstAutoTestV8.fixed_main --dry-run
/usr/bin/python3 -m FirstAutoTestV8.fixed_main
```

`--dry-run`只打印路线、参数和校验配置，不连接车辆。实际运行前保留一次回车确认；解除急停无需回车。

各路径在`configs/fixed.py`的`ROUTE_PARAMETERS`中配置原有十项全局参数，
`"节点速度"`是可选的第十一项。五组配置中的节点速度目前均已注释；仅保留十项
也能通过校验。注释、删除或设为`None`时不向节点写入`2F0`，例如：

```python
"return": {
    # "节点速度": 1.0,  # 可选，取消注释后才写每个节点的2F0
    "最大速度": 1.5,  # 全局220上限，按现场需求修改
    # 其余九项全局参数……
},
```

每条路线先按原逻辑准备全局参数。只有配置了有效节点速度时，才把该值作为
float/4字节插入每个节点的251提交前，最后发250启动；否则使用不含2F0的路线。
启动日志显示是否写入节点速度，JSON事件和路线报表未配置时记录`null`。
十项配置与原有“十项加额外220刷新，共11次参数写入”是两回事，原有220刷新策略保留。
节点速度请求值不代表实际车速；220、转向、避障和减速等约束仍需现场核对。
2F0与220的完整优先关系尚待厂商确认，程序不会擅自提高各阶段220。

各路线使用`configs/fixed.py`的参数和既有寄存器映射：最大速度`0x220`、转向限速`0x224`、加减速度与两级减速参数`0x600/604/608/60C/610/614/618/61C`。定点入口先确认上一条路线空闲，按`220、224、600、604、608、60C、610、614、618、61C`顺序逐项完整写入本阶段十项参数，每项等待成功回执；即使数值相同也不跳过。随后回读十项并按既有容差核对，全部一致后额外单独重写一次`220`并再次回读核对，成功后才下发路线点位和`250=1`。每条路线恰好11次单项参数写入，保持同一WebSocket连接，没有固定等待；通信回执、急停和货叉到位等待仍保留。路线启动后不再写运动参数。每条路线使用本阶段配置的最大速度，包括1.0和0.8m/s的阶段，不强制统一为1.5。正常核对不打印，JSON日志保存完整写入顺序、十项回读、额外220写入与回读以及参数准备耗时；读写失败或回读不一致阻止发路线。正式入口和通用profile函数保持原样。

实车对照中，写加减速度参数后曾出现`220`回读1.5但速度停在1.0的现象；随后单独重写`220=1.5`并等待2秒，采样最高速度恢复到1.4999m/s。当前“完整十项再额外重写220”方案仍属验证，控制器内部原因尚未确认，须用下面的`--write-profile`测试检查第一程速度，不能认定已修复。正式入口和通用profile写入顺序保持原样。

第一次`--write-profile`测试中，九项写完立即写220、仅在220之后等待2秒，最高速度仍为1.0m/s。因此仅调整最后写入顺序不足以确认修复。此前增加过220写入前的独立等待，用于验证前九项写入与速度刷新之间是否需要处理间隔；这两段诊断等待目前已关闭，回读一致不能作为速度已恢复的证明。

[profile_speed_gap.txt](../../../../reports/history_speed/profile_speed_gap.txt)随后记录了前后各等待2秒仍只跑1.0m/s，间隔等待方案也未证明修复。为对比单写220成功测试中的新连接，提供`--prepare-profile`：只写并核对其余九项，不写220、不发路线，然后关闭连接。再单独运行`--write-parameters 220=1.5 --parameter-settle-seconds 2`，从新连接写速度并执行直线。这个对照还需实车结果，不能认定控制器按连接缓存参数。

后续[fresh_connection_speed.txt](../../../../reports/history_speed/fresh_connection_speed.txt)同样只跑1.0，因此换连接没有证明修复。更新后的[restore_220.txt](../../../../reports/history_speed/restore_220.txt)单写220正向达到1.5000，[reverse_220_only.txt](../../../../reports/history_speed/reverse_220_only.txt)单写220倒车达到1.4973；只写220正反向均能接近设置上限。此前曾采用“跳过相同的九项参数、保留最后单写220”的策略，现已改为每条路线完整写十项后额外单写220。不能丢弃加减速和减速距离配置，也不能把单写220成功等同于所有阶段均已修复。

[profile_changed_only.txt](../../../../reports/history_speed/profile_changed_only.txt)验证的是此前跳过相同参数的策略，在其余参数相同时最高速度为1.4924m/s，不能证明当前11次写入方案有效。`--write-profile --profile-name loading_route2`可切入0.8m/s的进库参数组，之后用`--write-profile --profile-name return`切回1.5m/s，用于验证实际参数变化后的表现。参数组选择不会改变直线测试的点位、货叉高度或路线类型，阶段切换的运动命令由现场操作者执行。

当前`pickup`最大速度为1.0m/s，`loading_route2`为0.8m/s，`loading_route1`、`return`及`final_return`为1.5m/s。最大速度是上限，实际速度还受转向限速、加减速、路线长度和控制器其他限速影响；回读一致说明寄存器设置一致，不代表车辆必然达到该速度。

独立直线测试`return_to_28_test`可诊断速度差异：

要单独验证“先配置十项，再保留已有参数执行”，使用`prepare_motion_parameters`。它默认读取`configs/fixed.py`的return参数组，确认路线空闲后按原顺序逐项写十项并回读核对，全部成功后关闭连接；不额外重写220，不增加固定等待，不发送路线、250启动或货叉命令。可用`--profile-name`选择其他组，`--dry-run`只打印配置。货叉到位由现场操作者确认，本脚本不控制货叉，也不替代完整定点流程。

```bash
cd /home/neardi/ws_livox/src/agv_base_driver
PYTHONPATH=. python -m agv_base_driver.FirstAutoTestV8.prepare_motion_parameters
PYTHONPATH=. python -m agv_base_driver.FirstAutoTestV8.return_to_28_test --keep-controller-parameters
```

先确认第一条命令输出“十项参数核对完成”，再执行第二条（当前点到28；回原出发点加`--return`）。第二条只读已有运动参数并发送测试路线，不再次写运动参数；不要在两步之间用其他程序修改参数。观察第一程0x40最高速度，不能把分开运行本身当作已解决生效问题。定点入口保持原逻辑，本测试由现场操作者运行。

`prepared_stage_speed_test`现在执行两组、共四程：准备loading_route2十项并关闭连接→保留参数到28再回原出发点→准备return十项并关闭连接→保留参数到28再回原出发点。当前最大速度分别为0.8和1.5m/s，取自配置。每组开始前完整写十项，组内往返两程使用同一执行连接、不再写运动参数；完成整组往返后才切换下一组。任何一步失败就停止后续步骤；没有额外固定等待，不控制货叉。每组分别汇总去、回程0x40最高速度，用于对比同组首程和回程、以及完成往返后的阶段切换。`--keep-controller-parameters --profile-name`只选择对照显示的配置，不改变寄存器。当前测试结果尚未接入定点入口。

```bash
PYTHONPATH=. python -m agv_base_driver.FirstAutoTestV8.prepared_stage_speed_test --dry-run
PYTHONPATH=. python -m agv_base_driver.FirstAutoTestV8.prepared_stage_speed_test | tee prepared_stage_roundtrip_speed.txt
```

默认适用于车辆在原出发点一端，每组都执行去28再返回；若车辆在28一端，增加`--return`，每组都先回原出发点再去28。现场操作者确认四程通道和货叉状态后运行，核对各组十项参数及四程0x40速度统计。此测试用于核实是否需要完成往返，尚未确认这一机制。一次通过不保证全部定点路线都达到速度上限，也不能确认关闭连接是否为成功原因。

```bash
cd /home/neardi/ws_livox/src/agv_base_driver
# 只读当前十项参数、0x40速度和getControlState外部限速，不发送路线。
PYTHONPATH=. python -m agv_base_driver.FirstAutoTestV8.return_to_28_test --inspect-parameters
# 只写入与return配置不同的参数，执行当前点到28的路线并记录速度。
PYTHONPATH=. python -m agv_base_driver.FirstAutoTestV8.return_to_28_test
# 保留手动写好的控制器参数，执行同一条测试路线作对比。
PYTHONPATH=. python -m agv_base_driver.FirstAutoTestV8.return_to_28_test --keep-controller-parameters
# 仅把0x220当前值重写一次，其他九项保留，用于定位写入副作用；仍会执行路线。
PYTHONPATH=. python -m agv_base_driver.FirstAutoTestV8.return_to_28_test --rewrite-register 220
# 强制重写全部十项参数，复现原来的写入行为；仍会执行路线。
PYTHONPATH=. python -m agv_base_driver.FirstAutoTestV8.return_to_28_test --force-rewrite-all
# 复用当前定点写入流程：完整逐项写十项并回读，再额外单写220并回读。
PYTHONPATH=. python -m agv_base_driver.FirstAutoTestV8.return_to_28_test --return --write-profile
# 仅准备九项参数并关闭连接，不发送车辆运动命令。
PYTHONPATH=. python -m agv_base_driver.FirstAutoTestV8.return_to_28_test --prepare-profile
# 一个TABLE报文写一项，用于单项对比；这里把最大速度设为1.5m/s。
PYTHONPATH=. python -m agv_base_driver.FirstAutoTestV8.return_to_28_test --return --write-parameters 220=1.5
# 一个TABLE报文同时写两项；这里把最大速度设为1.0m/s并略调转向限速。
PYTHONPATH=. python -m agv_base_driver.FirstAutoTestV8.return_to_28_test --return --write-parameters 220=1.0 224=0.6 --parameter-settle-seconds 2
```

行驶测试可加`--return`返回原出发点。程序打印写入前、写入后和完成后的参数，以及启动后的`0x220/224`、带时间的`0x40`速度和行驶中外部限速。`current_max_fv/bv/target_v`分别为前进、后退、任务限速，协议约定`-1`表示该项不生效；缺失字段显示“未提供”。`current_max_autonav_v`为自动导航外部限速。速度轮询包含其他状态查询，启动确认前及采样间的短时峰值可能漏记；未采样到1.5m/s不能单独证明车辆未达到它。诊断不调整限速或防撞设置。

连续往返测试加`--round-trips N`（1至5），执行`2*N`程，仅在最开始按选定模式写一次参数，后续不重写、不换WebSocket连接。每程从重新读取的实际位姿开始，直线交替到节点28 `(1.43408, -0.461246, -0.030706)`和节点2 `(-6.94693, -0.386347, 0.0413902)`，等待本程完成后自动执行下一程；不掉头、不改变货叉高度。每程独立采样`0x40`并汇总最高速度，方便判断完成一个来回后是否恢复速度。急停仍暂停并在释放后自动继续；路线错误或超时则停止后续测试并报错。只读和准备参数模式不支持往返。

```bash
cd /home/neardi/ws_livox/src/agv_base_driver
PYTHONPATH=. python -m agv_base_driver.FirstAutoTestV8.return_to_28_test --return --force-rewrite-all --round-trips 2 | tee round_trip_speed.txt
```

上例强制按原顺序逐项写十个参数一次，随后自动执行`28->2->28->2->28`四程（两个来回），不是每程重新写参数。`--return`适用于车辆当前在28端；若在2端则去掉它。需现场确认整段往返通道安全，再由操作者执行；干运行可额外加`--dry-run`。也可将`--force-rewrite-all`替换为`--write-profile`测试实际定点参数写入函数，或替换为`--write-parameters 220=1.5 --parameter-settle-seconds 2`测试单项写入；这些参数模式仍互斥。本选项仅用于诊断，没有在定点正式流程中加入往返预热。

[round_trip_speed.txt](../../../../reports/history_speed/round_trip_speed.txt)记录了一次完整测试：启动时十项参数按原顺序逐项单独写入并回读一致，同一连接内不再写参数；四程最高速度依次为`1.0000、1.5000、1.4984、1.5000m/s`。第2程已恢复设置速度，第3程与第1程同为倒车也恢复，因此不能解释为固定倒车限速，也不能认为必须完成整个来回才能恢复。该结果证明这次在不重新写参数、不换连接的情况下后续路线恢复，尚不能区分参数延迟生效、路线切换时加载参数或其他内部状态变化；也不证明阶段切换后首条路线已修复。禁止据此在正式流程中自动插入空跑或取消其他九项参数。

本地`TCP协议-中文.pdf`的TABLE章节只说明读写报文及回执，没有提供220/600系列寄存器定义或参数应用/刷新指令。第13页说明`collisionWarning=0`表示没有触发防撞停车，不能用来排除防撞减速；`min_obs_slow_down_vel`是障碍物减速最低接受速度，不是当前生效限速，`freedetect`是前方路线通行检测距离。测试现在从既有`getControlState`响应中一并打印这些字段、路线模式/加载状态/序号及停车状态，缺失仍显示“未提供”，不增加查询次数、不改变防撞配置。要确认参数何时应用到当前路线，仍需控制器厂商提供寄存器及应用时序说明。

测试入口默认比较后再写入，容差沿用`MOTION_PARAMETER_READBACK_TOLERANCE`；数值一致时不重写，但仍核对十项回读值。单项重写支持`220/224/600/604/608/60C/610/614/618/61C`，每次只重写一个地址的当前值，其他地址保持不变。`--write-parameters`保留同包诊断，`--force-rewrite-all`保留旧顺序的十项重写。`--write-profile`直接调用当前定点入口的参数写入函数，默认使用return配置：完整逐项写十项并回读，随后额外单写220并回读，共11次参数写入，无固定等待；用`--profile-name`选择其他参数组。测试入口只在开始准备一次参数（往返模式后续程不重写），定点六箱流程则每条路线都准备一次。所有这些模式互斥。最高速度在1.49～1.5m/s之间显示“接近1.5”，并保留实际数值。

`0x211=0`之后会读取并记录实际位姿和目标位姿的误差。定点模式默认只记录误差，不因位置或yaw偏差阻断抬叉、降叉或下一路线；`configs/fixed.py`中的`ENFORCE_ROUTE_ARRIVAL_POSITION`设为`True`时才启用位置校验阻断。位姿读取失败、急停或控制器明确错误仍会停止流程。

`USE_PLACEMENT_ANCHOR_CORRECTION`保留为定点模式同排放货补偿的兼容总开关，同时受主`configs/layout.py`的`paired_box_spacing_compensation.enabled`控制。第1/3/5箱使用扫描结果、`box_layouts`和`turnaround_box_geometry_by_box`生成的理论点；第2箱只继承第1箱放货横向残差，第4箱继承第3箱，第6箱继承第5箱，配对由主配置的`predecessors`维护。复用正式流程的残差投影和平移算法：前箱降叉后实际20点相对目标的误差投影到车厢横向，再整体平移同排后箱16/17/18/20，保持yaw和相对几何；不继承纵向误差，不跨排累计。`include_point20_arrival_error`控制是否计入停车误差，`max_abs_inherited_offset_m`限制继承量，当前为±0.05m。定点模式不做取货修正、不读取视觉误差，视觉残差始终为0。

终端显示同排放货残差、实际继承量和限幅情况；每条下发路线仍完整打印节点ID、坐标、`route_type`、`point_type`、货叉高度和线段类型。正常参数写入/回读提示不打印，核对和异常报错继续执行。JSON日志记录同排残差及补偿前后点位。

## 当前正式入口

完整行为及坐标填写见本文“3. 全局地图六箱”。正式模式为handshake_turnaround
或manual_turnaround，两者共享扫描布局和运动参数；确认后对齐扫描车厢yaw。
正式入口只允许global_map，拒绝camera_turnaround，不订阅取货坐标或误差JSON。

各阶段参数仍在configs/motion.py 的 fixed_route_parameters：approach用于2→29，loading_route2用于进库，
return用于前五箱倒退，final_return用于第六箱20->57。节点速度可选，缺失/None不写2F0，
非法值在启动前拒绝；实际速度仍受220、转向和减速等约束。独立fixed_main保留自己的配置。

prepare_placement_tasks按本次扫描前左角、车厢方向、point20_base、box_layouts及
turnaround_box_geometry_by_box生成六箱16/17/18/20；本次车外1.35m偏移不改变这些点。
active_box_layout保持three_rows_two_cols，operation_mode保持normal，standalone_box_index为0。

模块入口为main.py；workflows/turnaround.py执行正式流程；runtime.py维护阶段握手窗口；
core/configuration.py校验地图坐标和模式；turnaround_preview.py提供不连接设备的预览。

## 车厢局部定位模式（历史实验，非正式入口）

此节保留历史实验说明。当前main正式六箱拒绝carriage_local；仅保留独立实验代码，
配置校验须明确experimental=True。不能只修改localization_mode后从正式入口启动。

`configs/operation.py` 中 `localization_mode="global_map"` 是默认方案，原有路线保持原样。
设置为 `"carriage_local"` 后，仍沿用 `manual_turnaround` 的人工取货确认，或
`camera_turnaround` 的外部握手与取货误差补偿。每箱确认取货后从动态节点2用
全局 TABLE 路线到达车厢外入口切换点；
每箱在该点停车，用主 `getLaser` 2D 雷达重新拟合前墙和侧墙，再经 1202
低速闭环倒车到局部 POINT_16、17、18、20。放货后正向经过本箱的引导点，
返回本次接管时记录的局部入口位姿，停车并释放 1202，下一箱重新建立局部定位。
第六箱退出后继续使用现有全局节点 57 收尾路线。

局部原点是车厢封闭前墙的左角，`+x` 指向车门，`+y` 指向右墙。
车辆车头朝门口，倒车进库时局部 `x` 递减，车头局部 yaw 约为 `0`。当前布局的
`point20_base` 及“前后/横向”偏移沿该坐标的正方向直接复用；
局部定位模式会将当前配置的首箱基准和箱位布局转换到车厢局部坐标；具体值以 `config.py`
的 `point20_base` 和 `box_layouts` 为准，不应依赖固定示例数值。
POINT_16/17/18 是入口引导点，后排箱的这些点可能在车门外；
POINT_20 必须在车厢纵向范围内，所有点必须满足横向边界检查。
局部控制误差只使用 2D 雷达拟合出的位姿，不读取全局地图位姿。

局部目标点从现有每箱进库任务投影得到，保留相机取货补偿和同排后箱继承；
局部行驶中不使用全局地图位姿计算控制误差。启用前必须填写及验证：

- `carriage_local.global_entry_pose`：车厢外全局切换点 `(x, y, yaw)`；
- `carriage_local.control.wheelbase_m`：实测的等效转向轴距；
- `carriage_local.loaded_half_width_m/loaded_front_m/loaded_rear_m`：载货状态下相对底盘定位点的包络尺寸；缺失时禁止启用；
- `carriage_local.laser_extrinsic`：默认读 `scan_link.laserOffset`，如不准则填写实测 `(x, y, yaw)`；
- `carriage_model.length_m/width_m`：车厢内壁尺寸，并核对入口雷达能同时看到前墙和至少一侧墙；
- `carriage_local.wall_fit` 和 `carriage_local.control`：拟合门限、扫描超时、运动脉冲、速度、舵轮速度、停车容差及超时须在仿真和现场逐项标定。

任一帧雷达定位质量不足、位姿突跳、底盘报错、航向误差超限或单段超时，
局部执行器会发送零速度并终止流程，需要人工排查；失败后不会自动继续全局路线。
该功能目前仅通过离线模拟测试，
尚未完成实车标定；特别要确认 1202 `wheelTheta`/`thetavel` 的转向约定、
通信周期和失联停车行为。

离线测试：

```bash
cd /home/neardi/ws_livox/src/agv_base_driver
PYTHONPATH=. pytest -q test/test_carriage_local.py test/test_turnaround_workflow.py test/test_main_preflight.py
```

## 远距离车厢模型扫描

`fixed_model` / `fixed_model_slope` 每次扫描自动保存原始二维点云到
`FirstAutoTestV8/logs/scan_captures/carriage_scan_*.json`；配置了 `log_dir` 时，
保存在该目录下的 `scan_captures/`。相机、人工确认和独立定点入口共用此保存逻辑。
文件时间为UTC，每次独立留档，不自动覆盖或删除旧记录，终端和运行日志会记录保存路径。
JSON包含未经过ROI筛选的原始扫描距离及角度参数、雷达外参、逐帧地图位姿、扫描配置和拟合结果。
预先丢弃的帧单独存入 `discarded_frames`；读取位姿失败的帧保留在 `incomplete_frames`。
扫描失败或Ctrl+C也会保存已采集的数据。文件兼容现有 `diagnostics.plot_scan` 和
`diagnostics.compare_captures`，无需为了保存数据额外启动采集程序。

独立定点模式取货仅经过23/24前置点，不使用26/27或排间预备点移动。
首箱为 `2→9`、`9→24→5`；后五箱为 `5→23/24→取货点`、`取货点→23/24→5`。
进库保持 `5→16→17→18→20`，前五箱放货返回 `20→18→17→16→5`，末箱 `20→57`。
当前首箱偏移为前后0.80m、横向0.55m、yaw偏移0°；相机入口以定点配置为准。
扫描前和放货后的工作高度均为3cm，载货路线高度8cm；旧通用路线高度 `FORK_HEIGHT` 保持4cm。
相机正式入口复用定点的首箱偏移和位置计算方向；定点默认固定地图负X/负Y。
人工确认入口仍沿用扫描方向。

默认 `carriage_detection_mode="fixed_model"` 使用平地快速固定模型流程；需要恢复现场旧流程时改为
`legacy_corners`。新模式不再
要求四个后角都可见，而是融合多帧二维扫描，拟合固定尺寸的前墙和至少一侧墙。
平地模式不做 roll/pitch 展平；置信度不足时停止，不回退到旧角点。

二维点云直接使用原始 TABLE 0x100 位姿和 `scan_link.laserOffset` 转换到地图，
不再应用额外的二维扫描地图补偿；实际扫描和离线诊断使用同一转换。

定点和非定点入口共用 `carriage_yaw_source="left_wall"`：三墙模型仍负责角点、尺寸和质量校验，
路线车厢航向改用经过物理前左角的左墙独立拟合结果，多帧采用圆周平均，方向从前端指向开口。
左墙有效点或覆盖不足时要求重扫；设置为 `"model"` 可恢复三墙综合航向。
扫描日志记录两种航向、差值、最终来源及左墙拟合质量，角点不会因为切换航向来源重新移动。
旧 `legacy_corners` 扫描同样按此配置选择左墙方向或两侧墙综合方向。

航向来源与位置旋转分别控制：人工确认入口的 `turnaround_use_yaw_correction` 保留原值；
相机正式入口与独立定点共用 `PLACEMENT_OFFSETS_FOLLOW_YAW=False`，
按固定地图方向生成摆放坐标。
POINT_20航向使用选定车厢yaw并叠加现有yaw偏移，16/17/18航向仍由相邻线段决定；
同排放货残差沿选定车厢yaw的横向投影，不改变已有配对、限幅和补偿开关。

平地 `fixed_model` 直接从控制器读取：

- `scan_link.laserOffset`：雷达相对车体的平面 `x/y/yaw`；
- TABLE `0x100`：地图位置和 yaw；
- 平地不读取 `getAgvStatus.data.posture`，直接按旧版二维扫描使用 `roll=0°/pitch=0°`；
  因此控制器姿态字段缺失不会中断平地车厢检测。

`fixed_model_slope` 必须显式切换，要求实时 `posture`，并使用独立的本次平地零点和
2D 雷达有效高度。未将 `slope_compensation_verified` 改为 `True` 前只生成候选结果，
不会把 POINT_20 交给路线。

`carriage_model.length_m/width_m` 必须手动填写车厢内壁尺寸；当前配置为
`4.2 x 2.1 m`。二维雷达只能识别扫描平面实际命中的结构，门框、货物或
坡度造成的遮挡不会被软件补回。当前 ROI 配置为角度 `-30°~+30°`、距离
`0.5~15 m`；
直接扩大视野可能让杂线占满 RANSAC 候选集，必须使用同一批原始扫描对照验收。
扫描成功诊断会记录地图角点和 `front_left_sensor_xy`，后者用于同站位比较，
不是第二套驾驶坐标。安装倾角须独立测量，不能将底盘姿态直接当成雷达安装外参。

启动方式：

```bash
# 在本文顶部指定的源码目录，加载ROS环境后执行（二选一）
/usr/bin/python3 -m FirstAutoTestV8.main
/usr/bin/python3 FirstAutoTestV8.py
```

建议先在仿真或断开驱动输出的环境中验证，再连接真实 AGV。

六箱任务由扫描得到的第1箱 `POINT_20`、车厢 yaw 和 `box_layouts` 生成。每箱确认取货后
从实时动态节点2进入车厢，不调用原地掉头；六箱均走
`2->16->17->18->20`，六箱节点顺序一致，不使用15点。
放货后按反向节点顺序返回本箱动态节点2；第六箱按最终退出路线收尾。
地图坐标的 `y` 不能直接当作车辆左右方向；启用车厢 yaw 转换时，横向偏移按扫描车厢轴
转换到地图坐标。

## 全局地图六箱调头的代码边界

正式模式为handshake_turnaround和manual_turnaround，完整交接顺序见顶部第3节。
扫描后先从实际点2直行29；每箱收到取货确认后，确认停车和路线空闲，再对齐扫描车厢yaw。
读取全新全局位姿作为点2；第1～4箱进库2->16->17->18->20，第5、6箱进库2->17->18->20。
前4箱退出经16，第5箱退出20->18->17->30，第6箱保留20->57。第5、6箱2->17及第5箱17->30均为直线类型0。

旧相机坐标、视觉误差、同排继承实现只在实验或独立定点代码中保留，正式流程不调用。
下文箱内几何与TABLE参数仍是共用工具；后面的视觉协议内容是历史实验资料。

### POINT_16/17/18/20 的生成

当前全局六箱先使用已有墙线和 `point20_base` 确定首箱基准，再按 `box_layouts` 生成刚性局部布局（详见本文末节）。独立定点及旧入口保留原计算。POINT_16/17/18 根据
`turnaround_box_geometry_by_box` 按箱号生成；完整六箱流程优先使用该表，旧的
`turnaround_box_geometry` 只作兼容回退。手动与相机模式共用这套基础几何，不需要手工维护
每箱的地图坐标。

当前六箱 POINT_16/17/18 生成代码固定使用扫描得到的 `CarriageAngle`；
`turnaround_use_yaw_correction` 是兼容配置，不能据此认为关闭后当前算法会改为地图轴：

```text
carriage_forward = (cos(CarriageAngle), sin(CarriageAngle))
carriage_right   = (-sin(CarriageAngle), cos(CarriageAngle))
```

纵向距离沿 `carriage_forward`，横向距离沿车厢横向轴。因此车厢角度非零时，横向
修正会同时产生地图 `dx` 和 `dy`，不能把地图 Y 直接理解为车辆左右。

箱位 POINT_20 的布局偏移按扫描车厢轴转换。16/17/18 的 yaw 按驶向下一节点的路线方向反向计算，
POINT_20 保留箱位 yaw。相机运行补偿对当前箱相关点位作刚性平移，不修改 yaw。

第二箱不再生成POINT_15，不需要15点几何参数。任务和日志中的可选 `point_15` 字段
仅保留旧数据兼容，当前六箱均为 `None`。

### loading_route2 TABLE 参数地址

手动和相机掉头流程进入车厢时都会写入 `fixed_route_parameters.loading_route2`。下表是
`route_control.py` 中的 TABLE 地址映射；具体数值以 `config.py` 当前配置为准：

| 参数 | TABLE 地址 |
|---|---:|
| 最大速度 | `0x220` |
| 最大转向角时线速度 | `0x224` |
| 基本加速度 | `0x600` |
| 基本减速度 | `0x604` |
| 舵轮加速度 | `0x608` |
| 最大减速距离 | `0x60C` |
| 一级减速距离 | `0x610` |
| 一级减速速度 | `0x614` |
| 二级减速距离 | `0x618` |
| 二级减速速度 | `0x61C` |

## 历史视觉联动实验资料（不适用于当前正式六箱）

以下至“扩展到多个卡位”为旧camera_turnaround实验说明；其中历史“正式”字样、
旧启动示例和补偿开关不再适用于main入口，以顶部第3节为准。

### 视觉联动协议

双方使用 `/agv/navigation_status`，消息类型为 `std_msgs/msg/String`。视觉侧对每箱
严格按照“误差 JSON -> `ok`”发送。本程序按 `cycle` 缓存 JSON，收到对应 `ok`
后才使用；旧箱号、乱序箱号和冲突重复消息不会用于补偿。JSON 缺失或无效时，
等待 `message_timeout_s` 后按零补偿继续，不阻断已完成的取货。

```json
{
  "protocol": "RACK_PICKUP_MOTION_ERROR_V1",
  "cycle": 1,
  "row": 1,
  "column": 1,
  "rack_name": "r11",
  "planned_pickup_pose": [0.0, 0.0, 0.0],
  "actual_pickup_pose": [0.0, 0.0, 0.0],
  "lateral_error_m": 0.02,
  "longitudinal_error_m": 0.0,
  "heading_error_rad": 0.0,
  "lateral_positive_direction": "pickup_facing_left"
}
```

本程序当前严格使用
`actual_pickup_pose[1] - planned_pickup_pose[1]` 作为放箱补偿误差；不计算欧式距离，
也不让地图 X 误差参与当前箱补偿。协议中的 `lateral_error_m` 保留为视觉坐标系
横向投影值，只用于日志对照。纵向和航向误差仅校验、记录，不用于改变纵向位置或 yaw。

### 当前箱的取货横向补偿

现场定义 `(-sin(CarriageAngle), cos(CarriageAngle))` 为 `carriage_right`。车厢侧先
计算地图Y误差，再取反：

```text
map_y_error_m = actual_pickup_pose.y - planned_pickup_pose.y
requested_right_offset = -map_y_error_m
applied_offset = clamp(
    requested_right_offset,
    -carriage_left_limit,
    +carriage_right_limit,
)
map_offset = applied_offset * carriage_right
```

正 `applied_offset` 表示向车厢右侧移动，负值表示向车厢左侧移动。当前箱的
POINT_16/17/18/20 加同一个 `map_offset`，补偿不会写回基础任务，也不会直接累计
到下一排。

每箱默认限幅配置为：

```python
{"carriage_right": 0.05, "carriage_left": 0.01}
```

即向车厢右侧最多补5 cm，向车厢左侧最多补1 cm。运行前必须根据现场安全空间
确认该限幅。

### 同排后一箱继承前箱最终残差

只在 `camera_turnaround + active_box_layout="three_rows_two_cols"` 生效，传播关系为：

```text
第1箱 -> 第2箱
第3箱 -> 第4箱
第5箱 -> 第6箱
```

不跨排传播。前箱降叉后读取实际 POINT_20，并计算：

```text
视觉残差 = 原始地图Y误差 + 已应用的反向补偿
停车误差 = (实际POINT_20 - 补偿后目标POINT_20) 投影到 carriage_right
前箱最终残差 = 视觉残差 + 停车误差
后一箱继承量 = clamp(前箱最终残差, -0.05 m, +0.05 m)
```

偶数箱的固定处理顺序为：

```text
原始理论任务
-> 继承同排前箱最终残差
-> 应用本箱自己的视觉补偿
-> 生成并校验TABLE路线
```

例如第一箱货物向车厢右侧偏5 cm，只能向左补1 cm，且实际 POINT_20 又向右停偏
0.5 cm：

```text
视觉残差 = 5.0 - 1.0 = 4.0 cm（向右）
停车误差 = 0.5 cm（向右）
第一箱最终残差 = 4.5 cm（向右）
第二箱先向右继承4.5 cm，再叠加第二箱自己的视觉补偿
```

### 补偿开关（联调前必须确认）

两个开关相互独立：

```python
"pickup_lateral_compensation": {
    "enabled": False,  # 当前关闭取货视觉补偿
    "error_source": "map_y",
    ...
},
"paired_box_spacing_compensation": {
    "enabled": True,   # 当前开启同排残差继承
    ...
},
```

如果需要先跑纯理论点，两个都设为 `False`；基础路线和中心距确认后，再把两个都设为
`True` 进行补偿联调。当前只关闭第一个、打开第二个：取货误差JSON不被消费，
当前箱不做视觉平移，后一箱仍继承前箱放货停车横向残差。修改配置后需要重启程序。

若只想验证当前箱视觉补偿、不验证同排继承，可以设置：

```text
pickup_lateral_compensation.enabled = True
paired_box_spacing_compensation.enabled = False
```

### 历史实验启动示例（正式入口已禁用）

视觉侧终端：

```bash
cd ~/agv_rack_nav_test/nav_lift_test
conda deactivate
source /opt/ros/jazzy/setup.bash
/usr/bin/python3 -u c9_ros2_pickup_bridge.py --row-rack-counts 2,2,2
```

车厢侧终端：

```bash
cd /home/neardi/ws_livox/src/agv_base_driver/agv_base_driver
source /opt/ros/jazzy/setup.bash
/usr/bin/python3 -m FirstAutoTestV8.main
```

以上直接运行源码，不要求重新构建工作空间。不要用 `PYTHONPATH=.` 覆盖ROS环境，
也不要同时启动两个车厢侧实例，否则双方都会订阅同一握手消息。

### 现场日志和故障判断

正常联动重点查看：

```text
[第N箱拍照补偿]       原始误差、请求方向、实际限幅值、POINT_20前后位置
[同排间距估算]        奇数箱视觉残差、POINT_20停车误差、最终残差
[同排间距补偿]        偶数箱继承量、地图dx/dy、继承前后中心距
[第N箱路线校验]       实际TABLE编码的16/17/18/20
```

设置 `terminal_log_level="debug"` 可显示完整路线逐点和补偿前后四点。运行记录默认
写入本模块 `logs/`（也可通过 `log_dir` 指定），其中保存规划点、实际点、补偿信息
和最终 TABLE 编码点，可用于确认“算出了补偿但路线没有真正下发”的问题。

常见现象：

- 只收到 `ok`、没有 JSON：等待最多2秒，当前箱按零视觉补偿继续。
- 当前箱未修正但偶数箱发生移动：检查两个 `enabled` 是否只关闭了第一个。
- 地图 x 也有少量变化：车厢角度非零时属于沿车厢横向轴平移的正常结果。
- 方向与现场相反：先核对日志中的 `carriage_right_axis` 和 CarriageAngle，不要直接
  根据地图 Y 判断左右。
- TABLE 点与计算点不一致：下发前一致性校验会禁止启动该路线，应保留完整日志。

### 测试

```bash
cd ~/ws_livox/src/agv_base_driver
PYTHONPATH=. pytest -q test/test_turnaround_workflow.py test/test_main_preflight.py
```

覆盖内容包括正负误差、左右限幅、不同车厢角度、缺失 JSON、乱序/冲突消息、
刚体平移、POINT_20 停车误差、同排继承顺序、六箱统一节点顺序和最终 TABLE 编码。

### 扩展到多个卡位

当前掉头流程可以作为单个卡位的“局部装货执行器”。扩展到十几个卡位时，建议在
外层增加卡位调度：每个卡位配置 `approach_pose`、`scan_pose`、`exit_pose` 和允许
的车厢扫描区域；到达扫描点后动态得到该车厢的 POINT_20 与 CarriageAngle，再
调用同一套六箱流程。切换卡位时必须清空上一车厢的视觉消息和同排残差缓存，不能
把第一个车厢的误差传播到下一个车厢。

## 单箱测试

正式入口不再支持独立单箱参数；`standalone_box_index` 仅保留配置键并必须为 `0`。

也可以使用模块方式启动：

```bash
python -m agv_base_driver.FirstAutoTestV8.main
```

## 动态车厢地图单箱流程

将 `CONFIG["workflow_mode"]` 设置为 `"dynamic_single_box"` 后，程序执行一次单箱动态地图闭环；默认的
`"six_box"` 模式不变。动态流程要求在 `dynamic_single_box` 中填写全局地图的建图进出路线点，点位格式为：

```python
{
    "node_id": 101,
    "pose": (1.0, 2.0, 0.0),
    "route_type": 0,
}
```

程序会记录当前全局地图和建图开始位姿，调用 `buildAMap`，按全局地图路线进出车厢，然后严格按
`saveBuildMap -> getMapData -> endCreateMap` 保存临时地图。切换临时地图后使用 `initPos` 初始化到
`(0, 0, 0)`，在临时地图中扫描并执行一次 `POINT_16/17/18/20` 单箱路线。完成后切回原全局地图，恢复
建图开始位姿并确认切图成功，最后删除临时地图。

`dynamic_single_box.pickup_mode` 支持 `manual` 和 `camera`。异常时不会删除临时地图；如果切图恢复或
删除失败，流程进入 `FAILED`，保留现场地图和日志，避免下一箱在未知地图状态下自动开始。

## 六箱共享临时地图批次（轮式里程计改造）

当前动态批次默认`map_dimension="3d"`，通过`buildMap3d/saveMap3d/get3dMaps/stopBuild`管理三维地图，
保存配套二维投影供原路线流程使用。切图时启动三维定位并核对六维位姿，恢复时保留原全局的二维或三维定位模式。
独立原地测试入口：`python3 -m agv_base_driver.FirstAutoTestV8.diagnostics.map3d_stationary ws://192.168.31.7:6060 --verify-localization --delete-test-map`。
完整命令及验证边界见建图指南。下文二维保存接口仅为`map_dimension="2d"`兼容模式。

动态批次仍然只建图、切图和扫描一次，六箱完成后恢复全局地图并删除临时图。
当前 `mapping_control_mode="wall_distance"` 已改为读取TABLE `0x60` 的轮式x/y/yaw，
不再积分速度。当前明确执行四段：S→A按实时2D前墙距离到2.1m；A→S按实时雷达退回初始墙距；
到S停车并记录外移轮式参考、停用雷达；S→C继续倒车2.7m；C→S前进回到外移参考。
四段保持当前前进或倒车方向进行小幅转向纠偏。位置/航向参考偏差只记录或触发纠偏；
雷达短暂断更先限速过渡、持续断更停车等待恢复；绝不使用轮式预测墙距宣布到A或回到S。

2026-10-16旧版曾以一次错误初始墙距和轮式预测误报A完成。当前初始墙距及跳变重捕获须多帧稳定，
到点须多个不同雷达帧确认，不再以未校准轮式位移筛选雷达。进库距离保护按用户要求关闭；
故障停车、反馈看门狗、无进展和段超时保留。新四段版尚未实车验收，轮式距离比例仍待现场测量。

距离、纠偏参数、只读诊断、分段验证、SSH同步和回退的完整说明见
[MAPPING_WHEEL_GUIDE.md](MAPPING_WHEEL_GUIDE.md)。原有navigation/TABLE备用建图模式保留。
旧的S/C墙距、straight_line_mode和odom_correction_gain不参与新的轮式控制。

```bash
cd /home/neardi/ws_livox/src/agv_base_driver
# 只读轮式位姿，不发送任何运动或参数写入命令。
PYTHONPATH=. python3 -m agv_base_driver.FirstAutoTestV8.diagnostics.wheel_odometry ws://192.168.31.7:6060
# 会建图并运动：S→A、A→S、S→C、C→S分别停车确认。
PYTHONPATH=. python3 -m agv_base_driver.FirstAutoTestV8.main ws://192.168.31.7:6060 --stage create-map --session /tmp/dynamic_box_session.json --mapping-confirm-segments
```

`wall-test/switch-map/run-six/restore-global/delete-map/full`分阶段入口保留。
`wall-test`仍是原来的只读ROS /scan二维前墙诊断；其静止成功不代表四段运动已经验证。
临时地图保存和切换失败仍进入恢复逻辑，保留地图供现场排查。
保存后现增加完成确认轮询：目标地图列出且可读后才结束建图，完整记录保存响应；
数值错误码1不会被当成True成功。详见建图指南的“地图保存完成确认”。

### 每节点2F0速度实验：return_to_28_test（2 ↔ 28）

之前同一连接内28→2首程0x40最高1.0m/s、后续程达到约1.5m/s的测试，对应
`return_to_28_test.py`，不是执行30→31→32的`speed_test.py`。
默认当前点2→28，`--return`是当前点28→2，`--round-trips 2`连续执行四程。
每程起点使用当时读取的实际位姿，保持读取到的货叉高度；车辆需已在相应起点，
程序不会先驶往起点。

可选节点速度与全局参数统一放在`configs/fixed.py`的`ROUTE_PARAMETERS`中，
旧的`RETURN_TO_28_TEST`独立配置已经移除。默认读取`return`组：

```python
ROUTE_PARAMETERS = {
    # 其他阶段……
    "return": {
        "节点速度": 2.0,
        "最大速度": 1.7,
        # 其余九项全局参数……
    },
}
```

不加`--node-speed`时读取该组可选节点速度；省略、注释或设为`None`则不写2F0。
配置有效节点速度时，在每个节点属性的`0x251`提交之前插入
`{"address":"2f0","len":4,"type":"float","data":[2.0]}`。
每程起点、终点均写相同正值，往返时也如此。`float/4字节/m/s`及终点同值
是实验采用的格式，本地协议没有2F0定义；现场固定220=1.5时，2F0分别设1.0/1.5，
观察到速度分别跟随到约1.0/1.5。定点六箱入口现在也读取各阶段的节点速度。

`--node-speed 1.0`只是本次运行临时覆盖节点速度，不修改文件；`--no-node-speed`
本次不向节点写2F0，也不修改文件。这两个选项不能同时使用。
只读检查和准备九项参数模式始终不发送路线。启动时打印节点速度来源和值。
独立测试可以用`--no-node-speed`禁用以做对照；定点六箱流程要求每组提供有限正数。

原有十项仍只映射220/224/600等十个全局地址，节点速度随每程路线下发。
例如从2点一个来回：先按模式处理十项全局参数，再下发2→28的两个节点
（每个节点带2F0），到站后再下发28→2的两个节点（也各自带2F0）。

先离线查看首程完整TABLE报文（起点示例坐标、货叉高度0仅供预览）：

```bash
cd /home/neardi/ws_livox/src/agv_base_driver
PYTHONPATH=. /usr/bin/python3 -m agv_base_driver.FirstAutoTestV8.return_to_28_test --force-rewrite-all --round-trips 1 --dry-run
```

车辆在2点、现场准备好后，使用配置速度执行一个来回，并保存控制台记录：

```bash
PYTHONPATH=. /usr/bin/python3 -u -m agv_base_driver.FirstAutoTestV8.return_to_28_test --force-rewrite-all --round-trips 1 2>&1 | tee /tmp/return_to_28_2f0_config_test.log
```

`--force-rewrite-all`只在开始时重写十项全局参数，同一连接连续跑两程；
只有配置或命令行指定节点速度时，才在每程两个节点中增加2F0。节点速度与220独立下发，允许请求值大于220，以便按本轮
配置验证两者关系；不能据此认定实际车速会超过220或两者有固定优先关系。
如果车辆在28点，加`--return`，第一程就是28→2。只测单程则去掉`--round-trips 1`；
四程测试用`--round-trips 2`。若想只测试全局参数，可显式使用`--no-node-speed`。

实验模式打印每程完整TABLE路线、0x40控制输出速度和0x20反馈速度及各自峰值。
两个来源串行读取，有时间差；读取失败单独记数，不用另一来源补值。
原有连续往返汇总仍统计0x40控制输出；其后新增参数与速度核验汇总，分别显示每程
0x220回读情况、0x40控制输出和0x20反馈的峰值、与目标差值、接近目标的采样次数。
路线写入失败会阻止发送0x250启动位，且不自动重试。

每程自动打印`2->28路线用时=…s`或`28->2路线用时=…s`，往返汇总同时显示各程
用时和已完成各程用时合计。使用单调时钟，从调用路线下发开始，到等待函数确认
路线结束时截止；包含路线下发、启动确认、行驶中的诊断读取及中途急停等待，
不包含此前参数设置、程间准备及结束后的参数/位姿回读。它是程序观察的路线
执行用时，包含通信和轮询检测延迟，不等同于精确物理起步至停车时间。
启动失败、超时或中断只报告已用时，不记作完成用时。只测2→28一程：

```bash
PYTHONPATH=. /usr/bin/python3 -u -m agv_base_driver.FirstAutoTestV8.return_to_28_test --force-rewrite-all
```

确认最大速度时分开检查三项证据：本次是否确实写入0x220并得到成功回执；控制器
0x220回读是否等于目标；控制输出和反馈速度是否接近目标。未写入而沿用已有参数
会明确标注，不报成本次写入成功。每程发路线前强制核对0x220，回读失败或不一致
不发送该程路线；行驶中约每秒及结束后继续检查，报告不一致和读取失败次数，
这些时刻之外是否变化无法由轮询证明。行驶中的诊断异常不自动重写参数或路线。

参数回读容差沿用`1e-5`；速度采样对比使用`±0.01 m/s`，是本测试的比较阈值，
不是厂家精度指标。1.4947～1.4999m/s均接近1.5m/s，不要求浮点采样刚好为1.5000，
也不通过提高设定值凑数。接近目标的采样次数不等于连续保持时间，反馈仅代表
控制器报告值；独立物理车速仍需独立测量。采样对比暂取220和2F0中较小值，作为测试参考而非控制器优先级定义。

2F0随路线整包写入，启动成功可确认该报文得到了成功回执；本地没有按节点查询
已存速度的接口，不能将直接读取2F0暂存地址视为全部节点验证，也不能由220回读
或一次1.5m/s峰值证明2F0的语义。进一步验证可固定220=1.5，在相同路线分别显式
设置`--node-speed 1.0`和`--node-speed 1.5`，比较0x40/0x20是否随之变化，
并向厂商确认逐节点速度查询方式。所有实车测试由现场操作者启动。

原始对照必须显式加`--no-node-speed`（单纯省略`--node-speed`现在会读取配置）。
控制器状态可能跨运行保留，省略2F0不等于
清零，比较时需要记录控制器初始状态，尤其关注第一次发路线的巡航速度。
实验通过并不等于已找到根因或修复正式流程。

离线检查（不连接车辆）：

```bash
PYTHONPATH=. /usr/bin/python3 -m pytest -q test/test_return_to_28_speed.py
```

### 独立直线测试：ID3 → ID28

`straight_3_to_28.py` 单独执行以下路线，坐标属于控制器当前地图，yaw 单位为弧度：

```text
ID3  = (-7.26176, -0.466243, -0.0160024)
ID28 = ( 1.43408, -0.461246, -0.030706)
```

在车辆已定位且处于 ID3 附近时运行：

```bash
cd /home/neardi/ws_livox/src/agv_base_driver
PYTHONPATH=. python3 -m agv_base_driver.FirstAutoTestV8.straight_3_to_28 \
  ws://192.168.31.7:6060
```

只查看参数和路线、不连接车辆：

```bash
PYTHONPATH=. python3 -m agv_base_driver.FirstAutoTestV8.straight_3_to_28 --dry-run
```

也可直接执行 `python3 agv_base_driver/FirstAutoTestV8/straight_3_to_28.py`。
参数在此文件的 `CONFIG["return"]` 中维护，最大速度以文件当前值为准、转向限速 0.65 m/s、
基本加减速度均为 2.0，其他值按本文件配置。脚本按 0830/v14 的顺序从 `0x220`
开始逐项写入全部十个参数，每项等待成功响应，然后下发 TABLE 直线路线并等待完成。
运行期间沿用实际货叉高度；不调用 fixed_main 的分段调速逻辑，不自动重发路线。
最大速度为控制器速度上限；实际速度仍受控制器约束。默认路线等待超时 120 秒，
可用 `--timeout 180` 修改。启动后异常或 Ctrl+C 会尝试软急停，后续重试前需解除软急停。

#### 1.5 m/s 与 1.0 m/s 的对照记录

现场寄存器定义确认 `0x220` 是最小舵角（0度）时的最大线速度，`0x224` 是最大
舵角时的最大线速度。`0x610/614` 是终点一级减速距离/速度，`0x618/61C` 是终点
二级减速距离/速度。这些地址映射与脚本一致。回读上限一致仍不能证明控制器运动时
使用了相同上限。现场用户确认 `0x20` 是反馈速度，`0x40` 的四个float是
控制速度、角度、角速度、叉高。原有测试日志只读取 `0x40` 的第一个值，
该值应称为控制输出速度，不能混作反馈车速。记录器完整读取 `0x40` 的16字节。
`0x40` 的写权限/写入控制效果尚未确认，不能将其当最大速度参数写入。
若220=1.5、40=1.0，控制输出已降为1.0，需要结合舵角、限速、防撞和任务状态查原因；
若40=1.5、20=1.0，需要查输出之后的执行与反馈环节。应比较巡航段，排除起步和到站减速。

同一只读记录器可在现场操作者运行调度软件时观察，不写参数、不发路线、不发急停：

```bash
PYTHONPATH=. python3 -m agv_base_driver.FirstAutoTestV8.diagnostics.speed_trace \
  ws://192.168.31.7:6060 --duration 30 --output /tmp/scheduler_speed.jsonl
```

在 ID3 附近由现场操作者执行脚本对照，临时指定 1.5 不改文件配置：

```bash
PYTHONPATH=. python3 -m agv_base_driver.FirstAutoTestV8.straight_3_to_28 \
  ws://192.168.31.7:6060 --max-speed 1.5 --diagnose-speed \
  --speed-log /tmp/straight_speed.jsonl
```

脚本先逐项写十个参数，再逐项回读，任何回读不一致都阻止下发路线；诊断模式记录
写参数前、写完后、启动后及行驶中的数据。JSONL 保留本连接原始收发报文及阶段，
批量读取 `0x20/40/24`、十项参数和 `0x211`，同时记录 `agvSpeed.x` 及完整
`getControlState`，用于对比外部限速、防撞减速、路线状态及参数是否被覆盖。
只读观察器不能看到调度软件另一连接的原始写入报文，仍需软件导出实际写入清单。

也可用 `--keep-controller-parameters --diagnose-speed` 执行同一条 ID3→ID28 路线，
完全不写运动参数，用来区分参数写入和路线下发的影响；该选项仍会运动。
`--max-speed` 与该选项互斥。`--dry-run` 可与诊断选项一起使用，始终不连接。
日志路径若未指定默认在本模块 `logs/speed_*.jsonl` 下；显式输出路径必须不存在，
避免覆盖前一次对照证据。采样是串行轮询，各来源有时间差，短时峰值可能漏记。

现场定义图把 `0x610`、`0x618` 各显示为两个float：减速距离、减速速度。
`--parameter-layout paired` 按该结构将 `610/614`、`618/61C` 各作为一次
`len=8` 写入，其他六项仍逐项写。默认 `scalar` 保留此前十次单值写入。
`--parameter-order speed-first` 保留220最先写入；`speed-last` 将220移到最后。
这些是现场对照选项，尚未证明可解除1.0m/s上限。先仅改变成对写入方式：

```bash
PYTHONPATH=. python3 -m agv_base_driver.FirstAutoTestV8.straight_3_to_28 \
  ws://192.168.31.7:6060 --max-speed 1.5 --parameter-layout paired \
  --diagnose-speed
```

本命令仍执行 ID3→ID28。若要比较顺序，在同一命令中追加
`--parameter-order speed-last`；每次须由操作者将车辆回到ID3附近。
预览时追加 `--dry-run`，输出 `parameter_writes` 包含实际下发顺序、字节长度和数组。

2026-10-10现场对照：`/tmp/scheduler_speed.jsonl` 中控制输出40最高1.4984882、
反馈20最高1.6356272（包含瞬态）；`logs/speed_straight_20261010_123715_138616.jsonl`
中，paired+speed-first下发后控制输出40最高1.0、反馈20最高1.0285623。
两次十项参数回读均相同，220全程1.5。这证明该次脚本的降速已存在于控制输出端，
成对写减速参数未证明修复。两次getControlState均返回FREE/无活动路径，即使211=1，
因此不能靠其外部限速字段排除TABLE路线内部限速。比较图和摘要保存于
`logs/speed_comparison_20261010_1237.png/.json`。

用现场曾成功的单写220方式对照同一条路线：

```bash
PYTHONPATH=. python3 -m agv_base_driver.FirstAutoTestV8.straight_3_to_28 \
  ws://192.168.31.7:6060 --max-speed 1.5 --write-speed-only --diagnose-speed
```

该模式仅写并回读220；其余九项沿用控制器值，诊断记录它们的实际值，不宣称它们
与文件配置一致。仍会执行ID3→ID28，不写40。`--write-speed-only` 与
`--keep-controller-parameters` 互斥。仅写220恢复速度的触发原因尚未确认，
不能把这次对照选项作为所有阶段切换问题已解决的证明。

2026-10-10的 `logs/speed_straight_20261010_124159_963960.jsonl` 已确认单写220成功：
控制输出40峰值1.5、反馈20峰值1.5836247（包含瞬态）。该次参数写入报文只有220，
不能由此认定任意整组参数切换均已修复。

连续3个往返（6程）由现场操作者运行：

```bash
PYTHONPATH=. python3 -m agv_base_driver.FirstAutoTestV8.straight_3_to_28 \
  ws://192.168.31.7:6060 --max-speed 1.5 --write-speed-only \
  --diagnose-speed --round-trips 3
```

`--round-trips` 支持1至5个往返，同一连接只在第1程前写参数；往返模式自动记录诊断。
车辆须已在3或28点的0.5m范围内，程序按当前位置选择出发端。从28开始则顺序为
28→3倒车、3→28正向，重复3次，最后回28；从3开始则先正向、后倒车，最后回3。
每程用实际位姿作为起点、配置端点作为终点，不调头，沿用实际货叉高度。
反向前，反馈20须连续两次小于等于0.05m/s绝对值；每程结束检查距目标点不超过0.5m，
失败或中断即取消后续路线，路线执行阶段异常仍按原逻辑尝试软急停。
日志中记录 `leg_start/leg_summary/round_trip_summary`，每条诊断带程号；终端显示
各程反馈20、控制40峰值。采样不到时显示“无有效采样”，不会继承上一程峰值。

连续往返实测记录 `logs/speed_straight_20261010_124756_944646.jsonl` 已完成全部6程，
从28点出发并返回28点。通信记录仅一次220=1.5写入；路线交替28→3、3→28共3轮。
六程控制40峰值分别为1.498663、1.4989055、1.5、1.49497、1.4995257、1.4998403m/s；
反馈20峰值为1.5759612、1.6657343、1.6465755、1.6011412、1.6591654、1.6213948m/s，
包含反馈瞬态波动。该结果验证单写220方式在本次正向/倒车中都没有1.0m/s控制输出上限。
图片和摘要在 `logs/speed_round_trips_20261010_124756.png/.json`。
整组参数写入时具体哪个寄存器/处理时序触发1.0m/s输出仍未确认，不能将本结果
推广为所有参数组切换均已修复。

单项写入排查沿用同一条3↔28路线，不更改参数数值：

```bash
PYTHONPATH=. python3 -m agv_base_driver.FirstAutoTestV8.straight_3_to_28 \
  ws://192.168.31.7:6060 --max-speed 1.5 --write-speed-only \
  --round-trips 3 --probe-register 600
```

第1程前只写220=1.5，作为基准；第1程停稳后、第2程前，读取600当前值，
单独重写同一数值并核对回读。之后不再写参数，完成余下五程并返回出发端。
不读取文件CONFIG的600值来覆盖现场值，不写20或40。
`--probe-register` 可选224、600、604、608、60C、610、614、618、61C，
每次只选择一个；必须同时指定`--max-speed`、`--write-speed-only`及至少2个往返。
第1程若未采样到设置速度的95%，程序取消单项重写及后续路线，避免把未建立的基准
用于比较。读取值无效、写入失败或回读不符也会取消后续路线。
该门限只判断本次对照是否具备基准，不证明所有运行时刻都达到目标速度。

日志记录`parameter_probe`及写入前后采样，随后每程单独汇总20反馈和40控制峰值。
可比较第1、3、5程（相同方向）与第2、4、6程，判断降速是否出现在单项写入之后、
是否在下一条路线恢复。如果没有复现，只说明这一项在此次条件下未单独触发；
不能排除多项写入组合、路线切换或控制器内部状态的影响。
加`--dry-run`可离线预览，所有运动测试仍由现场操作者执行。

已有五组原始速度日志中，十项参数读值始终相同（220=1.5、224=0.65、
600/604=2、608=1、60C/610=1.2、614=0.5、618=0.3、61C=0），
但整组写入两次最高控制速度为1.0，调度软件和单写220运行接近1.5。
所以参数回读差异无法解释这些实测结果，具体写入副作用仍需上述单项对照或
调度软件真实写入报文。[speed_224.txt](../../../../reports/history_speed/speed_224.txt)中单独重写224后控制速度曾达到1.4985；
这是较早的40采样记录，不能作为20反馈速度或所有条件下排除224影响的证明。


## 可选 MID360 动态 ROI 任务旁路

两套六箱入口均支持 `MID360_DYNAMIC_ROI_TELEMETRY=1`，发布最终实际进库路线的 P18/P20、箱号和阶段。
未设置时无新连接或 ROS 依赖；启用时使用独立只读地图查询及私有 ROS Context，不改路线、速度或货叉控制。
检测板卡另需启动 mid360_dynamic_input.py；实际动态缩框默认关闭，完成雷达坐标与定位更新语义核验前只能预览。
正常放货完成转 return 恢复固定范围；异常退出发布 fault 或由任务心跳超时触发检测故障。


> 本页当前六箱说明核对来源：`main.py`、`workflows/turnaround.py`、`core/configuration.py`、`config.py` 和 `configs/rotation.py`。实际部署和定位效果以现场核对为准。


## 全局六箱：第一箱墙线锚定与固定局部布局

当前全局六箱复用本次扫描已经完成的拟合，不再增加墙面拟合。前墙取通过质量检查的三墙模型前墙；侧墙取既有左墙TLS结果的位置及方向，多帧在公共截面汇总位置。第一箱由向内平移的两面墙线交点确定：`point20_base.前后偏移` 为首箱定位点到前墙的垂距，`横向偏移` 为到基准侧墙的垂距，单位米。

第2～6箱仍将 `box_layouts` 中相对第一箱的前后/横向距离，按同一个扫描车厢yaw旋转平移；旋转保持箱间局部间距和平行关系。两面墙略不垂直时，只有首箱同时按两面墙垂距锚定，后续箱以固定刚性布局为准，不逐箱求两条墙距线交点。后续箱实际墙距会输出供核对，不应等同于配置局部坐标。地图Y也不能直接解释为距侧墙的距离。

首箱完整墙线缺失、法向无效或两墙夹角不满足现有正交容差时，全局六箱在行驶前拒绝生成路线。独立定点和旧实验入口保留原计算。诊断 `wall_anchored_base` 保存首箱基准、墙线与反算距离；扫描原有 `point20_construction` 保留原模型偏移记录用于对照，正式全局六箱的基准以 `wall_anchored_base` 为准。离线几何验证不代表实车停靠精度。
