# 动态三维建图：实时雷达进退库、轮式里程计库外往返

## 当前默认三维地图

`dynamic_single_box.map_dimension="3d"`。运动仍为S→A→S→C→S，二维雷达只判断进退库墙距；地图改用三维点云建图。定点扫描和六箱几何算法未改。

地图生命周期为：记录原地图和原定位模式 → `buildMap3d`并确认`statuCode=5` → 四段运动 → `saveMap3d` → 等待`get3dMaps`列出新图 → `save2dProjection`并确认同名投影可读 → `stopBuild`并确认退出 → `startLocation3d`启动临时图定位 → `initPos3d`按保存时的六维位姿初始化并核对 → 六箱 → 恢复原地图和原定位模式 → 删除临时三维图及投影并验证两者均消失。

三维建图时`inbuildmap`仍可能为false，不能用二维标志阻断运动。板卡实测三维建图状态为5、三维定位为6。刚结束建图后没有定位进程，单独`switchMap3d`返回成功不表示定位已运行；此时用`startLocation3d`。已有三维定位进程时可快速切图。初始化成功还须核对实际地图、运行模式与位姿。

原全局若运行二维定位，保存`0x100`位姿，退出三维定位后用普通`switchMap`启动二维定位并初始化；原全局若是三维定位，保存完整x/y/z/roll/pitch/yaw并按六维恢复。二维运行时SSE里的yaw可能是缓存，不能混作当前二维航向。临时图初始化也不硬写零，而使用建图最后实测的三维位姿。

现场实测`delMap`可删除新建三维地图及同名二维投影；只有原全局恢复确认后才能删除。旧二维session不能混入三维流程，需重新`--stage create-map`。运行中断在车未回S时，不会把原S位姿强行写回；停止建图后留待现场重新定位。

### 单独原地验证三维地图

已撤回二维自动重定位分支。原地测试只使用记录位姿恢复（默认，兼容`--restore-mode saved-pose`）。开始时必须已有有效全局定位：记录原地图名、定位模式和地图位姿；三维定位保存x/y/z/roll/pitch/yaw，二维定位保存x/y/yaw。原地建图、验证临时图后，回到原全局地图，把记录位姿作为初始化位置并核对恢复结果。这里记录的是地图位姿，不是0x60轮式位姿，也不是全地图自动搜索。若原来运行三维定位，恢复后仍是三维定位；不会为搜索位置改用二维定位。`--relocalize-before`和`--restore-mode auto`已移除，命令白名单禁止`globalLocalize`及`relocalize`。

本方法要求测试前定位正确、车辆原地不动；完整运动流程则要求先实际返回起点。不能通过回写旧坐标使未知物理位置自动恢复。如果没有有效定位，先在车载界面完成全局定位，再运行测试。测试期间检测到车辆移动时，不在异常恢复中把起点位姿写回未知位置。

```bash
cd /home/neardi/ws_livox/src/agv_base_driver
# 沿用已有定位，结束后按记录位姿恢复
PYTHONPATH=. python3 -u -m agv_base_driver.FirstAutoTestV8.diagnostics.map3d_stationary ws://192.168.31.7:6060 --global-map 1013_1 --hold 5 --restore-mode saved-pose --verify-localization --delete-test-map
```

终端默认只显示中文阶段及最终通过/失败结果，已确认忽略的历史码10032/10060不再提示。详细请求、响应、事件与异常堆栈自动写入`/tmp/agv_stationary_3d_details.jsonl`，可用`--log-file`指定路径，用`--verbose`恢复协议输出。每次运行有独立run_id，启动时把上次详细日志移入同目录的`agv_stationary_3d_details_history/`，并重置本次状态文件`/tmp/agv_stationary_3d_details.status.json`。状态只记录本次结果及当前未解除问题；恢复全局定位后清掉当前异常提示，但本次测试失败仍记为failed，不冒充测试通过。读取脚本按状态文件的run_id过滤，只读本次摘要，不重放旧终端日志和历史traceback。历史日志仅归档，未执行控制器故障寄存器清除。

最终成功仍包含`STATIONARY_3D_TEST_PASSED`；脚本失败退出码为1，不再默认将完整traceback刷到终端。

该入口检查停车和路线空闲，无预对齐、货叉和运动命令；单独验证三维建图、保存、投影、临时图定位和原定位恢复。命令白名单阻止下发行驶或TABLE写入。省略`--verify-localization`只测保存与恢复；省略`--delete-test-map`保留测试图。正式`--stage create-map`仍会执行四段运动。

下文二维保存接口说明仅对应显式`map_dimension="2d"`的兼容模式；默认三维保存不使用floor，不假定自动加`_1`。

更新日期：2026-10-17。仅修改动态批次的`mapping_control_mode="wall_distance"`；备用navigation/table、定点六箱、角点扫描算法和后续地图生命周期保留。

## 当前四段流程

建图前先执行故障检查和车厢方向预对齐。确认`buildAMap`及`inbuildmap=true`后，读取`0x60`稳定轮式位姿作为起始直线与航向参考；再读取稳定的2D雷达初始前墙距离D。地图位姿与轮式位姿分别保存，不清零控制器。

| 段 | 方向 | 到点依据 |
|---|---|---|
| S→A | 前进进库 | 实时2D前墙距离达到目标，默认2.1m |
| A→S | 倒车退出 | 实时2D前墙距离恢复到初始D |
| S→C | 在S继续倒车向库外 | 返回S后记录的轮式参考向外2.7m，可配置 |
| C→S | 前进返回 | 返回上述轮式参考 |

每段结束均确认停车；`--mapping-confirm-segments`会在四个停车点等待人工回车，自动模式不等待。用户所说“10m”只是举例，当前没有将外移距离改成10m。

S→A、A→S不使用轮式预测墙距判断到点，也不以轮式累计位移筛选雷达。初始墙距及大跳变重捕获需要3个稳定新观测；到点需要3个不同新观测确认。缓存重复帧不能重复计数。跳变、无效拟合和明确雷达故障时发零速等待。断更超过0.5秒且离目标仍有0.20m以上余量时，允许使用最后有效墙距以最高0.05m/s继续短暂过渡；超过1秒或接近目标则停车。过渡期间不能宣布到点，不更新或推算墙距；停车后恢复需3个稳定新帧。持续无效最终由段超时终止。

返回S停车后记录`outside_start_s`并永久停用本次雷达读取。S→C目标为该参考减`exit_past_start_m`；C→S返回该参考。轮式目标到达或越过后停车，最终横向/航向残差只记录，不增加反复调整。

前两段雷达终点有`distance_tolerance_m=0.05`到点范围。返回S的物理位置仍会受雷达拟合、车身方向及该到点范围影响；单个墙距不能保证二维位置绝对相同。

## 配置与保留保护

配置位于`config.py`的`CONFIG["dynamic_single_box"]`：

```python
"wall_distance_targets_m": {"S": 7.3, "A": 2.1, "C": 10.0},
"wheel_mapping": {
    "exit_past_start_m": 2.7,
    "entry_distance_limits_enabled": False,
    "entry_max_distance_m": 5.2,
    "radar_stable_samples": 3,
    "radar_jump_gate_m": 0.30,
    "radar_max_age_s": 0.5,
    "radar_hard_age_s": 1.0,
    "radar_delay_speed_m_s": 0.05,
    "radar_delay_min_remaining_m": 0.20,
    "heading_correction_enter_deg": 4.0,
    "heading_correction_exit_deg": 2.0,
},
```

初始D现场测量，旧配置S=7.3、C=10.0和旧地图S/A/C坐标不参与本模式。`radar_disable_before_start_m`、`radar_odom_gate_m`仅为兼容旧配置，不参与新流程。5.2m可选故障保护保持关闭，固定进库包络已移除；打开可选保护时也不能用它宣布A完成。

轮式航向和横向反馈继续用于行驶纠偏：偏航超过4°降到最高0.1m/s，回到2°以内恢复正常最高0.2m/s。舵角上限0.25rad、变化率0.35rad/s。不增加原地调头动作。

保留急停、轮锁、控制通信故障、轮式读取失败/重置、反馈看门狗、8秒无进展和单段180秒超时。雷达等待和到点确认期间不误计为无运动进展。未扩大60001/10060的既有条件豁免；预对齐前严格清理旧路线、确认故障与停车状态。

接收线程持续读取最新消息，拟合线程不重复计算同一帧。原始时间戳/帧序号存在时优先用于区分新帧；该桥接接口缺少这些字段时，仍用扫描内容变化保守判断新鲜度，重复收到相同内容不续期。日志另记消息到达时间、解析/拟合耗时和扫描年龄，不能以本机收到消息证明上游数据新鲜。

## 地图保存完成确认

协议第20页要求先保存并读到地图后才结束建图，调用顺序保持`saveBuildMap → 确认可读 → endCreateMap`。`map_save_timeout_s=60`、`map_save_poll_s=0.5`控制等待；只发送一次保存请求，随后轮询列表和目标地图。若固件添加楼层后缀，仅允许在本次唯一名称及其`_<floor>`候选之间解析，实际名称写回session；不使用其他地图替代。

保存前阻止覆盖已有候选名称。记录`mapping_save_requested/response/waiting/verified/failed/timeout`；接口数值1不再误判为布尔True成功。目标不存在、返回空数据或名称不匹配时不能标记MAP_SAVED，也不能进入后续切图和六箱。超时仍走原故障恢复，不自动重发保存或重新建图。

## 现场验证入口

车上SSH目标为`neardi@192.168.20.199`；车上连接控制器使用`192.168.31.7:6060`及`:1202`。

```bash
cd /home/neardi/ws_livox/src/agv_base_driver
# 只读，不发送运动或写入命令
PYTHONPATH=. python3 -m agv_base_driver.FirstAutoTestV8.diagnostics.wheel_odometry ws://192.168.31.7:6060 --samples 30
PYTHONPATH=. python3 -m agv_base_driver.FirstAutoTestV8.main ws://192.168.31.7:6060 --stage wall-test
# 会运动：四段分别停车并等待现场确认
PYTHONPATH=. python3 -m agv_base_driver.FirstAutoTestV8.main ws://192.168.31.7:6060 --stage create-map --session /tmp/dynamic_box_session.json --mapping-confirm-segments
```

去掉确认参数即自动执行四段；正常到点仍然停车。原`switch-map/run-six/restore-global/delete-map/full`入口保留。段间等待不得手动移动车辆或重置轮式里程计。

日志`mapping_segment_started/completed/failed`分别记录四段、终点依据、实时墙距或轮式目标、原始位姿、段长和残差。`mapping_waiting_for_radar/resumed`记录测距等待与恢复；`mapping_radar_disabled`标记返回S后的切换。逐周期数据保存到`logs/mapping_wheel_*.jsonl`。

## 同步、回退与验证边界

本地根目录`sync_mapping_to_agv.ps1`默认只检查，加`-Install`才备份替换。默认远端根目录`/home/neardi/ws_livox/src/agv_base_driver/agv_base_driver`。普通SSH/SCP不启动远端Codex、不修改认证，不同步地图、日志、session或密码。

安装先对比远端文件与修改前基线，存在独有改动时合并后再同步；时间戳备份位于`.agv_mapping_backups/`，安装结果输出对应回退命令。安装后仅执行导入、配置和哈希检查，不自动启动运动。

四段版已提供离线仿真，覆盖错误初始单帧、雷达丢失/恢复、重复帧、轮式比例变化不影响雷达终点和外移往返。未完成四段版实车验收。0x60按12字节三个float读取，但单位、距离比例与真实位移仍需卷尺实测；外移和回位仍依赖轮式里程计。

2026-10-16旧版09:47运行错误地锁定3.659m初始墙距，再依靠轮式预测提前宣布A完成；旧方案不再适用。2026-10-17四段实车已完成运动，但最后查询临时地图失败；本轮补充保存响应、完成等待和名称核对。旧日志未记录保存完整响应，不能断言历史失败具体属于保存拒绝、异步完成或名称问题；新保存流程尚待现场下一次实际建图验证。
