# 运动观测日志 v1

当前平面反馈来源统一为控制器融合位姿 `TABLE 0x100`。新运动记录包含
`controller_pose` 和 `pose_source=controller_table_0x100`；旧 `wheel_pose` 字段
保留为相同数值的兼容别名。`odometry_prediction`、`wheel_origin`、`odom_line`
属于兼容状态/字段名，当前表示使用融合位姿更新墙面参考，不代表读取 `0x60`。
旧日志仍按原始来源解释，不追溯改写为新来源。

地图交接停位记录使用 `pose_guard`，携带来源、坐标阶段、地图名及启动标识。
跨地图阶段只核查停车、速度和地图状态，不将旧阶段坐标与新阶段坐标相减；
日志中的 `independently_verified=false` 表示未独立验证切换期间的外力位移。

每趟 `motion_test_时间_随机编号/` 包含：

| 文件 | 内容 |
|---|---|
| `manifest.json` | 独立配置与实际运动配置快照、状态、时间定义、记录错误 |
| `timeline.jsonl` | 按入队顺序追加的扫描、观测、控制周期、实际发送、事件与协议日志 |
| `startup_request.json` / `startup.json` | 原扫描请求、预对齐结果、实际 ROI / 扫描几何、原扫描捕获文件路径 |
| `scan_captures/*.json` | 原 getLaser 扫描自己的完整帧、位姿、外参和结果，独立来源 |
| `scan_plots/` | 原扫描生成的诊断图 |
| 原 Journal 文件 | 原流程的阶段和异常记录 |

网页启动日志为日志根目录下的 `viewer.log`，不写入运动控制接口。

## 时间与帧标识

所有 timeline 行都有 `kind` 和 `t`。`t` 为该行入队时的**主机单调时钟秒数**，不是传感器时间。`scan.packet.scan_received_at` 为主机首次收到这个独立帧的单调时钟；`message_received_at` 为消息接收时间；`scan.received_unix_s` 是接收回调记录的 UTC Unix 时间。`source_header.stamp` 原样保留，上述时钟没有被声明为同步。

`frame_id` 优先取源 stamp，其次 seq，没有两者时取内容签名。`scan_freshness_basis` 标明依据；重复身份不更新扫描年龄。即使控制循环没有消费某个帧，`scan` 行仍保存该帧。重连使用同一个解码器，不用重复消息伪造新帧。

原起点扫描来自原 getLaser 通道，使用自己的 sample_number / captured_at / pose 和原捕获文件，不将它与持续 ROS 头顶扫描合并成同一帧。原扫描 ROI 采用运行时真正生效的原配置，原始点图采用原 `scan_to_xy` 使用的扫描几何；其结果为 map 坐标，页面单独显示数值，不未经变换叠加到雷达坐标。

## timeline 行类型

| kind | 主要字段与语义 |
|---|---|
| `scan` | `frame_id, source=head, packet, received_unix_s`；`packet.scan` 是完整 mm 数组，不因拟合抽样缩短；`source_raw` 保留原消息，`source_range_unit` 标明原单位，原 header / 几何 / 上游 laser_offset 也保留 |
| `observation` | `frame_id, points, walls, side_diagnostics, front, front_diagnostics, front_error, fit_ms`；本帧实际算法的结果，不是网页重算 |
| `control` | `frame_id, segment_name, wheel_pose, feedback_received_at, remaining_m, target_wall_m, front_wall_m, side, walls, speed_m_s, steering_rad, wait_reason, scan_age_s, stable_frames, stable_duration_s, stable_confirmed, fit_ms` |
| `command` | **发送成功后**记录 `sent_at, speed_m_s, steering_rad, frame_id, feedback_received_at, source=control/keepalive, phase, scan_age_s, stop_reason`；零速、终点减速、保活看门狗停车同样记录 |
| `event` | 阶段、原扫描结果、固定目标建立、等待原因变化、状态恢复、到点、异常等；`event=phase` 的 `phase` 是整趟阶段 |
| `protocol` | 状态接口原请求/应答；异步写入，网页没有协议发送接口 |

**实际指令以 `command` 为准。** `side.speed` 是侧墙控制器的速度上限请求；纵向终点减速或等待会降低实际速度，不能用请求覆盖发送记录。发送日志代表软件调用成功，不等同于底盘已完成执行；轮式反馈单独保留。

`side` 包含 `state, reason, target_left_m, distance_error_m, yaw_error_rad, blend, heading_correction_rad`。稳定确认要求独立新帧，至少 3 帧且 0.5 秒，确认后 `stable_confirmed=true`；历史计数清空不表示目标重新失效。

旧算法显式启用 `bridge_front_dropout_enabled` 时，登车桥前墙丢失可进入 `side.state=BRIDGE_STRAIGHT`，`bridge_heading_only=true`，`front_mode=bridge_front_unavailable`。当前默认的 `side_guided` 不使用此航向直行分支；前墙短时缺失继续沿侧墙居中，见下方前墙融合说明。`head_front_mode` 记录模式变化、当前进度和拟合错误。

## 区域、候选与内点

`observation.points` 是用本帧完整原始距离数组得到的所有有效点，原点在雷达，按上游 yaw 旋转一次，不叠加平移。

`side_diagnostics.roi.side_exclusion_half_width_m` 保存实际左右侧分界；`longitudinal_clip=null` 明确没有前后矩形截断。`valid_count, sampled_count, left_count_before_sampling, right_count_before_sampling` 保留抽样前后点数。

新记录的 `roi.max_lateral_distance_m=2.2` 限制侧墙拟合的横向范围；`far_background_count` 是抽样前被排除的远处背景点数，`lateral_roi_count` 是保留点数。原始扫描和 `observation.points` 仍保存全部有效点，前墙测距量程不受此限制。旧记录缺少该字段时，网页按旧范围显示，不套用当前配置。

`walls.beside_sensor` 与 `side_diagnostics.entry_evidence` 记录真实墙线支持点是否延伸到雷达所在纵向位置。`left_support_x_m/right_support_x_m` 为两侧内点 X 坐标 5%～95% 范围；二者都覆盖 X=0 才构成实际入口证据。默认允许提前锁定中心线，因此“建立目标”和“实际入口”分开记录。关闭 `pre_entry_centering_enabled` 的旧行为才用 `walls_not_beside_sensor` 表示仅预览前方墙。

提前居中控制的 `side.tracking_source` 为 `radar_update`（本周期稳定接收并采用新墙线）、`odometry_prediction`（沿已确认参考预测）或 `heading_only`（参考未使用/停车）。`side.reference.prediction` 保存当前轮式位姿下预测的 `left_m/right_m/left_yaw/right_yaw`；`odom_line/goal_odom_line` 为平滑后/新观测的左右墙线全局法向参数，中心参考由左墙偏移减固定目标得到，网页不重新估计。`active=false` 时参考只用于诊断，不表示正在控制。

`side.reference.last_valid_frame_id/last_valid_age_s` 关联最近真正接纳的观测，不因里程计预测或重复扫描刷新。`preview_acquired_progress_m` 为提前锁定位置，`entrance_progress_m` 为实际入口位置（未确认时 null），`stage=before_entry/inside`。`observation_reason` 表示当前原始观测被接受、等待稳定或被拒绝的原因；不会把预测包装成有效原始墙线。`observation_wheel_pose/pose_association` 记录扫描接收时刻的轮式关联结果；`time_basis=host_receive_time_not_sensor_synchronized` 明确非传感器时钟同步，`sensor_offset_xy` 只复用上游平移，不改变原始点云。

`head_reference_acquired/head_entrance_confirmed` 分别记录参考锁定和实际进厢事件；`command.tracking_source/reference_frame_id` 随实际指令保存。独立观察的 `--record-scans` 同时记录 `wheel_pose`，命令行重算回放可使用预测控制器；旧观察日志缺少轮式历史时明确标注旧算法。网页运动回放始终使用当时记录的结果，不运行当前算法。

新运动目录以 Asia/Shanghai 时间命名；网页列表从 `manifest.created_unix_s` 转换为北京时间显示，旧目录不重命名，时间戳定义不变。

为了减少后台编码与磁盘开销，记录器将侧墙子集保存为对同一行 `points` 的整数索引：

- `fit_indices`：均匀抽样后真正送入拟合的点；`left_indices / right_indices`：抽样后分别通过侧向区域筛选的点。
- `candidates.left/right[].point_indices`：候选支持点；同时保留 yaw、offset、inliers、coverage、RMS 与候选拒绝原因。
- `selected.left/right.point_indices`：最终内点；`support` 是实测支持段端点；`yaw / offset_m` 定义记录中的直线。
- `reason`：本帧总结果。识别失败时仍保留候选及原因，不能把前一帧几何当作当前识别。

`point_encoding=indices_into_points` 标识这种存储。网页进程只按索引还原点，不重新拟合；兼容之前直接保存点数组的记录。`front_diagnostics.points / inliers` 直接保留前墙算法使用的区域点和内点，`entry_direction / half_angle_deg / range_min_m / range_max_m` 给出实际扇区。负方向进入时扇区朝车尾，退出不会翻转。

实际拟合进程在跨进程传输前完成侧墙点索引编码，写盘进程不重复编码；原始扫描完整保留。观测新增 `fit_started_at / fit_completed_at`（本机单调时间）、`fit_queue_age_s`（开始拟合时扫描的接收年龄）和 `result_transfer_s`（拟合完成到主进程收到结果的间隔），用于区分拟合排队、拟合耗时及结果传输延迟。这些时间均不能证明上游传感器采集时间。

`NaN / Infinity / -Infinity` 在合法 JSON 中以同名字符串无损保留；还原距离时可用 `float(value)`，无效点不会参与拟合。字符串内容中的这些单词不会被修改。

## 失败与恢复读取

生产者只进行非阻塞有界入队；后台线程序列化和写盘。溢出、写入或关闭失败会设置记录故障，运动循环和速度保活都检查该故障，禁止继续非零速度。零速发送不被日志失败阻挡；异常后不自动倒车。

停车并结束采集后，刷完已接受的记录，更新 manifest 状态。突发断电或进程终止可能留下末尾残行；网页只索引完整行并显示残缺警告。没有原始扫描的旧日志显示“无法完整回放”，不会补造点云。

Ctrl+C 由主进程处理；拟合和写盘子进程忽略终端进程组的 SIGINT，等待主进程停止采集并通知退出，使已接受的记录有机会完成写入。

## 双墙引导前墙融合

`front.selector=side_guided` 保持 `distance_m` 为实际墙面的雷达原点垂距；无效时 observation.front 为 null。front_diagnostics 包含 measured_valid、corridor_source（current_pair/reference_assisted）、associated_pose、perpendicular_error_deg、coverage_m、roi_polygon、side_strips、excluded_points 和 reason。前墙点集可按既有 point_encoding 机制压缩为对应的 *_indices，网页展开后坐标不变。

control.front_wall_m 只写通过几何、时间和独立帧确认的真实测量。进入和退出阶段 front_prediction_m 为最近接受的真实墙面在当前控制器融合位姿下的预测；front_source=measured/odometry_prediction/waiting 分别表示实测、预测和等待。预测可在起点已确认、反馈正常且侧墙控制允许时用于行驶与速度控制，绝不用于确认到点；remaining_m 此时为预测剩余距离，不能当作实测字段。

front_requires_measurement 在剩余距离不超过 front_wall.measured_stop_zone_m（默认 0.5 米）后锁定；此后缺少已确认实测则 front_mode=front_near_target_wait 并零速等待。可信恢复候选已到停车范围则 front_mode=front_endpoint_confirming，先停车再确认。front_range_discontinuity、front_ambiguous、corridor_conflict 会锁定矛盾，缺失帧不能解除，须真实独立帧恢复；front_reject_reason 保留未采纳原因，正常预测时不会把每种拟合拒绝变成停车事件。command 同步记录 front_source/front_prediction_m/front_requires_measurement，便于区分实际发送的预测行驶和等待。

front_estimated_length_m 和 front_length_check 仅在实际入口确认后辅助核对常见 4.2 米厢长，不是硬性长度门限。旧日志没有这些字段仍可回放。

关联诊断 front_diagnostics.pose_association 记录扫描时间、缓存时间范围、最近时间差、缓存竞争及重试耗时；pose_association_reason 区分匹配失败和上下文过期。control.decision_at 是决策时刻，stop_confirmation_s 是阻塞停车确认耗时；记录写入时刻可能晚于决策。
