# 框 1 动态 X 最大边界

动态模式仅覆盖框 1 的有效 max_x，不改手动六边界和其他框。默认关闭，进程重启不恢复开启状态。

## 数学与坐标

使用最终实际路线的 `u=normalize(P20.xy-P18.xy)`，`d=dot(P20.xy-current.xy,u)`。
`max_x=1.555+0.65*clamp(d/1.38,0,1)`，到达/越过目标时为 1.555 米。
只对箱 2/4/6 的 loading/unloading 生效，正常 return/pickup/奇数箱恢复手动固定值。

边界属于输入点云 frame（当前 livox_frame），没有增加点云 TF 变换。
目标/当前位置同为控制器 TABLE 0x100 的车辆参考点与同一地图；地图身份包含定位维度码和地图名（如 6:1027_1）；不能混用二维 scan_link 外参。
`dynamic_roi_geometry_verified` 和 `dynamic_roi_pose_semantics_verified` 都默认 false。
前者必须核实 MID360 安装方向、+X 与边界标定，后者必须核实控制器实时更新/定位失效语义，才可人工配置为 true。
网页不能绕过此门限；未核验时只显示预览值，实际范围仍为手动范围。
0x100 和实测三维 SSE 没有定位采样时间戳/序号；当前检测通信接收年龄与定位状态，不声称可识别持续返回旧定位值。
同值静止位姿有效；没有按数值是否变化猜测过期。

## 启动

独立输入适配（只读 getAgvStatus、TABLE get 0x100，自有 WebSocket）：

```bash
ros2 launch mid360_dashboard dashboard.launch.py start_dynamic_input:=true
# 已有工作台时可独立启动输入适配
ros2 run mid360_obstacle_avoidance mid360_dynamic_input.py --ros-args -p controller_url:=ws://192.168.31.7:6060
```

两套装载入口的旁路上报均需显式选择：

```bash
source /home/neardi/ws_livox/install/setup.bash
export MID360_DYNAMIC_ROI_TELEMETRY=1
python3 -m FirstAutoTestV8.fixed_main
# 或 python3 -m FirstAutoTestV8.main
```

未设置此环境变量时，不建立新连接、ROS 上报节点或新增控制依赖。
上报组件用私有 ROS Context，不接管相机握手 executor；地图在扫描前后核对，目标从实际下发路线解析。
不能同时运行两个任务上报或两个位姿适配节点；检测节点拒绝歧义来源。
动态开关与开始/停止检测是两个独立开关。开启动态模式要求任务/位姿持续上报；结束流程后应关闭动态模式。

## ROS / Web 接口

均以 `/mid360_obstacle_avoidance/` 为前缀：

* `loading_context`：新增 LoadingRoiContext，volatile depth 1，10 Hz 任务心跳、会话、目标版本、地图、P18/P20、阶段。
* `vehicle_pose`：新增 VehiclePoseInput，volatile depth 1，独立只读连接、源 ID/序号、定位状态与读取耗时。
* `dynamic_roi_state`：新增 DynamicRoiState，transient-local depth 1，10 Hz/输入变化时更新；包含完整有效 ROI 集合、配置版本、有效范围序号、预览与实际值。
* `set_dynamic_roi_mode`：新增 SetDynamicRoiMode；enabled 和 expected_revision，返回节点实际确认状态。
* 网页 `ws` 新增 `{command:"set_dynamic_roi",enabled:true,revision:N,id:...}`，返回 ack；状态流增加 dynamic。

现有消息布局不变。`roi_state`、`roi_collection`、标记和 DetectorConfig 显示有效边界；动态刷新不增加配置 revision。
所有手动编辑、添加复制、保存、算法参数保存明确使用手动配置。开关切换会改变配置 revision，防止多浏览器竞态。
框 1 max_x 在动态开启时由节点拒绝手动修改，不能删除框 1 或恢复全部启动值；其他框和其余五边界照常编辑。

## 故障及保存

缺失/过期（默认 0.5 秒）、非法位姿、目标冲突、跳变、地图或参考点不符：
有效 max_x 回退为 `max(手动 max_x,动态下限+延伸)`，检测开启时通过原 stop_required 请求停车；停止检测时仍不请求停车。
其他框继续聚类；obstacle_detected 只代表实际点云检出，动态故障单独上报。
无点群而动态判定无效时 nearest_distance 为 NaN，不是“已判定无障碍”的 +inf。
恢复需三次有效位姿及一帧新有效点云；地图/参考点错配或已观察到的定位失效须重新扫描并建立新任务会话；同一会话切换箱号/目标版本不能清除此故障，不能收到一个旧值就自动恢复。
位姿适配关闭超时连接，重连不复用旧响应。目标切换显式增加版本并重建跳变基线。

YAML 仅显式保存时写入：旧 roi_max_x 仍是手动值，新增三个数值键保留注释和原子替换；开关、d、瞬时动态值/故障回退值从不落盘。
生产现场 YAML 与电脑旧配置不同，部署只备份保留，不用电脑配置覆盖。

## 验证与回退

使用独立 ROS 域、临时 YAML 和合成任务/位姿/点云，运行 C++ 数学/状态机、实际节点集成、浏览器及原多框回归。
物理标定、定位源冻结语义以及真实障碍物测试须现场完成，不以合成测试替代。
部署备份源码、安装、配置与 PID/参数；默认保持动态关闭，保留当前检测启停状态。回退停止新增进程并恢复备份。
