# 独立三维建图与回位切图

## 头顶雷达正式流程

已将板卡独立头顶雷达工程整合到本目录的 `head_lidar/`。统一入口为 `python3 -m DynamicMapping3D.main --profile head-lidar`，包含对正完成标志、停稳等待、S→A→S、保存/结束建图、固定局部起始z初始化，以及任意出口停车位置的六参数全局初始化。操作命令、记录和边界见[头顶雷达操作说明](HEAD_LIDAR_GUIDE.md)。

该配置不自动搬货、返程或删图；定位效果人工查看。下方为保留的legacy流程，未指定 `--profile head-lidar` 时仍按旧入口运行，不要混用配置及session。

这是与 `FirstAutoTestV8` 并列的独立入口。现有非定点、定点模式的代码、配置和启动方式不改；本模块只读复用其通信、扫描、建图运动和六箱函数。不要同时运行两个车辆控制程序。

## legacy 流程（非 head-lidar）

本节描述 `coordinate_sync.enabled=false` 的 legacy 路径；启用坐标同步时使用下一节的锚点流程。历史部署状态以板卡实际文件和部署记录为准，不以旧“仅在本地”的描述推断当前状态。

已有全局定位且停车 → 建图前预对齐 → 记录全局S → 开始三维建图 → 移动前记录局部S → S→A→S→C→S → 保存三维地图与二维投影并记录结束位姿E → 结束建图 → 用E启动局部图定位 → 非定点六箱 → 动态2 → 直线圆弧到P → 前进直线到局部S → 实时确认位置、航向和停车 → 切回原全局图并按全局S初始化 → 确认原定位模式和位姿 → 删除本批临时图及投影。

三份记录互不替代：全局S属于原地图，局部S是新图中最初的起点，E用于新图的首次定位。三维位姿保存完整x/y/z/roll/pitch/yaw。返回原地图时恢复原来的二维或三维定位模式，不调用`globalLocalize`/`relocalize`。P的平面导航坐标仅利用两份S进行平移、旋转换算；不修改点云、不假定建图起点为零、不把轮式坐标当地图坐标。

全局导航到装车位由现有流程负责。本模块要求开始时已有有效定位。原地测试不能移动或被外力挪走；切图时使用的是已知起点初值，不是全地图搜索。

## 可选：S原点坐标同步与纯ok交接

坐标同步默认关闭。新批次启用后采用 `frame_policy="start_origin"`：**约定保存地图保持建图起点的原点、方向和历史坐标关系**。这是本版运行前提，当前API没有独立证明保存阶段是否优化历史轨迹；不得把离线测试或数值接近当作实车精度验证。不新增SLAM、多点配准或自动校正。

```text
全局图预对齐、停车 → 记录S_G并冻结全局扫描／点位
→ 启动三维建图，移动前记录实际局部S_W
→ S→A→S→C→S，最后实际停在E
→ 记录保存前E_W，保存三维地图及二维投影
→ 停止建图前采集稳定E_L → 结束建图
→ 用E_L初始化局部定位并确认
→ 发ok → 同门按局部地图生成的拍照点完成拍照、取货和返回
→ 收到外部ok，核对停车、局部地图和实时位姿
→ 实时动态2开始本箱装货，重复六箱
→ 动态2→P→局部S → 恢复原全局地图并确认 → 删临时图
```

S和E用途不同：S建立G/L关系，E只给新图初始化。E可以偏离S，不需要知道E的全局位置。局部S理论为(0,0,0)，程序仍保存实际读数，不写死、不清零控制器。新路径只处理x/y/yaw，不补造z/roll/pitch。

```text
S_L = S_W
T_LG = P(S_L) · inverse(P(S_G))
T_GL = inverse(T_LG)
```

P()为二维位姿矩阵，T_LG从G到L，yaw归一化到[-π,π)。E不参与上述变换求解。session分别记录S_G/S_W/S_L/E_W/E_L、原始读数中的地图名称、来源、时间、变换版本及“未独立验证”标记；不会把状态流中的原地图名称改写成已验证的最终地图身份。

保存与投影确认后、stopBuild之前连续读取至少三份稳定E。要求停车且轮式连续性检查通过；保存前后E变化超过独立门限（默认0.05m、2°）时，停止建图、保留地图/session，退出3等待核对。没有稳定E也不能初始化。门限仅检查同一物理E的保存坐标一致性，不改变原有建图运动的偏差处理。小于门限的差异不用于拟合T_LW，直接采用保存后的E作为初始化值。

### 配置与数据归属

在独立的settings.json中设置以下字段即可启用；P仍需后续提供真实坐标，完整作业开始前必须校验：

```json
{
  "pickup_mode": "ok_only",
  "coordinate_sync": {
    "enabled": true,
    "frame_policy": "start_origin",
    "save_position_tolerance_m": 0.05,
    "save_yaw_tolerance_deg": 2.0,
    "points": {},
    "routes": {},
    "evidence_file": null
  }
}
```

这是需要合并到现场配置的片段，不能替代真实的全局地图、P和运动参数。默认模板保留manual和同步关闭，避免替换旧设置时自动改变交接方式。

- points：显式登记全局数据，格式为`{"map_id":"实际全局地图名","kind":"pose","value":[x,y,yaw]}`；支持pose、point、direction、vector、geometry。
- routes：显式登记全局TABLE路线，kind为route。深复制后仅转换260前三项，保留速度、动作、货叉高度、路线类型与未知扩展字段。
- 只接受本批次原始G数据生成局部副本；校验地图、批次、原始ID和变换版本。已经在L的点、实时动态2和在L重新构造的路线，不再转换。
- **同门的拍照点在新局部地图中生成，本模块不导入旧全局拍照点，不新增拍照导航，也不导出新坐标协议。**
- 独立流程的全局扫描仍在建图前冻结。FirstAutoTestV8正式局部六箱新增并默认 saved_map_scan：S→A→C→S，保存并按S点关系切入最终局部图、定位稳定后复扫，不执行环境配准，直接生成局部六箱，再2→首箱29。saved_map_registration与原mapping_scan保持可选；详见 ../FirstAutoTestV8/LOCAL_MAP_SIX.md。
- 改变布局或路线几何后不能混用旧扫描快照。0x100与局部定位状态流不一致时不能开始路线。

### ok交接约定

`pickup_mode="ok_only"`只在六箱阶段初始化ROS，只订阅现有`/agv/navigation_status`话题（名称沿用原配置），不订阅相机坐标。每箱发布一次纯文本ok，等待同门回复纯文本ok；不采用RACK_PICKUP_MOTION_ERROR_V1误差JSON，不增加JSON等待。既有六箱路线、停车残差补偿、速度与货叉逻辑继续复用。

首箱在E初始化、目标地图与定位稳定性确认后直接发ok。对方回复表示本轮拍照取货完成、已返回交接位置并停稳；收到回复后核对实际地图、停车及位姿。每箱路线再次读取实时动态2，读取失败不得回退使用历史E。自发消息按ROS发布者GID过滤；来源不明的ok不能放行。每轮清理已缓存及可立即处理的旧消息，非等待窗口内的ok和JSON均忽略。

纯ok没有轮次编号，无法识别跨轮次迟到的外部回复；双方必须按一发一回串行运行。默认等待超时沿用原配置turnaround_confirmation_timeout（210秒）。发送意图在发消息前保存到session，避免丢失回执后自动重发；交接或六箱中断后不自动续发ok、不自动重做货叉动作。manual/camera模式及其原有误差处理不变。

### 原图恢复、重试与旧批次

新批次不要求人工证据JSON或resolve-frame。transform-preview仍只读本地session，不连接车辆：

```bash
PYTHONPATH=. python3 -m DynamicMapping3D.main --config DynamicMapping3D/settings.json --stage transform-preview
```

旧session中缺失frame_policy时仍按evidence模式处理，不会因为新配置默认值改变而自动放行。旧模式的resolve-frame --frame-evidence入口保留，仅在明确的外部证据成立时进行原有校正；S原点批次不能用该入口改写约定或自动吸收保存坐标变化。

switch-map从保存、等待或允许的切图失败阶段重试时，重新核对停车及保存时E的轮式连续性；变换ready不等于可以跳过检查。0x60只检测是否明显离开E或发生重置，不作为地图坐标，也不能保证发现所有打滑、外力移动或微小漂移。初始化只下发x/y/yaw，检查API回执、目标地图、定位模式和连续稳定独立读取后才允许六箱；本机采样序号不能证明控制器上游缓存新鲜度。

返程到S_L并确认后，用局部实时位姿经T_GL反算全局初值，恢复原二维或三维定位模式，确认后才删图。数学计算误差、锚点对应误差、实际定位误差分开记录；缺少独立数据时后两项为null。同步开启的原地测试同样使用S约定及稳定E检查，不扫描、不降叉、不行驶、不初始化交接ROS、不发ok。


## 板卡运行位置

进入**内层**项目目录，使`DynamicMapping3D`和`FirstAutoTestV8`都在当前目录：

```bash
cd /home/neardi/ws_livox/src/agv_base_driver/agv_base_driver
# 只显示帮助，不连接车辆
PYTHONPATH=. python3 -m DynamicMapping3D.main
# 只读本模块的最新session和日志摘要，不连接车辆
PYTHONPATH=. python3 -m DynamicMapping3D.main --stage status
```

板卡内部控制器默认`ws://192.168.31.7:6060`，运动接口从该地址推导同主机1202。SSH目标`neardi@192.168.20.199`不是内部控制器地址。可以用位置参数覆盖WebSocket地址。

## 第一次先做原地测试

车辆停稳，结束其他测试程序，确保原全局地图定位有效：

```bash
PYTHONPATH=. python3 -u -m DynamicMapping3D.main --stage stationary-test
```

这条命令在传输层禁止行驶、货叉、TABLE写入和自动全局搜索；不会预对齐、不会执行S/A/C运动。它完成三份记录、三维保存、投影核对、临时图定位、局部S确认、原全局定位恢复和测试地图删除。未达到确认范围会保留局部地图并进入等待，不能把等待当作通过。

默认原地采集5秒；JSON配置`stationary_hold_s`可设1～30秒，保存和切图另需时间。`delete_after_stationary=false`可保留测试地图供查看。

## 配置P：没有真实点位不执行完整作业

`config.example.json`中的`via_global_pose`是`null`，没有预填假坐标。模板不会被安装工具当作现场设置文件使用或覆盖现场设置：

```bash
cp DynamicMapping3D/config.example.json DynamicMapping3D/settings.json
```

现场编辑`settings.json`：

- `expected_global_map`：开始时应处于的全局地图，例如当前的`1013_1`。
- `via_global_map`：P所属的同一张全局地图。
- `via_global_pose`：你标定的`[x米, y米, yaw弧度]`。
- `pickup_mode`：`manual`沿用人工取货确认；`camera`保留原有相机模式；`ok_only`只使用ROS纯ok交接，不接收相机坐标或误差JSON，需要原有ROS环境。
- `return_speed_m_s`：返程独立上限，默认0.2，首次验证不允许高于0.2。
- `position_tolerance_m`、`yaw_tolerance_deg`：P/S确认范围，默认0.05米、2度；连续三次确认。
- `mapping`：仅对本模块副本覆盖轮式/墙距/地图等待参数；未覆盖项读取车上现有参数，不写入旧CONFIG。

P需位于S朝向的后方接近线上，并具有与S一致的车身航向，才能前进直线到S。几何条件不符会提示调整P，不会把P自动投影到另一位置。每个装车位使用对应的P配置；本轮没有新增全局调度或装车位编号选择器。

## 分段验证（下列阶段会有车辆或货叉动作）

缺少P时仍可以单独建图和切图；完整作业开始前必须提供真实P。首次实车逐段运行：

```bash
# 会先预对齐，再执行四段建图运动；每段停车后人工回车继续
PYTHONPATH=. python3 -u -m DynamicMapping3D.main --config DynamicMapping3D/settings.json --stage create-map --confirm-segments
# 用保存的E启动临时三维图定位，不下发行驶路线
PYTHONPATH=. python3 -u -m DynamicMapping3D.main --config DynamicMapping3D/settings.json --stage switch-map
# 执行六箱，结束在动态2；会执行原来的取放货及掉头动作
PYTHONPATH=. python3 -u -m DynamicMapping3D.main --config DynamicMapping3D/settings.json --stage run-six
# 两段返程，P点停车确认，S点到位后仍保留局部图
PYTHONPATH=. python3 -u -m DynamicMapping3D.main --config DynamicMapping3D/settings.json --stage return-start --confirm-segments
# 必须再次实时核对局部S，才写回原全局位姿
PYTHONPATH=. python3 -u -m DynamicMapping3D.main --config DynamicMapping3D/settings.json --stage restore-global
# 全局定位核对成功后才删除本批次拥有的临时图
PYTHONPATH=. python3 -u -m DynamicMapping3D.main --config DynamicMapping3D/settings.json --stage delete-map
```

上述验证通过且现场确认路径后，才使用全自动串联入口。省略确认参数不增加段间人工等待，六箱原有人工/外部ok握手仍保留：

```bash
PYTHONPATH=. python3 -u -m DynamicMapping3D.main --config DynamicMapping3D/settings.json --stage full
```

动态2→P的直线圆弧由当前节点携带路线类型2，P→S为类型0；两段独立停车、确认。返程完整运动参数写入后回读，每个节点额外写入速度0.2或更低，不继承六箱高速。返程不启用旧路线的脱离自动重发；异常停车并保留地图和session。

## 进度、日志、等待与中断

- session默认`/tmp/dynamic_mapping_3d/session.json`；可通过`--session`指定新的独立路径。
- 日志默认`/tmp/dynamic_mapping_3d/logs/`，每次运行有独立run_id；完整报文、事件和异常保存为JSONL，同时复用旧记录器生成独立CSV/JSON路线记录。
- `latest.json`只保存本模块最新运行摘要；`status`不读取旧模式日志、不重放历史traceback。加`--verbose`才显示协议详情。
- 临时地图名称为`dm3d_<batch_id>`，只删除本批次对应的精确名称。
- 退出码：0阶段成功、1失败、3等待回位或最终坐标确认、130人工中断。等待和恢复成功都不能冒充完整测试通过。
- 超差等待时保持局部图，处理好现场后重新运行`return-start`；它读取实际位置，已经在S则只复核，不盲信上次标记。切图前还会再次实时核对。
- P可在下一次显式`return-start`时通过配置更新，重新校验并从实际位置生成路线，不沿用旧P的完成标记。
- 六箱中断不自动重做取放货。`WORKING/FAILED`下不能重新运行`run-six`；需现场核对已完成的箱和载货状态。不能把箱数改成6来跳过确认。
- 每箱退回动态2后立即保存完成箱数；中断时保留已完成进度，但不会凭进度自动重放未完成箱的动作。
- 中断或故障时尽力停止本模块拥有的路线/建图，不在未知位置自动写回全局S。若当前没有可用的局部定位，须现场处理；不提供绕过确认的强制切图。
- 完整结束并删除临时图后，下次新建批次会归档上一份session；未完成批次不得直接覆盖。运行锁由系统在进程退出时释放；锁文件保留不代表程序仍在运行，不需要手动删除。

已确认的历史码在默认终端中不单独刷屏。原地测试保留原诊断对10032的豁免；**运动安全检查仍沿用原接口的限制**，不因为新模块而扩大电机错误码豁免。急停、轮锁、通信失效等仍会阻止动作。

## 同步与回退

本机PowerShell，默认只检查：

```powershell
.\DynamicMapping3D\sync.ps1
.\DynamicMapping3D\sync.ps1 -Install
```

普通SSH/SCP的密码在本机终端输入，不保存密码，不启动车载Codex，不修改登录方式。仅构建新文件夹顶层的Python代码、说明、PowerShell脚本和`config.example.json`；不上传`settings.json`、日志、session、测试缓存、地图或备份。

车上有独有改动会先报冲突，不覆盖。安装要求停车、未建图且没有相关测试进程；在`DynamicMapping3D/_backups/`备份，校验哈希并做禁止联网的导入/帮助检查。对原`FirstAutoTestV8`源文件进行安装前后哈希核对。回退命令在同步完成后打印，并保存到`DynamicMapping3D/_deploy/receipt.json`；回退仅恢复新模块文件。

## 验证边界

本轮离线检查278项通过：原有建图与相机相关131项、本模块147项（本轮新增38项）。另有1项历史哈希基线检查在修改前已失败，涉及9份旧源文件与历史基线不一致；未更新或覆盖该基线。本轮前后74份旧文件哈希全部相同。报告见`_artifacts/test_results.xml`和`_artifacts/legacy_isolation_report.json`。本轮未连接、同步或操作板卡；此前部署回执不代表本轮代码已部署。

离线测试可以验证状态机、换算、调用顺序、路线编码和隔离性，不能证明实车定位精度。点位换算不会消除里程计误差、SLAM漂移、地面打滑或错误的初始全局定位。局部S采集新鲜度、S/A/C运动、P的可通行路径和实际回位误差必须按现场顺序验证。部署和帮助检查不会自动启动原地测试或运动。


> 入口核对来源：`main.py` 的 profile 分派及 [头顶雷达操作说明](HEAD_LIDAR_GUIDE.md)；legacy 会话和 head-lidar 会话不可混用。
