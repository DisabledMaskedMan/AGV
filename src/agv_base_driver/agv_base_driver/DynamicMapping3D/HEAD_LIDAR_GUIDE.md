# 头顶雷达正式建图与双向切图

正式入口为 `DynamicMapping3D.main --profile head-lidar`。源码、C++扩展、扫描、运动、保存和初始化代码均在本文件夹内；无需依赖 `experiments/head_lidar_mapping`。旧实验入口及其历史地图/session不删除，不能与正式入口同时运行。

## FirstAutoTestV8完整六箱接入

命令行非定点六箱现由 `FirstAutoTestV8/config.py` 的 `batch_start.use_local_map` 单独控制。
默认False继续当前全局图六箱；True选择 `config.sasc_test.json` 的 **S→A→C** 路线，
一次启动扫描中冻结墙线与正式G六箱，再用同一物理S的二维关系转换到L，
从C直接首箱交接，完整六箱退出至原扫描截面的57后，以实时六维局部位姿恢复原全局图。
主命令仍为 `/usr/bin/python3 -B -u -m FirstAutoTestV8.main`，默认没有段间暂停或恢复回车。
定位稳定与接口受理分别记录，精度仍需现场验收；地图和投影保留。
完整配置和现场顺序见 [局部六箱接入说明](../FirstAutoTestV8/LOCAL_MAP_SIX.md)。

已有API默认行为保留；`create_local_map(..., plan_six=True)` 额外冻结并导出
`MappingResult.planning_snapshot_path`。`confirm_segments=True` 显式要求建图段间确认，默认不交互。
恢复API仍读取实时位姿，不接受用历史E或S替代。局部／全局初始化均记录3秒反馈窗口，
正式六箱外层要求反馈稳定后才进入下一步；独立建图API继续区分受理和精度验收。

## 本轮执行范围

S点扫描对正 → 对正工作进程发送本次完成标志并以0退出 → 连续停稳至少1秒 → 记录全局六维S → 启动三维建图 → 移动前记录局部六维S → S→A→S → 保存三维地图和二维投影 → 保存后、结束建图前记录原始E → 结束建图 → 在新局部图发送六参数初始化。

建图流程不调用自动搬货、拍照交接或自动返程。地图只在全局定位人工确认后通过单独的清理调用删除。控制器空闲不能代替对正代码完成。运动参数及拟合内核沿用已实车跑通版本；不自动写激光防撞开关，也不清故障。激光防撞屏蔽、恢复及异常恢复仍需后续实现和验证。

局部初始化：x/y/roll/pitch/yaw使用原始E，z使用本批次局部S.z。全局初始化：读取切图时实际局部位姿，完整刚体转换后，仅将发送z替换为本批次全局S.z。没有任何地图z硬编码为1.72m。

## Python 调用

从上述板卡工作目录运行，或将它加入 Python 的模块路径：

```python
from DynamicMapping3D.api import create_local_map, restore_global, cleanup_local_map

def progress(event):
    print(event)

batch = create_local_map(config_path="DynamicMapping3D/head_lidar/config.example.json",
                         on_progress=progress)
print(batch.session_path, batch.local_map, batch.feedback)
# 在局部地图下作业；人工退出车厢，在全局图覆盖区域停稳。
restored = restore_global(batch, on_progress=progress)
print(restored.global_map, restored.feedback)
# 人工确认全局地图上的位置和朝向正确后，才执行：
cleaned = cleanup_local_map(restored, global_localization_confirmed=True)
```

函数同步执行，不要求终端交互，默认不启动网页。每次创建使用独立会话；结果包含批次、会话、配置路径、地图、阶段、接口受理状态和反馈。异常 `MappingOperationError` 提供 `stage`、`session_path` 和 `cause`。中断或出错后保留会话；进程重启可使用 `restore_global(session_path, config_path=...)` 或 `cleanup_local_map(session_path, config_path=..., global_localization_confirmed=True)`，配置必须指向同一控制器。切换初始化受理并不代表已自动验收定位效果。

## 板卡命令

工作目录为 `/home/neardi/ws_livox/src/agv_base_driver/agv_base_driver`。默认协议地址仍为 `ws://192.168.31.7:6060`。示例配置要求原全局图为 `1027_1`、三维定位，使用C++后端；改用其他原图时先修改一份自己的workflow配置。

先运行原地建图及局部初始化（不旋转、不降叉、不行驶）：

```bash
/usr/bin/python3 -B -u -m DynamicMapping3D.main --profile head-lidar \
  --config DynamicMapping3D/head_lidar/config.example.json \
  --mode control --real --stage stationary-test \
  --session DynamicMapping3D/runs/stationary_01/session.json
```

查看新局部图匹配度后，在同一物理位置恢复原全局图：

```bash
/usr/bin/python3 -B -u -m DynamicMapping3D.main --profile head-lidar \
  --config DynamicMapping3D/head_lidar/config.example.json \
  --mode control --real --stage restore-global \
  --session DynamicMapping3D/runs/stationary_01/session.json
```

原地测试完成、原全局定位正确、车辆回S且停稳后，使用新会话执行进出库建图及局部初始化：

```bash
/usr/bin/python3 -B -u -m DynamicMapping3D.main --profile head-lidar \
  --config DynamicMapping3D/head_lidar/config.example.json \
  --mode control --real --stage create-map --switch-after-save --confirm-segments \
  --session DynamicMapping3D/runs/trip_01/session.json
```

段间确认仅表示允许继续下一段，不替代停车检查。每批次使用新的session路径，不能覆盖旧批次。

只读网页优先使用 `--viewer-port` 指定的端口；若被其他服务或旧批次网页占用，
自动选择后续空闲端口并在终端打印实际地址。通过 VS Code Remote-SSH 访问时，
请转发终端显示的实际端口。旧网页进程不会被关闭。

局部地图观察或人工作业结束后，人工将叉车退出车厢，到全局图覆盖、可看到外部环境的位置停稳。不要求回S。然后执行上述 `restore-global`，但session改为该批次的 `trip_01/session.json`。该命令不发送行驶或货叉动作。

也可在同一恢复命令中增加 `--confirm-before-global-restore`。程序显示本批次和地图后等待回车，
在等待期间手动挪车到全局图覆盖区并停稳，确认局部定位正常后按回车。程序随后重新读取当前位置，
核对停车、当前局部地图、批次及六维变换，再切回原全局图。等待时 Ctrl+C 或输入结束不会发送切图。
全局初始化接口受理不等于定位精度通过；本命令保留临时地图，人工核对后再单独清理。

完整测试也可在 `--stage create-map --switch-after-save` 命令增加
`--confirm-before-global-restore`：建图并完成局部初始化后关闭本阶段连接，再显示地图并等待回车；
人工挪车停稳后重新读取当前位置并恢复全局图。Ctrl+C 保留已保存的局部图和会话，不自动恢复或删图。

确认全局地图位置和朝向正确后，单独清理该批次局部三维地图及同名二维投影：

```bash
/usr/bin/python3 -B -u -m DynamicMapping3D.main --profile head-lidar \
  --config DynamicMapping3D/head_lidar/config.example.json \
  --mode control --real --stage delete-map --confirm-global-localization \
  --session DynamicMapping3D/runs/trip_01/session.json
```

清理会核对本批次已受理的全局初始化、当前原全局三维图、停车状态和地图归属，不要求返回S。两份地图均不存在时重复调用直接完成；清理失败时只重试清理，日志和会话保留。`create-map`、`restore-global`、`delete-map` 是对应三条阶段命令。

`--stage status`和`--stage transform-preview`仅读取指定session文件，不连接车辆。后者显示两份S、原始E、变换及全局初始化记录。

## 完成标准与记录

等待正确目标地图的三维定位进程就绪后发送一次 `initPos3d`。接口受理即结束本阶段，终端提示“初始化指令已受理，匹配度请人工查看”。匹配度及反馈位姿仅显示记录，无反馈显示“暂无反馈”；不设定位效果通过门限。

`LOCALIZED`和`GLOBAL_RESTORED`阶段名称仅用于兼容；对应初始化记录中的 `quality_evaluated=false` 表示未自动验收定位效果。

同一物理S建立 `T_global_from_local = T_global_S × inverse(T_local_S)`。位置单位米、角度弧度，旋转约定为 `Rz(yaw) Ry(pitch) Rx(roll)`，与现有 `carriage_model._rotation_matrix` 一致。保持建图帧的假设及实车精度未独立验证；保存前后E有异常变化时仍停止并保留现场。

session的 `head_mapping` 分别保存原始S/E、六维变换、局部初始化实际发送值及z来源，以及全局切图时的原始局部位姿、完整全局计算结果、实际发送值、地图/批次/时间和接口响应。E不参与求解变换，不会被发送值覆盖。

旧会话缺少六维变换时不自动补算后放行。切图期间检测移动、接口错误、地图不符、数据缺失或受理结果不明确时保留地图与发送意图，不自动重发，不自动驾驶；需现场核对。

## 融合位姿与独立实车进出库

启动、观察、运动和地图交接的平面位姿统一读取 TABLE 0x100，不再读取0x60；不新增里程计积分。雷达墙线控制、实测到点及A点回车退出保持原逻辑。日志旧wheel_pose字段仅作为读取兼容别名，实际来源见pose_source。

```bash
cd /home/neardi/ws_livox/src/agv_base_driver/agv_base_driver
/usr/bin/python3 -B -u -m DynamicMapping3D.main --profile head-lidar --config DynamicMapping3D/head_lidar/config.example.json --mode control --real --stage motion-test
```

该命令会对正并执行S→A→S，不创建或切换地图。到A点停稳后按回车退出。Conda Python 3.13不能加载板卡已有的Python 3.12扩展，须使用上述系统解释器；不自动降级。

坐标连续性只在同一地图阶段内检查。建图启停、切图和初始化分别建立新阶段，切换期间只用停车、速度和地图状态检查，不跨坐标系相减，也不能独立证明车辆未被外力移动。初始化受理不代表定位精度验收。旧会话仍可查看，新版本不自动恢复旧0x60停位记录；旧批次请用对应旧版处理。

## 建图参数位置

`FirstAutoTestV8/route_positions_config.py` 统一维护建图参数: `SAS` / `SASC` 维护路线点位, `DYNAMIC_SINGLE_BOX` 维护建图运动、雷达、定位与旧流程参数. 头顶雷达路线使用配置中的 `route` 选择；`SAS` 执行 S→A→S，`SASC` 执行 S→A→C，C 使用建图阶段控制器位姿绝对 X（当前为 4.7 米）。SASC 的 A→C 不依赖前墙，沿 S→A 建立的中心线行驶，中心线偏差直接由当前 `TABLE 0x100` 融合位姿计算；不使用额外的 PoseHistory 里程计外推。`CONFIG["dynamic_single_box"]` 保留作为兼容接口.
