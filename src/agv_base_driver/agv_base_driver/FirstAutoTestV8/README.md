# FirstAutoTestV8 现场操作与配置手册

> 当前默认模式：**全局地图正式六箱联调**（`configs/operation.py`：`workflow_mode="six_box"`、`point_4_confirmation_mode="handshake_turnaround"`）。  
> 旧版千行历史实验记录已完整归档至 [docs/README_HISTORICAL_ARCHIVE.md](docs/README_HISTORICAL_ARCHIVE.md)。

---

## 一、最常用指令（直接复制运行）

### 1. 启动正式六箱作业
> 联调握手模式下，程序启动时会自动检查外部取货节点是否在线。

```bash
cd /home/neardi/ws_livox/src/agv_base_driver/agv_base_driver
source /opt/ros/jazzy/setup.bash
/usr/bin/python3 -B -u -m FirstAutoTestV8.main
```

### 2. 独立原地调头 / 指定航向
> 角度规则：**正数 = 逆时针**，**负数 = 顺时针**；默认启用 `configs/rotation.py` 的快速调头（`fast_turn`）参数。

```bash
cd /home/neardi/ws_livox/src/agv_base_driver/agv_base_driver

# 原地调头 180°（逆时针 / 顺时针）
/usr/bin/python3 -B rotate_in_place_test.py --angle 180
/usr/bin/python3 -B rotate_in_place_test.py --angle -180

# 相对旋转 90°（逆时针 / 顺时针）
/usr/bin/python3 -B rotate_in_place_test.py --angle 90
/usr/bin/python3 -B rotate_in_place_test.py --angle -90

# 转到全局地图绝对航向（单位：度，例如 0° / 180°）
/usr/bin/python3 -B rotate_in_place_test.py --target-yaw 0
/usr/bin/python3 -B rotate_in_place_test.py --target-yaw 180

# 关闭快速模式、用旧版保守停车逻辑对照测试
/usr/bin/python3 -B rotate_in_place_test.py --angle 180 --no-fast-turn
```

### 3. 运行中常用控制与恢复
- **临时软暂停（不中断整批）**：在运行终端按一次 `Ctrl+C`，按提示继续或退出。
- **拍急停 / 切手动模式后恢复**：支持暂停等待恢复后继续执行（已忽略手动模式提示码 `10032`）；处理完毕后切回自动并解除急停/软停，按终端提示恢复即可。
- **外部取货等待中手动续跑**（仅当车已停稳在原点 0、急停/软停已解除，且需人工放行本箱时使用）：
  ```bash
  source /opt/ros/jazzy/setup.bash
  ros2 topic pub --once /agv/navigation_status std_msgs/msg/String "{data: 'ok'}"
  ```
- **一键回 56 点车库**：启动阶段在交互提示中输入 `return_garage`。

---

## 二、日常改参速查

所有日常参数均已按 **【最常用置顶、历史遗留放底部】** 整理，详细清单见 [configs/README.md](configs/README.md)：

| 想改什么 | 文件 | 核心配置项 |
|---|---|---|
| **取货交接点（奇偶点 & 排距）** | `configs/motion.py` | `turnaround_return_points`（`yaw_mode="pickup"`，直接填货叉朝货架的取货 `(x, y, yaw)`，第 1 箱与第 1~5 箱退回自动 +180° 联动） |
| **退库 21 号门口途径点** | `configs/motion.py` | `turnaround_return_door_waypoint_outside_m`（默认车厢中线出门 `2.1 m`） |
| **进库 / 退库门内外分段速度** | `configs/motion.py` | `door_speed`（进库门外 `0.8`、门前 `1.5m` 起 `0.4`；退库车内 `0.4`、出门 `2.1m` 后 `1.2` m/s） |
| **原地调头速度与选向** | `configs/rotation.py` | `rotate_in_place`：`fast_turn_*` 参数；`loaded_turn_direction`（`"auto_2d_lidar"` 2D 雷达自动选宽侧 / `"shortest"` / `"cw"` 顺时针 / `"ccw"` 逆时针） |
| **安全检测开关** | `configs/safety.py` | `laser_switch_at_dynamic_point2`（`0x162` 避障）与 `loading_safety`（货箱 / 悬空 / 视觉检测开关） |
| **握手模式 / 日志 / 建图开关** | `configs/operation.py` | `point_4_confirmation_mode`、`terminal_log_level`、`batch_start.use_local_map` |
| **放货前墙距离 & 各箱中线间隙** | `configs/layout.py` | `point20_base_algorithm2`（`前后偏移`、`各箱地脚距中线间隙_cm`）与 `box_layouts` 排距 |

---

## 三、当前正式六箱完整流程速览

1. **启动与扫描**：检查外部取货对端在线 → 扫描车厢并拟合中线 → 生成 6 箱 `16 / 17 / 18 / 20` 放货点与退库 21 号门口途径点。
2. **第 1 箱首程**：从扫描位走 `2 → 29`（直接按 `odd` 取货朝向到位，不额外调头）→ 发 `ok` 等取货。
3. **每箱重载调头与进库（第 1~6 箱）**：收到取货完成 `ok` → 在原点 0 执行重载原地调头（默认由 2D 雷达 `scan_link` 检测左右空间并自动选更宽一侧旋转）→ 走单段路线 `2 → 200 → 16 → 17 → 18 → 20` 进库 → 到达后降叉放箱。
4. **放完退库与交接**：
   - **第 1~5 箱**：走单段退库路线 `2 → 200 → 21 → 29/30`（带行进中降叉监控）→ 到位后空载原地调头 180°（自动计算方向，让货叉朝奇偶点中点一侧扫过）→ 发 `ok` 进入下一箱取货。
   - **第 6 箱**：走 `20 → 57` 结束本批作业。

---

## 四、其他入口、离线单测与日志

### 其他启动入口
```bash
cd /home/neardi/ws_livox/src/agv_base_driver/agv_base_driver
source /opt/ros/jazzy/setup.bash

# 独立定点六箱测试（固定坐标，不扫车厢）
/usr/bin/python3 -B -u -m FirstAutoTestV8.fixed_main
```

### 离线单测（不连接实车、不下发运动指令）
```bash
PYTHONPATH=/home/neardi/ws_livox/src/agv_base_driver/agv_base_driver pytest -q \
  /home/neardi/ws_livox/src/agv_base_driver/agv_base_driver/FirstAutoTestV8/tests/test_return_waypoint21_and_turn_dir.py \
  /home/neardi/ws_livox/src/agv_base_driver/agv_base_driver/FirstAutoTestV8/tests/test_handoff_guard_and_speed.py
```

### 日志目录
- 每次运行的详细事件、耗时与扫描点位日志保存在 `FirstAutoTestV8/logs/`（如 `run_YYYYMMDD_HHMMSS.json`）。

---

## 五、专项文档与历史归档

- [configs/README.md](configs/README.md)：配置文件置顶速查表
- [LOCAL_MAP_SIX.md](LOCAL_MAP_SIX.md)：自主建图 / 局部图六箱说明
- [LOADING_SAFETY.md](LOADING_SAFETY.md)：进库安全检测（货箱 / 悬空 / 视觉）说明
- [BUTTON_BATCH_ENTRY.md](BUTTON_BATCH_ENTRY.md)：LoRa 按键触发批次入口说明
- [docs/README_HISTORICAL_ARCHIVE.md](docs/README_HISTORICAL_ARCHIVE.md)：原版完整历史 README 归档（含早期单箱、速度对照与相机补偿记录）
