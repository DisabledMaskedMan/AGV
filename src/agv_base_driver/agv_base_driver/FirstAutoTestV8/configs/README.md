# FirstAutoTestV8 现场日常改参速查表

每个配置文件都已按 **【一、最常用】置顶、旧版遗留参数放底部** 排好版；平时联调只需要看下面 5 个文件的前半部分：

| 想改什么 | 打开哪个文件 | 看最前面的哪个配置项 |
| :--- | :--- | :--- |
| **取货交接点（奇偶点 & 排距）** | `configs/motion.py` | `turnaround_return_points`（`yaw_mode="pickup"`，只改 `odd`/`even` 取货朝向和 `row_x_step_m`，第1箱与退回自动+180°联动） |
| **退库 21 号门口途径点距离** | `configs/motion.py` | `turnaround_return_door_waypoint_outside_m`（默认 `2.1` 米） |
| **进库 / 退库门内外速度** | `configs/motion.py` | `door_speed`（进库门外 `0.8`、门前 `1.5m` 起 `0.4`；退库车内 `0.4`、出门 `2.1m` 后 `1.2`） |
| **各阶段加减速 / 转向速度** | `configs/motion.py` | `fixed_route_parameters`（`loading_route1` / `loading_route2` / `return` / `final_return`） |
| **原地调头速度、刹车与选向** | `configs/rotation.py` | `fast_turn_*` 参数 + `loaded_turn_direction`（`"shortest"` 旧逻辑 / `"auto_2d_lidar"` 2D雷达自动选宽侧 / `"cw"` 顺时针 / `"ccw"` 逆时针） |
| **安全检测总开关（防撞/悬空/货箱/行人）** | `configs/safety.py` | `laser_switch_at_dynamic_point2` + `loading_safety` 前 3 行总开关 |
| **自动握手 / 人工确认 / 日志级别** | `configs/operation.py` | `point_4_confirmation_mode`（`handshake_turnaround` / `manual_turnaround`）、`terminal_log_level`（`core` / `debug`） |
| **自主建图开关与全局地图名** | `configs/operation.py` | `batch_start.use_local_map`（`False` 直接跑 / `True` 先自主建图）、`batch_start.expected_global_map`（`None` 自动认当前全局图，或填具体地图名） |
| **六箱放货前墙距离、每箱中线间隙与排距** | `configs/layout.py` | `point20_base_algorithm2`（`前后偏移`、`各箱地脚距中线间隙_cm`）+ `box_layouts` 的 `前后` 排距 |

> 注：`configs/experimental.py`、`configs/fixed.py` 与各文件底部的“旧流程遗留/未启用”区块在当前正式六箱联调中不生效，日常无需修改。
