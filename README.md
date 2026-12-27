# AGV / MID360 工作空间

常用功能从下表进入。现有包名、启动脚本与运行路径保持兼容。

| 功能 | 代码与配置 | 说明 |
|---|---|---|
| LoRa 呼叫器通讯 | `src/agv_base_driver/agv_base_driver/lora_caller.py` | [9600/8N1、站号 1](docs/LoRa呼叫器通讯.md) |
| 原地调头、指定航向 | `src/agv_base_driver/agv_base_driver/FirstAutoTestV8/api/rotation.py` | [函数调用](docs/原地调头函数说明.md) |
| 全局地图六箱、独立定点与调头 | `src/agv_base_driver/agv_base_driver/FirstAutoTestV8` | [入口、握手、路线与配置](src/agv_base_driver/agv_base_driver/FirstAutoTestV8/README.md) |
| 各货架路线、堆垛、充电 | 原 `agv_*.py` 启动入口 | [入口与状态](docs/旧入口兼容表.md) |
| 独立三维建图 | `src/agv_base_driver/agv_base_driver/DynamicMapping3D` | [头顶雷达入口与操作](src/agv_base_driver/agv_base_driver/DynamicMapping3D/HEAD_LIDAR_GUIDE.md)，[旧入口说明](src/agv_base_driver/agv_base_driver/DynamicMapping3D/README.md) |
| MID360 驱动 | `src/livox_ros_driver2` | 驱动与第三方资源独立保留 |
| 3D 避障与动态 ROI | `src/mid360_obstacle_avoidance` | [检测及启动说明](src/mid360_obstacle_avoidance/README.md) |
| 悬空物检测与旧二维工具 | `src/mid360_suspended_object_detection` | [检测说明及二维退役状态](src/mid360_suspended_object_detection/README.md) |
| 统一网页 | `src/mid360_dashboard` | [工作台启动与接口](src/mid360_dashboard/README.md)；不合并后端检测进程 |
| 旧侧墙/PLC检测 | `src/lidar_avoidance_node` | 仍有声明依赖，暂不认定废弃 |

- [模块职责与配置来源](docs/模块职责与配置来源.md)
- [整理验收与回退](docs/整理验收与回退.md)
- `reports/`：已完成的测试记录、历史终端输出。
- `tools/`：打包等工程工具。
- `archive/`：已确认退出运行链的资料；包含 COLCON_IGNORE。

`build/`、`install/`、`log/` 仍由 colcon 管理；运行日志和正在使用的扫描数据维持原路径。不要把现场运动脚本当作自动离线测试运行。


> 导航核对来源：各包 README、launch 文件及 AGV 模块入口；配置以板卡当前文件为准。
