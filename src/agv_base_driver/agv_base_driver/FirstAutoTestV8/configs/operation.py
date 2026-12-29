# 用途：运行模式配置：取货握手模式、师弟节点话题与预检超时、日志级别与启动入口。
"""运行入口、握手和日志。"""

OPERATION = {
    # ========================================================================
    # 【一、最常用】联调握手模式、日志级别与师弟节点检查
    # ========================================================================
    # 正式六箱取货确认方式：
    #   "handshake_turnaround" : 全自动 ROS 双向 ok 握手（与师弟 nav6_node 联调）
    #   "manual_turnaround"    : 终端回车人工确认（无师弟节点单测时使用）
    "point_4_confirmation_mode": "handshake_turnaround",
    "turnaround_confirmation_timeout": 210.0,  # 等待师弟取货返回 ok 的超时（秒）

    # 终端日志详细度："core"=简洁核心输出；"debug"=打印逐点坐标与原始消息
    "terminal_log_level": "core",
    "entry_voice_interval_s": 3.0,             # 进库语音播报最小间隔（秒）
    "log_dir": None,                           # 运行日志目录（None=使用 FirstAutoTestV8/logs/）

    # 与师弟 nav6_node 联调的 ROS 2 话题与在线预检参数
    "pickup_status_topic": "/agv/pickup_status",         # 本程序发布：请求取货 ok
    "navigation_status_topic": "/agv/navigation_status", # 本程序订阅：师弟取货完成 ok
    "pickup_peer_state_topic": "/nav6/state",            # 师弟只读状态心跳话题（JSON）
    "pickup_peer_discovery_timeout_s": 2.0,              # 启动等待师弟节点发现上限（秒）
    "pickup_peer_state_max_age_s": 3.0,                  # 师弟心跳允许最大延迟（秒）

    # ========================================================================
    # 【二、作业入口与地图模式】
    # ========================================================================
    "workflow_mode": "six_box",          # 正式入口固定 six_box
    "localization_mode": "global_map",   # 全局地图定位
    "batch_start": {
        "trigger": "cli",                # 命令行启动
        "use_local_map": False,          # False=直接用当前地图跑六箱；True=先居中自主建图(S→A→C→S)再切局部图跑六箱
        "expected_global_map": None,     # 自主建图前校验的全局地图名：填如 "1222801_1" 锁死该全局图；填 None 自动认底盘当前非临时全局图
        "local_plan_mode": "saved_map_scan",
        "local_mapping_config": "DynamicMapping3D/head_lidar/config.sasc_test.json",
        "button": {
            "enabled": False,
            "caller_id": 2,
            "button_id": 1,
            "global_mapping_start_pose": None,
        },
    },

    # ========================================================================
    # 【三、兼容校验保留键（启动校验要求保持默认值，请勿删除或改动）】
    # ========================================================================
    "standalone_box_index": 0,
    "operation_mode": "normal",
}
