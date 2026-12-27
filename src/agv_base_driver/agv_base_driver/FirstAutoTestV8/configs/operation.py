# 用途：运行配置：全局图／局部图切换、取货确认、语音和日志。
"""运行入口、握手和日志。"""

OPERATION = {
    "entry_voice_interval_s": 3.0,  # 进库语音提示最小间隔（秒）

    # 默认仍运行现有六箱流程；动态批次通过 --stage 或此模式显式启用。
    "workflow_mode": "six_box",  # 运行正式六箱流程

    # 整批入口和每箱确认独立；CLI选择全局/先建局部图，按钮尚未接入派车。
    "batch_start": {
        "trigger": "cli",  # 由命令行启动整批作业
        "use_local_map": False,  # False 使用当前全局图，True 先建局部图再跑六箱
        "local_plan_mode": "saved_map_scan",  # 局部图规划方式：切图后复扫／配准转换／建图中复扫
        "local_mapping_config": "DynamicMapping3D/head_lidar/config.sasc_test.json",  # 局部建图参数文件
        "button": {
            "enabled": False,
            "caller_id": 2,
            "button_id": 1,
            "global_mapping_start_pose": None,  # 未来现场填写全局(x,y,yaw)，rad
        },
    },

    # 正式入口仅允许 global_map；carriage_local 实验配置保留供独立模块读取。
    "localization_mode": "global_map",  # 全局地图定位；carriage_local 为独立实验选项

    # 正式入口：handshake_turnaround 双向ok / manual_turnaround 终端确认。
    # 旧 manual / camera / fixed 取放货流程不能通过启动校验。
    "point_4_confirmation_mode": "manual_turnaround",  # 握手取货；manual_turnaround 为终端人工确认
    "turnaround_confirmation_timeout": 210.0,

    # 终端默认只显示运行和补偿结论；改为 debug 才显示路线逐点、原始消息等详情。
    "terminal_log_level": "core",  # 终端日志级别，core 为简洁输出
    "pickup_status_topic": "/agv/pickup_status",  # 本程序只发布：请求取货ok
    "navigation_status_topic": "/agv/navigation_status",  # 本程序只订阅：完成ok

    # 旧单箱选择键供兼容读取；正式入口只允许完整六箱（0）。
    "standalone_box_index": 0,

    # 运行记录目录；None时使用本模块下的logs/。
    "log_dir": None,

    # 旧操作模式键供兼容读取；正式入口只允许 normal。
    "operation_mode": "normal",
}
