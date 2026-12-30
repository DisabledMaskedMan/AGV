# 用途：原地调头配置：快速调头速度、反推刹车、停稳判定、舵轮与方向选向。
"""现场标定的单舵轮原地调头参数。"""

ROTATION_CONFIG = {
    # ========================================================================
    # 【一、最常用 · 当前生效】快速原地调头与停稳参数（fast_turn_enabled=True）
    # ========================================================================
    "fast_turn_enabled": True,             # 总开关：True=快转+反推刹车+零停顿回舵
    "fast_turn_speed_m_s": 0.95,           # 巡航旋转轮速（米/秒）
    "fast_turn_startup_boost_m_s": 1.50,   # 起步超前补偿轮速（消除重载起步慢，米/秒）
    "fast_turn_slow_down_deg": 45.0,       # 距目标剩余多少度开始减速（度）
    "fast_turn_brake_xvel_m_s": 0.90,      # 到达提前停点后的反推刹车轮速（米/秒）
    "fast_turn_brake_release_m_s": 0.19,   # 轮速降到此值以下撤销反推刹车，防反转（米/秒）
    "fast_turn_brake_max_time_s": 1.8,     # 反推刹车最长持续时间（秒）
    "fast_turn_stop_scale": 0.922,         # 停距模型缩放系数（微调最终落角偏早/偏晚）
    "fast_turn_stop_confirm_s": 0.06,      # 停稳判定：零速后连续保持停稳时长（秒）
    "fast_turn_stop_confirm_v_m_s": 0.015, # 停稳判定：0x20 轮速低于此值视为停稳（米/秒）

    # 原点0重载调头（载着箱子原地转180°对准车厢）的旋转方向选择：
    #   "auto_2d_lidar" : 【当前已开启】调头前自动用顶部主2D雷达测车左右空地，货叉自动往更宽那侧摆过去
    #   "cw"            : 强制【顺时针】转（俯视车顶顺时针；载货调头时货叉向车头左手边摆）
    #   "ccw"           : 强制【逆时针】转（俯视车顶逆时针；载货调头时货叉向车头右手边摆）
    #   "shortest"      : 不限定方向，按角度哪边近转哪边（旧逻辑）
    "loaded_turn_direction": "auto_2d_lidar",
    "loaded_turn_lidar_min_safe_m": 1.8,   # 左右两侧均窄于此值(米)时终端提醒，仍选较宽侧
    "loaded_turn_lidar_max_range_m": 4.0,  # 2D雷达统计左右空地的最大半径(米，聚焦车周4米转弯圈)

    # ========================================================================
    # 【二、常用 · 当前生效】舵轮、容差、超时与通信地址
    # ========================================================================
    "yaw_tolerance_deg": 10.0,             # 调头完成允许的最终航向误差（度）
    "timeout": 45.0,                       # 单次原地调头总超时（秒）
    "max_drive_speed_m_s": 1.5,            # 1202 调头允许下发的最大轮速上限（米/秒）
    "steering_angle_rad": 1.57,            # 舵轮转入目标角（约 90°，弧度）
    "steering_speed_rad_s": 0.20,          # 舵轮转入角速度（弧度/秒；fast_turn回舵自动>=0.50）
    "steering_tolerance_rad": 0.06,        # 舵轮到位判定容差（弧度）
    "steering_timeout": 8.0,               # 舵轮转入到位超时（秒）
    "steer_return_hold_time": 0.5,         # 无法读取 0x24 舵角时的回舵保守等待（秒）
    "control_period": 0.01,                # 调头闭环控制周期（秒，100Hz）
    "max_position_drift": 3.0,             # 调头期间允许的最大中心 XY 漂移保护（米）
    "feedback_yaw_source": "table",        # 航向反馈来源（table=读取 TABLE 0x100）
    "table_url": "ws://192.168.31.7:6060", # 底盘 TABLE WebSocket 地址
    "drive_url": "ws://192.168.31.7:1202", # 底盘 1202 驱动 WebSocket 地址

    # 底盘激光防撞切区（仅当 0x162=0 防撞开启时生效；0x162=1 屏蔽防撞时自动跳过）：
    # 正常行走为通道 0，原地调头前切为通道 3，调头结束（含正常/超时/异常退出）后恢复为通道 0。
    "laser_area_switch_enabled": True,     # 调头时是否自动切换底盘激光防撞通道（0x480）
    "rotation_laser_area": 3,              # 原地调头时发送的防撞通道（0x480=3）
    "normal_laser_area": 0,                # 正常行走 / 调头结束恢复的防撞通道（0x480=0）
    "pause_on_soft_stop_enabled": True,    # 调头中遇到软急停(行人/避障)或防撞触发时原地保舵暂停并保持通道3，解除后自动续转
    "pause_clear_confirm_s": 0.20,         # 软急停/防撞解除后连续确认无触发的时长（秒），再恢复旋转

    # ========================================================================
    # 【三、未启用 / 旧版调头参数】
    # 注意：上方 fast_turn_enabled=True 时以下参数不参与当前运行，仅作关闭 fast_turn 回退保留。
    # ========================================================================
    # --- 旧版 0.60 m/s 滑行调头参数 ---
    "drive_speed_m_s": 0.60,
    "min_drive_speed_m_s": 0.05,
    "min_rotate_speed_m_s": 0.12,
    "slow_down_angle_deg": 60.0,
    "stop_lead_angle_deg": 10.0,
    "turn_180_slow_down_deg": 150.0,
    "turn_180_stop_lead_deg": 20.0,
    "turn_180_coast_deg_per_mps": 90.0,
    "stop_hold_time": 3.0,
    "max_stop_yaw_rate": 0.02,
    "stop_settle_samples": 3,
    "stop_hold_timeout": 8.0,
    "settle_samples": 2,

    # --- 未启用的级联 PID 实验参数（cascade_control_enabled=False） ---
    "cascade_control_enabled": False,
    "yaw_position_kp": 1.50,
    "max_desired_yaw_rate": 0.90,
    "yaw_rate_to_xvel_gain": 0.6,
    "yaw_rate_kp": 0.16,
    "yaw_rate_ki": 0.0,
    "yaw_rate_integral_limit": 0.0,

    # --- 未启用的调头位置纠偏实验参数（position_hold_enabled=False） ---
    "position_hold_enabled": False,
    "position_tolerance_m": 0.05,
    "position_correction_speed_m_s": 0.05,
    "position_correction_timeout": 8.0,
    "position_correction_max_distance_m": 0.50,
}


ROTATION = {
    "rotate_in_place": ROTATION_CONFIG,
}
