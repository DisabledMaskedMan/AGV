# 用途：原地调头配置：速度、舵轮角度、航向容差和停止条件。
"""现场标定的单舵轮原地调头参数。"""

ROTATION_CONFIG = {
        "timeout": 45.0,
        "yaw_tolerance_deg": 10.0,
        "drive_speed_m_s": 0.60,
        "min_drive_speed_m_s": 0.05,
        # 原地旋转减速阶段的最低速度；与普通旧参数分开，便于实车标定。
        "min_rotate_speed_m_s": 0.12,
        # yaw位置环+ yaw_rate速度环级联控制；默认关闭，便于与旧逻辑对比。
        "cascade_control_enabled": False,
        "feedback_yaw_source": "table",
        "stop_lead_angle_deg": 10.0,
        # Relative +180 deg at 0.60 m/s. Other turns keep the general settings.
        "turn_180_slow_down_deg": 150.0,
        "turn_180_stop_lead_deg": 20.0,  # 无足够轮速样本时沿用固定提前角
        # 仅用于默认空载 +180° 标定。设为 0 可恢复固定提前角。
        "turn_180_coast_deg_per_mps": 90.0,
        # fast_turn 模式（起步超前补偿 + 解析停距模型 + 0x20闭环反推刹车 + 零停顿回舵）
        "fast_turn_enabled": True,
        "fast_turn_speed_m_s": 0.95,
        "fast_turn_slow_down_deg": 45.0,
        "fast_turn_startup_boost_m_s": 1.50,
        "fast_turn_brake_xvel_m_s": 0.90,
        "fast_turn_brake_release_m_s": 0.19,
        "fast_turn_brake_max_time_s": 1.8,
        "fast_turn_stop_scale": 0.922,
        "fast_turn_stop_confirm_s": 0.06,
        "fast_turn_stop_confirm_v_m_s": 0.015,
        "yaw_position_kp": 1.50,             # 1/s
        "max_desired_yaw_rate": 0.90,        # rad/s
        "yaw_rate_to_xvel_gain": 0.6,       # (m/s)/(rad/s)
        "yaw_rate_kp": 0.16,                # (m/s)/(rad/s)
        "yaw_rate_ki": 0.0,                # (m/s)/rad
        "yaw_rate_integral_limit": 0.0,     # rad
        # 现场已验证可用的掉头速度上限。
        "max_drive_speed_m_s": 1.5,
        "steering_angle_rad": 1.57,
        "steering_speed_rad_s": 0.20,
        "steering_tolerance_rad": 0.06,
        "steering_timeout": 8.0,
        "slow_down_angle_deg": 60.0,  # 度，剩余角度小于此值时减速
        # STOP_HOLD 的第一版实车标定起始值，不代表理论最优值。
        "stop_hold_time": 3.0,       # 秒，最小停止保持时间
        "max_stop_yaw_rate": 0.02,   # rad/s，稳定判定的最大 yaw 速率
        "stop_settle_samples": 3,    # 次，连续满足 yaw 速率阈值的采样数
        "stop_hold_timeout": 8.0,    # 秒，STOP_HOLD 稳定判定超时
        # 回舵时如果无法读取 TABLE 0x24，使用此保守等待时间（秒）。
        "steer_return_hold_time": 0.5,
        "control_period": 0.01,      # 秒，控制循环周期
        "settle_samples": 2,
        "max_position_drift": 3.0,
        "position_hold_enabled": False,
        "position_tolerance_m": 0.05,
        "position_correction_speed_m_s": 0.05,
        "position_correction_timeout": 8.0,
        "position_correction_max_distance_m": 0.50,
        "table_url": "ws://192.168.31.7:6060",
        "drive_url": "ws://192.168.31.7:1202",
    }


ROTATION = {
    # 掉头参数。当前底盘的实际运动控制使用 1202/cmd_vel：
    # drive_speed_m_s           xvel，单位 m/s；这是掉头的可调速度
    # min_drive_speed_m_s       接近目标时的最低 xvel，单位 m/s
    # steering_angle_rad        舵轮目标角，1.57 rad 约等于 90 度
    # steering_speed_rad_s      thetavel，舵轮转动速度，单位 rad/s
    # steering_tolerance_rad    舵轮到位判定阈值，单位 rad
    # timeout                   最长掉头时间（秒）
    # yaw_tolerance_deg         允许的最终航向误差（度）
    # slow_down_angle_deg       剩余多少度时开始减速（度）
    # control_period            控制周期（秒）；0.05≈20Hz
    # settle_samples            连续满足误差的次数
    # max_position_drift        允许的 XY 漂移（米）。1202 是舵轮枢轴转向，
    #                           不承诺绕车体几何中心零漂移。
    # 命令行参数传入时会覆盖这里的默认值。
    "rotate_in_place": ROTATION_CONFIG,  # 原地调头参数，数值定义在本文件的 ROTATION_CONFIG
}
