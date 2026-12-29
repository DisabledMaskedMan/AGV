# 用途：扫描配置：车厢尺寸、雷达采样、墙线拟合、角点和坡面补偿。
"""车厢扫描、雷达几何和角点拟合。"""

SCAN = {
    # 全局地图六箱算法2平地扫描试验。Y（米）与 yaw（弧度）均为绝对值。
    # 任一项设为 None 即沿用该项的控制器原值，不叠加横向补偿。
    "six_scan_x_m": 0.941,  # 2026-12-29三姿态标定 0.925->0.941（同步至底盘平台后可改回None）
    "six_scan_y_m": None,  # 原软件覆盖 0.0355，已同步至底盘平台
    "six_scan_yaw_rad": None,  # 原软件覆盖 -0.01145，已同步至底盘平台
    # 新 fixed_model 使用 carriage_model；legacy_corners 使用下面旧参数。
    # upper/lower/right 是历史英文键名，不代表真实车辆上/下/右方向。
    "RANSAC_THRESHOLD": 0.01,
    "CORNER_THRESHOLD": 0.05,
    "RANSAC_ITERATIONS": 2000,
    "MIN_INLIERS": 80,
    "RANSAC_THRESHOLD4": 0.02,
    "RANSAC_ITERATIONS4": 500,
    "MIN_INLIERS4": 80,

    # 车厢左/右侧边线：门口扫描时允许覆盖到 +/-90 度。
    "UPPER_LINE_ANGLE_MIN_DEG": 0.0,
    "UPPER_LINE_ANGLE_MAX_DEG": 90.0,
    "LOWER_LINE_ANGLE_MIN_DEG": -90.0,
    "LOWER_LINE_ANGLE_MAX_DEG": 0.0,
    "UPPER_LOWER_ANGLE_THRESHOLD": 0.0,
    "LINE_ANGLE_DETECT_THRESHOLD": 5.0,

    # 后左/后右角恢复较宽的后方区域，允许角点落在45~90度范围。
    "LEFT_UPPER_ANGLE_MIN_DEG": 45.0,
    "LEFT_UPPER_ANGLE_MAX_DEG": 180.0,
    "LEFT_LOWER_ANGLE_MIN_DEG": -180.0,
    "LEFT_LOWER_ANGLE_MAX_DEG": -45.0,
    "FRONT_POINT_RANGE_MIN": -45.0,
    "FRONT_POINT_RANGE_MAX": 45.0,
    "R2C_X": 0.94,
    "R2C_Y": 0.0,

    # 主车厢雷达扫描采样控制：开机过滤帧不计入以下次数。
    # 平地 fixed_model：先丢弃4次，再采集9-4=5帧不同的原始点云。
    # 去重时重复响应不占采样次数，实际 getLaser 请求次数可以大于9。
    # 关闭去重时恢复按请求次数采样。坡面和旧版模式保持原行为。
    "scan_total_samples": 9,
    "scan_discard_samples": 4,
    "scan_require_unique_frames": True,
    "scan_unique_timeout_s": 20.0,  # 从预丢弃结束起计时，收不齐则停止并提示重扫
    "scan_duplicate_retry_s": 0.20,  # 收到重复点云后再请求的间隔（秒）

    # 参与计算的扫描帧中至少需要成功得到这么多帧四角点。
    "scan_min_successful_samples": 3,

    # 平地默认 fixed_model；坡面仅在完成现场验收后手动选 fixed_model_slope。
    # 旧角点算法使用 legacy_corners。
    "carriage_detection_mode": "fixed_model",  # 车厢扫描算法，fixed_model 使用三墙模型
    "carriage_yaw_source": "left_wall",  # 用左侧墙确定车厢航向

    # 角点来源：three_wall 保留原算法；two_wall 使用当次前墙、左墙独立拟合的交点。
    # two_wall 要求 carriage_yaw_source=left_wall；修改后重新启动。
    # 切换时只留下面一行生效，另一行加 # 注释；修改后重新启动。
    # two_wall：先三墙识别，再两墙求角；两墙失败自动使用本次三墙结果。
    "carriage_corner_source": "two_wall",  # two_wall 用前墙、左墙交点作为左前角

    # "carriage_corner_source": "three_wall",  # 原三墙角点
    "carriage_model": {
        # 标称内壁尺寸；拟合优先采用可见墙面的实测尺寸，允许偏差10cm。
        "length_m": 4.2,
        "width_m": 2.1,
        # 地图位姿来自 TABLE 0x100；scan_link 二维外参实时读取。
        # 平地模式不读取控制器 posture，固定使用二维平面 roll/pitch=0°。
        "max_abs_tilt_deg": 7.0,
        "max_tilt_span_deg": 0.5,
        # 保留兼容键；当前快速路径按每帧地图位姿转换后统一融合。
        "fit_in_sensor_frame": True,
        "max_vehicle_yaw_span_deg": 0.5,
        # 1.25 cm preserves more wall detail than 2.5 cm while keeping the
        # fused RANSAC cloud compact.
        "voxel_size_m": 0.0125,
        "roi_angle_min_deg": -30.0,
        "roi_angle_max_deg": 30.0,
        "roi_range_min_m": 0.5,
        # 十几米目标不能使用8m上限；角度范围保持窄，避免杂线占满候选集。
        "roi_range_max_m": 15.0,
        "ransac_threshold_m": 0.025,
        "ransac_iterations": 1200,
        "min_line_inliers": 20,
        # 正面墙宽2.1m，左右侧墙长度4.2m。
        "min_front_coverage_m": 1.6,
        "min_side_coverage_m": 2.5,
        "orthogonal_tolerance_deg": 8.0,
        "parallel_tolerance_deg": 12.0,
        "max_rms_error_m": 0.05,
        "min_total_inliers": 120,
        "require_both_sides": True,
        # Pair lines broadly because RANSAC offsets are noisy, then fit the
        # observed dimensions within the nominal-size +/- 10 cm envelope.
        "side_width_tolerance_m": 0.25,
        "dimension_fit_tolerance_m": 0.10,
        # 保留足够多的不同方向/不同位置墙段，避免环境长线挤掉车厢墙。
        "max_line_candidates": 64,
        # 长轴先验为车厢相对scan_link方向；0度表示与雷达x轴同向。
        # 地图中会叠加TABLE位姿yaw，直线方向按180度等价处理。
        "expected_axis_yaw_offset_deg": 0.0,
        "expected_axis_tolerance_deg": 20.0,
        # 单帧允许更少内点，多帧聚合后使用上面的120点验收。
        "frame_min_total_inliers": 24,
        "min_consistent_frames": 3,
        "max_frame_yaw_span_deg": 4.0,
        "max_frame_corner_spread_m": 0.20,
        "max_vehicle_position_span_m": 0.05,
        # 调试时保存拟合前/后的二维点云图片；正式运行关闭即可。
        "diagnostic_plots_enabled": False,
        "diagnostic_plots_dir": "/home/neardi/ws_livox/src/agv_base_driver/agv_base_driver/FirstAutoTestV8/diagnostics/output",
    },
    "slope_compensation": {
        # 仅 fixed_model_slope 使用；到地面高度暂代姿态旋转参考点高度。
        "two_d_laser_effective_height_m": 1.83,
        "calibration_samples": 30,
        "calibration_max_position_span_m": 0.02,
        "calibration_max_attitude_span_deg": 0.2,
        "max_relative_tilt_deg": 6.0,
        # 未做平地/正负坡度实车验收前，候选 POINT_20 不进入路线。
        "slope_compensation_verified": False,
    },
}
