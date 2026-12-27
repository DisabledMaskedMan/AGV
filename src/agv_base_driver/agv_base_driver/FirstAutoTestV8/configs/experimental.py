# 用途：实验和兼容配置：SAS／SASC 建图点位、动态单箱和旧相机流程。
"""头顶雷达建图路线参数，距离单位为米。

S 为建图起点，使用开始建图时的车辆位置自动记录，无需填写坐标。
A 以距前墙的距离确定；SASC 的 C 使用建图阶段控制器位姿的绝对 X 坐标。
"""

SAS = {
    "a_front_wall_distance_m": 2.1,
    "entry_distance_limit_enabled": False,
    "entry_max_distance_m": 5.2,
}

SASC = {
    "a_front_wall_distance_m": 2.1,  # A 到前墙的距离
    "entry_distance_limit_enabled": False,
    "entry_max_distance_m": 5.2,
    "c_map_x_m": -10,               # 建图阶段控制器位姿的绝对 X
}
# Historical spelling retained for callers that imported the reserved route
# before it was wired into the head-lidar workflow.
SASCS = SASC

# 建图和旧流程配置: dynamic_single_box
# 头顶雷达正式建图和独立测试按配置选择 SAS 或 SASC。
# 下方包括复用参数和旧入口参数；头顶雷达 A 与入库行程保护由上方 SAS 覆盖。
DYNAMIC_SINGLE_BOX = {
        # --- 地图与建图 ---
        # 旧动态单箱启用标志，头顶雷达独立入口不以此开关启动。
        "enabled": False,
        # 旧建图接口地图维度：3d 为三维。
        "map_dimension": "3d",
        # 三维状态接口，None 时推导默认地址。
        "map3d_sse_url": None,  # 默认从6060地址推导同主机9999的三维状态接口
        # None 表示启动时通过 getMapDataRedis 读取当前地图名。
        # 原全局地图名；None 时读取当前地图名。
        "global_map_name": None,
        # 地图楼层标识。
        "floor": "1",
        # 临时地图名称前缀。
        "temp_map_prefix": "carriage_batch",
        # 旧动态批次箱数。
        "box_count": 6,
        # 旧建图导航速度，米/秒；头顶雷达侧墙速度另在 side_wall 中设置。
        "mapping_speed_m_s": 0.5,
        # 建图开始前等待停稳的时间，秒。
        "mapping_start_settle_s": 1.0,
        # 建图启动超时，秒。
        "mapping_start_timeout_s": 10.0,
        # 旧流程对齐：建图前在 S 点复用 fixed_model 扫描车厢方向，并将车头调到
        # 与车厢长轴平行；头顶雷达另有侧墙居中与转向控制。
        # 旧流程建图前是否对齐。
        "mapping_pre_align_enabled": True,
        # 旧流程对齐航向容差，度。
        "mapping_pre_align_yaw_tolerance_deg": 1.0,
        # 旧流程对齐超时，秒。
        "mapping_pre_align_timeout_s": 120.0,
        # 动态批次建图默认使用2D雷达墙距闭环；navigation/table仅作备用。
        # 旧建图控制类型：wall_distance、navigation 或 table。
        "mapping_control_mode": "wall_distance",  # wall_distance / navigation / table
        # 旧流程段间人工确认开关。
        "mapping_confirm_segments": False,  # --mapping-confirm-segments可临时启用
        # 旧墙距流程使用 0x60；头顶雷达使用 0x100 控制器融合位姿，不积分速度。
        # 旧流程 S 为轮式原点；头顶雷达使用融合位姿，C 是 S 外侧的相对位置。
        # --- 进出库与运动保护 ---
        # 行程、反馈和停车保护；头顶雷达复用其中部分字段。
        "wheel_mapping": {
            # 可选故障保护默认关闭，不替代实时雷达到点，也不采用固定进库包络。
            # 入库行程保护开关；头顶雷达由上方 SAS 覆盖。
            "entry_distance_limits_enabled": False,  # 进库距离保护关闭；不参与正常到点
            # 入库最大行程，米；关闭保护时不限制正常入库，头顶雷达由 SAS 覆盖。
            "entry_max_distance_m": 5.2,
            # 前墙稳定确认所需独立帧数。
            "radar_stable_samples": 3,
            # 前墙测距一致性阈值，米。
            "radar_jump_gate_m": 0.30,
            # 旧四段路线从 S 向外到 C 的距离，米；当前头顶雷达不执行 C 段。
            "exit_past_start_m": 2.7,
            # 旧参数兼容字段。
            "radar_disable_before_start_m": 0.5,  # 兼容旧配置；新流程在A->S完成后停用雷达
            # 旧路线进入航向纠偏的角度，度。
            "heading_correction_enter_deg": 4.0,
            # 旧路线退出航向纠偏的角度，度。
            "heading_correction_exit_deg": 2.0,
            # 旧航向纠偏速度，米/秒。
            "correction_speed_m_s": 0.1,
            # 转向角变化速度限制，弧度/秒。
            "steering_rate_rad_s": 0.35,
            # 转向方向符号，1 或 -1。
            "steering_polarity": 1,
            # 横向偏差纠偏增益。
            "cross_track_gain": 0.5,
            # 横向纠偏最大航向角，度。
            "max_cross_track_heading_deg": 10.0,
            # 旧路径雷达与位姿一致性阈值，米。
            "radar_odom_gate_m": 0.30,  # 兼容旧配置；新流程不以轮式预测筛选墙距
            # 旧路径雷达数据软时效，秒。
            "radar_max_age_s": 0.5,
            # 雷达数据硬超时，秒。
            "radar_hard_age_s": 1.0,
            # 旧路径雷达延迟时的速度，米/秒。
            "radar_delay_speed_m_s": 0.05,
            # 旧路径延迟速度条件中的最小剩余距离，米。
            "radar_delay_min_remaining_m": 0.20,
            # 等待初始墙面测量超时，秒。
            "initial_wall_timeout_s": 10.0,
            # 位姿反馈最大年龄，秒。
            "feedback_timeout_s": 1.0,
            # 位姿读取超时，秒。
            "odom_read_timeout_s": 0.5,
            # 起点位姿采样数。
            "origin_samples": 3,
            # 起点采样允许的位置范围，米。
            "origin_position_span_m": 0.02,
            # 起点采样允许的航向范围，度。
            "origin_yaw_span_deg": 0.5,
            # 位姿跳变检查的基础余量，米。
            "odom_jump_margin_m": 0.2,
            # 位姿连续性检查速度上界，米/秒，不是速度指令。
            "odom_max_speed_m_s": 2.0,
            # 位姿连续性检查角速度上界，弧度/秒。
            "odom_max_yaw_rate_rad_s": 3.0,
            # 持续无有效行驶进展的超时，秒。
            "no_progress_timeout_s": 8.0,
            # 认定有行驶进展的最小距离，米。
            "no_progress_distance_m": 0.01,
            # 等待停车确认的超时，秒。
            "stop_timeout_s": 5.0,
            # 停车确认允许的速度上限，米/秒。
            "stop_speed_m_s": 0.02,
            # 停车采样间允许的位置变化，米。
            "stop_pose_step_m": 0.005,
            # 停车采样间允许的航向变化，度。
            "stop_yaw_step_deg": 0.5,
        },
        # 旧流程前墙距离目标，米；头顶雷达 A 由 SAS 覆盖、S 用本次实测、当前不执行 C。
        "wall_distance_targets_m": {
            "S": 7.3,
            "A": 2.1,
            "C": 10.0,
        },
        # 动态建图测距固定订阅ROS /scan，仅读取msg中name=scan的2D扫描。
        # 旧墙距流程 ROS 扫描话题。
        "wall_distance_scan_topic": "/scan",
        # 旧墙距流程扫描名称。
        "wall_distance_scan_name": "scan",
        # 旧墙距扫描等待超时，秒。
        "wall_distance_scan_timeout_s": 5.0,
        # 可留空并复用主WebSocket地址；需要时可单独指定ROS bridge地址。
        # ROS 扫描桥地址，None 时沿用主连接配置。
        "ros_scan_websocket_url": None,
        # --- 墙距控制 ---
        # 墙距控制参数，头顶雷达复用部分字段，侧墙参数另行配置。
        "wall_distance_control": {
            # 建图闭环只使用主2D雷达车头中心 +/-5°内的小墙面。
            # 旧前墙拟合选择器。
            "front_wall_selector": "patch_plane",
            # 旧前墙拟合最少点数。
            "wall_patch_min_points": 10,
            # 限制候选线搜索规模；最终内点判断和TLS仍使用整个±5°点集。
            # 旧前墙候选搜索的最大点数。
            "wall_patch_max_hypothesis_points": 16,
            # 旧前墙拟合阈值，米。
            "wall_patch_fit_threshold_m": 0.05,
            # 旧前墙拟合残差上限，米。
            "wall_patch_max_rms_m": 0.08,
            # 旧前墙拟合深度范围，米。
            "wall_patch_max_depth_span_m": 0.50,
            # 旧前墙离群点过滤轮数。
            "wall_patch_outlier_passes": 1,
            # 旧墙距控制前进速度，米/秒。
            "speed_forward_m_s": 0.2,
            # 旧墙距控制后退速度，米/秒。
            "speed_backward_m_s": 0.2,
            # 旧墙距控制速度上限，米/秒；头顶雷达还受侧墙速度限制。
            "max_speed_m_s": 0.20,
            # 到目标的距离容差，米。
            "distance_tolerance_m": 0.05,
            # 旧墙距控制角度容差，度。
            "angle_tolerance_deg": 4.0,
            # 停车确认的稳定采样数。
            "stable_samples": 5,
            # 控制循环周期，秒。
            "control_period_s": 0.10,
            # 单段运动超时，秒。
            "segment_timeout_s": 180.0,
            # 旧墙距跳变限制，米。
            "wall_jump_limit_m": 0.30,
            # 旧墙距无效扫描数量限制。
            "wall_invalid_scan_limit": 5,
            # 旧墙线拟合最少点数。
            "wall_fit_min_points": 8,
            # 旧墙线拟合阈值，米。
            "wall_fit_threshold_m": 0.04,
            # 车辆沿车库方向直线行走。默认只用墙距闭环，不因墙线
            # 角度小偏差拒绝测量或阻塞到点；现场需要严格筛选时再打开。
            # 旧墙距模式是否检查墙线角度。
            "enforce_wall_angle": False,
            # 旧墙距控制直线模式开关。
            "straight_line_mode": True,
            # 旧直线模式等待稳定时间，秒。
            "straight_line_settle_s": 0.5,
            # 只用于从侧墙等候选线中筛选前墙，不作为车辆失败条件。
            # 旧前墙候选拟合角度限制，度。
            "front_wall_fit_angle_limit_deg": 25.0,
            # 旧墙线角度限制，度。
            "wall_angle_limit_deg": 12.0,
            # 旧前墙扫描扇区半角，度。
            "sector_half_angle_deg": 5.0,
            # 旧墙距扫描最大范围，米。
            "max_range_m": 30.0,
            # 剩余距离到速度的比例增益。
            "distance_kp": 0.8,
            # 航向纠偏比例增益。
            "heading_kp": 0.8,
            # 旧位姿纠偏增益。
            "odom_correction_gain": 0.25,
            # 接近目标的最小速度，米/秒。
            "min_speed_m_s": 0.03,
            # 进度日志间隔，秒。
            "progress_log_period_s": 1.0,
            # 旧墙距控制最大转向角，弧度。
            "max_steering_rad": 0.25,
            # 零速指令重复次数。
            "stop_repeats": 3,
            # 速度指令保活开关。
            "command_keepalive": True,
            # 速度指令保活周期，秒。
            "command_period_s": 0.05,
            # 诊断统计采样数。
            "diagnostic_samples": 10,
        },
        # 建图期间使用控制器公开的坐标导航接口。现场若确认固件只接受
        # TABLE 路线，可改为 ``table``；普通六箱流程不受此项影响。
        # --- 定位、安全检查与旧流程 ---
        # 旧调试入口的导航接口类型。
        "mapping_navigation_mode": "navigation",  # 兼容旧调试入口
        # 建图前是否清理旧任务。
        "mapping_preflight_clear_task": True,
        # 建图前稳定状态确认次数。
        "mapping_preflight_stable_samples": 3,
        # 建图前检查超时，秒。
        "mapping_preflight_timeout_s": 10.0,
        # 地图保存超时，秒。
        "map_save_timeout_s": 60.0,
        # 地图保存状态轮询间隔，秒。
        "map_save_poll_s": 0.5,
        # --- 旧流程坐标路线 ---
        # 旧导航/TABLE 路线坐标，(x, y, yaw) 单位为米、米、弧度；不是头顶雷达 SAS 的实测 S 或 A 墙距。
        "mapping_points": {
            "S": (0.989631, -0.391729, 0.0),
            "A": (6.247050, -0.391729, 0.0),
            "C": (-2, -0.391729, 0.0),
        },
        # 切图等待超时，秒。
        "map_switch_timeout_s": 30.0,
        # 定位等待超时，秒。
        "localization_timeout_s": 30.0,
        # 定位状态稳定确认次数。
        "localization_stable_samples": 2,
        # 旧路线执行超时，秒。
        "route_timeout_s": 360.0,
        # 旧动态流程取货模式。
        "pickup_mode": "manual",  # manual / camera
        # 失败时是否保留临时地图。
        "keep_failed_temp_map": True,
        # 清理失败时是否阻止后续动作。
        "block_after_cleanup_failure": True,
        # 点位均为预先全局地图坐标；route_type 绑定当前点到下一点。
        # 旧动态单箱入口路线点列表。
        "mapping_route_in": [],
        # 旧动态单箱退出路线点列表。
        "mapping_route_out": [],
        # 旧进出路线超时，秒。
        "mapping_route_timeout_s": 360.0,
        # 旧入口预设建图起始位姿，None 表示未指定。
        "mapping_start_pose": None,
    }


EXPERIMENTAL = {
    "dynamic_single_box": DYNAMIC_SINGLE_BOX,
    "carriage_local": {
        "global_entry_pose": None,  # 现场标定的入口外全局(x, y, yaw)
        "laser_source": "getLaser",
        "origin": "front_left_corner",
        "x_positive": "toward_opening",
        "y_positive": "toward_right_wall",
        # 与当前16->20路线的车头姿态一致：车头朝门口，倒车沿-x进库。
        "inward_motion": "reverse",
        "drive_url": "ws://192.168.31.7:1202",
        # None 表示使用控制器 scan_link.laserOffset；也可填(x, y, yaw)。
        "laser_extrinsic": None,
        "wall_fit": {
            "initial_samples": 3,
            "max_initial_position_spread_m": 0.06,
            "max_initial_yaw_spread_deg": 2.0,
            "max_scan_duration_s": 2.0,
            "min_points": 80,
            "min_front_coverage_m": 0.8,
            "min_side_coverage_m": 1.0,
            "min_total_inliers": 45,
            "max_rms_error_m": 0.05,
            "ransac_threshold_m": 0.035,
            "max_yaw_jump_deg": 8.0,
            "max_position_jump_m": 0.20,
        },
        "control": {
            "period_s": 0.10,
            "motion_pulse_s": 0.40,
            "max_pose_age_s": 0.50,
            "segment_timeout_s": 90.0,
            "max_speed_m_s": 0.12,
            "min_speed_m_s": 0.025,
            "max_acceleration_m_s2": 0.12,
            "max_steering_rad": 0.30,
            "steering_rate_rad_s": 0.35,
            "steering_speed_rad_s": 0.35,
            "wheelbase_m": None,  # 必须填写实测等效转向轴距
            "heading_gain_s": 0.8,
            "position_tolerance_m": 0.05,
            "yaw_tolerance_deg": 8.0,
            "max_heading_error_deg": 30.0,
            "max_cross_track_error_m": 0.20,
            "settle_samples": 3,
            "stop_repeats": 3,
        },
        "boundary_margin_m": 0.05,
        # 载货状态下车体及货物相对底盘定位点的包络，须现场实测。
        "loaded_half_width_m": None,
        "loaded_front_m": None,
        "loaded_rear_m": None,
        "entry_yaw_tolerance_deg": 30.0,
    },

    # CarriageAngle/Length/Width 是运行时扫描结果；初始值仅作占位。
    "yaw_offset": 0,
    "x_offset": 2.0,
    "y_offset": 0.2,

    # POINT_50 坐标仍供掉头兼容函数读取；当前六箱首箱从扫描位姿出发。
    "turnaround_point_50": (4.0274,0.0816894,-3.052),

    # 旧实验拍照姿态，正式六箱不读取；两次调头均相对当前位置180度。
    "FIRST_PHOTO_POSE": (6.33726,0.384925,-3.12516),

    # fixed 旧取货点保留供兼容函数和实验模块读取，正式入口不执行该流程。
    # 名称含 fixed 的路线参数仍被当前掉头流程调用，不得按名字清理。
    "fixed_pickup_points": {
        1: (9.2599, 1.1971, -3.099),
        2: (9.2152, 2.2461, -3.099),
        3: (10.6586, 1.2567, -3.099),
        4: (10.6139, 2.3057, -3.099),
        5: (12.0573, 1.3163, -3.099),
        6: (12.0126, 2.3653, -3.099),
    },

    # c9动态取货坐标通信配置。
    "camera_pose_topic": "/agv/rack_pickup_pose",
    "camera_trigger_message": "ok",
    "prepoint_5_node_id": 55,
    "pickup_point_1_node_id": 1,
    "camera_pose_wait_timeout": 0.5,

    # 单次相机整排响应的最长等待时间（秒）。
    "camera_pose_total_timeout": 210.0,

    # 旧相机兼容配置：预备节点到取货节点的目标距离（米）。
    "camera_prepoint_distance_m": 1.50,

    # 每两箱换到下一排时，取货区POINT_4沿地图x方向前移的距离（单位：m）。
    "point4_row_x_offset": 1.4,

    # 相机箱位修正：True复用fixed锚点网格算法；False以
    # 第1箱实际POINT_20为基准，按配置“前后/横向”直接叠加地图X/Y。
    # fixed模式不读取此开关。
    "camera_use_fixed_box_correction": True,
}
