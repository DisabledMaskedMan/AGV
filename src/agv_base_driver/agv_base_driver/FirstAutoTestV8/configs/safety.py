# 用途：检测配置：货箱突出物、悬空和视觉行人开关，以及门口触发距离。
"""六箱检测开关和相关安全距离。"""

SAFETY = {
    "laser_switch_at_dynamic_point2": True,  # 六箱自动切换底盘防撞区域 0x480
    # 距离单位为米。以扫描推算的车厢门槛线为零，取 AGV 定位点沿车厢纵轴向外的投影。
    # 和取货列间距、雷达到前墙的距离无关。修改后重启六箱入口生效。
    "laser_switch_distances": {
        "global_map": {  # 全局图完整六箱流程
            "entry_m": 2.1,  # 进库：距门槛 ≤ 此值时，区域 0 → 1
            "exit_m": 1.1,   # 退库：退至门外 ≥ 此值时，区域 1 → 0
        },
        "batch_map": {"entry_m": 2.1, "exit_m": 2.1},  # 局部图六箱沿用原距离
    },
    # 全局图和局部图六箱共用以下开关；改完重启六箱入口。
    "loading_safety": {
        "suspended_enabled": False,  # 第2～6箱进退库进入门槛内外区域开，离开区域关（143／110两路）
        "cargo_enabled": False,       # 第2～4箱靠近16点、第5～6箱靠近17点开；到20点停稳关闭
        "person_detection_enabled": False,  # 第1～6箱进库到门外边界发True，退到门外边界以外发False
        "enable_distance_m": 0.30,    # 货箱检测到 16／17 点的开启距离（米）
        "switch_timeout_s": 1.0,      # 工作台检测启停的确认期限（秒）
        "door_inside_m": 1.0,         # 悬空检测区域在门槛内侧的距离（米）
        "door_outside_m": 1.0,        # 门槛外侧距离（米），悬空区域和视觉启停共用
        "control_url": "ws://127.0.0.1:8090/api/obstacle-control/ws",  # 货箱和悬空检测的工作台接口
    },
    "dangerous_Distance": 0.05,
    "emergency_stop": 0,

    # 最终进库时AGV右侧边线与车厢右墙的目标距离（单位：m）。
    # 这是所有箱子共用的右墙安全距离，不是箱子之间的横向间距。
    "right_wall_target_distance": 0.08,

    # 新六箱路线只以控制器0x211作为到站信号。
    # 2D边线检测属于旧流程的现场安全分支；在车厢内路线中会把靠近
    # 17点的正常几何关系误判为边线相交，从而提前急停并伪装成到站。
    # 普通旧流程仍保留自己的radar等待参数，不受此项影响。
    "turnaround_wait_mode": "no_radar",
}
