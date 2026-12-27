# 用途：放货布局：首箱位置、六箱排列、间距和车厢内进库点位。
"""放货基准、箱位间距和车厢内点位。"""

LAYOUT = {
    # 六箱正式点位：1 = 原布局，2 = 前墙中线 + 第三排门框自适应。
    # 修改后重启并重新扫描。已冻结的批次沿用生成时的配置。
    "六箱定位算法": 2,

    # 该点由雷达提取的车厢角点计算得到。这里的偏移只用于首个
    # 基础 POINT_20，与货箱尺寸、排间隙和布局场景完全无关。
    # 单位：米；yaw偏移单位：度。

    # 当前全局六箱：首箱用本次扫描已有前墙/侧墙确定基准，
    # 前后/横向分别表示首箱到前墙/基准侧墙的垂距（米）。
    # 后续箱按box_layouts相对首箱的车厢局部偏移整体旋转平移，保持间距。
    # 独立定点及旧实验入口仍使用各自原有基准计算，不据此改变其含义。
    "point20_base": {
        "前后偏移": 0.87,
        "横向偏移": 0.50,
        "yaw偏移": 0.0,
    },

    # 算法2用于间隙预览，选择 2 时也用于正式点位。车厢中线确定首箱位置及方向，门框单独测量。
    # 各箱间隙均从靠近中线的地脚外沿量起。
    "point20_base_algorithm2": {
        # 1 原左前角 + 半车宽，2 左右墙联合拟合。独立有效帧不足3帧时回退1。
        "中线计算方式": 2,
        "前后偏移": 0.87,     # 局部 X 正向：前墙 → 车门
        "笼车地脚外宽": 0.98,     # 米，20 点位于左右地脚正中
        "笼车外长": 1.33,         # 米，用于间隙预览
        "笼车前端距20点": 0.76,   # 米，货箱最前端在 20 点前方 76 cm（尾端为 1.33 - 0.76 = 57 cm）

        # ── 横向定位 Y（单位 cm）──
        # 旧版用首箱间隙和 box_layouts 相对偏移，新版只用下方六个值定 Y。
        "地脚距中线间隙_cm": 3.0,    # 仅旧版：第 1 箱内侧地脚到中线
        "逐箱中线定位生效": False,   # False = 旧版，True = 新版

        # 仅新版：站在车门往里看。冒号前是箱号，后是内侧地脚到中线的距离。
        # 数值调大 → 该箱靠近同侧车壁；调小 → 靠近中线。同排 3 + 3 = 箱间隙 6 cm。
        "各箱地脚距中线间隙_cm": {
            # 左列      右列
            1: 2.0,     2: 2.5,    # 第一排 · 靠前墙
            3: 2.0,     4: 2.5,    # 第二排 · 中间
            5: 2.0,     6: 2.5,    # 第三排 · 靠车门
        },

        # 前壁加强筋基准：检出>=4根确认筋时，1~6箱整体朝车门净退让 delta_x；无筋平墙自动回退原基准。
        "前壁加强筋基准生效": True,
        "前壁加强筋最大退让_cm": 5.0,
        "前壁加强筋自动出图": True,

        # 仅旧版：False 沿用首箱相对偏移，True 允许按门框中线定位。新版门框只用于间隙预览。
        "第三排门框定位生效": False,
        # 两侧测量可靠且任一侧达到阈值才按门框定位。否则沿用相对首箱的偏移。
        "第5箱地脚距门框中线间隙_cm": 2.0,
        "门框突出判定阈值_cm": 2.0,
    },

    # 当前启用的车厢内货箱布局：三排两列。
    "active_box_layout": "three_rows_two_cols",  # 当前采用三排两列箱位


    "box_layouts": {
        "three_rows_two_cols": {
            "中文名称": "三排两列",
            "排数": 3,
            "列数": 2,
            "箱位中心偏移": {
                1: {"前后": 0.00, "横向": 0.00},
                2: {"前后": 0.00, "横向": 1.025},
                3: {"前后": 1.34, "横向": 0.00},
                4: {"前后": 1.34, "横向": 1.025},
                5: {"前后": 2.66, "横向": 0.044},
                6: {"前后": 2.66, "横向": 0.98},
            },
            "箱位yaw偏移": 0.0,
            "位置计算方式": "显式中心点偏移",
            "实际位置修正方式": "网格基准线修正",
        },
    },

    # 50点流程箱内路线的几何参数（单位：m）。
    # 启用turnaround_use_yaw_correction时，纵向/横向分别沿扫描得到的
    # CarriageAngle车厢长轴/左法向；关闭时则直接作为地图x/y增量使用。
    # 纵向距离是POINT_20向POINT_16方向的车厢长轴投影距离；
    # 六箱正式流程使用下方按箱号的 side 配置。
    "turnaround_use_yaw_correction": True,
    "turnaround_box_geometry": {
        "point16_lateral": 0.10,
        "point17_lateral": 0.05,
        "point18_lateral": 0.03,
        "point16_to_point17": 1.20,
        "point17_to_point18": 1.00,
        "point18_to_point20": 1.00,
        "odd_box_side": "left",
        "even_box_side": "right",
    },

    # 六箱掉头路线的独立几何参数；路线类型由代码按箱号生成。
    "turnaround_box_geometry_by_box": {
        1: {
            "point16_lateral": 0.10,
            "point17_lateral": 0.05,
            "point18_lateral": 0.0,
            "point16_to_point17": 2.40,
            "point17_to_point18": 1.40,
            "point18_to_point20": 0.60,
            "side": "left",
        },
        2: {
            "point16_lateral": 0.13,
            "point17_lateral": 0.05,
            "point18_lateral": 0.03,
            "point16_to_point17": 2.60,
            "point17_to_point18": 0.80,
            "point18_to_point20": 1.00,
            "side": "right",
        },
        3: {
            "point16_lateral": 0.10,
            "point17_lateral": 0.04,
            "point18_lateral": 0.0,
            "point16_to_point17": 1.40,
            "point17_to_point18": 1.40,
            "point18_to_point20": 0.60,
            "side": "left",
        },
        4: {
            "point16_lateral": 0.15,
            "point17_lateral": 0.07,
            "point18_lateral": 0.04,
            "point16_to_point17": 2.20,
            "point17_to_point18": 1.40,
            "point18_to_point20": 0.60,
            "side": "right",
        },
        5: {
            "point16_lateral": 0.25,
            "point17_lateral": 0.20,
            "point18_lateral": 0.158,
            "point16_to_point17": 1.20,
            "point17_to_point18": 1.00,
            "point18_to_point20": 1.50,
            "side": "left",
        },
        6: {
            "point16_lateral": 0.25,
            "point17_lateral": 0.20,
            "point18_lateral": 0.167,
            "point16_to_point17": 1.20,
            "point17_to_point18": 1.00,
            "point18_to_point20": 1.50,
            "side": "right",
        },
    },

    # 以下视觉/同排补偿参数只保留供旧实验和独立定点入口使用。
    # 正式handshake_turnaround/manual_turnaround均不应用这些补偿。
    # camera_turnaround实验收到货架侧取货实际停车误差后，对当前箱整体横向修正。
    # 现场定义 carriage_right=(-sin(CarriageAngle), cos(CarriageAngle))。
    # 地图Y误差先取反：负dy向车厢右侧补偿，正dy向车厢左侧补偿；
    # 视觉 lateral_error_m 仅作为日志对照。
    "pickup_lateral_compensation": {
        "enabled": False,
        # 严格使用actual_pickup_pose.y-planned_pickup_pose.y；视觉侧
        # lateral_error_m只用于日志对照，不驱动放箱补偿。
        "error_source": "map_y",
        "message_timeout_s": 2.0,
        "limits_m": {
            1: {"carriage_right": 0.05, "carriage_left": 0.01},
            2: {"carriage_right": 0.05, "carriage_left": 0.01},
            3: {"carriage_right": 0.05, "carriage_left": 0.01},
            4: {"carriage_right": 0.05, "carriage_left": 0.01},
            5: {"carriage_right": 0.05, "carriage_left": 0.01},
            6: {"carriage_right": 0.05, "carriage_left": 0.01},
        },
    },

    # 同排后一箱继承前一箱放货后的估算横向残差，
    # 先恢复配置中心距，再叠加后一箱自己的取货补偿。
    "paired_box_spacing_compensation": {
        "enabled": True,
        "predecessors": {2: 1, 4: 3, 6: 5},
        "include_point20_arrival_error": True,
        "max_abs_inherited_offset_m": 0.05,
    },

    # 第2个箱子的POINT_16局部横向位置（单位：m）。
    # 以首箱精确POINT_20的横向基准计算，不是地图坐标的固定x/y增量。
    # 当前设置为1.9m，使车辆从入口进入时距车厢右侧约0.2m。
    "second_box_point16_lateral_offset": 1.9,

    # 第2/3/5/6箱内路线点相对POINT_20的固定地图y偏移（单位：m）。
    "point16_y_offset_from_point20": -0.15,
    "point17_y_offset_from_point20": -0.10,
    "point18_y_offset_from_point20": 0.0,

    # manual/camera 模式 POINT_18 与 POINT_20 的纵向距离。
    "point18_to_point20_distance": 0.5,

    # fixed 定点模式专用 POINT_18 与 POINT_20 纵向距离及首箱 PID 距离。
    "fixed_point18_to_point20_distance": 1.0,
}
