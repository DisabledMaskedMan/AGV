# 用途：放货布局配置：六箱定位算法、逐箱中线间隙、排距与车厢内 16/17/18 引导点。
"""放货基准、箱位间距和车厢内点位。"""

LAYOUT = {
    # ========================================================================
    # 【一、最常用】六箱放货位置（当前生效：算法 2 + 逐箱中线定位）
    # ========================================================================
    # 1 = 旧左墙偏移布局，2 = 前墙中线 + 逐箱中线定位（当前生效）
    "六箱定位算法": 2,

    "point20_base_algorithm2": {
        # --- 核心定位参数（当前生效） ---
        "中线计算方式": 2,          # 1=左前角+半车宽，2=左右墙联合拟合（不足3帧自动回退1）
        "前后偏移": 0.89,           # 第1/2箱 20 点距前墙距离（米，正方向：前墙 → 车门）
        "笼车地脚外宽": 0.98,       # 米，20 点位于左右地脚正中
        "笼车外长": 1.33,           # 米，用于间隙预览
        "笼车前端距20点": 0.76,     # 米，货箱最前端在 20 点前方 76 cm（尾端 57 cm）

        # --- 横向定位 Y（当前生效：逐箱中线定位） ---
        "逐箱中线定位生效": True,   # True=仅按下方 6 个值定横向 Y（忽略下方 box_layouts 的“横向”）
        # 站在车门往里看：数值越大该箱越靠同侧车壁，越小越靠中线（单位：厘米）
        "各箱地脚距中线间隙_cm": {
            # 左列      右列
            1: 2.0,     2: 2.5,    # 第一排 · 靠前墙
            3: 2.0,     4: 2.5,    # 第二排 · 中间
            5: 2.0,     6: 0,    # 第三排 · 靠车门
        },

        # --- 前壁加强筋自动退让 ---
        "前壁加强筋基准生效": True, # 检出>=4根筋时，1~6箱整体朝车门退让 delta_x
        "前壁加强筋最大退让_cm": 5.0,
        "前壁加强筋自动出图": True,

        # --- 以下 4 项仅在“逐箱中线定位生效=False”旧版模式下生效 ---
        "地脚距中线间隙_cm": 3.0,
        "第三排门框定位生效": False,
        "第5箱地脚距门框中线间隙_cm": 2.0,
        "门框突出判定阈值_cm": 2.0,
    },

    # 三排纵向排距配置（注意：逐箱中线定位生效=True 时，这里的“前后”生效，“横向”被忽略）
    "active_box_layout": "three_rows_two_cols",
    "box_layouts": {
        "three_rows_two_cols": {
            "中文名称": "三排两列",
            "排数": 3,
            "列数": 2,
            "箱位中心偏移": {
                1: {"前后": 0.00, "横向": 0.00},
                2: {"前后": 0.00, "横向": 1.025},
                3: {"前后": 1.33, "横向": 0.00},
                4: {"前后": 1.33, "横向": 1.025},
                5: {"前后": 2.66, "横向": 0.044},
                6: {"前后": 2.66, "横向": 0.98},
            },
            "箱位yaw偏移": 0.0,
            "位置计算方式": "显式中心点偏移",
            "实际位置修正方式": "网格基准线修正",
        },
    },

    # ========================================================================
    # 【二、常用】车厢内进库引导点（16 / 17 / 18）几何参数
    # ========================================================================
    "turnaround_use_yaw_correction": True,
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
            "point16_lateral": 0.20,
            "point17_lateral": 0.07,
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
            "point16_lateral": 0.25,
            "point17_lateral": 0.118,
            "point18_lateral": 0.031,
            "point16_to_point17": 2.20,
            "point17_to_point18": 1.255,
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
    # 通用默认引导点几何（按箱号未覆盖时的兜底值）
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

    # ========================================================================
    # 【三、旧模式 / 相机补偿遗留（当前算法2 + 师弟联调不使用，保留兼容）】
    # ========================================================================
    # 算法1（六箱定位算法=1）首箱基准
    "point20_base": {
        "前后偏移": 0.87,
        "横向偏移": 0.50,
        "yaw偏移": 0.0,
    },
    # 旧相机视觉补偿参数（仅 camera_turnaround 实验入口使用）
    "pickup_lateral_compensation": {
        "enabled": False,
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
    "paired_box_spacing_compensation": {
        "enabled": True,
        "predecessors": {2: 1, 4: 3, 6: 5},
        "include_point20_arrival_error": True,
        "max_abs_inherited_offset_m": 0.05,
    },
    # 旧手动/旧定点路线固定偏移（正式六箱不使用）
    "second_box_point16_lateral_offset": 1.9,
    "point16_y_offset_from_point20": -0.15,
    "point17_y_offset_from_point20": -0.10,
    "point18_y_offset_from_point20": 0.0,
    "point18_to_point20_distance": 0.5,
    "fixed_point18_to_point20_distance": 1.0,
}
