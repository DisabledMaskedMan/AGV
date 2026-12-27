"""LiDAR 点云转换、RANSAC 拟合和车厢角点检测。

车厢方向以 AGV 沿进库方向前进为准：历史变量 ``upper`` 对应车厢左侧，
``lower`` 对应车厢右侧，``right`` 对应车厢进库前端。历史英文键名为兼容
现有调用保留，不能按字面理解为车辆方向。
"""

import math

import numpy as np

from .config import CONFIG

# 旧算法函数的默认参数/调用仍使用这些名称；显式别名保留兼容，避免
# ``from .config import *`` 把 CONFIG 字典键误认为模块常量。
CORNER_THRESHOLD = CONFIG["CORNER_THRESHOLD"]
FRONT_POINT_RANGE_MAX = CONFIG["FRONT_POINT_RANGE_MAX"]
FRONT_POINT_RANGE_MIN = CONFIG["FRONT_POINT_RANGE_MIN"]
LEFT_LOWER_ANGLE_MAX_DEG = CONFIG["LEFT_LOWER_ANGLE_MAX_DEG"]
LEFT_LOWER_ANGLE_MIN_DEG = CONFIG["LEFT_LOWER_ANGLE_MIN_DEG"]
LEFT_UPPER_ANGLE_MAX_DEG = CONFIG["LEFT_UPPER_ANGLE_MAX_DEG"]
LEFT_UPPER_ANGLE_MIN_DEG = CONFIG["LEFT_UPPER_ANGLE_MIN_DEG"]
LINE_ANGLE_DETECT_THRESHOLD = CONFIG["LINE_ANGLE_DETECT_THRESHOLD"]
LOWER_LINE_ANGLE_MAX_DEG = CONFIG["LOWER_LINE_ANGLE_MAX_DEG"]
LOWER_LINE_ANGLE_MIN_DEG = CONFIG["LOWER_LINE_ANGLE_MIN_DEG"]
RANSAC_ITERATIONS = CONFIG["RANSAC_ITERATIONS"]
RANSAC_THRESHOLD = CONFIG["RANSAC_THRESHOLD"]
UPPER_LINE_ANGLE_MAX_DEG = CONFIG["UPPER_LINE_ANGLE_MAX_DEG"]
UPPER_LINE_ANGLE_MIN_DEG = CONFIG["UPPER_LINE_ANGLE_MIN_DEG"]
UPPER_LOWER_ANGLE_THRESHOLD = CONFIG["UPPER_LOWER_ANGLE_THRESHOLD"]


class CarriageCornerDetectionError(RuntimeError):
    """车厢四角检测的可诊断失败。"""

    def __init__(self, stage, message, diagnostics):
        super().__init__(message)
        self.stage = str(stage)
        self.diagnostics = dict(diagnostics)


def carriage_corner_diagnostics(points):
    """统计每个角点提取区域的有效点数与当前配置。"""
    regions = {
        "车厢左侧边线": ("UPPER_LINE_ANGLE_MIN_DEG", "UPPER_LINE_ANGLE_MAX_DEG"),
        "车厢右侧边线": ("LOWER_LINE_ANGLE_MIN_DEG", "LOWER_LINE_ANGLE_MAX_DEG"),
        "车厢进库前端面": ("FRONT_POINT_RANGE_MIN", "FRONT_POINT_RANGE_MAX"),
        "车厢后左角": ("LEFT_UPPER_ANGLE_MIN_DEG", "LEFT_UPPER_ANGLE_MAX_DEG"),
        "车厢后右角": ("LEFT_LOWER_ANGLE_MIN_DEG", "LEFT_LOWER_ANGLE_MAX_DEG"),
    }
    region_points = {}
    for name, (min_key, max_key) in regions.items():
        minimum = float(CONFIG[min_key])
        maximum = float(CONFIG[max_key])
        region_points[name] = {
            "angle_min_deg": minimum,
            "angle_max_deg": maximum,
            "point_count": len(get_angle_points(points, minimum, maximum)),
        }
    return {
        "valid_point_count": len(points),
        "regions": region_points,
        "ransac_threshold_m": float(CONFIG["RANSAC_THRESHOLD"]),
        "ransac_min_inliers": int(CONFIG["MIN_INLIERS"]),
        "line_angle_threshold_deg": float(CONFIG["LINE_ANGLE_DETECT_THRESHOLD"]),
        "corner_threshold_m": float(CONFIG["CORNER_THRESHOLD"]),
    }


def normalize_angle(theta):
    """把角度归一化到 [-pi, pi) 区间。"""
    while theta > math.pi:
        theta -= 2 * math.pi
    while theta < -math.pi:
        theta += 2 * math.pi
    return theta

def angle_to_deg(theta):
    """角度弧度 -> 度，统一转换入口。"""
    return math.degrees(normalize_angle(theta))

def extract_radar_corner_points(corners):
    """提取雷达坐标系下的四个角点，顺序固定为后左、前左、前右、后右。

    返回字典仍使用历史键名 ``left_upper``、``right_upper``、
    ``right_lower``、``left_lower``，以保持现有调用兼容。
    """
    required_order = ["left_upper", "right_upper", "right_lower", "left_lower"]
    points = []

    for name in required_order:
        p = corners.get(name)
        if p is None:
            raise ValueError(f"corners 中缺少 {name}")
        points.append(np.asarray(p, dtype=float))

    return np.asarray(points, dtype=float)

def scan_to_xy(data):
    """
    将 LiDAR 数据转换成雷达坐标系 XY

    x = r*cos(theta)
    y = r*sin(theta)

    注意：
    laserOffset 不参与这里的坐标计算。
    因为这里要求的是“雷达坐标系”，即雷达原点为 (0, 0)。
    """
    scan = data

    points = []

    for i, r in enumerate(scan):

        # 无效距离
        if not np.isfinite(r):
            continue

        r = r / 1000.0  # mm -> m
        
        if r < CONFIG["range_min"] or r > CONFIG["range_max"]:
            continue

        theta = CONFIG["angle_start"] + i * CONFIG["increment"]

        x = r * math.cos(theta)
        y = r * math.sin(theta)

        points.append({
            "index": i,
            "angle": theta,
            "range": r,
            "x": x,
            "y": y
        })

    return points

def scan4_to_xy(data):
    scan = data
    points = []
    for i, r in enumerate(scan):
        # 无效距离
        if not np.isfinite(r):
            continue
        r = r / 1000.0  # mm -> m
        if r < CONFIG["range_min4"] or r > CONFIG["range_max4"]:
            continue

        theta = CONFIG["angle_start4"] + i * CONFIG["increment4"]

        x = r * math.cos(theta)
        y = r * math.sin(theta)

        points.append({
            "index": i,
            "angle": theta,
            "range": r,
            "x": x,
            "y": y
        })
    return points

# ============================================================
#    Ax + By + C = 0
#    并且 A^2 + B^2 = 1
# ============================================================
def ransac_line(points,
                threshold=CONFIG["RANSAC_THRESHOLD"],
                iterations=CONFIG["RANSAC_ITERATIONS"],
                min_inliers=CONFIG["MIN_INLIERS"]):
    """
    对二维点进行RANSAC直线拟合。

    参数：
        points       : [(x,y), ...]
        threshold    : 点到直线的最大距离，单位 m
        iterations   : RANSAC迭代次数
        min_inliers  : 最少内点数

    返回：
        A, B, C
        inlier_indices
    """

    if len(points) < 2:
        return None, []

    pts = np.asarray(points, dtype=float)
    n = len(pts)
    xs = pts[:, 0]
    ys = pts[:, 1]

    # 向量化批量采样与内点计数（与逐次采样等价，避免纯 Python 循环开销）
    i1 = np.random.randint(0, n, size=iterations)
    i2 = np.random.randint(0, n - 1, size=iterations)
    i2 = np.where(i2 >= i1, i2 + 1, i2)

    x1 = xs[i1]
    y1 = ys[i1]
    x2 = xs[i2]
    y2 = ys[i2]
    dx = x2 - x1
    dy = y2 - y1
    dist2 = dx * dx + dy * dy
    valid = dist2 >= 1e-8
    if not np.any(valid):
        return None, []

    x1, y1, x2, y2 = x1[valid], y1[valid], x2[valid], y2[valid]
    A_all = y1 - y2
    B_all = x2 - x1
    C_all = x1 * y2 - x2 * y1
    norms = np.hypot(A_all, B_all)
    A_all /= norms
    B_all /= norms
    C_all /= norms

    best_count = 0
    best_idx = -1
    chunk = 256
    m = len(A_all)
    for start in range(0, m, chunk):
        end = min(start + chunk, m)
        d = np.abs(
            A_all[start:end, None] * xs[None, :]
            + B_all[start:end, None] * ys[None, :]
            + C_all[start:end, None]
        )
        counts = np.count_nonzero(d < threshold, axis=1)
        local_best = int(np.argmax(counts))
        c_best = int(counts[local_best])
        if c_best > best_count:
            best_count = c_best
            best_idx = start + local_best

    if best_idx < 0 or best_count < min_inliers:
        return None, []

    best_distances = np.abs(A_all[best_idx] * xs + B_all[best_idx] * ys + C_all[best_idx])
    best_inliers = np.where(best_distances < threshold)[0]
    if len(best_inliers) < min_inliers:
        return None, []

    # ========================================================
    # 用RANSAC得到的内点再做一次最小二乘精确拟合
    # ========================================================
    inlier_pts = pts[best_inliers]

    A_mat = np.column_stack(
        (inlier_pts[:, 0],
         inlier_pts[:, 1],
         np.ones(len(inlier_pts)))
    )

    # 求：
    # A*x + B*y + C = 0
    #
    # 即求 A_mat * [A,B,C] = 0
    _, _, vh = np.linalg.svd(A_mat)

    line = vh[-1]

    A, B, C = line

    norm = math.sqrt(A * A + B * B)

    A /= norm
    B /= norm
    C /= norm

    return (A, B, C), best_inliers.tolist()

def ransac_line_with_angle(points,
                           expected_angle,
                           angle_threshold=math.radians(15),
                           threshold=0.03,
                           iterations=1000,
                           min_inliers=20):

    if len(points) < 2:
        return None, []

    pts = np.asarray(points, dtype=float)
    n = len(pts)
    xs = pts[:, 0]
    ys = pts[:, 1]

    # 向量化批量采样 + 方向角过滤 + 内点计数
    i1 = np.random.randint(0, n, size=iterations)
    i2 = np.random.randint(0, n - 1, size=iterations)
    i2 = np.where(i2 >= i1, i2 + 1, i2)

    x1 = xs[i1]
    y1 = ys[i1]
    x2 = xs[i2]
    y2 = ys[i2]
    dx = x2 - x1
    dy = y2 - y1
    dist2 = dx * dx + dy * dy
    valid = dist2 >= 1e-8
    if not np.any(valid):
        return None, []

    x1, y1, x2, y2 = x1[valid], y1[valid], x2[valid], y2[valid]
    A_all = y1 - y2
    B_all = x2 - x1
    C_all = x1 * y2 - x2 * y1
    norms = np.hypot(A_all, B_all)
    A_all /= norms
    B_all /= norms
    C_all /= norms

    line_angles = np.arctan2(-A_all, B_all)
    diffs = np.abs((line_angles - expected_angle + math.pi) % (2.0 * math.pi) - math.pi)
    ang_ok = diffs <= angle_threshold
    if not np.any(ang_ok):
        return None, []

    A_all = A_all[ang_ok]
    B_all = B_all[ang_ok]
    C_all = C_all[ang_ok]

    best_count = 0
    best_idx = -1
    chunk = 256
    m = len(A_all)
    for start in range(0, m, chunk):
        end = min(start + chunk, m)
        d = np.abs(
            A_all[start:end, None] * xs[None, :]
            + B_all[start:end, None] * ys[None, :]
            + C_all[start:end, None]
        )
        counts = np.count_nonzero(d < threshold, axis=1)
        local_best = int(np.argmax(counts))
        c_best = int(counts[local_best])
        if c_best > best_count:
            best_count = c_best
            best_idx = start + local_best

    if best_idx < 0 or best_count < min_inliers:
        return None, []

    best_distances = np.abs(A_all[best_idx] * xs + B_all[best_idx] * ys + C_all[best_idx])
    best_inliers = np.where(best_distances < threshold)[0]
    if len(best_inliers) < min_inliers:
        return None, []

    # --------------------------------------------
    # 对RANSAC内点重新精确拟合
    # --------------------------------------------
    inlier_pts = pts[best_inliers]

    A_mat = np.column_stack((
        inlier_pts[:, 0],
        inlier_pts[:, 1],
        np.ones(len(inlier_pts))
    ))

    _, _, vh = np.linalg.svd(A_mat)

    A, B, C = vh[-1]

    norm = math.sqrt(A * A + B * B)

    A /= norm
    B /= norm
    C /= norm

    return (A, B, C), best_inliers.tolist()

# ============================================================
# 点到直线距离
# ============================================================
def point_line_distance(x, y, line):
    """
    line = (A,B,C)

    Ax + By + C = 0
    """

    A, B, C = line

    return abs(A * x + B * y + C) / math.sqrt(A * A + B * B)

# ============================================================
# 两条直线求交点
# ============================================================
def line_intersection(line1, line2):
    """
    两条直线：
        A1*x + B1*y + C1 = 0
        A2*x + B2*y + C2 = 0
    返回：
        (x,y)
    """

    A1, B1, C1 = line1
    A2, B2, C2 = line2

    D = A1 * B2 - A2 * B1

    if abs(D) < 1e-10:
        return None

    x = (B1 * C2 - B2 * C1) / D
    y = (C1 * A2 - C2 * A1) / D

    return np.array([x, y])

# ============================================================
# 计算直线方向角
# ============================================================
def line_angle(line):
    """
    返回直线方向角。

    直线 Ax + By + C = 0
    方向向量可以取：
        (B, -A)
    """

    A, B, C = line

    dx = B
    dy = -A

    return math.atan2(dy, dx)

def offset_point_by_carriage_axes(origin, carriage_yaw, longitudinal, lateral):
    """沿车厢正面/侧面平行方向偏移一个地图坐标点。

    ``longitudinal`` 和 ``lateral`` 都是米制距离，不会与 yaw 相乘。
    yaw 只定义两条单位轴：车厢正面/长度方向 ``eL`` 和左侧/宽度方向
    ``eW``。因此无论车厢如何旋转，实际偏移距离仍分别保持原配置值。
    """
    ox, oy = (float(origin[0]), float(origin[1]))
    yaw = float(carriage_yaw)
    longitudinal = float(longitudinal)
    lateral = float(lateral)
    if not all(math.isfinite(value) for value in
               (ox, oy, yaw, longitudinal, lateral)):
        raise ValueError("车厢轴向偏移参数必须是有限数值")

    cos_y = math.cos(yaw)
    sin_y = math.sin(yaw)
    # eL=(cos(yaw), sin(yaw)); eW=(-sin(yaw), cos(yaw))。
    return (
        ox + longitudinal * cos_y - lateral * sin_y,
        oy + longitudinal * sin_y + lateral * cos_y,
    )
def point_from_line_distances(carriage_yaw, dist_to_right,
                             dist_to_upper,
                             origin=(0.0, 0.0)):
    """
    根据车厢偏航角、左侧边线和进库前端面方向的两条距离，计算目标点在地图坐标系的 x, y，
    并返回该点的方向角。该点的方向与车厢偏航角一致。

    参数：
        carriage_yaw    : 车厢偏航角（弧度）
        dist_to_right   : 点到车厢进库前端面的纵向距离（m）
        dist_to_upper   : 相对车厢左侧边线的横向距离（m）
        origin          : 参考原点，默认 (0, 0)
                          可以理解为车厢前左角或车厢体坐标系原点。
                          参数名 ``right``、``upper`` 是历史命名，不表示车辆右侧或上方。

    返回：
        (x_map, y_map, yaw)
    """
    x_map, y_map = offset_point_by_carriage_axes(
        origin, carriage_yaw, dist_to_right, dist_to_upper,
    )
    # POINT_20 航向与车厢长轴一致；yaw偏移由扫描流程单独加到该航向，
    # 不参与 X/Y 坐标计算。
    return x_map, y_map, float(carriage_yaw)

def angle_difference(a, b):
    """
    两个角度之间的最小夹角
    """

    d = a - b

    while d > math.pi:
        d -= 2 * math.pi

    while d < -math.pi:
        d += 2 * math.pi

    return abs(d)

def get_front_points(points, front_angle_deg=60):
    """获取前方 sensor 视角内的点，默认 ±60°。"""
    result = []
    for p in points:
        angle_deg = angle_to_deg(p["angle"])
        if -front_angle_deg <= angle_deg <= front_angle_deg:
            result.append(p)
    return result

def find_left_upper_corner(points,
                           upper_line,
                           threshold=0.05):
    """按历史键名查找车厢后左角；``upper_line`` 实际为车厢左侧边线。"""

    candidate_points = []

    for p in points:
        angle_deg = math.degrees(p["angle"])

        if (CONFIG["LEFT_UPPER_ANGLE_MIN_DEG"] <= angle_deg <= CONFIG["LEFT_UPPER_ANGLE_MAX_DEG"]):
            candidate_points.append(p)

    if len(candidate_points) < 2:
        return None

    # 从 最小到最大 排列
    candidate_points.sort(
        key=lambda p: math.degrees(p["angle"]),
        reverse=False
    )

    for i in range(len(candidate_points) - 1):

        current = candidate_points[i]
        next_point = candidate_points[i + 1]

        current_distance = point_line_distance(
            current["x"],
            current["y"],
            upper_line
        )

        next_distance = point_line_distance(
            next_point["x"],
            next_point["y"],
            upper_line
        )

        if current_distance <= threshold and next_distance > threshold:
            return np.array([
                current["x"],
                current["y"]
            ])

    return None

def find_left_lower_corner(points,
                           lower_line,
                           threshold=0.05):
    """按历史键名查找车厢后右角；``lower_line`` 实际为车厢右侧边线。"""

    candidate_points = []

    for p in points:
        angle_deg = math.degrees(p["angle"])

        if (CONFIG["LEFT_LOWER_ANGLE_MIN_DEG"] <= angle_deg <= CONFIG["LEFT_LOWER_ANGLE_MAX_DEG"]):
            candidate_points.append(p)

    if len(candidate_points) < 2:
        return None

    candidate_points.sort(
        key=lambda p: math.degrees(p["angle"]),
        reverse=True
    )

    for i in range(len(candidate_points) - 1):

        current = candidate_points[i]
        next_point = candidate_points[i + 1]

        current_distance = point_line_distance(
            current["x"],
            current["y"],
            lower_line
        )

        next_distance = point_line_distance(
            next_point["x"],
            next_point["y"],
            lower_line
        )

        if current_distance <= threshold and next_distance > threshold:
            return np.array([
                current["x"],
                current["y"]
            ])

    return None

def get_angle_points(points, angle_min_deg, angle_max_deg):
    """
    根据LiDAR扫描角度提取点
    angle_min_deg ~ angle_max_deg
    """

    angle_min = math.radians(angle_min_deg)
    angle_max = math.radians(angle_max_deg)

    result = []

    for p in points:
        theta = p["angle"]

        if angle_min <= theta <= angle_max:
            result.append(p)

    return result

# ============================================================
# 自动寻找车厢左、右侧边线（函数名中的 upper/lower 为历史命名）
# ============================================================
def find_upper_lower_lines(points,
                           line_threshold=CONFIG["RANSAC_THRESHOLD"],
                           iterations=CONFIG["RANSAC_ITERATIONS"]):
    """使用全局配置提取车厢左、右侧边线。"""
    upper_points = get_angle_points(points,
                                    CONFIG["UPPER_LINE_ANGLE_MIN_DEG"],
                                    CONFIG["UPPER_LINE_ANGLE_MAX_DEG"])
    upper_xy = [(p["x"], p["y"]) for p in upper_points]
    upper_line, _ = ransac_line_with_angle(
        upper_xy,
        expected_angle=math.radians(CONFIG["UPPER_LOWER_ANGLE_THRESHOLD"]),
        angle_threshold=math.radians(CONFIG["LINE_ANGLE_DETECT_THRESHOLD"]),
        threshold=CONFIG["RANSAC_THRESHOLD"],
        iterations=CONFIG["RANSAC_ITERATIONS"],
        min_inliers=CONFIG["MIN_INLIERS"],
    )

    if upper_line is None:
        raise RuntimeError("RANSAC没有找到车厢左侧边线")

    lower_points = get_angle_points(points,
                                    CONFIG["LOWER_LINE_ANGLE_MIN_DEG"],
                                    CONFIG["LOWER_LINE_ANGLE_MAX_DEG"])
    lower_xy = [(p["x"], p["y"]) for p in lower_points]
    lower_line, _ = ransac_line_with_angle(
        lower_xy,
        expected_angle=math.radians(CONFIG["UPPER_LOWER_ANGLE_THRESHOLD"]),
        angle_threshold=math.radians(CONFIG["LINE_ANGLE_DETECT_THRESHOLD"]),
        threshold=CONFIG["RANSAC_THRESHOLD"],
        iterations=CONFIG["RANSAC_ITERATIONS"],
        min_inliers=CONFIG["MIN_INLIERS"],
    )
    if lower_line is None:
        raise RuntimeError("RANSAC没有找到车厢右侧边线")

    # print("\n车厢左侧边线：")
    # print(f"A = {upper_line[0]:.6f}, B = {upper_line[1]:.6f}, C = {upper_line[2]:.6f}")
    # print("左侧边线RANSAC内点数:", len(upper_inliers))

    # print("\n车厢右侧边线：")
    # print(f"A = {lower_line[0]:.6f}, B = {lower_line[1]:.6f}, C = {lower_line[2]:.6f}")
    # print("右侧边线RANSAC内点数:", len(lower_inliers))

    return upper_line, lower_line

# ============================================================
# 主算法
# ============================================================
def detect_carriage_corners(data):
    """检测车厢四角，统一读取全局 CONFIG。

    返回的 ``corners`` 历史键顺序为 ``left_upper``、``right_upper``、
    ``right_lower``、``left_lower``，物理顺序分别为后左、前左、前右、后右。
    返回的 ``lines`` 中 ``upper_line``、``lower_line``、``right_line`` 分别
    表示车厢左侧边线、右侧边线、进库前端面。
    """
    points = scan_to_xy(data)
    diagnostics = carriage_corner_diagnostics(points)
    print("有效LiDAR点数:", len(points))

    try:
        upper_line, lower_line = find_upper_lower_lines(
            points,
            line_threshold=CONFIG["RANSAC_THRESHOLD"],
            iterations=CONFIG["RANSAC_ITERATIONS"],
        )
    except RuntimeError as exc:
        stage = "车厢左侧边线" if "左侧边线" in str(exc) else "车厢右侧边线"
        raise CarriageCornerDetectionError(stage, str(exc), diagnostics) from exc

    upper_angle = line_angle(upper_line)
    lower_angle = line_angle(lower_line)
    
    # 直线方向具有 180° 等价性，先对角度加倍后求圆周均值，避免
    # upper_angle/lower_angle 跨越 ±pi 或拟合方向相反时直接平均失真。
    mean_line_angle = 0.5 * math.atan2(
        math.sin(2.0 * upper_angle) + math.sin(2.0 * lower_angle),
        math.cos(2.0 * upper_angle) + math.cos(2.0 * lower_angle),
    )
    expected_angle = normalize_angle(mean_line_angle + math.pi / 2.0)
    # right_expected_angle = normalize_angle(upper_angle + math.pi / 2)
    # if abs(normalize_angle(lower_angle + math.pi / 2 - right_expected_angle)) > math.radians(5):
    #     right_expected_angle = normalize_angle(lower_angle + math.pi / 2)

    front_points = get_angle_points(points, CONFIG["FRONT_POINT_RANGE_MIN"], CONFIG["FRONT_POINT_RANGE_MAX"])
    front_xy = [(p["x"], p["y"]) for p in front_points]

    # print(expected_angle/math.pi*180)
    # print(upper_angle/math.pi*180)
    # print(lower_angle/math.pi*180)
    # print(right_expected_angle/math.pi*180)

    right_line, _ = ransac_line_with_angle(
        front_xy,
        expected_angle=expected_angle,
        angle_threshold=math.radians(CONFIG["LINE_ANGLE_DETECT_THRESHOLD"]),
        threshold=CONFIG["RANSAC_THRESHOLD"],
        iterations=CONFIG["RANSAC_ITERATIONS"],
        min_inliers=CONFIG["MIN_INLIERS"],
    )
    if right_line is None:
        raise CarriageCornerDetectionError(
            "车厢进库前端面", "RANSAC没有找到车厢进库前端面", diagnostics
        )

    right_upper = line_intersection(right_line, upper_line)
    right_lower = line_intersection(right_line, lower_line)
    if right_upper is None:
        raise CarriageCornerDetectionError(
            "车厢前左角", "车厢前左角的两条拟合线平行，无法求交点", diagnostics
        )
    if right_lower is None:
        raise CarriageCornerDetectionError(
            "车厢前右角", "车厢前右角的两条拟合线平行，无法求交点", diagnostics
        )
    left_upper = find_left_upper_corner(points, upper_line, threshold=CONFIG["CORNER_THRESHOLD"])
    left_lower = find_left_lower_corner(points, lower_line, threshold=CONFIG["CORNER_THRESHOLD"])
    if left_upper is None:
        raise CarriageCornerDetectionError(
            "车厢后左角", "没有找到车厢后左角的轮廓跳变", diagnostics
        )
    if left_lower is None:
        raise CarriageCornerDetectionError(
            "车厢后右角", "没有找到车厢后右角的轮廓跳变", diagnostics
        )

    # print("\n==============================")
    # print("车厢四个角点")
    # print("==============================")
    # print("车厢后左角:", left_upper)
    # print("车厢前左角:", right_upper)
    # print("车厢前右角:", right_lower)
    # print("车厢后右角:", left_lower)

    corners = {
        "left_upper": left_upper,
        "right_upper": right_upper,
        "right_lower": right_lower,
        "left_lower": left_lower,
    }

    return corners, {
        "right_line": right_line,
        "upper_line": upper_line,
        "lower_line": lower_line,
    }

def plot_corners(data, corners, out_path="carriage_corners.png"):
    """绘制点云和后左、前左、前右、后右四个车厢角点，并保存为 PNG。"""
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib import font_manager
    except Exception as e:
        print("Matplotlib 未安装，无法绘图：", e)
        return

    # 现场常用 Linux 镜像安装了该中文字体；不存在时保持 Matplotlib 默认回退。
    try:
        chinese_font_path = font_manager.findfont(
            "Droid Sans Fallback", fallback_to_default=False
        )
        chinese_font = font_manager.FontProperties(fname=chinese_font_path)
    except ValueError:
        chinese_font = None
    chinese_text_kwargs = (
        {"fontproperties": chinese_font} if chinese_font is not None else {}
    )

    points = scan_to_xy(data)
    # points = get_angle_points(points, 120, 180)
    xs = [p["x"] for p in points]
    ys = [p["y"] for p in points]

    fig, ax = plt.subplots(figsize=(8, 8))
    ax.scatter(xs, ys, s=4, c="gray", alpha=0.7)

    corner_names = [
        ("left_upper", "车厢后左角", "red"),
        ("right_upper", "车厢前左角", "green"),
        ("right_lower", "车厢前右角", "blue"),
        ("left_lower", "车厢后右角", "purple"),
    ]

    for name, display_name, color in corner_names:
        p = corners.get(name)
        if p is None:
            continue
        ax.scatter([p[0]], [p[1]], s=80, color=color)
        ax.text(
            p[0], p[1], display_name, color=color, fontsize=10, weight="bold",
            **chinese_text_kwargs,
        )

    ax.set_title("车厢角点（前方为进库方向）", **chinese_text_kwargs)
    ax.set_xlabel("LiDAR x (m)")
    ax.set_ylabel("LiDAR y (m)")
    ax.grid(True, alpha=0.3)
    ax.axis("equal")
    fig.tight_layout()
    fig.savefig(out_path, dpi=200)
    print(f"可视化图已保存到: {out_path}")
    plt.close(fig)
