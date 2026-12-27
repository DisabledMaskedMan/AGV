"""Legacy front-wall math with passive, per-call point diagnostics.

Copied from FirstAutoTestV8.workflows.mapping_wall; no algorithm changes.
The adapter rotates the selected patch once; outputs are converted back once.
Regression tests compare scalar estimates with the original functions.
"""
import math
import numpy as np
from .bootstrap import legacy_path
legacy_path()
from FirstAutoTestV8.workflows.mapping_wall import WallEstimate,WallDistanceError

def _fit_wall(points, *, direction, min_points=30, threshold=0.04,
              sector_half_angle_deg=25.0, max_range_m=30.0,
              candidate_angle_limit_deg=25.0,
              max_angle_error_deg=None, diagnostics=None):
    """在车体坐标系中拟合前/后方墙线。

    ``direction`` 为 +1（车头朝墙的正向行驶）或 -1（倒车离墙）。
    通过运动方向选择墙所在半平面，避免把左右侧墙误选为目标墙。
    """
    if direction not in (1, -1):
        raise ValueError("direction必须是1或-1")
    candidates = []
    half_angle = math.radians(float(sector_half_angle_deg))
    for x, y in points:
        if not (math.isfinite(x) and math.isfinite(y)):
            continue
        distance = math.hypot(x, y)
        if distance <= 0.05 or distance > float(max_range_m):
            continue
        angle = math.atan2(y, x)
        # 正向时墙在车头，倒车时墙在车尾。角度窗口允许小幅偏航。
        center = 0.0 if direction == 1 else math.pi
        error = (angle - center + math.pi) % (2.0 * math.pi) - math.pi
        if abs(error) <= half_angle:
            candidates.append((float(x), float(y)))
    if diagnostics is not None: diagnostics['points']=list(candidates)
    if len(candidates) < int(min_points):
        raise WallDistanceError(
            f"前墙有效点不足: {len(candidates)}/{int(min_points)}"
        )

    def fit_tls(work):
        cx = sum(p[0] for p in work) / len(work)
        cy = sum(p[1] for p in work) / len(work)
        sxx = sum((p[0] - cx) ** 2 for p in work)
        syy = sum((p[1] - cy) ** 2 for p in work)
        sxy = sum((p[0] - cx) * (p[1] - cy) for p in work)
        line_angle = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
        nx, ny = -math.sin(line_angle), math.cos(line_angle)
        if direction * nx < 0.0:
            nx, ny = -nx, -ny
        signed_distance = nx * cx + ny * cy
        # RANSAC 取到的同一条直线法向可能整体反向。距离闭环只需要
        # 法向距离的正值；统一法向符号，避免瞬时符号翻转误报“距离无效”。
        if signed_distance < 0.0:
            nx, ny = -nx, -ny
            signed_distance = -signed_distance
        residuals = [nx * x + ny * y - signed_distance for x, y in work]
        rms = math.sqrt(sum(value * value for value in residuals) / len(residuals))
        return nx, ny, signed_distance, residuals, rms

    # Deterministic RANSAC prevents parallel side walls and obstacles from
    # dominating a least-squares fit over the entire forward scan sector.
    best = None
    count = len(candidates)
    # 建图车体沿车库方向直线行走。墙线角度只作为诊断和可选的拟合
    # 约束，不能因为车辆已经越过目标或墙线有小角度偏差而卡住流程。
    candidate_angle_limit = (
        None if candidate_angle_limit_deg in (None, 0, False)
        else math.radians(float(candidate_angle_limit_deg))
    )
    final_angle_limit = (
        None if max_angle_error_deg in (None, 0, False)
        else math.radians(float(max_angle_error_deg))
    )
    iterations = min(600, max(100, count * 2))
    for iteration in range(iterations):
        first = (iteration * 37) % count
        second = (first + 1 + (iteration * 101) % (count - 1)) % count
        x1, y1 = candidates[first]
        x2, y2 = candidates[second]
        dx, dy = x2 - x1, y2 - y1
        length = math.hypot(dx, dy)
        if length < 0.05:
            continue
        nx, ny = -dy / length, dx / length
        if direction * nx < 0.0:
            nx, ny = -nx, -ny
        angle_error = math.atan2(ny, direction * nx)
        if candidate_angle_limit is not None and abs(angle_error) > candidate_angle_limit:
            continue
        distance = nx * x1 + ny * y1
        # 即使关闭严格角度阈值，也不能接受法向投影在车辆后方的
        # 直线，否则侧墙/遮挡线可能被 RANSAC 选中并产生负距离。
        if distance <= 0.0:
            continue
        inliers = [p for p in candidates
                   if abs(nx * p[0] + ny * p[1] - distance) <= float(threshold)]
        if len(inliers) < int(min_points):
            continue
        fit = fit_tls(inliers)
        if fit[2] <= 0.0:
            continue
        candidate = (len(inliers), -fit[4], inliers)
        if best is None or candidate[:2] > best[:2]:
            best = candidate
    if best is None:
        raise WallDistanceError("前墙没有满足角度和残差阈值的直线")
    work = best[2]
    if diagnostics is not None: diagnostics['candidate_inliers']=list(work)
    nx, ny, signed_distance, residuals, rms = fit_tls(work)
    refined = [point for point, residual in zip(work, residuals)
               if abs(residual) <= float(threshold)]
    if len(refined) >= int(min_points):
        work = refined
        nx, ny, signed_distance, residuals, rms = fit_tls(work)
    if rms > float(threshold):
        raise WallDistanceError(
            f"前墙拟合残差超限: rms={rms:.3f}m > {float(threshold):.3f}m"
        )
    if signed_distance <= 0.0:
        raise WallDistanceError("前墙法向距离无效")
    angle_error = math.atan2(ny, direction * nx)
    if final_angle_limit is not None and abs(angle_error) > final_angle_limit:
        raise WallDistanceError(
            "前墙角度超限: %.2fdeg" % math.degrees(angle_error)
        )
    if diagnostics is not None: diagnostics['inliers']=list(work)
    return WallEstimate(
        distance_m=float(signed_distance),
        angle_error_rad=float(angle_error),
        point_count=len(work),
        rms_error_m=float(rms),
        normal_x=float(nx),
        normal_y=float(ny),
    )


def laser_points_in_body(packet):
    """把 getLaser packet 转为车体坐标点。"""
    scan = packet.get("scan", [])
    start = float(packet["angle_start"])
    increment = float(packet["increment"])
    range_min = float(packet.get("range_min", 0.05))
    range_max = float(packet.get("range_max", 30.0))
    offset = packet.get("laser_offset", (0.0, 0.0, 0.0))
    if isinstance(offset, dict):
        lx, ly, lyaw = (float(offset[key]) for key in ("x", "y", "yaw"))
    else:
        lx, ly, lyaw = (float(value) for value in offset[:3])
    c, s = math.cos(lyaw), math.sin(lyaw)
    result = []
    for index, raw in enumerate(scan):
        try:
            radius = float(raw) / 1000.0
        except (TypeError, ValueError):
            continue
        if not math.isfinite(radius) or not (range_min <= radius <= range_max):
            continue
        angle = start + index * increment
        x = radius * math.cos(angle)
        y = radius * math.sin(angle)
        result.append((x * c - y * s + lx, x * s + y * c + ly))
    return result


def estimate_front_wall(packet, *, direction=1, config=None, diagnostics=None):
    config = config or {}
    if str(config.get("front_wall_selector", "sector_line")).lower() == "patch_plane":
        return _estimate_patch_plane_wall(packet, direction=direction, config=config, diagnostics=diagnostics)
    if str(config.get("front_wall_selector", "sector_line")).lower() in (
        "center_ray", "center_point", "point",
    ):
        return _estimate_center_ray_wall(packet, direction=direction, config=config, diagnostics=diagnostics)
    # 默认不以墙线角度拒绝前墙。车体路线已经与车库平行，距离闭环
    # 才是建图段的停止条件；需要严格筛选时再显式打开该开关。
    enforce_angle = bool(config.get("enforce_wall_angle", False))
    return _fit_wall(
        laser_points_in_body(packet), direction=direction, diagnostics=diagnostics,
        min_points=int(config.get("wall_fit_min_points", 30)),
        threshold=float(config.get("wall_fit_threshold_m", 0.04)),
        # Keep the standalone helper's historical default; the dynamic batch
        # config explicitly sets the production motion window to +/-5 degrees.
        sector_half_angle_deg=float(config.get("sector_half_angle_deg", 25.0)),
        max_range_m=float(config.get("max_range_m", 30.0)),
        candidate_angle_limit_deg=float(
            config.get("front_wall_fit_angle_limit_deg", 25.0)
        ),
        max_angle_error_deg=(
            float(config.get("wall_angle_limit_deg", 12.0))
            if enforce_angle else None
        ),
    )


def _estimate_center_ray_wall(packet, *, direction=1, config=None, diagnostics=None):
    """Measure the wall with the ray closest to the vehicle's 0-degree axis.

    The dynamic mapping controller intentionally does not infer carriage
    geometry. Every valid ray inside the configured +/-5 degree window is
    projected onto the forward axis and averaged. The laser x extrinsic is
    used only to recover the ray depth; it is not added to the result.
    """
    config = config or {}
    if direction not in (1, -1):
        raise ValueError("方向必须是1或-1")
    packet_points = laser_points_in_body(packet)
    if isinstance(packet.get("laser_offset"), dict):
        laser_x = float(packet["laser_offset"].get("x", 0.0))
    else:
        offset = packet.get("laser_offset", (0.0, 0.0, 0.0))
        laser_x = float(offset[0]) if offset else 0.0
    half_angle = math.radians(float(config.get("sector_half_angle_deg", 5.0)))
    max_range = float(config.get("max_range_m", 30.0))
    min_range = float(config.get("wall_range_min_m", 0.05))
    candidates = []
    for x, y in packet_points:
        radius = math.hypot(x - laser_x, y)
        angle = math.atan2(y, x - laser_x)
        # The packet points are already in body coordinates.  Subtracting the
        # laser x offset gives the ray depth measured from the laser itself.
        if min_range <= radius <= max_range and abs(angle) <= half_angle:
            candidates.append((abs(angle), radius, angle))
    if not candidates:
        raise WallDistanceError("0°前墙测距没有有效点")
    if diagnostics is not None:
        diagnostics['points']=[(r*math.cos(a),r*math.sin(a)) for _,r,a in candidates]
        diagnostics['inliers']=list(diagnostics['points'])
    projected = [depth * math.cos(angle) for _, depth, angle in candidates]
    distance = sum(projected) / len(projected)
    ray_angle = sum(item[2] for item in candidates) / len(candidates)
    if not math.isfinite(distance) or distance <= 0.0:
        raise WallDistanceError("0°前墙法向距离无效")
    return WallEstimate(
        distance_m=float(distance),
        angle_error_rad=float(ray_angle),
        point_count=len(candidates),
        rms_error_m=0.0,
        normal_x=1.0,
        normal_y=0.0,
        selector="center_ray",
        inlier_count=len(candidates),
    )


def _estimate_patch_plane_wall(packet, *, direction=1, config=None, diagnostics=None):
    """Fit the small front-wall patch visible inside the +/-5 degree sector."""
    config = config or {}
    if direction not in (1, -1):
        raise ValueError("方向必须是1或-1")
    scan = packet.get("scan", [])
    angle_start = float(packet["angle_start"])
    increment = float(packet["increment"])
    range_min = float(packet.get("range_min", 0.05))
    range_max = min(float(packet.get("range_max", 30.0)),
                    float(config.get("max_range_m", 30.0)))
    half_angle = math.radians(float(config.get("sector_half_angle_deg", 5.0)))
    points = []
    depths = []
    angles = []
    for index, raw in enumerate(scan):
        try:
            depth = float(raw) / 1000.0
        except (TypeError, ValueError):
            continue
        angle = angle_start + index * increment
        if (not math.isfinite(depth) or not range_min <= depth <= range_max
                or abs(angle) > half_angle + 1e-9):
            continue
        points.append((depth * math.cos(angle), depth * math.sin(angle)))
        depths.append(depth)
        angles.append(angle)
    minimum = max(2, int(config.get("wall_patch_min_points", 10)))
    if diagnostics is not None: diagnostics['points']=list(points)
    if len(points) < minimum:
        raise WallDistanceError(
            "前墙小面有效点不足: %d/%d" % (len(points), minimum)
        )

    def fit_tls(values):
        cx = sum(point[0] for point in values) / len(values)
        cy = sum(point[1] for point in values) / len(values)
        sxx = sum((point[0] - cx) ** 2 for point in values)
        syy = sum((point[1] - cy) ** 2 for point in values)
        sxy = sum((point[0] - cx) * (point[1] - cy) for point in values)
        line_angle = 0.5 * math.atan2(2.0 * sxy, sxx - syy)
        nx, ny = -math.sin(line_angle), math.cos(line_angle)
        if nx < 0.0:
            nx, ny = -nx, -ny
        distance = nx * cx + ny * cy
        residuals = [nx * x + ny * y - distance for x, y in values]
        rms = math.sqrt(sum(value * value for value in residuals) / len(values))
        return nx, ny, distance, residuals, rms

    threshold = float(config.get("wall_patch_fit_threshold_m", 0.05))
    # +/-5度内通常只有15到18条射线。先用点对生成候选直线并选择最大
    # 一致点簇，避免少量近处杂波把整体TLS拟合拉偏。
    max_hypothesis_points = max(
        2, int(config.get("wall_patch_max_hypothesis_points", 16))
    )
    stride = max(1, math.ceil(len(points) / max_hypothesis_points))
    hypothesis_points = points[::stride]
    if hypothesis_points[-1] is not points[-1]:
        hypothesis_points.append(points[-1])
    best = None
    # Evaluate the same point-pair hypotheses in their original order. Batch
    # only residual membership; cache identical support sets so scalar TLS
    # and its tie-breaking score remain identical to the original algorithm.
    hypotheses=[]
    for first in range(len(hypothesis_points)):
        x1,y1=hypothesis_points[first]
        for second in range(first+1,len(hypothesis_points)):
            x2,y2=hypothesis_points[second]
            dx,dy=x2-x1,y2-y1
            length=math.hypot(dx,dy)
            if length<1e-4: continue
            nx,ny=-dy/length,dx/length
            if nx<0: nx,ny=-nx,-ny
            distance=nx*x1+ny*y1
            if distance<=0 or not math.isfinite(distance): continue
            hypotheses.append((nx,ny,distance))
    if hypotheses:
        array=np.asarray(points)
        h=np.asarray(hypotheses)
        masks=np.abs(array[:,0,None]*h[:,0]+array[:,1,None]*h[:,1]-h[:,2])<=threshold
        cache={}
        for column,(_,_,distance) in enumerate(hypotheses):
            mask=masks[:,column]
            count=int(np.count_nonzero(mask))
            if count<minimum: continue
            key=mask.tobytes()
            cached=cache.get(key)
            if cached is None:
                inliers=[points[i] for i in np.flatnonzero(mask)]
                fit=fit_tls(inliers)
                cached=cache[key]=(inliers,fit)
            inliers,fit=cached
            candidate=(count,-fit[4],-abs(fit[2]-distance),inliers)
            if best is None or candidate[:3]>best[:3]: best=candidate
    if best is None:
        raise WallDistanceError(
            "前墙小面没有满足一致性阈值的点簇: candidates=%d minimum=%d threshold=%.3f"
            % (len(points), minimum, threshold)
        )
    work = list(best[3])
    if diagnostics is not None: diagnostics['candidate_inliers']=list(work)
    rejected = len(points) - len(work)
    for _ in range(max(0, int(config.get("wall_patch_outlier_passes", 1)))):
        nx, ny, distance, residuals, rms = fit_tls(work)
        kept = [point for point, residual in zip(work, residuals)
                if abs(residual) <= threshold]
        if len(kept) < minimum:
            break
        rejected += len(work) - len(kept)
        work = kept
    nx, ny, distance, residuals, rms = fit_tls(work)
    if rms > float(config.get("wall_patch_max_rms_m", 0.08)):
        raise WallDistanceError("前墙小面拟合残差超限: rms=%.3fm" % rms)
    if not math.isfinite(distance) or distance <= 0.0:
        raise WallDistanceError("前墙小面法向距离无效")
    laser_offset = packet.get("laser_offset", (0.0, 0.0, 0.0))
    if isinstance(laser_offset, dict):
        laser_yaw = float(laser_offset.get("yaw", 0.0))
    else:
        laser_yaw = float(laser_offset[2]) if len(laser_offset) >= 3 else 0.0
    body_angle = math.atan2(
        math.sin(math.atan2(ny, nx) + laser_yaw),
        math.cos(math.atan2(ny, nx) + laser_yaw),
    )
    if diagnostics is not None: diagnostics['inliers']=list(work)
    return WallEstimate(
        distance_m=float(distance), angle_error_rad=float(body_angle),
        point_count=len(work), rms_error_m=float(rms),
        normal_x=float(math.cos(body_angle)),
        normal_y=float(math.sin(body_angle)), selector="patch_plane",
        inlier_count=len(work), rejected_count=int(rejected),
        depth_span_m=float(max(depths) - min(depths)),
    )

