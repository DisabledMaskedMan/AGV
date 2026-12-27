"""Robust fixed-size carriage model fitting for fused 2D laser scans."""

from dataclasses import dataclass
import math

import numpy as np


class CarriageModelError(RuntimeError):
    """Raised when the observed scan cannot support a safe carriage pose."""

    def __init__(self, reason, diagnostics=None):
        super().__init__(str(reason))
        self.reason = str(reason)
        self.diagnostics = dict(diagnostics or {})


@dataclass(frozen=True)
class CarriageModelEstimate:
    # Historical physical front-left corner: the same corner as legacy
    # ``map_points[1]``/POINT_20, not the internal template anchor.
    front_left: tuple
    yaw: float
    rms_error_m: float
    inlier_count: int
    front_coverage_m: float
    left_coverage_m: float
    right_coverage_m: float
    point_count: int
    # Distance measured between the two fitted side walls.  The configured
    # carriage width remains the theoretical target; this value only lets the
    # local template validation absorb small wall-fit bias/noise.
    observed_side_distance_m: float = None
    observed_length_m: float = None


@dataclass(frozen=True)
class _Line:
    normal: np.ndarray
    d: float
    direction: np.ndarray
    inliers: int
    coverage: float
    support_points: np.ndarray = None


@dataclass(frozen=True)
class LeftWallEstimate:
    yaw: float
    rms_error_m: float
    inlier_count: int
    coverage_m: float
    normal: tuple = None
    offset: float = None


def fit_left_wall_yaw(points, estimate, *, length_m, width_m,
                      threshold_m, min_inliers, min_coverage_m,
                      max_rms_error_m, direction_tolerance_deg=12.0):
    """Fit the physical wall through the public front-left corner."""
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 2:
        raise ValueError("左墙拟合输入必须是(N,2)数组")
    points = points[np.isfinite(points).all(axis=1)]
    axis = np.array((math.cos(estimate.yaw), math.sin(estimate.yaw)))
    normal_axis = np.array((-axis[1], axis[0]))
    corner = np.asarray(estimate.front_left, dtype=float)
    length = estimate.observed_length_m or float(length_m)
    width = estimate.observed_side_distance_m or float(width_m)
    opposite = corner + width * normal_axis
    front_distance, _ = _point_segment_distances(points, corner, opposite)
    left_distance, _ = _point_segment_distances(points, corner, corner + length * axis)
    right_distance, _ = _point_segment_distances(points, opposite, opposite + length * axis)
    along = (points - corner) @ axis
    margin = max(0.05, 2.0 * float(threshold_m))
    candidates = points[
        (left_distance <= 3.0 * float(threshold_m))
        & (left_distance < front_distance) & (left_distance < right_distance)
        & (along >= margin) & (along <= length - margin)
    ]
    support = candidates
    for _ in range(3):
        if len(support) < max(2, int(min_inliers)):
            raise CarriageModelError("左墙有效点不足，请重新扫描", {
                "left_wall_inlier_count": len(support), "required": int(min_inliers),
            })
        normal, offset, direction = _refine_line(support)
        residual = np.abs(candidates @ normal + offset)
        support = candidates[residual <= float(threshold_m)]
    if len(support) < max(2, int(min_inliers)):
        raise CarriageModelError("左墙有效点不足，请重新扫描", {
            "left_wall_inlier_count": len(support), "required": int(min_inliers),
        })
    normal, offset, direction = _refine_line(support)
    if float(np.dot(direction, axis)) < 0.0:
        direction = -direction
    low, high = _percentile_pair(support @ direction)
    coverage = high - low
    rms = float(np.sqrt(np.mean(np.square(support @ normal + offset))))
    angle_error = _line_angle_difference(direction, axis)
    if (coverage < float(min_coverage_m) or rms > float(max_rms_error_m)
            or angle_error > math.radians(float(direction_tolerance_deg))):
        raise CarriageModelError("左墙拟合质量不足，请重新扫描", {
            "left_wall_coverage_m": coverage, "required_coverage_m": float(min_coverage_m),
            "left_wall_rms_error_m": rms, "direction_error_deg": math.degrees(angle_error),
        })
    return LeftWallEstimate(
        yaw=_normalize_angle(math.atan2(direction[1], direction[0])),
        rms_error_m=rms, inlier_count=len(support), coverage_m=float(coverage),
        normal=tuple(float(v) for v in normal), offset=float(offset),
    )


def _normalize_angle(angle):
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def quaternion_to_roll_pitch(x, y, z, w):
    """Return ROS-standard roll and pitch from a normalized quaternion."""
    values = np.asarray((x, y, z, w), dtype=float)
    if not np.isfinite(values).all():
        raise ValueError("姿态四元数包含非有限值")
    norm = float(np.linalg.norm(values))
    if norm < 1e-9:
        raise ValueError("姿态四元数长度为0")
    x, y, z, w = values / norm
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    return roll, pitch


def _rotation_matrix(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ], dtype=float)


def scan_points_to_map(points_xy, *, pose, roll, pitch, extrinsic):
    """Level 2D scan vectors, then apply planar laser and map transforms.

    ``extrinsic`` is the controller-provided ``laserOffset`` expressed as
    ``x, y, yaw``. The controller does not expose the scanner height, so this
    corrects the scan-vector projection but cannot compensate the height-based
    horizontal shift that appears while the chassis is tilted.
    """
    points = np.asarray(points_xy, dtype=float)
    if points.ndim != 2 or points.shape[1] != 2:
        raise ValueError("二维雷达点必须是(N,2)数组")
    if not np.isfinite(points).all():
        raise ValueError("二维雷达点包含非有限值")
    required = ("x", "y", "yaw")
    missing = [name for name in required if extrinsic.get(name) is None]
    if missing:
        raise ValueError("控制器laserOffset缺少：" + "、".join(missing))

    points_3d = np.column_stack((points, np.zeros(len(points), dtype=float)))
    lidar_to_base = _rotation_matrix(
        0.0, 0.0, float(extrinsic["yaw"]),
    )
    translation = np.array(
        [float(extrinsic["x"]), float(extrinsic["y"]), 0.0],
        dtype=float,
    )
    if not np.isfinite(translation).all() or not math.isfinite(float(extrinsic["yaw"])):
        raise ValueError("控制器laserOffset包含非有限值")
    base_points = points_3d @ lidar_to_base.T + translation

    # A ROS orientation maps base_link into the level world frame. Removing yaw
    # leaves the roll/pitch leveling transform used before the normal map-yaw.
    leveled = base_points @ _rotation_matrix(float(roll), float(pitch), 0.0).T
    yaw = float(pose["yaw"])
    cy, sy = math.cos(yaw), math.sin(yaw)
    map_xy = leveled[:, :2] @ np.array([[cy, sy], [-sy, cy]], dtype=float)
    map_xy += np.array([float(pose["x"]), float(pose["y"])], dtype=float)
    return map_xy


def scan_points_to_map_slope(
    points_xy, *, pose, roll, pitch, reference_roll, reference_pitch,
    extrinsic, laser_height_m,
):
    """Project a 2D scan using posture relative to a stationary level zero."""
    points = np.asarray(points_xy, dtype=float)
    if points.ndim != 2 or points.shape[1] != 2 or not np.isfinite(points).all():
        raise ValueError("二维雷达点必须是有限的(N,2)数组")
    try:
        x, y, yaw = (float(extrinsic[name]) for name in ("x", "y", "yaw"))
        height = float(laser_height_m)
        angles = [float(roll), float(pitch), float(reference_roll), float(reference_pitch)]
        map_pose = [float(pose[name]) for name in ("x", "y", "yaw")]
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError("坡度变换缺少有效位姿、外参或高度") from exc
    if not all(math.isfinite(value) for value in (x, y, yaw, height, *angles, *map_pose)):
        raise ValueError("坡度变换参数包含非有限值")
    if height <= 0.0:
        raise ValueError("二维雷达有效高度必须大于0")
    laser_points = np.column_stack((points, np.zeros(len(points))))
    base_points = laser_points @ _rotation_matrix(0.0, 0.0, yaw).T
    base_points += np.array([x, y, height])
    current = _rotation_matrix(angles[0], angles[1], 0.0)
    reference = _rotation_matrix(angles[2], angles[3], 0.0)
    leveled = base_points @ (current @ reference.T).T
    cy, sy = math.cos(map_pose[2]), math.sin(map_pose[2])
    map_xy = leveled[:, :2] @ np.array([[cy, sy], [-sy, cy]])
    map_xy += map_pose[:2]
    return map_xy


def voxel_downsample(points, voxel_size_m):
    """Keep one centroid per XY voxel so repeated frames do not fake support."""
    points = np.asarray(points, dtype=float)
    size = float(voxel_size_m)
    if size <= 0.0 or len(points) == 0:
        return points.copy()
    keys = np.floor(points / size).astype(np.int64)
    _, inverse = np.unique(keys, axis=0, return_inverse=True)
    counts = np.bincount(inverse)
    result = np.empty((len(counts), 2), dtype=float)
    result[:, 0] = np.bincount(inverse, weights=points[:, 0]) / counts
    result[:, 1] = np.bincount(inverse, weights=points[:, 1]) / counts
    return result


def _refine_line(points):
    center = points.mean(axis=0)
    _, _, vh = np.linalg.svd(points - center, full_matrices=False)
    direction = vh[0]
    direction /= np.linalg.norm(direction)
    normal = np.array((-direction[1], direction[0]), dtype=float)
    return normal, -float(np.dot(normal, center)), direction


def _line_angle_difference(a, b):
    dot = float(np.clip(abs(np.dot(a, b)), 0.0, 1.0))
    return math.acos(dot)


def _percentiles(values, quantiles):
    """Return NumPy-compatible linear quantiles without a full sort."""
    values = np.asarray(values)
    if values.size == 0:
        return np.full(len(tuple(quantiles)), np.nan, dtype=float)
    quantiles = np.asarray(tuple(quantiles), dtype=float)
    ranks = (values.size - 1) * quantiles / 100.0
    lower = np.floor(ranks).astype(int)
    upper = np.ceil(ranks).astype(int)
    partition = np.partition(values, np.unique(np.concatenate((lower, upper))))
    weight = ranks - lower
    return partition[lower] + weight * (partition[upper] - partition[lower])


def _percentile_pair(values, low=5.0, high=95.0):
    """Compute two projection quantiles with one partial selection."""
    result = _percentiles(values, (float(low), float(high)))
    return float(result[0]), float(result[1])


def _line_candidates(points, *, threshold, iterations, min_inliers,
                     min_coverage, max_candidates, random_seed,
                     expected_axis=None, expected_tolerance=None):
    rng = np.random.default_rng(random_seed)
    candidates = []
    count = len(points)
    if count < 2:
        return candidates
    for _ in range(int(iterations)):
        i, j = rng.choice(count, 2, replace=False)
        delta = points[j] - points[i]
        length = float(np.linalg.norm(delta))
        if length < max(0.05, threshold * 2.0):
            continue
        direction = delta / length
        if expected_axis is not None and expected_tolerance is not None:
            direction_error = min(
                _line_angle_difference(direction, expected_axis),
                _line_angle_difference(
                    direction,
                    np.array((-expected_axis[1], expected_axis[0]), dtype=float),
                ),
            )
            if direction_error > float(expected_tolerance):
                continue
        normal = np.array((-direction[1], direction[0]), dtype=float)
        d = -float(np.dot(normal, points[i]))
        mask = np.abs(points @ normal + d) <= threshold
        if int(mask.sum()) < min_inliers:
            continue
        inlier_points = points[mask]
        normal, d, direction = _refine_line(inlier_points)
        distances = np.abs(points @ normal + d)
        mask = distances <= threshold
        if int(mask.sum()) < min_inliers:
            continue
        along = points[mask] @ direction
        lo, hi = _percentile_pair(along)
        coverage = hi - lo
        if coverage < min_coverage:
            continue
        # Reject lines made only from two corner clusters. A real wall should
        # occupy most projection bins even when a few scan samples are missing.
        if hi > lo:
            bins = np.linspace(lo, hi, 7)
            occupied = sum(
                np.any((along >= bins[index]) & (along <= bins[index + 1]))
                for index in range(len(bins) - 1)
            )
            if occupied < 4:
                continue
        candidate = _Line(
            normal, d, direction, int(mask.sum()), coverage,
            np.asarray(points[mask], dtype=float),
        )
        duplicate = False
        for existing_index, existing in enumerate(candidates):
            angle = _line_angle_difference(candidate.direction, existing.direction)
            same_offset = min(
                abs(candidate.d - existing.d), abs(candidate.d + existing.d)
            ) <= threshold * 2.0
            if angle <= math.radians(2.0) and same_offset:
                duplicate = True
                if candidate.inliers * candidate.coverage > existing.inliers * existing.coverage:
                    candidates[existing_index] = candidate
                break
        if not duplicate:
            candidates.append(candidate)
    # Delay truncation until all RANSAC samples have been seen.  A score-only
    # cap lets a long environmental line hide the shorter carriage walls.
    candidates.sort(key=lambda line: line.inliers * line.coverage, reverse=True)
    selected = []
    angle_bin_size = math.radians(10.0)
    max_per_angle = max(4, int(math.ceil(float(max_candidates) / 4.0)))
    angle_counts = {}
    offsets_by_angle = {}
    for candidate in candidates:
        angle = math.atan2(float(candidate.direction[1]), float(candidate.direction[0])) % math.pi
        bucket = int(math.floor(angle / angle_bin_size))
        if angle_counts.get(bucket, 0) >= max_per_angle:
            continue
        normal = np.asarray(candidate.normal, dtype=float).copy()
        offset = float(candidate.d)
        if normal[0] < -1e-9 or (abs(normal[0]) <= 1e-9 and normal[1] < 0.0):
            offset = -offset
        existing_offsets = offsets_by_angle.setdefault(bucket, [])
        if any(abs(offset - value) < max(0.10, threshold * 4.0)
               for value in existing_offsets):
            continue
        selected.append(candidate)
        angle_counts[bucket] = angle_counts.get(bucket, 0) + 1
        existing_offsets.append(offset)
        if len(selected) >= int(max_candidates):
            break
    # Fill any remaining slots by score, preserving distinct offsets even when
    # their directions fall in a crowded bucket.
    if len(selected) < int(max_candidates):
        for candidate in candidates:
            if any(candidate is existing for existing in selected):
                continue
            selected.append(candidate)
            if len(selected) >= int(max_candidates):
                break
    return selected


def _line_intersection(first, second):
    matrix = np.vstack((first.normal, second.normal))
    determinant = float(np.linalg.det(matrix))
    if abs(determinant) < 1e-8:
        return None
    return np.linalg.solve(matrix, -np.array((first.d, second.d), dtype=float))


def _parallel_line_distance(first, second):
    """Return the distance between two nearly parallel normalized lines."""
    first_normal = np.asarray(first.normal, dtype=float)
    second_normal = np.asarray(second.normal, dtype=float)
    # The two RANSAC normals are only approximately parallel.  Subtracting
    # their ``d`` values assumes identical normals and can turn a 2.15 m gap
    # into 2.28 m after a one-degree direction bias.  Measure the second line
    # at a point on the first line instead.
    point_on_first = -float(first.d) * first_normal
    return abs(float(np.dot(second_normal, point_on_first) + second.d)) / max(
        float(np.linalg.norm(second_normal)), 1e-12,
    )


def _orient_long_axis(direction, *, sensor, front_point, expected_yaw):
    """Orient a side-line direction from the closed wall toward the opening."""
    axis = np.asarray(direction, dtype=float).copy()
    if expected_yaw is not None:
        expected_axis = np.array(
            (math.cos(float(expected_yaw)), math.sin(float(expected_yaw))),
            dtype=float,
        )
        if float(np.dot(axis, expected_axis)) < 0.0:
            axis = -axis
    # The opening is on the scanner side of the closed wall. This resolves the
    # otherwise unavoidable 180-degree line-direction ambiguity.
    if float(np.dot(axis, np.asarray(front_point) - np.asarray(sensor))) > 0.0:
        axis = -axis
    return axis


def _front_left_from_intersections(first, second, long_axis):
    """Choose the left endpoint required by the historical estimate contract."""
    e_left = np.array((-long_axis[1], long_axis[0]), dtype=float)
    points = (np.asarray(first, dtype=float), np.asarray(second, dtype=float))
    return max(points, key=lambda point: float(np.dot(point, e_left)))


def _point_segment_distances(points, start, end):
    segment = end - start
    length_squared = float(np.dot(segment, segment))
    if length_squared <= 1e-12:
        return np.linalg.norm(points - start, axis=1), np.zeros(len(points))
    t = np.clip(((points - start) @ segment) / length_squared, 0.0, 1.0)
    closest = start + t[:, None] * segment
    return np.linalg.norm(points - closest, axis=1), t


def _evaluate(points, front_left, yaw, length, width, threshold):
    e_long = np.array((math.cos(yaw), math.sin(yaw)), dtype=float)
    e_left = np.array((-e_long[1], e_long[0]), dtype=float)
    front_right = front_left - width * e_left
    rear_left = front_left + length * e_long
    rear_right = front_right + length * e_long
    front_distance, front_t = _point_segment_distances(points, front_left, front_right)
    left_distance, left_t = _point_segment_distances(points, front_left, rear_left)
    right_distance, right_t = _point_segment_distances(points, front_right, rear_right)
    all_distances = np.column_stack((front_distance, left_distance, right_distance))
    assignment = np.argmin(all_distances, axis=1)
    residual = all_distances[np.arange(len(points)), assignment]
    inliers = residual <= threshold

    coverages = []
    segment_lengths = (width, length, length)
    parameters = (front_t, left_t, right_t)
    supports = []
    for index, (parameter, segment_length) in enumerate(zip(parameters, segment_lengths)):
        mask = inliers & (assignment == index)
        supports.append(int(mask.sum()))
        if int(mask.sum()) >= 2:
            low, high = _percentile_pair(parameter[mask])
            coverage = (high - low) * segment_length
        else:
            coverage = 0.0
        coverages.append(coverage)
    rms = float(np.sqrt(np.mean(np.square(residual[inliers])))) if inliers.any() else math.inf
    return {
        "residual": residual,
        "inliers": inliers,
        "inlier_count": int(inliers.sum()),
        "supports": tuple(supports),
        "coverages": tuple(coverages),
        "rms": rms,
    }


def _refine_hypothesis(points, front_left, yaw, length, width, threshold,
                       nominal_length, nominal_width, dimension_tolerance,
                       *, lock_yaw=False):
    try:
        from scipy.optimize import least_squares
    except ImportError:
        return np.asarray(front_left, dtype=float), float(yaw), float(length), float(width)

    band_scale = 2.0 if lock_yaw else 3.0
    initial = _evaluate(points, front_left, yaw, length, width, threshold * band_scale)
    selected = initial["residual"] <= threshold * band_scale
    if int(selected.sum()) < 6:
        return np.asarray(front_left, dtype=float), float(yaw), float(length), float(width)
    selected_points = points[selected]
    origin = np.asarray(front_left, dtype=float)
    optimize_dimensions = dimension_tolerance is not None
    yaw_tol = math.radians(0.05) if lock_yaw else math.radians(3.0)
    initial_parameters = [origin[0], origin[1], yaw]
    lower_bounds = [origin[0] - 0.15, origin[1] - 0.15, yaw - yaw_tol]
    upper_bounds = [origin[0] + 0.15, origin[1] + 0.15, yaw + yaw_tol]
    if optimize_dimensions:
        length_lower = float(nominal_length) - float(dimension_tolerance)
        length_upper = float(nominal_length) + float(dimension_tolerance)
        width_lower = float(nominal_width) - float(dimension_tolerance)
        width_upper = float(nominal_width) + float(dimension_tolerance)
        initial_parameters.append(float(np.clip(length, length_lower, length_upper)))
        initial_width = float(np.clip(width, width_lower, width_upper))
        initial_parameters.append(initial_width)
        lower_bounds.append(length_lower)
        upper_bounds.append(length_upper)
        lower_bounds.append(width_lower)
        upper_bounds.append(width_upper)

    def residual(parameters):
        candidate_origin = parameters[:2]
        candidate_yaw = parameters[2]
        candidate_length = parameters[3] if optimize_dimensions else float(length)
        candidate_width = parameters[4] if optimize_dimensions else float(width)
        quality = _evaluate(
            selected_points, candidate_origin, candidate_yaw, candidate_length, candidate_width,
            threshold * 10.0,
        )
        point_residuals = np.minimum(quality["residual"], threshold * 4.0)
        if not optimize_dimensions:
            return point_residuals
        # Measured wall returns control the fit; dimensions are weak priors so
        # real size differences within tolerance remain observable.
        prior_scale = threshold * 2.0 / max(float(dimension_tolerance), 1e-6)
        dimension_priors = np.array((
            (candidate_length - float(nominal_length)) * prior_scale,
            (candidate_width - float(nominal_width)) * prior_scale,
        ))
        return np.concatenate((point_residuals, dimension_priors))

    result = least_squares(
        residual,
        np.asarray(initial_parameters, dtype=float),
        bounds=(np.asarray(lower_bounds, dtype=float), np.asarray(upper_bounds, dtype=float)),
        loss="soft_l1",
        f_scale=threshold,
        max_nfev=150,
    )
    if optimize_dimensions:
        result_length, result_width = float(result.x[3]), float(result.x[4])
    else:
        result_length, result_width = float(length), float(width)
    return result.x[:2], _normalize_angle(result.x[2]), result_length, result_width


def refine_carriage_estimate(points, estimate, *, length_m, width_m,
                             ransac_threshold_m=0.025,
                             dimension_tolerance_m=0.12):
    """Refine a known U pose against one frame without another RANSAC pass."""
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 2:
        raise ValueError("车厢模型输入必须是(N,2)数组")
    points = points[np.isfinite(points).all(axis=1)]
    if len(points) < 6:
        raise CarriageModelError("当前帧有效点不足以精修车厢模型", {
            "point_count": len(points),
        })
    nominal_length = float(length_m)
    nominal_width = float(width_m)
    threshold = float(ransac_threshold_m)
    dimension_tolerance = (
        None if dimension_tolerance_m is None else float(dimension_tolerance_m)
    )
    initial_length = getattr(estimate, "observed_length_m", None) or nominal_length
    initial_width = (
        getattr(estimate, "observed_side_distance_m", None) or nominal_width
    )
    e_left = np.array((-math.sin(estimate.yaw), math.cos(estimate.yaw)))
    internal_front = np.asarray(estimate.front_left, dtype=float) + initial_width * e_left
    seed_internal_front = internal_front
    internal_front, yaw, length, width = _refine_hypothesis(
        points, seed_internal_front, estimate.yaw, initial_length, initial_width,
        threshold, nominal_length, nominal_width, dimension_tolerance,
    )
    quality = _evaluate(points, internal_front, yaw, length, width, threshold)
    front_coverage, internal_left, internal_right = quality["coverages"]
    seed_min_side = min(float(estimate.left_coverage_m), float(estimate.right_coverage_m))
    if seed_min_side > 0.0 and min(internal_left, internal_right) < seed_min_side - 0.35:
        ly_front, ly_yaw, ly_len, ly_wid = _refine_hypothesis(
            points, seed_internal_front, estimate.yaw, initial_length, initial_width,
            threshold, nominal_length, nominal_width, dimension_tolerance,
            lock_yaw=True,
        )
        ly_quality = _evaluate(points, ly_front, ly_yaw, ly_len, ly_wid, threshold)
        ly_fc, ly_il, ly_ir = ly_quality["coverages"]
        if (min(ly_il, ly_ir) > min(internal_left, internal_right) + 0.15
                and ly_quality["rms"] <= max(quality["rms"] * 1.5, threshold * 2.0)):
            internal_front, yaw, length, width = ly_front, ly_yaw, ly_len, ly_wid
            quality = ly_quality
            front_coverage, internal_left, internal_right = ly_fc, ly_il, ly_ir
    e_left = np.array((-math.sin(yaw), math.cos(yaw)))
    public_front_left = internal_front - width * e_left
    return CarriageModelEstimate(
        front_left=(float(public_front_left[0]), float(public_front_left[1])),
        yaw=float(yaw), rms_error_m=float(quality["rms"]),
        inlier_count=int(quality["inlier_count"]),
        front_coverage_m=float(front_coverage),
        left_coverage_m=float(internal_right),
        right_coverage_m=float(internal_left),
        point_count=len(points),
        observed_side_distance_m=float(width),
        observed_length_m=float(length),
    )


def fit_carriage_model(
    points, *, length_m, width_m, sensor_origin=(0.0, 0.0),
    ransac_threshold_m=0.04, ransac_iterations=1200, min_line_inliers=8,
    min_front_coverage_m=0.8, min_side_coverage_m=1.0,
    orthogonal_tolerance_deg=8.0, max_rms_error_m=0.05, min_total_inliers=24,
    random_seed=0, expected_yaw=None, require_both_sides=False,
    expected_yaw_tolerance_deg=20.0, width_tolerance_m=None,
    dimension_tolerance_m=None, max_candidates=24, parallel_tolerance_deg=12.0,
):
    """Fit an open-rear U-shaped carriage using dimensions as soft priors.

    The constrained path identifies two parallel side walls and a front wall
    connecting them. ``require_both_sides`` defaults to false for compatibility
    with older callers; production fixed_model requires both side walls.
    """
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 2:
        raise ValueError("车厢模型输入必须是(N,2)数组")
    points = points[np.isfinite(points).all(axis=1)]
    length = float(length_m)
    width = float(width_m)
    if length <= 0.0 or width <= 0.0:
        raise ValueError("车厢内长和内宽必须大于0")
    threshold = float(ransac_threshold_m)
    min_total = int(min_total_inliers)
    if len(points) < min_total:
        raise CarriageModelError("有效点不足", {"point_count": len(points)})

    width_tolerance = (
        max(0.20, width * 0.15)
        if width_tolerance_m is None else float(width_tolerance_m)
    )
    dimension_tolerance = (
        None if dimension_tolerance_m is None else float(dimension_tolerance_m)
    )
    if dimension_tolerance is not None and dimension_tolerance <= 0.0:
        raise ValueError("车厢宽度尺寸先验容差必须大于0")
    candidates = _line_candidates(
        points, threshold=threshold, iterations=int(ransac_iterations),
        min_inliers=int(min_line_inliers),
        min_coverage=min(float(min_front_coverage_m), float(min_side_coverage_m)),
        max_candidates=max(12, int(max_candidates)), random_seed=random_seed,
        expected_axis=(
            None if expected_yaw is None else np.array(
                (math.cos(float(expected_yaw)), math.sin(float(expected_yaw))),
                dtype=float,
            )
        ),
        expected_tolerance=(
            None if expected_yaw is None
            else math.radians(float(expected_yaw_tolerance_deg))
        ),
    )
    if len(candidates) < 2:
        raise CarriageModelError(
            "没有找到两条可靠的正交墙线，墙线候选不足",
            {"point_count": len(points), "line_candidates": len(candidates)},
        )

    sensor = np.asarray(sensor_origin, dtype=float)
    tolerance = math.radians(float(orthogonal_tolerance_deg))
    parallel_tolerance = math.radians(float(parallel_tolerance_deg))
    expected_tolerance = math.radians(float(expected_yaw_tolerance_deg))
    expected_axis = None
    if expected_yaw is not None:
        expected_axis = np.array(
            (math.cos(float(expected_yaw)), math.sin(float(expected_yaw))),
            dtype=float,
        )
    side_pair_count = 0
    orthogonal_pair_count = 0
    hypotheses = []
    best_coverage_candidate = None
    best_coverage_balance = -math.inf
    closest_side_distance = math.inf
    closest_side_distance_value = None
    closest_front_length = math.inf

    def endpoint_samples(line, axis):
        support = line.support_points
        if support is None or len(support) < 2:
            return []
        values = support @ axis
        result = []
        bands = ((2.5, 7.5), (7.5, 12.5), (12.5, 17.5),
                 (82.5, 87.5), (87.5, 92.5), (92.5, 97.5))
        bounds = _percentiles(values, tuple(value for band in bands for value in band))
        for lower, upper in zip(bounds[::2], bounds[1::2]):
            selected_points = support[(values >= lower) & (values <= upper)]
            if len(selected_points) == 0:
                selected_points = support[np.argsort(values)[:max(2, len(support) // 20)]]
            point = np.mean(selected_points, axis=0)
            # Project the noisy endpoint back onto the fitted infinite wall.
            point = point - (float(np.dot(point, line.normal)) + line.d) * line.normal
            if not any(np.linalg.norm(point - existing) < 0.08 for existing in result):
                result.append(point)
        # The closed wall is the endpoint farther from the scanner.  Keeping
        # only that end prevents the opening/rear endpoints from fabricating a
        # second short "front" wall.
        if len(result) > 1:
            farthest = max(result, key=lambda point: float(np.linalg.norm(point - sensor)))
            result = [farthest]
        return result

    def endpoint_front_line(first_side, second_side, axis):
        first_endpoints = endpoint_samples(first_side, axis)
        second_endpoints = endpoint_samples(second_side, axis)
        if not first_endpoints or not second_endpoints:
            return []
        options = []
        for first_point in first_endpoints:
            for second_point in second_endpoints:
                segment = second_point - first_point
                measured = float(np.linalg.norm(segment))
                if measured < 0.5:
                    continue
                if abs(measured - width) > max(width_tolerance, 0.35):
                    continue
                direction = segment / measured
                normal = np.array((-direction[1], direction[0]), dtype=float)
                d = -float(np.dot(normal, 0.5 * (first_point + second_point)))
                distances = np.abs(points @ normal + d)
                along = (points - first_point) @ direction / measured
                side_a_distance = np.abs(points @ first_side.normal + first_side.d)
                side_b_distance = np.abs(points @ second_side.normal + second_side.d)
                mask = (
                    (distances <= max(threshold * 2.0, 0.06))
                    & (along >= -0.08) & (along <= 1.08)
                    & (np.minimum(side_a_distance, side_b_distance) > threshold * 1.5)
                )
                if int(mask.sum()) < 6:
                    continue
                selected_points = points[mask]
                refined_normal, refined_d, refined_direction = _refine_line(selected_points)
                projected = selected_points @ refined_direction
                low, high = _percentile_pair(projected)
                support_coverage = high - low
                candidate = _Line(
                    refined_normal, refined_d, refined_direction,
                    int(mask.sum()), support_coverage, selected_points,
                )
                options.append((float(np.linalg.norm(0.5 * (first_point + second_point) - sensor)), candidate))
        options.sort(key=lambda item: item[0], reverse=True)
        return [candidate for _, candidate in options[:4]]

    def consider(front_line, side_a, side_b, *, side_distance, front_length):
        nonlocal best_coverage_candidate, best_coverage_balance, closest_front_length
        closest_front_length = min(closest_front_length, float(front_length))
        intersection_a = _line_intersection(front_line, side_a)
        intersection_b = _line_intersection(front_line, side_b)
        if intersection_a is None or intersection_b is None:
            return
        measured_front = float(np.linalg.norm(intersection_a - intersection_b))
        front_tolerance = max(0.25, width * 0.15)
        if abs(measured_front - width) > front_tolerance:
            return
        if float(front_line.coverage) < float(min_front_coverage_m):
            return
        midpoint = 0.5 * (intersection_a + intersection_b)
        e_long = _orient_long_axis(
            side_a.direction, sensor=sensor, front_point=midpoint,
            expected_yaw=expected_yaw,
        )
        yaw = math.atan2(e_long[1], e_long[0])
        front_left = _front_left_from_intersections(
            intersection_a, intersection_b, e_long,
        )
        candidate_length = float(length)
        if dimension_tolerance is not None:
            endpoint_lengths = []
            for side_line, front_corner in (
                (side_a, intersection_a), (side_b, intersection_b),
            ):
                support = side_line.support_points
                if support is None or len(support) < 20:
                    continue
                along = (np.asarray(support) - front_corner) @ e_long
                selected = along[
                    (along >= 0.08)
                    & (along <= float(length) + float(dimension_tolerance) + 0.10)
                ]
                if len(selected) >= 20:
                    endpoint = float(_percentiles(selected, (99.5,))[0])
                    if abs(endpoint - float(length)) <= float(dimension_tolerance):
                        endpoint_lengths.append(endpoint)
            # Only use the measured endpoint when both side walls support it;
            # a cropped/occluded wall must not shorten the carriage model.
            if len(endpoint_lengths) == 2:
                candidate_length = float(np.median(endpoint_lengths))
        # RANSAC wall offsets include wall thickness, corner returns and map
        # projection noise.  Validate the local U with the measured side gap;
        # otherwise a 2.15 m fitted gap against a 2.10 m nominal template
        # makes the opposite side look like a missing wall.
        quality_width = float(side_distance)
        quality = _evaluate(
            points, front_left, yaw, candidate_length, quality_width, threshold,
        )
        front_cov, left_cov, right_cov = quality["coverages"]
        balance = min(
            front_cov / max(float(min_front_coverage_m), 1e-9),
            left_cov / max(float(min_side_coverage_m), 1e-9),
            right_cov / max(float(min_side_coverage_m), 1e-9),
        ) if require_both_sides else min(
            front_cov / max(float(min_front_coverage_m), 1e-9),
            max(left_cov, right_cov) / max(float(min_side_coverage_m), 1e-9),
        )
        if balance > best_coverage_balance:
            best_coverage_balance = balance
            best_coverage_candidate = {
                "front_coverage_m": front_cov,
                "left_coverage_m": right_cov,
                "right_coverage_m": left_cov,
                "inlier_count": quality["inlier_count"],
                "side_distance_m": float(side_distance),
                "length_m": candidate_length,
                "front_length_m": float(measured_front),
                "yaw_deg": math.degrees(yaw),
                "front_left": tuple(float(value) for value in (
                    front_left - quality_width * np.array((-math.sin(yaw), math.cos(yaw)))
                )),
                "front_right": tuple(float(value) for value in front_left),
            }
        # If the measured-gap template has a bad side assignment, retry the
        # exact nominal width before rejecting this geometric wall triplet.
        if (
            (front_cov < float(min_front_coverage_m)
             or (require_both_sides and (
                 left_cov < float(min_side_coverage_m)
                 or right_cov < float(min_side_coverage_m))))
            and abs(quality_width - width) > 1e-6
        ):
            nominal_quality = _evaluate(
                points, front_left, yaw, candidate_length, width, threshold,
            )
            nominal_front, nominal_left, nominal_right = nominal_quality["coverages"]
            if nominal_front >= float(min_front_coverage_m) and (
                not require_both_sides
                or (nominal_left >= float(min_side_coverage_m)
                    and nominal_right >= float(min_side_coverage_m))
            ):
                quality = nominal_quality
                quality_width = float(width)
                front_cov, left_cov, right_cov = quality["coverages"]
        if front_cov < float(min_front_coverage_m):
            return
        if require_both_sides:
            if left_cov < float(min_side_coverage_m) or right_cov < float(min_side_coverage_m):
                return
        elif max(left_cov, right_cov) < float(min_side_coverage_m):
            return
        geometry_penalty = (
            20.0 * abs(float(side_distance) - width)
            + 20.0 * abs(measured_front - width)
            + 2.0 * abs(front_length - width)
        )
        score = (
            quality["inlier_count"] + 5.0 * sum(quality["coverages"])
            - 100.0 * quality["rms"] - geometry_penalty
        )
        hypotheses.append((
            score, np.asarray(front_left), yaw, quality_width, candidate_length,
        ))
        # Keep a nominal-width hypothesis as well.  Small RANSAC offset bias
        # can make the measured gap slightly wider than the configured model;
        # the nominal pass preserves the exact-size synthetic/clean case while
        # the measured-gap pass handles the field projection bias.
        if abs(quality_width - width) > 1e-6:
            nominal_quality = _evaluate(
                points, front_left, yaw, candidate_length, width, threshold,
            )
            nominal_front, nominal_left, nominal_right = nominal_quality["coverages"]
            if nominal_front >= float(min_front_coverage_m) and (
                not require_both_sides
                or (nominal_left >= float(min_side_coverage_m)
                    and nominal_right >= float(min_side_coverage_m))
            ):
                nominal_score = (
                    nominal_quality["inlier_count"]
                    + 5.0 * sum(nominal_quality["coverages"])
                    - 100.0 * nominal_quality["rms"] - geometry_penalty
                )
                hypotheses.append((
                    nominal_score, np.asarray(front_left), yaw, width, candidate_length,
                ))

    # First pass: build the U from two parallel side lines and one front line.
    for side_index, first_side in enumerate(candidates):
        for second_side in candidates[side_index + 1:]:
            side_angle = _line_angle_difference(
                first_side.direction, second_side.direction,
            )
            if side_angle > parallel_tolerance:
                continue
            if expected_axis is not None:
                if _line_angle_difference(first_side.direction, expected_axis) > expected_tolerance:
                    continue
                if _line_angle_difference(second_side.direction, expected_axis) > expected_tolerance:
                    continue
            side_distance = _parallel_line_distance(first_side, second_side)
            side_error = abs(float(side_distance) - width)
            if side_error < closest_side_distance:
                closest_side_distance = side_error
                closest_side_distance_value = float(side_distance)
            if abs(side_distance - width) > width_tolerance:
                continue
            if (
                first_side.coverage < float(min_side_coverage_m)
                or second_side.coverage < float(min_side_coverage_m)
            ):
                continue
            side_pair_count += 1
            for front_line in candidates:
                if front_line is first_side or front_line is second_side:
                    continue
                if front_line.coverage < float(min_front_coverage_m):
                    continue
                angle_a = _line_angle_difference(front_line.direction, first_side.direction)
                angle_b = _line_angle_difference(front_line.direction, second_side.direction)
                if abs(angle_a - math.pi / 2.0) > tolerance:
                    continue
                if abs(angle_b - math.pi / 2.0) > tolerance:
                    continue
                orthogonal_pair_count += 1
                intersection_a = _line_intersection(front_line, first_side)
                intersection_b = _line_intersection(front_line, second_side)
                if intersection_a is None or intersection_b is None:
                    continue
                front_length = float(np.linalg.norm(intersection_a - intersection_b))
                consider(
                    front_line, first_side, second_side,
                    side_distance=side_distance, front_length=front_length,
                )
            # A real front wall may be split into several short scan segments
            # and never appear as one RANSAC candidate. Build a local front
            # line from the closed-end samples of this side pair.
            common_axis = np.asarray(first_side.direction, dtype=float).copy()
            if float(np.dot(common_axis, second_side.direction)) < 0.0:
                common_axis = -common_axis
            for front_line in endpoint_front_line(first_side, second_side, common_axis):
                p1 = _line_intersection(front_line, first_side)
                p2 = _line_intersection(front_line, second_side)
                if p1 is None or p2 is None:
                    continue
                consider(
                    front_line, first_side, second_side,
                    side_distance=side_distance,
                    front_length=float(np.linalg.norm(p1 - p2)),
                )

    # Compatibility fallback: callers that explicitly allow one side can still
    # use the previous front+one-side geometry. Production fixed_model does not.
    if not hypotheses and not require_both_sides:
        for front in candidates:
            for side in candidates:
                if front is side:
                    continue
                angle = _line_angle_difference(front.direction, side.direction)
                if abs(angle - math.pi / 2.0) > tolerance:
                    continue
                orthogonal_pair_count += 1
                intersection = _line_intersection(front, side)
                if intersection is None:
                    continue
                e_long = _orient_long_axis(
                    side.direction, sensor=sensor, front_point=intersection,
                    expected_yaw=expected_yaw,
                )
                yaw = math.atan2(e_long[1], e_long[0])
                e_left = np.array((-e_long[1], e_long[0]), dtype=float)
                for front_left in (intersection, intersection + width * e_left):
                    quality = _evaluate(points, front_left, yaw, length, width, threshold)
                    front_cov, left_cov, right_cov = quality["coverages"]
                    if front_cov < float(min_front_coverage_m):
                        continue
                    if max(left_cov, right_cov) < float(min_side_coverage_m):
                        continue
                    score = (
                        quality["inlier_count"] + 5.0 * sum(quality["coverages"])
                        - 100.0 * quality["rms"]
                    )
                    hypotheses.append((score, np.asarray(front_left), yaw, width, length))

    diagnostics_base = {
        "point_count": len(points),
        "line_candidates": len(candidates),
        "side_pair_count": side_pair_count,
        "orthogonal_pair_count": orthogonal_pair_count,
        "require_both_sides": bool(require_both_sides),
        "expected_yaw_deg": (
            None if expected_yaw is None else math.degrees(float(expected_yaw))
        ),
        "side_width_m": width,
        "side_width_tolerance_m": width_tolerance,
        "dimension_fit_tolerance_m": dimension_tolerance,
        "best_coverage_candidate": best_coverage_candidate,
        "closest_side_distance_error_m": (
            None if not math.isfinite(closest_side_distance)
            else float(closest_side_distance)
        ),
        "closest_side_distance_m": closest_side_distance_value,
        "closest_front_length_m": (
            None if not math.isfinite(closest_front_length)
            else float(closest_front_length)
        ),
        "required_front_coverage_m": float(min_front_coverage_m),
        "required_side_coverage_m": float(min_side_coverage_m),
    }
    if not hypotheses:
        reason = (
            "没有找到满足2.1m间距的左右侧墙和2.1m正面墙"
            if require_both_sides else "缺少足够覆盖的前墙和侧墙"
        )
        raise CarriageModelError(reason, diagnostics_base)

    best = None
    best_refined_coverage_candidate = None
    best_refined_balance = -math.inf
    hypotheses.sort(key=lambda item: item[0], reverse=True)
    for _, front_left, yaw, hypothesis_width, hypothesis_length in hypotheses[:8]:
        refined_origin, refined_yaw, refined_length, refined_width = _refine_hypothesis(
            points, front_left, yaw, hypothesis_length, hypothesis_width, threshold,
            length, width, dimension_tolerance,
        )
        quality = _evaluate(
            points, refined_origin, refined_yaw, refined_length,
            refined_width, threshold,
        )
        front_cov, left_cov, right_cov = quality["coverages"]
        cov_failed = (
            front_cov < float(min_front_coverage_m)
            or (require_both_sides and (
                left_cov < float(min_side_coverage_m)
                or right_cov < float(min_side_coverage_m)
            ))
            or (not require_both_sides and max(left_cov, right_cov) < float(min_side_coverage_m))
        )
        if cov_failed:
            ly_origin, ly_yaw, ly_len, ly_wid = _refine_hypothesis(
                points, front_left, yaw, hypothesis_length, hypothesis_width, threshold,
                length, width, dimension_tolerance, lock_yaw=True,
            )
            ly_quality = _evaluate(
                points, ly_origin, ly_yaw, ly_len, ly_wid, threshold,
            )
            ly_fc, ly_lc, ly_rc = ly_quality["coverages"]
            ly_ok = (
                ly_fc >= float(min_front_coverage_m)
                and (
                    (ly_lc >= float(min_side_coverage_m) and ly_rc >= float(min_side_coverage_m))
                    if require_both_sides
                    else max(ly_lc, ly_rc) >= float(min_side_coverage_m)
                )
            )
            if ly_ok:
                refined_origin, refined_yaw, refined_length, refined_width = (
                    ly_origin, ly_yaw, ly_len, ly_wid,
                )
                quality = ly_quality
                front_cov, left_cov, right_cov = ly_fc, ly_lc, ly_rc
        balance = min(
            front_cov / max(float(min_front_coverage_m), 1e-9),
            left_cov / max(float(min_side_coverage_m), 1e-9),
            right_cov / max(float(min_side_coverage_m), 1e-9),
        ) if require_both_sides else min(
            front_cov / max(float(min_front_coverage_m), 1e-9),
            max(left_cov, right_cov) / max(float(min_side_coverage_m), 1e-9),
        )
        if balance > best_refined_balance:
            best_refined_balance = balance
            best_refined_coverage_candidate = {
                "front_coverage_m": front_cov,
                "left_coverage_m": right_cov,
                "right_coverage_m": left_cov,
                "inlier_count": quality["inlier_count"],
            }
        if front_cov < float(min_front_coverage_m):
            continue
        if require_both_sides:
            if left_cov < float(min_side_coverage_m) or right_cov < float(min_side_coverage_m):
                continue
        elif max(left_cov, right_cov) < float(min_side_coverage_m):
            continue
        score = quality["inlier_count"] + 5.0 * sum(quality["coverages"]) - 100.0 * quality["rms"]
        if best is None or score > best[0]:
            best = (
                score, refined_origin, refined_yaw, quality,
                refined_length, refined_width,
            )
    if best is None:
        raise CarriageModelError(
            "模型精修后墙面覆盖不足",
            {
                **diagnostics_base,
                "pre_refinement_hypotheses": len(hypotheses),
                "best_refined_coverage_candidate": best_refined_coverage_candidate,
            },
        )

    _, front_left, yaw, quality, observed_length, observed_side_distance = best
    if quality["inlier_count"] < min_total:
        raise CarriageModelError(
            "模型内点不足",
            {**diagnostics_base, "inlier_count": quality["inlier_count"], "required": min_total},
        )
    if quality["rms"] > float(max_rms_error_m):
        raise CarriageModelError(
            "模型残差过大",
            {**diagnostics_base, "rms_error_m": quality["rms"], "limit_m": float(max_rms_error_m)},
        )
    front_coverage, left_coverage, right_coverage = quality["coverages"]
    e_left = np.array((-math.sin(yaw), math.cos(yaw)), dtype=float)
    # The template is internally anchored at the opposite front endpoint.
    # Restore the historical public corner contract used by legacy map_points.
    front_reference = front_left - float(observed_side_distance) * e_left
    return CarriageModelEstimate(
        front_left=(float(front_reference[0]), float(front_reference[1])),
        yaw=float(yaw), rms_error_m=float(quality["rms"]),
        inlier_count=int(quality["inlier_count"]),
        front_coverage_m=float(front_coverage),
        left_coverage_m=float(right_coverage),
        right_coverage_m=float(left_coverage), point_count=len(points),
        observed_side_distance_m=float(observed_side_distance),
        observed_length_m=float(observed_length),
    )


def evaluate_carriage_estimate(points, estimate, *, length_m, width_m,
                               threshold_m):
    """Evaluate a previously estimated U without searching for another one."""
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 2:
        raise ValueError("车厢模型输入必须是(N,2)数组")
    width = getattr(estimate, "observed_side_distance_m", None)
    if width is None or not math.isfinite(float(width)):
        width = float(width_m)
    # The public estimate stores the historical front-left endpoint; the
    # internal template evaluator is anchored at the opposite endpoint.
    e_left = np.array((-math.sin(float(estimate.yaw)), math.cos(float(estimate.yaw))))
    model_front_left = np.asarray(estimate.front_left, dtype=float) + float(width) * e_left
    observed_length = getattr(estimate, "observed_length_m", None)
    if observed_length is None or not math.isfinite(float(observed_length)):
        observed_length = float(length_m)
    quality = _evaluate(
        points, model_front_left, float(estimate.yaw), float(observed_length),
        float(width), float(threshold_m),
    )
    # Public coverage order follows the historical physical wall names:
    # front, left (upper_line), right (lower_line).  The internal evaluator
    # stores the two side assignments in the opposite endpoint order.
    quality["coverages"] = (
        quality["coverages"][0], quality["coverages"][2], quality["coverages"][1],
    )
    quality["supports"] = (
        quality["supports"][0], quality["supports"][2], quality["supports"][1],
    )
    return quality


__all__ = [
    "CarriageModelError", "CarriageModelEstimate", "fit_carriage_model",
    "LeftWallEstimate", "fit_left_wall_yaw",
    "refine_carriage_estimate", "evaluate_carriage_estimate",
    "quaternion_to_roll_pitch",
    "scan_points_to_map", "voxel_downsample",
]
