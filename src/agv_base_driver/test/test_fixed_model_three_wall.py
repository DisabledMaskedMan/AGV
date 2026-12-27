import math

import numpy as np
import pytest

from agv_base_driver.FirstAutoTestV8.core.carriage_model import (
    CarriageModelError,
    CarriageModelEstimate,
    evaluate_carriage_estimate,
    fit_carriage_model,
)
from agv_base_driver.FirstAutoTestV8.main import (
    _aggregate_frame_estimates,
    _fit_fused_frame_estimate,
)


LENGTH = 4.2
WIDTH = 2.1


def _u_points(distance, *, yaw=math.pi, noise=0.006, count=180, seed=3,
              physical_width=WIDTH,
              physical_length=LENGTH,
              include_front=True, include_left=True, include_right=True):
    rng = np.random.default_rng(seed)
    e_long = np.array((math.cos(yaw), math.sin(yaw)))
    e_left = np.array((-e_long[1], e_long[0]))
    front_center = -distance * e_long
    front_right = front_center - 0.5 * physical_width * e_left
    front_left = front_right + physical_width * e_left
    rear_right = front_right + physical_length * e_long
    rear_left = front_left + physical_length * e_long
    pieces = []
    if include_front:
        t = np.linspace(0.0, 1.0, count)
        pieces.append(front_right + t[:, None] * (front_left - front_right))
    if include_left:
        t = np.linspace(0.0, 1.0, count)
        pieces.append(front_left + t[:, None] * (rear_left - front_left))
    if include_right:
        t = np.linspace(0.0, 1.0, count)
        pieces.append(front_right + t[:, None] * (rear_right - front_right))
    points = np.vstack(pieces)
    return points + rng.normal(0.0, noise, points.shape)


def _fit(points, *, yaw=math.pi, min_front=1.6, min_side=2.5,
         width_tolerance=0.25, dimension_tolerance=0.10):
    return fit_carriage_model(
        points,
        length_m=LENGTH,
        width_m=WIDTH,
        sensor_origin=(0.0, 0.0),
        ransac_threshold_m=0.025,
        ransac_iterations=1400,
        min_line_inliers=20,
        min_front_coverage_m=min_front,
        min_side_coverage_m=min_side,
        orthogonal_tolerance_deg=8.0,
        max_rms_error_m=0.05,
        min_total_inliers=120,
        random_seed=2,
        expected_yaw=yaw,
        expected_yaw_tolerance_deg=20.0,
        require_both_sides=True,
        width_tolerance_m=width_tolerance,
        dimension_tolerance_m=dimension_tolerance,
    )


@pytest.mark.parametrize(("distance", "yaw"), [
    (3.0, math.radians(0.5)),
    (6.0, math.radians(0.5)),
    (10.0, math.radians(179.5)),
    (15.0, math.radians(179.5)),
])
def test_three_wall_fit_keeps_front_and_side_roles(distance, yaw):
    estimate = _fit(_u_points(distance, yaw=yaw), yaw=yaw)

    assert estimate.front_coverage_m >= 1.6
    assert estimate.front_coverage_m < 2.1
    assert estimate.left_coverage_m >= 2.5
    assert estimate.right_coverage_m >= 2.5
    assert abs(estimate.rms_error_m) < 0.02
    assert abs(math.atan2(math.sin(estimate.yaw - yaw), math.cos(estimate.yaw - yaw))) < math.radians(1)
    expected_front_left = -distance * np.array((math.cos(yaw), math.sin(yaw)))
    expected_front_left -= 0.5 * WIDTH * np.array((-math.sin(yaw), math.cos(yaw)))
    assert estimate.front_left == pytest.approx(expected_front_left, abs=0.005)


def test_same_pose_repeat_scans_stay_within_five_millimeters():
    estimates = [
        _fit(_u_points(10.0, yaw=math.pi, seed=seed))
        for seed in (30, 31, 32)
    ]
    corners = np.asarray([estimate.front_left for estimate in estimates])

    assert np.max(np.ptp(corners, axis=0)) < 0.005


def test_three_wall_fit_rejects_missing_side_wall():
    with pytest.raises(CarriageModelError, match="左右侧墙"):
        _fit(_u_points(10.0, include_right=False))


def test_three_wall_fit_rejects_short_front_wall():
    points = _u_points(10.0, include_front=False)
    short_front = np.column_stack((
        np.full(50, 10.0), np.linspace(-0.3, 0.3, 50),
    ))
    points = np.vstack((points, short_front))
    with pytest.raises(CarriageModelError, match="左右侧墙"):
        _fit(points)


def test_three_wall_fit_ignores_long_parallel_decoy_wall():
    points = _u_points(10.0, seed=8)
    decoy = np.column_stack((
        np.linspace(10.0, 5.8, 220), np.full(220, 3.15),
    ))
    clutter = np.random.default_rng(18).uniform(
        low=(1.0, -5.0), high=(14.0, 5.0), size=(80, 2),
    )
    estimate = _fit(np.vstack((points, decoy, clutter)))

    assert estimate.front_left == pytest.approx((10.0, WIDTH / 2.0), abs=0.06)
    assert estimate.left_coverage_m >= 3.0
    assert estimate.right_coverage_m >= 3.0


def test_three_wall_fit_follows_measured_dimensions_within_prior_tolerance():
    actual_width = 2.17
    actual_length = 4.27
    distance = 10.0
    yaw = math.pi
    estimate = _fit(
        _u_points(distance, yaw=yaw, seed=3, physical_width=actual_width,
                  physical_length=actual_length),
        yaw=yaw,
    )

    assert estimate.observed_side_distance_m == pytest.approx(actual_width, abs=0.02)
    assert estimate.observed_length_m == pytest.approx(actual_length, abs=0.02)
    expected_reference = np.array((distance, 0.5 * actual_width))
    assert estimate.front_left == pytest.approx(expected_reference, abs=0.03)


@pytest.mark.parametrize("actual_length", (4.27, 4.29))
def test_three_wall_fit_measures_visible_length_longer_than_nominal(actual_length):
    estimate = _fit(
        _u_points(10.0, physical_length=actual_length, seed=12), yaw=math.pi,
    )

    assert estimate.observed_length_m == pytest.approx(actual_length, abs=0.03)


def test_three_wall_fit_keeps_nominal_length_when_visible_wall_is_short_by_ten_centimeters():
    estimate = _fit(
        _u_points(10.0, physical_length=4.1, seed=12), yaw=math.pi,
    )

    assert estimate.observed_length_m == pytest.approx(LENGTH, abs=0.04)


def test_evaluate_estimate_uses_front_left_without_width_shift():
    yaw = 0.0
    front_left = np.array((3.0, 1.05))
    e_long = np.array((1.0, 0.0))
    e_left = np.array((0.0, 1.0))
    model_front_left = front_left + WIDTH * e_left
    rear_left = model_front_left + LENGTH * e_long
    rear_right = front_left + LENGTH * e_long
    points = np.vstack((
        np.linspace(front_left, model_front_left, 80),
        np.linspace(model_front_left, rear_left, 160),
        np.linspace(front_left, rear_right, 160),
    ))
    estimate = CarriageModelEstimate(
        front_left=tuple(front_left), yaw=yaw, rms_error_m=0.0,
        inlier_count=len(points), front_coverage_m=WIDTH,
        left_coverage_m=LENGTH, right_coverage_m=LENGTH,
        point_count=len(points), observed_side_distance_m=WIDTH,
    )
    quality = evaluate_carriage_estimate(
        points, estimate, length_m=LENGTH, width_m=WIDTH, threshold_m=0.01,
    )
    # Shared corner samples are assigned to one adjacent segment, so the
    # percentile coverage is slightly shorter than the nominal segment.
    assert quality["coverages"][0] >= 1.8
    assert quality["coverages"][1] >= 3.7
    assert quality["coverages"][2] >= 3.7


def test_three_wall_fit_handles_gapped_front_wall():
    points = _u_points(10.0, seed=11, count=320)
    front = points[:320]
    keep = np.ones(len(front), dtype=bool)
    keep[70:115] = False
    keep[190:235] = False
    points = np.vstack((front[keep], points[320:]))
    estimate = _fit(points)
    assert estimate.front_coverage_m >= 1.6
    assert estimate.left_coverage_m >= 2.5
    assert estimate.right_coverage_m >= 2.5


def test_frame_aggregate_uses_consistent_cluster_and_ignores_one_outlier():
    good = _fit(_u_points(10.0, seed=4))
    outlier = type(good)(
        front_left=(good.front_left[0] + 0.8, good.front_left[1] - 0.6),
        yaw=good.yaw + math.radians(30),
        rms_error_m=0.04,
        inlier_count=130,
        front_coverage_m=1.8,
        left_coverage_m=3.0,
        right_coverage_m=3.0,
        point_count=540,
    )
    estimate, consistent = _aggregate_frame_estimates(
        [good, good, good, good, outlier],
        {
            "min_consistent_frames": 3,
            "max_frame_yaw_span_deg": 4.0,
            "max_frame_corner_spread_m": 0.2,
        },
    )

    assert len(consistent) == 4
    assert estimate.front_left == pytest.approx(good.front_left, abs=1e-8)
    assert estimate.yaw == pytest.approx(good.yaw, abs=1e-8)


def test_fused_fit_checks_each_frame_without_direction_prior():
    rng = np.random.default_rng(22)
    frames = [
        _u_points(10.0, yaw=math.radians(179.5), seed=seed, count=100)
        for seed in (22, 23, 24)
    ]
    frames.append(rng.uniform(low=(2.0, -4.0), high=(14.0, 4.0), size=(120, 2)))
    model = {
        "length_m": LENGTH,
        "width_m": WIDTH,
        "voxel_size_m": 0.025,
        "ransac_threshold_m": 0.025,
        "ransac_iterations": 1200,
        "min_line_inliers": 20,
        "min_front_coverage_m": 1.6,
        "min_side_coverage_m": 2.5,
        "orthogonal_tolerance_deg": 8.0,
        "parallel_tolerance_deg": 12.0,
        "max_rms_error_m": 0.05,
        "require_both_sides": True,
        "side_width_tolerance_m": 0.25,
        "max_line_candidates": 64,
        "random_seed": 2,
        "min_consistent_frames": 3,
    }

    estimate, accepted, _fused, quality, frame_estimates = _fit_fused_frame_estimate(
        frames, [(0.0, 0.0)] * len(frames), [None] * len(frames),
        model, frame_min_total=24,
    )

    assert estimate is not None
    assert accepted == [0, 1, 2]
    assert [item["accepted"] for item in quality] == [True, True, True, False]
    assert len(frame_estimates) == len(accepted)
    assert abs(estimate.front_left[0] - 10.0) < 0.06
    assert abs(estimate.front_left[1] - 0.963) < 0.06
    frame_median, consistent = _aggregate_frame_estimates(frame_estimates, model)
    assert len(consistent) == 3
    assert frame_median.front_left == pytest.approx(estimate.front_left, abs=0.01)
