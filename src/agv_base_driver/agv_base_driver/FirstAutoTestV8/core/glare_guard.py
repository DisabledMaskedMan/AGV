"""Physics-verified glare dropout tolerance and dominant-plane side wall extraction.

Design:
- Zero intrusion on normal/clean scans: all helpers are only invoked when the
  primary strict path fails or detects elevated stepped-wall RMS.
- Ray-penetration verification distinguishes true specular reflection (r == 0)
  or geometric step occlusion from open space / false walls (r > r_model + 0.15 m).
"""
from __future__ import annotations

import math
import numpy as np


def make_glare_tier2_model(model):
    """Build a Tier-2 model config: lower coverage floor, stricter RMS/consistency."""
    m = dict(model)
    m["min_front_coverage_m"] = min(float(model.get("min_front_coverage_m", 1.6)), 0.75)
    m["min_side_coverage_m"] = min(float(model.get("min_side_coverage_m", 2.5)), 1.85)
    m["frame_min_front_coverage_m"] = min(
        float(model.get("frame_min_front_coverage_m", m["min_front_coverage_m"])), 0.75,
    )
    m["frame_min_side_coverage_m"] = min(
        float(model.get("frame_min_side_coverage_m", m["min_side_coverage_m"])), 1.85,
    )
    m["max_rms_error_m"] = min(float(model.get("max_rms_error_m", 0.05)), 0.018)
    m["dimension_fit_tolerance_m"] = min(
        float(model.get("dimension_fit_tolerance_m", 0.10)), 0.08,
    )
    # Keep original orthogonal_tolerance_deg during RANSAC pairing so stepped/glared
    # raw lines are not prematurely discarded before TLS/least-squares refinement.
    m["max_frame_corner_spread_m"] = min(
        float(model.get("max_frame_corner_spread_m", 0.20)), 0.05,
    )
    m["max_frame_yaw_span_deg"] = min(
        float(model.get("max_frame_yaw_span_deg", 4.0)), 1.0,
    )
    m["_glare_tier2"] = True
    return m


def _ray_segment_t(origin, ray_dirs, p0, p1):
    """Vectorized ray-segment intersection.

    Returns (r, u) where r > 0 is distance along unit ray_dirs and u in [0, 1]
    is parameter along segment p0 -> p1. Non-hits have r = +inf.
    """
    seg = p1 - p0
    # Cross product in 2D: a x b = a_x b_y - a_y b_x
    denom = ray_dirs[:, 0] * seg[1] - ray_dirs[:, 1] * seg[0]
    diff = p0 - origin
    valid = np.abs(denom) > 1e-9
    r = np.full(len(ray_dirs), np.inf, dtype=float)
    u = np.full(len(ray_dirs), -1.0, dtype=float)
    if not np.any(valid):
        return r, u
    num_r = diff[0] * seg[1] - diff[1] * seg[0]
    num_u = diff[0] * ray_dirs[valid, 1] - diff[1] * ray_dirs[valid, 0]
    r_val = num_r / denom[valid]
    u_val = num_u / denom[valid]
    hit = (r_val > 0.2) & (u_val >= 0.04) & (u_val <= 0.96)
    idx = np.flatnonzero(valid)[hit]
    r[idx] = r_val[hit]
    u[idx] = u_val[hit]
    return r, u


def verify_glare_dropout(
    raw_scans,
    poses,
    extrinsics,
    estimate,
    model,
    *,
    fused_quality,
    max_penetration_ratio=0.05,
    min_front_density_pts_m=55.0,
    max_rms_m=0.018,
    max_width_error_m=0.08,
):
    """Verify that missing wall coverage is physically consistent with glare/shadow.

    Checks:
    1. Zero-penetration: rays aimed at the fitted front/left/right wall segments
       must NOT pass through the wall to hit background objects (> r_model + 0.15 m).
       Specular reflection returns r == 0 (no echo), giving 0% penetration.
    2. High point density & tight RMS on visible wall segments.
    3. Observed width stays within +/- 8 cm of nominal carriage width.
    """
    if not raw_scans or len(raw_scans) != len(poses) or len(raw_scans) != len(extrinsics):
        return False, {"reason": "missing_raw_scans_for_ray_verification"}

    nominal_w = float(model["width_m"])
    obs_w = float(getattr(estimate, "observed_side_distance_m", None) or nominal_w)
    obs_l = float(getattr(estimate, "observed_length_m", None) or float(model["length_m"]))
    rms = float(fused_quality["rms"])
    front_cov = float(fused_quality["coverages"][0])
    front_pts = int(fused_quality["supports"][0])
    front_density = front_pts / max(front_cov, 0.1)

    if abs(obs_w - nominal_w) > max_width_error_m:
        return False, {
            "reason": "width_error_exceeded",
            "observed_width_m": obs_w,
            "nominal_width_m": nominal_w,
            "limit_m": max_width_error_m,
        }
    if rms > max_rms_m:
        return False, {"reason": "rms_exceeded", "rms_error_m": rms, "limit_m": max_rms_m}
    if front_density < min_front_density_pts_m:
        return False, {
            "reason": "front_density_too_low",
            "front_density_pts_m": round(front_density, 1),
            "required": min_front_density_pts_m,
        }

    # Build the 3 carriage wall segments in map frame
    yaw = float(estimate.yaw)
    axis = np.array((math.cos(yaw), math.sin(yaw)), dtype=float)
    right_dir = np.array((-axis[1], axis[0]), dtype=float)
    fl = np.asarray(estimate.front_left, dtype=float)
    fr = fl + obs_w * right_dir
    rl = fl + obs_l * axis
    rr = fr + obs_l * axis
    segments = ((fl, fr), (fl, rl), (fr, rr))
    # Outward normals pointing AWAY from carriage interior:
    # front wall interior is +axis -> outward is -axis
    # left wall (at fl) interior is +right_dir -> outward is -right_dir
    # right wall (at fr) interior is -right_dir -> outward is +right_dir
    out_normals = (-axis, -right_dir, right_dir)
    wall_names = ("front", "left", "right")

    totals = {name: {"rays": 0, "hit": 0, "zero": 0, "penetrated": 0, "occluded": 0} for name in wall_names}

    for scan_pkt, pose, ext in zip(raw_scans, poses, extrinsics):
        ranges = np.asarray(scan_pkt["scan"], dtype=float) * 0.001
        if ranges.ndim != 1 or len(ranges) == 0:
            continue
        a0 = float(scan_pkt["angle_start"])
        inc = float(scan_pkt["increment"])
        pyaw = float(pose["yaw"])
        cp, sp = math.cos(pyaw), math.sin(pyaw)
        ex, ey, ea = float(ext["x"]), float(ext["y"]), float(ext["yaw"])
        origin = np.array((float(pose["x"]) + ex * cp - ey * sp,
                           float(pose["y"]) + ex * sp + ey * cp), dtype=float)
        angles = a0 + np.arange(len(ranges)) * inc + pyaw + ea
        ray_dirs = np.column_stack((np.cos(angles), np.sin(angles)))

        r_front, _ = _ray_segment_t(origin, ray_dirs, *segments[0])
        r_left, _ = _ray_segment_t(origin, ray_dirs, *segments[1])
        r_right, _ = _ray_segment_t(origin, ray_dirs, *segments[2])
        r_all = np.column_stack((r_front, r_left, r_right))
        nearest_idx = np.argmin(r_all, axis=1)
        nearest_r = r_all[np.arange(len(ranges)), nearest_idx]
        hits_model = np.isfinite(nearest_r)

        for wi, name in enumerate(wall_names):
            m = hits_model & (nearest_idx == wi)
            if not np.any(m):
                continue
            rm = ranges[m]
            rt = nearest_r[m]
            is_zero = (~np.isfinite(rm)) | (rm <= 0.01)
            # Measure true perpendicular signed distance outside the wall (grazing-angle safe!)
            p_meas = origin + rm[:, None] * ray_dirs[m]
            d_out = (p_meas - segments[wi][0]) @ out_normals[wi]
            pen_margin = 0.15 if wi == 0 else 0.25
            is_pen = (~is_zero) & (d_out > pen_margin)
            is_occ = (~is_zero) & (d_out < -pen_margin)
            is_hit = (~is_zero) & (~is_pen) & (~is_occ)
            totals[name]["rays"] += int(m.sum())
            totals[name]["hit"] += int(is_hit.sum())
            totals[name]["zero"] += int(is_zero.sum())
            totals[name]["penetrated"] += int(is_pen.sum())
            totals[name]["occluded"] += int(is_occ.sum())

    ratios = {}
    for name in wall_names:
        n_rays = totals[name]["rays"]
        pen_ratio = totals[name]["penetrated"] / max(1, n_rays)
        zero_ratio = totals[name]["zero"] / max(1, n_rays)
        ratios[name] = {
            **totals[name],
            "penetration_ratio": round(pen_ratio, 4),
            "zero_ratio": round(zero_ratio, 4),
        }
        if n_rays < 10:
            return False, {"reason": f"{name}_too_few_rays", "walls": ratios}
        if pen_ratio > max_penetration_ratio:
            return False, {
                "reason": f"{name}_wall_penetrated",
                "penetration_ratio": round(pen_ratio, 4),
                "limit": max_penetration_ratio,
                "walls": ratios,
            }

    return True, {
        "reason": "ray_verified_glare_dropout",
        "observed_width_m": round(obs_w, 4),
        "rms_error_m": round(rms, 5),
        "front_density_pts_m": round(front_density, 1),
        "walls": ratios,
    }


def select_dominant_plane_points(
    candidates,
    *,
    expected_axis,
    threshold_m,
    min_inliers,
    refine_line_fn,
    flat_rms_skip_m=0.0085,
):
    """If a side wall has a 5-7 cm step (elevated RMS), isolate its dominant flat tier.

    For already-flat walls (RMS <= 8.5 mm and >= 85% inliers), returns ``candidates``
    unchanged so clean scans keep bit-for-bit identical behavior.
    """
    pts = np.asarray(candidates, dtype=float)
    if len(pts) < max(4, int(min_inliers)):
        return pts
    normal, offset, direction = refine_line_fn(pts)
    res = np.abs(pts @ normal + offset)
    inliers = res <= float(threshold_m)
    rms = float(np.sqrt(np.mean(res[inliers] ** 2))) if np.any(inliers) else math.inf
    if rms <= flat_rms_skip_m and int(inliers.sum()) >= int(0.85 * len(pts)):
        return pts

    # Project onto expected wall normal to find 1D dominant offset cluster
    axis = np.asarray(expected_axis, dtype=float)
    axis = axis / max(float(np.linalg.norm(axis)), 1e-12)
    perp = np.array((-axis[1], axis[0]), dtype=float)
    u = pts @ axis
    v = pts @ perp
    v_min, v_max = float(v.min()), float(v.max())
    if v_max - v_min <= float(threshold_m) * 1.5:
        return pts

    band = max(0.018, float(threshold_m) * 0.85)
    grid = np.linspace(v_min, v_max, max(9, int(math.ceil((v_max - v_min) / 0.008)) + 1))
    best_mask = None
    best_score = -1.0
    for center in grid:
        m = np.abs(v - center) <= band
        if int(m.sum()) < max(4, int(min_inliers)):
            continue
        sub = pts[m]
        n_c, d_c, dir_c = refine_line_fn(sub)
        ang_err = math.acos(float(np.clip(abs(float(np.dot(dir_c, axis))), 0.0, 1.0)))
        if ang_err > math.radians(4.0):
            continue
        r_c = np.abs(pts @ n_c + d_c)
        m2 = r_c <= float(threshold_m)
        if int(m2.sum()) < max(4, int(min_inliers)):
            continue
        u_sub = pts[m2] @ dir_c
        lo, hi = np.percentile(u_sub, (5, 95))
        cov = float(hi - lo)
        rms_c = float(np.sqrt(np.mean(r_c[m2] ** 2)))
        score = cov * 100.0 + int(m2.sum()) * 0.25 - rms_c * 2000.0
        if score > best_score:
            best_score = score
            best_mask = m2

    if best_mask is not None and int(best_mask.sum()) >= max(4, int(min_inliers)):
        return pts[best_mask]
    return pts
