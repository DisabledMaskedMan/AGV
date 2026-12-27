"""Independent front/left TLS intersection, seeded by the accepted U model.

No reference scans, controller access, registration, or hidden backend fallback.
The selected scan backend supplies carriage_model._refine_line (native TLS in
C++ mode). Keep the three-wall recognizer and its existing quality gates.
"""
import math
import time
import numpy as np
from . import carriage_model as geometry


def fit_front_left_intersection(points, estimate, model):
    started = time.perf_counter()
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 2 or not np.isfinite(points).all():
        raise geometry.CarriageModelError('two-wall points must be finite (N,2)')
    corner = np.asarray(estimate.front_left, dtype=float)
    axis = np.array((math.cos(estimate.yaw), math.sin(estimate.yaw)))
    lateral = np.array((-axis[1], axis[0]))
    length = estimate.observed_length_m or float(model['length_m'])
    width = estimate.observed_side_distance_m or float(model['width_m'])
    threshold = float(model.get('ransac_threshold_m', .04))
    margin = max(.05, 2 * threshold)
    minimum = max(2, int(model.get('min_line_inliers', 8)))
    along, across = (points-corner) @ axis, (points-corner) @ lateral
    masks = (
        (abs(along) <= 3*threshold) & (across >= margin) & (across <= width-margin),
        (abs(across) <= 3*threshold) & (along >= margin) & (along <= length-margin),
    )
    fits = []
    for name, mask, expected, coverage_key in zip(
            ('front', 'side'), masks, (axis, lateral),
            ('min_front_coverage_m', 'min_side_coverage_m')):
        candidates = points[mask]
        support = candidates
        for _ in range(4):
            if len(support) < minimum:
                raise geometry.CarriageModelError('two-wall '+name+' has insufficient points')
            normal, offset, direction = geometry._refine_line(support)
            support = candidates[abs(candidates @ normal + offset) <= threshold]
        if len(support) < minimum:
            raise geometry.CarriageModelError('two-wall '+name+' has insufficient inliers')
        normal, offset, direction = geometry._refine_line(support)
        if normal @ expected < 0:
            normal, offset = -normal, -offset
        low, high = np.percentile(support @ direction, (5, 95))
        coverage = float(high-low)
        rms = float(np.sqrt(np.mean((support @ normal+offset)**2)))
        error = math.acos(float(np.clip(normal @ expected, -1, 1)))
        if (coverage < float(model.get(coverage_key, .8 if name == 'front' else 1.))
                or rms > float(model.get('max_rms_error_m', .05))
                or error > math.radians(float(model.get('parallel_tolerance_deg', 12.)))):
            raise geometry.CarriageModelError('two-wall '+name+' quality rejected',
                dict(coverage_m=coverage, rms_error_m=rms, direction_error_deg=math.degrees(error)))
        fits.append(dict(normal=normal, offset=float(offset), coverage_m=coverage,
                         rms_error_m=rms, inlier_count=len(support), support=support))
    normals = np.vstack([f['normal'] for f in fits])
    dot = float(normals[0] @ normals[1])
    tolerance = float(model.get('orthogonal_tolerance_deg', 8.))
    if abs(dot) > math.sin(math.radians(tolerance)) or abs(np.linalg.det(normals)) < .5:
        raise geometry.CarriageModelError('two-wall intersection angle rejected')
    side_n = fits[1]['normal']
    side_axis = np.array((side_n[1], -side_n[0]))
    if side_axis @ axis < 0:
        side_axis = -side_axis
    yaw = math.atan2(side_axis[1], side_axis[0])
    # In glare Tier-2 mode only: reject specular weak-echo range tail (+3~5 cm deeper)
    # by anchoring the front wall strictly orthogonal to side_axis at the clean near-wall surface.
    if bool(model.get('_glare_tier2')):
        front_pts = fits[0]['support']
        proj = front_pts @ side_axis  # larger proj = closer to scanner (clean wall); smaller = deeper glare tail
        p70 = float(np.percentile(proj, 70.0))
        clean_mask = (proj >= p70 - 0.012) & (proj <= p70 + 0.015)
        clean_proj = float(np.median(proj[clean_mask])) if np.any(clean_mask) else p70
        fits[0]['normal'] = side_axis.copy()
        fits[0]['offset'] = -clean_proj
        normals = np.vstack([f['normal'] for f in fits])
        dot = float(normals[0] @ normals[1])
    result = np.linalg.solve(normals, -np.array([f['offset'] for f in fits]))
    if not np.isfinite(result).all() or np.linalg.norm(result-corner) > .15:
        raise geometry.CarriageModelError('two-wall intersection too far from recognized corner')
    reference = {name: [*map(float, fit['normal']), fit['offset']]
                 for name, fit in zip(('front', 'side'), fits)}
    reference.update(front_source='independent_front_tls', side_source='independent_left_tls',
        raw_model_corner=list(map(float, corner)), orthogonal_tolerance_deg=tolerance)
    diagnostics = dict(source='two_wall', raw_model_corner=list(map(float, corner)),
        corner=list(map(float, result)), delta_m=list(map(float, result-corner)),
        wall_angle_deg=math.degrees(math.acos(float(np.clip(abs(dot), 0, 1)))),
        walls=[{k: v for k, v in f.items() if k not in ('normal', 'offset', 'support')} for f in fits],
        elapsed_ms=(time.perf_counter()-started)*1000)
    return tuple(map(float, result)), yaw, reference, diagnostics
