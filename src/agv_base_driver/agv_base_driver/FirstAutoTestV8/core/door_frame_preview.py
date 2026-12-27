"""Estimate the transverse opening for the algorithm 2 display only (metres).

Return the envelope of the two jambs, even when their peaks differ in depth.
Nothing here changes the scan geometry, door safety zone or any route.
"""
import math
from statistics import median
import numpy as np

DEPTH = .25
SIDE = .20
MIN_FRAMES = 3
REPEAT_TOL = .015


def effective_laser_offset(laser, diagnostics):
    """Reproject raw rays with the captured absolute overrides, never today's config."""
    ex, ey, ea = laser["laserOffset"][:3]
    sampling = (diagnostics or {}).get("sampling") or {}
    if sampling.get("six_scan_x"):
        ex = sampling["six_scan_x"]["effective_m"]
    if sampling.get("six_scan_y"):
        ey = sampling["six_scan_y"]["effective_m"]
    if sampling.get("six_scan_yaw"):
        ea = sampling["six_scan_yaw"]["effective_rad"]
    return ex, ey, ea


def local_frames(scan, frames, diagnostics):
    """Project distinct accepted flat scans, retaining the original ray order."""
    diag = diagnostics or {}
    if diag.get("mode", "fixed_model") != "fixed_model":
        return
    valid = [f for f in frames if not f.get("discarded") and f.get("pose") is not None]
    if diag.get("successful_frame_count", len(valid)) != len(valid):
        return  # cannot pair an omitted ROI with the accepted-frame indices
    accepted = set(diag.get("accepted_frame_indices", range(len(valid))))
    seen = set()
    yaw = scan.carriage_angle
    c, s = math.cos(yaw), math.sin(yaw)
    for index, frame in enumerate(valid):
        if index not in accepted:
            continue
        try:
            laser, pose = frame["laser"], frame["pose"]
            ranges = np.asarray(laser["scan"], dtype=float)
            signature = ranges.tobytes()
            if ranges.ndim != 1 or signature in seen:
                continue
            ex, ey, ea = effective_laser_offset(laser, diag)
            cp, sp = math.cos(pose["yaw"]), math.sin(pose["yaw"])
            dx = pose["x"] + ex*cp - ey*sp - scan.front_left[0]
            dy = pose["y"] + ex*sp + ey*cp - scan.front_left[1]
            a = laser["angle_start"] + np.arange(len(ranges))*laser["increment"]
            a += pose["yaw"] + ea - yaw
            r = ranges * .001
            ok = (np.isfinite(r) & (r > 0) & (r >= laser.get("range_min", 0))
                  & (r <= laser.get("range_max", math.inf)))
            r[~ok] = np.nan
            xy = np.column_stack((dx*c+dy*s+r*np.cos(a), -dx*s+dy*c+r*np.sin(a)))
        except (KeyError, ValueError, TypeError, IndexError, OverflowError):
            continue
        seen.add(signature)
        yield xy
        if len(seen) == 5:
            break


def _edge(depth, inset):
    """Reject isolated rays and unconnected objects; return one inward extent."""
    idx = np.flatnonzero((np.abs(depth) <= DEPTH) & (np.abs(inset) <= SIDE))
    if len(idx) < 4:
        return None
    jump = np.hypot(np.diff(depth[idx]), np.diff(inset[idx]))
    breaks = (np.diff(idx) > 2) | (jump > .05)
    candidates = []
    for run in np.split(idx, np.flatnonzero(breaks)+1):
        if len(run) < 4:
            continue
        x, y = depth[run], inset[run]
        if np.min(np.abs(x)) > .17 or np.min(np.abs(y)) > .035:
            continue
        if np.ptp(y) < .015 and np.ptp(x) < .05:
            continue
        # An inward tip needs support by another nearby ray, not a lone spike.
        adjacent = np.abs(np.diff(y)) <= .015
        supported = y[np.r_[adjacent, False] | np.r_[False, adjacent]]
        if not len(supported) or max(supported) < -.01:
            continue
        tip = float(max(supported))
        if tip >= SIDE-.005:  # truncated by the search window
            return None
        candidates.append(max(0., tip))
    return max(candidates, default=None)


def _consensus(samples):
    values = [v for v in samples if v is not None]
    if len(values) < MIN_FRAMES:
        return None
    mid = median(values)
    kept = [v for v in values if abs(v-mid) <= REPEAT_TOL]
    return median(kept) if len(kept) >= MIN_FRAMES else None


def measure(scan, clouds):
    """Clouds are distinct local XY frames. Sides are evaluated independently."""
    w, length = scan.carriage_width, scan.carriage_length
    if not all(math.isfinite(v) and v > 0 for v in (length, w)):
        raise ValueError("缺少车厢尺寸")
    samples = []
    for xy in clouds:
        x, y = xy.T
        samples.append([_edge(x-length, y), _edge(x-length, w-y)])
    left, right = (_consensus([pair[j] for pair in samples]) for j in (0, 1))
    opening = None if left is None or right is None else w-left-right
    return dict(left_m=left, right_m=right, opening_m=opening,
                samples_m=samples, length_m=length, width_m=w)


def attach_measurement(scan, frames, diagnostics, *, save_plot=False, plot_offsets=None, plot_config=None):
    """Reuse one capture for door, centreline, and front-rib measurements."""
    for key in (
        "joint_axis", "door_frame_preview", "door_frame_preview_error", "joint_axis_error",
        "front_rib_reference", "front_rib_reference_error", "rib_preview_plot_path",
    ):
        diagnostics.pop(key, None)
    try:
        if any(not diagnostics.get(k) for k in ("observed_length_m", "observed_side_distance_m")):
            return
        clouds = list(local_frames(scan, frames, diagnostics))
    except Exception as exc:
        diagnostics["door_frame_preview_error"] = diagnostics["joint_axis_error"] = str(exc)
        diagnostics["front_rib_reference_error"] = str(exc)
        return
    try:
        diagnostics["door_frame_preview"] = measure(scan, clouds)
    except Exception as exc:
        diagnostics["door_frame_preview_error"] = str(exc)
    try:
        from .carriage_axis import measure_axis
        diagnostics["joint_axis"] = measure_axis(scan, clouds)
    except Exception as exc:
        diagnostics["joint_axis_error"] = str(exc)
    try:
        from .front_rib_reference import measure_front_rib
        rib_info = measure_front_rib(scan, clouds)
        diagnostics["front_rib_reference"] = rib_info
        if save_plot:
            try:
                import threading
                from datetime import datetime, timedelta, timezone
                from pathlib import Path
                import numpy as _np
                tz_bj = timezone(timedelta(hours=8))
                stamp = datetime.now(tz_bj).strftime("%Y%m%d_%H%M%S")
                out_dir = Path(__file__).resolve().parents[1] / "logs"
                diagnostics["rib_preview_plot_path"] = str(out_dir / f"rib_preview_{stamp}.png")
                _clouds_copy = [_np.array(c, copy=True) for c in clouds]
                _rib_copy = dict(rib_info) if isinstance(rib_info, dict) else rib_info
                from copy import deepcopy
                _offsets_copy = deepcopy(plot_offsets)
                _config_copy = deepcopy(plot_config)
                _diag_copy = {key: deepcopy(diagnostics.get(key)) for key in
                              ("joint_axis", "door_frame_preview", "front_rib_reference")}

                def _render_rib_plot_async():
                    try:
                        from ..diagnostics.rib_preview_plot import save_rib_preview_plot
                        save_rib_preview_plot(
                            scan, _clouds_copy, _rib_copy,
                            offsets=_offsets_copy, output_dir=out_dir, tag=stamp,
                            planning_config=_config_copy, diagnostics=_diag_copy,
                        )
                    except Exception as plot_exc:
                        diagnostics["rib_preview_plot_error"] = str(plot_exc)

                threading.Thread(
                    target=_render_rib_plot_async,
                    name="rib_preview_plot",
                    daemon=True,
                ).start()
            except Exception as plot_exc:
                diagnostics["rib_preview_plot_error"] = str(plot_exc)
    except Exception as exc:
        diagnostics["front_rib_reference_error"] = str(exc)


def plan_diagnostics(plan):
    """Use only the snapshot that supplied this batch's actual carriage geometry."""
    mode = plan.get("mode", "saved_map_registration")
    if mode in ("mapping_scan", "saved_map_scan"):
        return (plan.get(mode) or {}).get("scan_diagnostics")
    if mode == "saved_map_registration":
        return (plan.get("source") or {}).get("diagnostics")
    return None
