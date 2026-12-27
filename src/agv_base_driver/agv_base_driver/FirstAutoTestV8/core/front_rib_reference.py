"""Front-wall stiffener rib detection and side-wall rib diagnostics (scan-local metres).

Design:
- Front wall: per-ray multi-frame median (zero spatial blur) + lower-mode Huber
  original-wall fit + double-ray confirmed peaks + FrameP80_Top3 protrusion height.
  Returns the net longitudinal shift ``delta_x_m`` from the mixed V0 front wall line
  to the front stiffener rib surface, with 0/100 flat-wall false-positive protection.
- Left/Right side walls: unified shadow-jump + continuous peak-valley extraction
  for terminal/plot diagnostic reference only (lateral centerline stays Way 2).
"""
from __future__ import annotations

import math
import warnings
import numpy as np
from scipy.signal import find_peaks


def _robust_line(u, z, delta=3.0):
    u = np.asarray(u, dtype=float)
    z = np.asarray(z, dtype=float)
    if len(u) < 2:
        return np.array([0.0, float(np.median(z)) if len(z) else 0.0], dtype=float)
    um = float(np.mean(u))
    A = np.column_stack((u - um, np.ones(len(u))))
    x = np.linalg.lstsq(A, z, rcond=None)[0]
    for _ in range(12):
        r = np.abs(A @ x - z)
        w = np.sqrt(delta / np.maximum(delta, r))
        x = np.linalg.lstsq(A * w[:, None], z * w, rcond=None)[0]
    return np.array([float(x[0]), float(x[1] - x[0] * um)], dtype=float)


def _measure_front(clouds_mm, width_mm):
    """Detect front-wall original surface vs stiffener rib surface in centred mm."""
    half = width_mm / 2.0
    n_frames = len(clouds_mm)
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)
        med = np.nanmedian(clouds_mm, axis=0)
    fm = (
        np.isfinite(med[:, 0])
        & np.isfinite(med[:, 1])
        & (np.abs(med[:, 1]) < half - 40.0)
        & (np.abs(med[:, 0]) < 100.0)
    )
    if n_frames > 1:
        with warnings.catch_warnings():
            warnings.simplefilter('ignore', RuntimeWarning)
            fm &= np.nanstd(clouds_mm[:, :, 0], axis=0) < 15.0

    idx = np.flatnonzero(fm)
    if len(idx) < 30:
        return dict(ok=False, reason="前墙有效射线不足", n_ribs=0, rib_height_mm=0.0, delta_x_mm=0.0)

    idx = idx[np.argsort(med[idx, 1])]
    fy = med[idx, 1]
    fx = med[idx, 0]

    # Mixed V0 front-wall line on the exact same front band (for net shift without double counting).
    v0_front_line = _robust_line(fy, fx, delta=6.0)

    # Iterative lower-mode Huber fit to isolate the recessed original front wall.
    wall_line = _robust_line(fy, fx, delta=4.0)
    for _ in range(10):
        r = fx - np.polyval(wall_line, fy)
        b0 = float(np.percentile(r, 30))
        wi = (r >= b0 - 8.0) & (r <= b0 + 4.5)
        if wi.sum() < 20:
            break
        wall_line = _robust_line(fy[wi], fx[wi], delta=2.5)

    fh = fx - np.polyval(wall_line, fy)
    b0 = float(np.percentile(fh, 30))
    wi = (fh >= b0 - 7.0) & (fh <= b0 + 4.5)
    if wi.sum() >= 20:
        wall_line = _robust_line(fy[wi], fx[wi], delta=2.5)
        fh = fx - np.polyval(wall_line, fy)
    wall_sigma = max(1.5, 1.4826 * float(np.median(np.abs(fh[wi]))) if wi.any() else 2.0)

    diffs = np.diff(fy)
    dy_med = float(np.median(diffs[diffs > 0])) if np.any(diffs > 0) else 10.0
    dist_rays = max(5, int(round(70.0 / max(2.0, dy_med))))
    pks, _ = find_peaks(
        fh,
        distance=dist_rays,
        prominence=max(4.5, 2.0 * wall_sigma),
        height=max(5.5, 2.5 * wall_sigma),
    )

    min_sup = max(1, int(math.ceil(n_frames * 0.6)))
    confirmed = []
    fp80_hs = []
    loc_hs = []
    peaks_detail = []

    for k in pks:
        yk = float(fy[k])
        nb = (np.abs(fy - yk) >= 35.0) & (np.abs(fy - yk) <= 115.0)
        vmin = float(np.percentile(fh[nb], 15)) if nb.sum() >= 4 else 0.0

        f_conf_v = []
        f_max_v = []
        for f in range(n_frames):
            cf = clouds_mm[f, idx]
            near = np.isfinite(cf[:, 0]) & (np.abs(cf[:, 1] - yk) <= 16.0)
            if near.any():
                vals = np.sort(cf[near, 0] - np.polyval(wall_line, cf[near, 1]))
                f_max_v.append(float(vals[-1]))
                f_conf_v.append(float(np.mean(vals[-2:])) if len(vals) >= 2 else float(vals[-1]))

        support = sum((v - vmin) >= 5.0 for v in f_conf_v)
        if support >= min_sup and f_max_v:
            confirmed.append(int(k))
            fp80_h = float(np.percentile(f_max_v, 80)) - vmin
            fp80_hs.append(fp80_h)
            if 0 < k < len(fh) - 1:
                v0, v1, v2 = fh[k - 1], fh[k], fh[k + 1]
                denom = v0 - 2.0 * v1 + v2
                ph = min(v1 + 3.0, v1 - 0.125 * (v2 - v0) ** 2 / denom) if denom < -1e-6 else v1
            else:
                ph = float(fh[k])
            loc_hs.append(float(ph - vmin))
            peaks_detail.append(dict(
                y_mm=yk,
                x_mm=float(fx[k]),
                h_wall_mm=float(fh[k]),
                h_fp80_mm=fp80_h,
                support=int(support),
            ))

    ok = len(confirmed) >= 4
    if ok:
        rib_height_mm = float(np.median(sorted(fp80_hs)[-3:]))
        rib_height_loc_mm = float(np.median(sorted(loc_hs)[-3:]))
        rib_line = np.array([wall_line[0], wall_line[1] + rib_height_mm], dtype=float)
        # Net shift relative to mixed V0 front-wall line (at centre Y=0) avoids double-counting
        # rib contribution already absorbed by V0 TLS and ignores front-wall corner tilt.
        v0_pull_mm = float(np.polyval(v0_front_line, 0.0) - np.polyval(wall_line, 0.0))
        delta_x_mm = max(0.0, float(np.polyval(rib_line, 0.0) - np.polyval(v0_front_line, 0.0)))
        reason = "前壁加强筋检出通过"
    else:
        rib_height_mm = 0.0
        rib_height_loc_mm = 0.0
        rib_line = wall_line.copy()
        v0_pull_mm = 0.0
        delta_x_mm = 0.0
        reason = f"前壁确认加强筋不足({len(confirmed)}<4)，沿用原前墙基准"

    return dict(
        ok=ok,
        reason=reason,
        n_ribs=len(confirmed),
        rib_height_mm=rib_height_mm,
        rib_height_loc_mm=rib_height_loc_mm,
        v0_pull_mm=v0_pull_mm,
        delta_x_mm=delta_x_mm,
        delta_x_m=delta_x_mm / 1000.0,
        wall_sigma_mm=wall_sigma,
        wall_line=wall_line.tolist(),
        v0_front_line=v0_front_line.tolist(),
        rib_line=rib_line.tolist(),
        peaks=peaks_detail,
    )


def _measure_side(clouds_mm, width_mm, length_mm, side="L"):
    """Unified shadow-jump + continuous peak-valley side-wall rib diagnostics."""
    half = width_mm / 2.0
    n_frames = len(clouds_mm)
    rib_u, rib_z, wall_u, wall_z, cycle_h = [], [], [], [], []

    for f in range(n_frames):
        cf = clouds_mm[f]
        za = (cf[:, 1] + half) if side == "L" else (half - cf[:, 1])
        m = (
            np.isfinite(cf[:, 0])
            & np.isfinite(za)
            & (cf[:, 0] > 180.0)
            & (cf[:, 0] < length_mm - 420.0)
            & (np.abs(za) < 60.0)
        )
        u, z = cf[m, 0], za[m]
        if len(u) < 6:
            continue
        order = np.argsort(u)
        u, z = u[order], z[order]

        pk_i, _ = find_peaks(z, prominence=3.0)
        vl_i, _ = find_peaks(-z, prominence=3.0)
        du_prev = np.r_[0.0, np.diff(u)]
        dz_prev = np.r_[0.0, np.diff(z)]
        sh_pk = np.flatnonzero((du_prev > 45.0) & (dz_prev >= 2.5))
        all_pk = sorted(set(pk_i.tolist()) | set(sh_pk.tolist()))
        all_vl = sorted(set(vl_i.tolist()) | set((sh_pk - 1).tolist()))

        for p in all_pk:
            near_v = [v for v in all_vl if abs(u[v] - u[p]) <= 180.0]
            if near_v:
                dh = float(z[p] - min(z[v] for v in near_v))
                if 3.0 <= dh <= 35.0:
                    rib_u.append(float(u[p]))
                    rib_z.append(float(z[p]))
                    cycle_h.append(dh)
        for v in all_vl:
            near_p = [p for p in all_pk if abs(u[p] - u[v]) <= 180.0]
            if near_p:
                dh = float(max(z[p] for p in near_p) - z[v])
                if 3.0 <= dh <= 35.0:
                    wall_u.append(float(u[v]))
                    wall_z.append(float(z[v]))

    ok = len(cycle_h) >= max(4, 2 * n_frames) and float(np.percentile(cycle_h, 85)) >= 5.5
    rl = _robust_line(rib_u, rib_z, delta=3.5) if len(rib_u) >= 4 else np.zeros(2)
    wl = _robust_line(wall_u, wall_z, delta=3.5) if len(wall_u) >= 4 else np.zeros(2)
    z_rib_mid = float(np.polyval(rl, length_mm * 0.5))
    z_wall_mid = float(np.polyval(wl, length_mm * 0.5))
    return dict(
        ok=ok,
        n_per_frame=len(cycle_h) / max(1, n_frames),
        rib_height_p85_mm=float(np.percentile(cycle_h, 85)) if cycle_h else 0.0,
        rib_height_p90_mm=float(np.percentile(cycle_h, 90)) if cycle_h else 0.0,
        rib_line=rl.tolist(),
        wall_line=wl.tolist(),
        z_rib_mid_mm=z_rib_mid,
        z_wall_mid_mm=z_wall_mid,
    )


def measure_front_rib(scan, clouds):
    """Measure front-wall stiffener rib shift and side-wall rib diagnostics.

    ``clouds`` is a list of ``(N, 2)`` arrays in scan-local metres where
    ``x`` runs front->door and ``y`` runs left(0)->right(carriage_width).
    """
    width_m = float(scan.carriage_width)
    length_m = float(scan.carriage_length)
    if not (math.isfinite(width_m) and width_m > 0 and math.isfinite(length_m) and length_m > 0):
        raise ValueError("缺少有效车厢尺寸，无法识别加强筋")
    if not clouds:
        return dict(ok=False, reason="缺少扫描帧", width_m=width_m, length_m=length_m, delta_x_m=0.0)

    # Keep only frames with matching ray length so per-ray indexing stays exact.
    lens = [len(c) for c in clouds if len(c) > 0]
    if not lens:
        return dict(ok=False, reason="空扫描帧", width_m=width_m, length_m=length_m, delta_x_m=0.0)
    target_len = max(set(lens), key=lens.count)
    aligned = []
    half_m = width_m / 2.0
    for c in clouds:
        arr = np.asarray(c, dtype=float)
        if arr.ndim == 2 and arr.shape == (target_len, 2):
            # Convert to centred mm: x=front->door, y_c=left(-)->right(+)
            aligned.append(np.column_stack((arr[:, 0] * 1000.0, (arr[:, 1] - half_m) * 1000.0)))
    if not aligned:
        return dict(ok=False, reason="无有效对齐点云帧", width_m=width_m, length_m=length_m, delta_x_m=0.0)

    clouds_mm = np.asarray(aligned, dtype=float)
    width_mm = width_m * 1000.0
    length_mm = length_m * 1000.0

    front = _measure_front(clouds_mm, width_mm)
    left = _measure_side(clouds_mm, width_mm, length_mm, "L")
    right = _measure_side(clouds_mm, width_mm, length_mm, "R")

    sides_ok = bool(left["ok"] and right["ok"])
    if sides_ok:
        eff_width_mm = width_mm - (left["z_rib_mid_mm"] + right["z_rib_mid_mm"])
        wall_width_mm = width_mm - (left["z_wall_mid_mm"] + right["z_wall_mid_mm"])
        rib_center_shift_mm = 0.5 * (left["z_rib_mid_mm"] - right["z_rib_mid_mm"])
    else:
        eff_width_mm = width_mm
        wall_width_mm = width_mm
        rib_center_shift_mm = 0.0

    return dict(
        ok=bool(front["ok"]),
        reason=front["reason"],
        width_m=width_m,
        length_m=length_m,
        frames=len(aligned),
        n_ribs=int(front["n_ribs"]),
        rib_height_mm=float(front["rib_height_mm"]),
        rib_height_loc_mm=float(front["rib_height_loc_mm"]),
        v0_pull_mm=float(front["v0_pull_mm"]),
        delta_x_mm=float(front["delta_x_mm"]),
        delta_x_m=float(front["delta_x_m"]),
        wall_sigma_mm=float(front.get("wall_sigma_mm", 0.0)),
        front=front,
        left=left,
        right=right,
        sides_ok=sides_ok,
        effective_width_m=eff_width_mm / 1000.0,
        original_wall_width_m=wall_width_mm / 1000.0,
        rib_center_shift_mm=rib_center_shift_mm,
    )


def effective_front_shift_m(scan, offsets, diagnostics):
    """Return active longitudinal shift (m) for Algorithm 2, or 0.0 if disabled/fallback."""
    if not isinstance(offsets, dict) or not bool(offsets.get("前壁加强筋基准生效", False)):
        return 0.0
    rib = (diagnostics or {}).get("front_rib_reference")
    if not isinstance(rib, dict) or not rib.get("ok"):
        return 0.0
    if rib.get("width_m") != scan.carriage_width or rib.get("length_m") != scan.carriage_length:
        return 0.0
    delta = rib.get("delta_x_m")
    if isinstance(delta, bool) or not isinstance(delta, (int, float)) or not math.isfinite(delta):
        return 0.0
    max_shift_m = float(offsets.get("前壁加强筋最大退让_cm", 5.0)) / 100.0
    if not math.isfinite(max_shift_m) or max_shift_m <= 0:
        return 0.0
    if delta <= 0.0 or delta > max_shift_m:
        return 0.0
    return float(delta)
