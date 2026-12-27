"""One carriage axis from both walls. All measurements stay in scan-local metres."""
import math
from dataclasses import replace
import numpy as np

from .box_geometry import layout_algorithm, front_geometry, centered_tasks, POINTS


def _wall(x, y, edge):
    mask = np.abs(y - edge) < .045
    for step in range(3):
        if mask.sum() < 10 or np.ptp(x[mask]) < 1.8:
            return None
        k, b = np.polyfit(x[mask], y[mask], 1)
        if step < 2:
            mask &= np.abs(y - k*x - b) < .022
    return [float(k), float(b)]


def _parallel_walls(x, y, width):
    """Shared-slope parallel wall fallback for stepped/partially shadowed side walls.

    Enforces left/right parallelism (k_left == k_right) within the nominal +/-4.5 cm
    inner cargo band so a local wall recess/step cannot create a false wedge tilt.
    """
    ml = np.abs(y) < .045
    mr = np.abs(y - width) < .045
    if ml.sum() < 10 or mr.sum() < 10:
        return None
    k, bl, br = 0.0, 0.0, float(width)
    for step in range(5):
        if step > 0:
            ml = np.abs(y - (k * x + bl)) < .022
            mr = np.abs(y - (k * x + br)) < .022
        if ml.sum() < 10 or mr.sum() < 10:
            return None
        nl, nr = int(ml.sum()), int(mr.sum())
        A = np.zeros((nl + nr, 3), dtype=float)
        b_vec = np.zeros(nl + nr, dtype=float)
        A[:nl, 0] = x[ml]
        A[:nl, 1] = 1.0
        b_vec[:nl] = y[ml]
        A[nl:, 0] = x[mr]
        A[nl:, 2] = 1.0
        b_vec[nl:] = y[mr]
        k, bl, br = [float(v) for v in np.linalg.lstsq(A, b_vec, rcond=None)[0]]
    if abs(k) > .05 or abs((br - bl) - width) > .08:
        return None
    span_l, span_r = float(np.ptp(x[ml])), float(np.ptp(x[mr]))
    if max(span_l, span_r) < 1.8 or min(span_l, span_r) < 1.0:
        return None
    res = np.concatenate((y[ml] - (k * x[ml] + bl), y[mr] - (k * x[mr] + br)))
    if float(np.sqrt(np.mean(res ** 2))) > .014:
        return None
    return [[k, bl], [k, br]]


def measure_axis(scan, clouds):
    width, length = scan.carriage_width, scan.carriage_length
    rows = []
    count = 0
    parallel_used = 0
    for cloud in clouds:
        count += 1
        x, y = cloud.T
        ok = np.isfinite(y) & (x > .20) & (x < length - .35)
        xo, yo = x[ok], y[ok]
        left, right = (_wall(xo, yo, edge) for edge in (0., width))
        if left is not None and right is not None and abs(left[0] - right[0]) <= .015:
            rows.append([left, right])
        else:
            pair = _parallel_walls(xo, yo, width)
            if pair is not None:
                rows.append(pair)
                parallel_used += 1
    result = dict(width_m=width, length_m=length, frames=count, valid=len(rows))
    if parallel_used:
        result['parallel_fallback'] = True
    if len(rows) >= 3:
        # Median of frame midlines keeps each accepted scan equally weighted.
        k, b = np.median(np.mean(rows, axis=1), axis=0)
        result.update(slope=float(k), offset_m=float(b-width/2),
                      walls=np.median(rows, axis=0).tolist())
    return result

def candidate(scan, diagnostics):
    data = (diagnostics or {}).get('joint_axis') or {}
    if not isinstance(data, dict) or data.get('width_m') != scan.carriage_width or data.get('length_m') != scan.carriage_length:
        return None
    k, b = data.get('slope'), data.get('offset_m')
    if not all(type(v) in (int, float) and math.isfinite(v) for v in (k, b)):
        return None
    valid, frames = data.get('valid'), data.get('frames')
    if type(valid) is not int or type(frames) is not int or not 3 <= valid <= frames <= 5:
        return None
    return k, b


def selected(scan, offsets, diagnostics):
    mode = offsets.get('中线计算方式', 1)
    if type(mode) is not int or mode not in (1, 2):
        raise ValueError('中线计算方式必须为整数 1 或 2')
    return candidate(scan, diagnostics) if mode == 2 else None


def planning_yaw(scan, config, diagnostics):
    if layout_algorithm(config) == 2:
        axis = selected(scan, config['point20_base_algorithm2'], diagnostics)
        if axis is not None:
            return _angle(scan.carriage_angle + math.atan(axis[0]))
    return scan.carriage_angle


def _angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def axis_frame(scan, axis):
    if axis is None:
        return scan
    k, b = axis
    yaw = _angle(scan.carriage_angle + math.atan(k))
    _, mid, _ = front_geometry(scan)
    half = scan.carriage_width/2
    corner = (mid[0]-b*math.sin(scan.carriage_angle)+half*math.sin(yaw),
              mid[1]+b*math.cos(scan.carriage_angle)-half*math.cos(yaw))
    # Virtual placement frame only. Keep the measured scan for safety and mapping.
    return replace(scan, front_left=corner, carriage_angle=yaw)


def place(scan, original, offsets, rear, axis):
    if axis is None:
        return centered_tasks(scan, original, offsets, rear=rear)
    frame = axis_frame(scan, axis)
    angle = math.atan(axis[0])
    c, s = math.cos(angle), math.sin(angle)
    x0, y0 = original[0].point_20[:2]

    def rotate(p):
        if p is None:
            return None
        dx, dy = p[0]-x0, p[1]-y0
        return x0+c*dx-s*dy, y0+s*dx+c*dy, _angle(p[2]+angle)

    rotated = [replace(t, **{f'point_{i}': rotate(getattr(t, f'point_{i}'))
                              for i in (15, *POINTS)}) for t in original]
    if rear.use_door:
        # Project the independently measured opening midpoint onto the new lateral axis.
        shift = c*(rear.shift_m-axis[1])-s*scan.carriage_length
        rear = replace(rear, left_m=rear.left_m+shift-rear.shift_m,
                       right_m=rear.right_m-shift+rear.shift_m)
    return centered_tasks(frame, rotated, offsets, rear=rear)


def comparison(scan, config, diagnostics):
    offsets = config['point20_base_algorithm2']
    axis = candidate(scan, diagnostics)
    selected_axis = selected(scan, offsets, diagnostics)
    data = (diagnostics or {}).get('joint_axis') or {}
    if not isinstance(data, dict):
        data = {}
    if selected_axis:
        mode = '左右墙联合拟合（平行约束兜底）' if data.get('parallel_fallback') else '左右墙联合拟合（原版）'
    else:
        mode = '左前角 + 半车宽'
    if offsets.get('中线计算方式') == 2 and not selected_axis:
        mode += '（联合拟合不足，已回退）'
    if not isinstance(data, dict):
        data = {}
    lines = ['════ 车厢中线对比 · 算法2 ════', f'车厢中线方式：{mode}']
    frame = axis_frame(scan, selected_axis)
    _, (x, y), _ = front_geometry(frame)
    yaw = frame.carriage_angle
    lines.append(f'中线前墙截面（地图 x, y, yaw）=({x:.4f}, {y:.4f}, {yaw:.6f})  (m, m, rad)')
    # At the measured rear plane, the tilted axis travels L/cos(delta).
    door_distance = scan.carriage_length * math.hypot(1., selected_axis[0] if selected_axis else 0.)
    for label, distance in (('门口截面中线点', door_distance),
                            ('第1箱20点在中线上的垂足', float(offsets['前后偏移']))):
        px, py = x + distance*math.cos(yaw), y + distance*math.sin(yaw)
        lines.append(f'{label}（地图 x, y, yaw）=({px:.6f}, {py:.6f}, {yaw:.6f})  (m, m, rad)')
    if axis is None:
        return '\n'.join(lines + [f"联合拟合有效帧：{data.get('valid',0)}，本次无可用对比"])
    k, b = axis
    old = scan.carriage_angle
    delta = math.atan(k)
    lines.extend([f"联合拟合有效帧：{data['valid']}/{data['frames']}",
        f'原航向 {math.degrees(old):.4f}°    联合航向 {math.degrees(_angle(old+delta)):.4f}°    差 {math.degrees(delta):+.4f}°',
        '同一条车厢中线在不同位置的横向差（联合减原，向右为正）'])
    layout = config['box_layouts'][config['active_box_layout']]
    positions = layout['箱位偏移' if layout.get('位置计算方式') == '保留旧版计算' else '箱位中心偏移']
    x = float(offsets['前后偏移'])
    for i in (1, 3, 5):
        dx = float((positions.get(i) or positions[str(i)])['前后'])
        lines.append(f'距前墙 {x+dx:.3f} m    {(k*(x+dx)+b)*1000:+.2f} mm')
    lines.append(f'门口截面              {(k*scan.carriage_length+b)*1000:+.2f} mm')
    return '\n'.join(lines)
