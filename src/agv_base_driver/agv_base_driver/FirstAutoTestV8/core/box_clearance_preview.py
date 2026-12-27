"""Plain, signed algorithm 2 clearances. Never modifies the six driving tasks."""
import math

from .box_geometry import foot_clearances, foot_geometry, local_xy, per_box_gaps, rear_reference
from .front_rib_reference import effective_front_shift_m


def _cm(metres):
    """Keep the sign of real gaps, suppress negative zero at display precision."""
    return f"{100 * metres:z.2f}"


def _axial_row(left, right):
    # Each seven-column field is centred on the corresponding [第N箱] below.
    return f"│           {_cm(left):^7}           {_cm(right):^7}           │"


def _dimension(value):
    return "无法计算" if value is None else _cm(value) + " cm"


def format_clearance_preview(
    scan, tasks, config, *, door=None, executing=False, axis=None,
    rib=None, rib_plot_path=None,
):
    """Project all six point 20 centres into the current carriage frame."""
    width, gap = foot_geometry(config)
    length = float(config["笼车外长"])
    if not math.isfinite(length) or length <= 0:
        raise ValueError("笼车外长必须是正的有限数值")
    has_asym_front = "笼车前端距20点" in config and config["笼车前端距20点"] is not None
    if has_asym_front:
        front_half = float(config["笼车前端距20点"])
        if not math.isfinite(front_half) or not (0.0 < front_half < length):
            raise ValueError("笼车前端距20点必须在 (0, 笼车外长) 之间")
        rear_half = length - front_half
    else:
        front_half = rear_half = length / 2.0
    if not math.isfinite(scan.carriage_length) or scan.carriage_length <= 0:
        raise ValueError("本次未获得有效车厢内长")

    diag_wrap = {"front_rib_reference": rib} if isinstance(rib, dict) else None
    front_shift = effective_front_shift_m(scan, config, diag_wrap)
    eff_config = (
        dict(config, 前后偏移=float(config["前后偏移"]) + front_shift)
        if front_shift > 0.0 else config
    )

    rear = rear_reference(scan, eff_config, door)
    from .carriage_axis import place, axis_frame
    preview = tasks if executing else place(scan, tasks, eff_config, rear, axis)
    frame = axis_frame(scan, axis)
    margins = foot_clearances(frame, preview, width)
    if axis is not None:
        # Wall gaps are projected against the original measured walls, not a shifted virtual wall.
        angle = math.atan(axis[0])
        projected_width = width * math.cos(angle) + length * abs(math.sin(angle))
        physical = foot_clearances(scan, preview, projected_width)
    xs = []
    for task in preview:
        angle = task.point_20[2] - frame.carriage_angle
        x, _ = local_xy(frame, task.point_20)
        if not math.isfinite(x) or not math.isfinite(angle):
            raise ValueError("本次扫描缺少有效的车厢几何数据")
        if abs(math.sin(angle)) > 1e-6:
            raise ValueError("笼车方向与车厢轴线不平行")
        xs.append(x)

    info = []
    if isinstance(rib, dict):
        if rib.get("ok"):
            state_txt = "已生效，六箱同步平移" if front_shift > 0.0 else "仅记录，未平移点位"
            info.append(
                f"前壁加强筋：检出 {rib.get('n_ribs', 0)} 根｜筋高 {rib.get('rib_height_mm', 0.0):.1f} mm"
                f"｜相对原V0净退让 {rib.get('delta_x_mm', 0.0) / 10.0:+z.2f} cm（{state_txt}）"
            )
        else:
            info.append(f"前壁加强筋：未检出（{rib.get('reason', '沿用原前墙基准')}）")
        if rib.get("sides_ok"):
            l_p85 = (rib.get("left") or {}).get("rib_height_p85_mm", 0.0)
            r_p85 = (rib.get("right") or {}).get("rib_height_p85_mm", 0.0)
            info.append(
                f"侧壁筋参考：左 {l_p85:.1f} mm  右 {r_p85:.1f} mm"
                f"｜有效筋间宽 {_cm(rib.get('effective_width_m', scan.carriage_width))} cm"
                f"（中线沿用原方式2）"
            )

    gaps = per_box_gaps(config)
    if gaps:
        label = (f"六箱各 {gaps[0]*100:g}" if len(set(gaps)) == 1 else
                 "1→6 " + " / ".join(f"{v*100:g}" for v in gaps))
        gap_line = f"地脚距中线：{label} cm"
    else:
        info.append(f"第三排定位：{rear.mode}")
        gap_line = f"首箱地脚距中线：{_cm(gap)} cm"
    if rear.use_door:
        info.extend([
            f"门框净宽：{_dimension(rear.opening(scan))}",
            f"左框内缩：{_dimension(rear.left_m)}      右框内缩：{_dimension(rear.right_m)}",
            f"门框中线偏移：{rear.shift_m*100:+z.2f} cm",
            f"第5箱地脚距门框中线：{_dimension(rear.gap_m)}",
        ])
    elif not rear.measured:
        info.append("门框未确认，第三排间隙按内壁估算")

    front_ext = front_half
    rear_ext = rear_half
    end_x = xs
    if axis is not None:
        tilt = math.atan(axis[0])
        end_x = [local_xy(scan, t.point_20)[0] for t in preview]
        lat_proj = width * abs(math.sin(tilt)) / 2.0
        front_ext = front_half * math.cos(tilt) + lat_proj
        rear_ext = rear_half * math.cos(tilt) + lat_proj
        if rear.use_door:
            info.append(
                f"门框相对联合中线的横向差：{(rear.shift_m-axis[1]-axis[0]*scan.carriage_length)*100:+z.2f} cm"
            )

    arrow = "│              ↕                 ↕              │"
    front_gap_l = end_x[0] - front_ext - front_shift
    front_gap_r = end_x[1] - front_ext - front_shift
    rows = [_axial_row(front_gap_l, front_gap_r)]
    for i in (0, 2, 4):
        left, right = margins[i:i + 2]
        middle = left[1] + right[0] - scan.carriage_width
        if axis is not None:
            left, right = physical[i:i + 2]
        if i == 4:
            a, b = rear.side_gaps(left[0], right[1])
            row = f"┃{_cm(a):>9}  [第5箱]  {_cm(middle):>7}  [第6箱]{_cm(b):>9}  ┃"
            arrow = arrow.replace("│", "┃")
        else:
            row = (f"│  {_cm(left[0]):>7}  [第{i+1}箱]  {_cm(middle):>7}"
                   f"  [第{i+2}箱]  {_cm(right[1]):>7}  │")
        rows.extend([arrow, row, arrow])
        if i < 4:
            rows.append(_axial_row(xs[i + 2] - xs[i] - length, xs[i + 3] - xs[i + 1] - length))
    rows.append(_axial_row(scan.carriage_length - end_x[4] - rear_ext,
                           scan.carriage_length - end_x[5] - rear_ext).replace("│", "┃"))

    y = local_xy(frame, preview[0].point_20)[1] - scan.carriage_width / 2
    line = "─" * 47
    cage_line = (
        f"笼车长度：{_cm(length)} cm（前端{_cm(front_half)}/尾端{_cm(rear_half)} cm）    笼车宽度：{_cm(width)} cm"
        if has_asym_front else
        f"笼车长度：{_cm(length)} cm    笼车宽度：{_cm(width)} cm"
    )
    if front_shift > 0.0:
        base_x = float(config["前后偏移"])
        offset_line = f"首箱局部偏移：X={xs[0]:.3f} m（原{base_x:.3f}+前筋{front_shift:.3f}）  Y={y:+.3f} m"
        front_header = f"        车厢前墙（前隙按前筋表面起算；距原V0前墙 {_cm(end_x[0] - front_ext)} cm）"
        mode_note = (
            f"[说明] 按算法2正式点位计算（前壁已按加强筋净退让 +{_cm(front_shift)} cm）"
            if executing else
            f"[说明] 算法2仅供预览（含前壁加强筋退让 +{_cm(front_shift)} cm），正式运行仍使用算法1"
        )
    else:
        offset_line = f"首箱局部偏移：X={xs[0]:.3f} m  Y={y:+.3f} m"
        front_header = "                    车厢前墙"
        mode_note = (
            "[说明] 按算法2正式点位计算"
            if executing else
            "[说明] 算法2仅供预览，正式运行仍使用算法1"
        )

    footer = [
        ("第1～4箱按内壁计算，第5、6箱按门框内沿投影计算"
         if rear.measured else "六箱侧向间隙按车厢内壁估算"),
        mode_note,
    ]
    if rib_plot_path:
        footer.append(f"[加强筋图] {rib_plot_path}")
    footer.append("═" * 49)

    return "\n".join([
        "════════════ 六箱间隙预览 · 算法2 ════════════",
        f"车厢内长：{_cm(scan.carriage_length)} cm    车厢内宽：{_cm(scan.carriage_width)} cm",
        *info,
        cage_line,
        gap_line,
        offset_line,
        "",
        front_header,
        "┌" + line + "┐", *rows, "┗━━━━" + " " * 39 + "━━━━┛",
        "                    车厢门框",
        "                    单位：cm",
        "",
        *footer,
    ])


def print_clearance_preview(scan, tasks, config, *, diagnostics=None):
    """Never show a model fallback as a live measurement or reuse the previous result."""
    try:
        for key, name in (("observed_side_distance_m", "内宽"), ("observed_length_m", "内长")):
            if diagnostics is not None and key in diagnostics:
                measured = diagnostics[key]
                if not measured or not math.isfinite(measured) or measured <= 0:
                    raise ValueError(f"本次未获得有效实测{name}")
        from .carriage_axis import selected, comparison
        offsets = config["point20_base_algorithm2"]
        axis = selected(scan, offsets, diagnostics)
        text = format_clearance_preview(
            scan, tasks, offsets, axis=axis,
            door=(diagnostics or {}).get("door_frame_preview"),
            rib=(diagnostics or {}).get("front_rib_reference"),
            rib_plot_path=(diagnostics or {}).get("rib_preview_plot_path"),
            executing=config.get("六箱定位算法", 1) == 2,
        )
        if "中线计算方式" in offsets and "box_layouts" in config:
            from . import terminal
            lines = comparison(scan, config, diagnostics).splitlines()
            # Keep the selected fit and its fallback warning in concise mode.
            text = (lines[1] if terminal.concise() else "\n".join(lines)) + "\n" + text
    except Exception as exc:
        text = f"[算法2间隙] 本次无法计算：{exc}"
    print(text, flush=True)
