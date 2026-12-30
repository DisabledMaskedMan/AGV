"""Last-scan cache and interactive resume selection for six-box turnaround."""
from datetime import datetime
import json
import math
from pathlib import Path

from .door_zone import DoorZone
from .manual_recovery import RecoveryCancelled
from .models import BoxTask
from ..lidar import normalize_angle


DIRECT_PLACE_ALIGNED_YAW_DEG = 45.0
LOW_FORK_WARNING_M = 0.02


def default_last_scan_path():
    return Path(__file__).resolve().parents[1] / "logs" / "last_carriage_scan.json"


def _pose_list(pose):
    x, y, yaw = pose
    vals = [float(x), float(y), float(yaw)]
    if not all(math.isfinite(v) for v in vals):
        raise ValueError("pose contains non-finite values")
    return vals


def save_last_scan(
    path,
    *,
    map_name,
    frame,
    scan_pose,
    carriage_yaw,
    tasks,
    door_zone=None,
):
    """Persist the latest valid six-box carriage scan atomically for resume."""
    path = Path(path)
    tasks = list(tasks)
    if len(tasks) != 6 or [t.box_index for t in tasks] != list(range(1, 7)):
        raise ValueError("save_last_scan requires 6 ordered BoxTask entries")
    payload = {
        "version": 1,
        "saved_at": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "map_name": str(map_name or ""),
        "frame": str(frame or ""),
        "scan_pose": _pose_list(scan_pose),
        "carriage_yaw": float(carriage_yaw),
        "tasks": [
            {
                "box_index": int(t.box_index),
                "point_16": _pose_list(t.point_16),
                "point_17": _pose_list(t.point_17),
                "point_18": _pose_list(t.point_18),
                "point_20": _pose_list(t.point_20),
                "right_offset": (
                    0.0 if getattr(t, "right_offset", None) is None else float(t.right_offset)
                ),
            }
            for t in tasks
        ],
        "door_zone": (
            None
            if door_zone is None
            else {
                "left": [float(door_zone.left[0]), float(door_zone.left[1])],
                "axis": [float(door_zone.axis[0]), float(door_zone.axis[1])],
                "across": [float(door_zone.across[0]), float(door_zone.across[1])],
                "width": float(door_zone.width),
                "inside": float(door_zone.inside),
                "outside": float(door_zone.outside),
            }
        ),
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    tmp.replace(path)
    return path


def load_last_scan(path, *, expected_map_name=None, expected_frame=None):
    """Load cached scan if present, valid, and matching map_name/frame."""
    path = Path(path)
    if not path.is_file():
        return None
    try:
        raw = json.loads(path.read_text(encoding="utf-8"))
        if not isinstance(raw, dict) or raw.get("version") != 1:
            return None
        map_name = str(raw.get("map_name") or "")
        frame = str(raw.get("frame") or "")
        if expected_map_name and map_name != str(expected_map_name):
            return None
        if expected_frame and frame != str(expected_frame):
            return None
        scan_pose = tuple(_pose_list(raw["scan_pose"]))
        carriage_yaw = float(raw["carriage_yaw"])
        if not math.isfinite(carriage_yaw):
            return None
        raw_tasks = raw.get("tasks")
        if not isinstance(raw_tasks, list) or len(raw_tasks) != 6:
            return None
        tasks = [
            BoxTask(
                box_index=int(item["box_index"]),
                point_16=tuple(_pose_list(item["point_16"])),
                point_17=tuple(_pose_list(item["point_17"])),
                point_18=tuple(_pose_list(item["point_18"])),
                point_20=tuple(_pose_list(item["point_20"])),
                right_offset=float(item.get("right_offset", 0.0)),
            )
            for item in raw_tasks
        ]
        if [t.box_index for t in tasks] != list(range(1, 7)):
            return None
        dz_raw = raw.get("door_zone")
        door_zone = None
        if dz_raw is not None:
            door_zone = DoorZone(
                left=(float(dz_raw["left"][0]), float(dz_raw["left"][1])),
                axis=(float(dz_raw["axis"][0]), float(dz_raw["axis"][1])),
                across=(float(dz_raw["across"][0]), float(dz_raw["across"][1])),
                width=float(dz_raw["width"]),
                inside=float(dz_raw["inside"]),
                outside=float(dz_raw["outside"]),
            )
        return {
            "saved_at": str(raw.get("saved_at") or "未知时间"),
            "map_name": map_name,
            "frame": frame,
            "scan_pose": scan_pose,
            "carriage_yaw": carriage_yaw,
            "tasks": tasks,
            "door_zone": door_zone,
        }
    except Exception:
        return None


def direct_place_needs_loaded_turn(current_yaw, target_yaw, *, threshold_deg=DIRECT_PLACE_ALIGNED_YAW_DEG):
    """Return (needs_turn, yaw_diff_deg) for direct placement from current pose."""
    diff_deg = abs(math.degrees(normalize_angle(float(current_yaw) - float(target_yaw))))
    return diff_deg > float(threshold_deg), diff_deg


def prompt_scan_or_reuse(cached, *, ask=input, report=print):
    """Ask whether to run a fresh scan or reuse the cached same-map scan."""
    saved_at = cached.get("saved_at", "未知时间")
    map_name = cached.get("map_name", "未知地图")
    while True:
        answer = ask(
            f"\n检测到上次车厢扫描（{saved_at}，地图 {map_name}）：\n"
            "按回车=重新扫描车厢 | 输入 c=复用上次扫描直接续跑 | q=退出：\n"
        ).strip().lower()
        if answer == "q":
            raise RecoveryCancelled("开跑前取消")
        if not answer:
            return "scan"
        if answer == "c":
            report(f"[续跑] 复用上次车厢扫描（{saved_at}，地图 {map_name}），跳过重新扫描。", flush=True)
            return "reuse"
        report("输入无效：按回车重新扫描，输入 c 复用上次扫描，或输入 q 退出。", flush=True)


def prompt_start_plan(
    ws,
    tasks,
    carriage_yaw,
    *,
    scan_source="本次扫描",
    ask=input,
    report=print,
    read_pose_fn=None,
    read_height_fn=None,
):
    """Prompt for normal start (Enter -> box 1 pickup) or resume menu (r -> pickup/place + box 1..6)."""
    while True:
        command = ask(
            "\n确认路线无人无障碍、能安全托起货架，现场人员手持急停后：\n"
            "按回车=正常从第1箱取货开始 | 输入 r=续跑（选取货/放货及箱号） | q=退出：\n"
        ).strip().lower()
        if command == "q":
            raise RecoveryCancelled("开跑前取消")
        if not command or command == "1":
            return 1, "pickup"
        if command != "r":
            report("输入无效：按回车正常从第1箱开始，输入 r 进入续跑选择，或输入 q 退出。", flush=True)
            continue

        # Resume sub-menu
        while True:
            mode_cmd = ask(
                "\n[续跑菜单] 请选择起始动作：\n"
                "  1 = 从第N箱【去取货】（空车 2->29/30 -> 握手取货 -> 放货）\n"
                "  2 = 从第N箱【直接放货】（叉上已有货，直接 2->16->17->18->20 放货）\n"
                "  b = 返回上一级 | q = 退出：\n"
            ).strip().lower()
            if mode_cmd == "q":
                raise RecoveryCancelled("开跑前取消")
            if mode_cmd == "b":
                break
            if mode_cmd not in ("1", "2"):
                report("输入无效：请输入 1（去取货）、2（直接放货）、b 返回或 q 退出。", flush=True)
                continue
            start_stage = "pickup" if mode_cmd == "1" else "place"
            stage_label = "去取货" if start_stage == "pickup" else "直接放货"

            box_cmd = ask(f"请输入起始箱号（1~6，b=返回，q=退出）[{stage_label}]：\n").strip().lower()
            if box_cmd == "q":
                raise RecoveryCancelled("开跑前取消")
            if box_cmd == "b":
                continue
            if box_cmd not in ("1", "2", "3", "4", "5", "6"):
                report("箱号无效：请输入 1 到 6 的整数。", flush=True)
                continue
            start_box = int(box_cmd)
            tail_desc = "放完退57点结束" if start_box == 6 else f"后续继续第 {start_box + 1}~6 箱"

            # Build clear pre-start summary
            if start_stage == "pickup":
                handoff_id = 29 if start_box % 2 else 30
                report(
                    f"\n[续跑确认] 来源：{scan_source}｜第 {start_box} 箱【去取货】\n"
                    f"  首程路线：当前点(2) -> 交接点 {handoff_id}（不空车调头，到位后握手取货）\n"
                    f"  后续流程：放第 {start_box} 箱，{tail_desc}",
                    flush=True,
                )
            else:
                target_yaw = float(carriage_yaw)
                turn_desc = "将按发车前实测车头朝向自动判断是否先重载调头"
                if read_pose_fn is not None:
                    try:
                        pose = read_pose_fn(ws)
                        needs_turn, diff_deg = direct_place_needs_loaded_turn(pose[2], target_yaw)
                        if needs_turn:
                            turn_desc = f"车头与车厢夹角 {diff_deg:.1f}°（>45°），将先重载调头再走 2->16->17->18->20"
                        else:
                            turn_desc = f"车头已对准车厢（偏差 {diff_deg:.1f}° ≤45°），不调头，直接走 2->16->17->18->20"
                    except Exception as exc:
                        turn_desc = f"朝向预读失败（{exc}），发车时将重新核对"
                height_desc = "保留当前实测叉高"
                low_fork_warn = False
                if read_height_fn is not None:
                    try:
                        h = float(read_height_fn(ws))
                        height_desc = f"保留当前实测叉高 {h:.3f} m"
                        low_fork_warn = h < LOW_FORK_WARNING_M
                    except Exception as exc:
                        height_desc = f"叉高预读失败（{exc}），发车时将重新读取"
                report(
                    f"\n[续跑确认] 来源：{scan_source}｜第 {start_box} 箱【直接放货】\n"
                    f"  货叉高度：{height_desc}\n"
                    f"  进库方式：{turn_desc}\n"
                    f"  后续流程：放完第 {start_box} 箱，{tail_desc}",
                    flush=True,
                )
                if low_fork_warn:
                    report(
                        f"  ⚠️ [警告] 当前实测叉高低于 {LOW_FORK_WARNING_M:.2f} m，请确认货箱已安全托起！",
                        flush=True,
                    )

            confirm = ask("确认无误请按回车发车；输入 r 重选；输入 q 退出：\n").strip().lower()
            if confirm == "q":
                raise RecoveryCancelled("开跑前取消")
            if not confirm:
                return start_box, start_stage
            if confirm == "r":
                continue
            report("已返回续跑菜单，请重新选择。", flush=True)
