#!/usr/bin/env python3
"""手动测试 FirstAutoTestV8 原地掉头。

示例：
  python3 rotate_in_place_test.py                 # 相对当前航向逆时针180度
  python3 rotate_in_place_test.py --angle 90     # 相对当前航向逆时针90度
  python3 rotate_in_place_test.py --angle -90    # 相对当前航向顺时针90度
  python3 rotate_in_place_test.py --target-yaw 0 # 转到地图绝对0度

当前车辆的运动控制使用 1202/cmd_vel；6060 仅用于读取 TABLE。speed
是 1202 的 xvel（m/s），不是 TCP 手册中 6060 remoteControl.t（rad/s）。
"""

import argparse
import json
from datetime import datetime, timezone
import math
import sys
from pathlib import Path

import websocket

# 允许直接从 agv_base_driver 目录执行本脚本。
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from agv_base_driver.FirstAutoTestV8.config import CONFIG
from agv_base_driver.FirstAutoTestV8.route_control import rotate_in_place_to_yaw


def _record_timing(result, directory=None):
    # 运动结束后再写文件，不在控制循环中读写日志。
    directory = directory or Path.home() / "ws_livox" / "logs" / "rotation_timing"
    fields = ("quick_return", "return_speed_command", "prepare_elapsed_s", "drive_elapsed_s", "stop_hold_elapsed_s",
              "steer_return_elapsed_s", "steer_home_confirmed", "elapsed",
              "start_yaw_deg", "target_yaw_deg", "final_yaw_deg", "yaw_error_deg",
              "position_drift", "peak_drive_speed_m_s", "slow_down_angle_deg",
              "stop_lead_angle_deg", "remaining_at_zero_deg", "coast_speed_m_s")
    now = datetime.now(timezone.utc)
    row = {key: result.get(key) for key in fields}
    row["utc"] = now.isoformat()
    path = directory / now.strftime("turn_%Y%m%dT%H%M%S_%fZ.json")
    try:
        directory.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(row, indent=2, allow_nan=False) + "\n", encoding="utf8")
    except (OSError, ValueError, TypeError) as exc:
        print("计时记录未写入", exc)
        return None
    return path


def main():
    parser = argparse.ArgumentParser(description="FirstAutoTestV8 1202 舵轮掉头测试")
    group = parser.add_mutually_exclusive_group()
    group.add_argument(
        "--angle", type=float,
        help="相对当前航向旋转角度，单位度；正为逆时针、负为顺时针，默认180",
    )
    group.add_argument(
        "--target-yaw", type=float,
        help="地图绝对目标航向，单位度",
    )
    parser.add_argument("--table-url", default="ws://192.168.31.7:6060",
                        help="TABLE位姿/状态读取地址（默认6060）")
    parser.add_argument("--drive-url", default="ws://192.168.31.7:1202",
                        help="实际运动控制地址（默认1202）")
    parser.add_argument(
        "--speed", type=float, default=None,
        help="1202 xvel 最大速度，单位m/s；默认读取config.py（最高1.50）",
    )
    parser.add_argument(
        "--min-speed", type=float, default=None,
        help="接近目标时的最低xvel，单位m/s；默认读取config.py",
    )
    parser.add_argument(
        "--slow-down-angle", type=float, default=None,
        help="剩余该角度以内开始减速，单位度。默认读取配置，显式指定时使用通用固定提前角",
    )
    parser.add_argument("--steering-angle", type=float, default=None,
                        help="舵轮目标角，单位rad，默认1.57")
    parser.add_argument("--steering-speed", type=float, default=None,
                        help="舵轮转动速度thetavel，单位rad/s，默认0.20")
    parser.add_argument("--steering-timeout", type=float, default=None,
                        help="等待舵轮到位超时时间，单位s")
    parser.add_argument("--drive-polarity", type=int, choices=(-1, 1), default=1,
                        help="实测方向相反时改为-1")
    parser.add_argument("--max-position-drift", type=float, default=None,
                        help="允许掉头期间XY漂移，单位m，默认3.0")
    parser.add_argument("--hold-position", dest="hold_position", action="store_true",
                        help="旋转后尽力回到起始XY位置（默认开启）")
    parser.add_argument("--no-hold-position", dest="hold_position", action="store_false",
                        help="关闭旋转后的XY回位")
    parser.set_defaults(hold_position=None)
    parser.add_argument("--position-tolerance", type=float, default=None,
                        help="XY回位目标误差，单位m，默认0.05")
    parser.add_argument("--position-correction-speed", type=float, default=None,
                        help="XY回位低速xvel，单位m/s，默认0.08")
    parser.add_argument("--position-correction-timeout", type=float, default=None,
                        help="XY回位最长时间，单位s，超时也继续后续流程")
    parser.add_argument("--timeout", type=float, default=None,
                        help="掉头总超时时间，单位s")
    parser.add_argument("--yaw-tolerance", type=float, default=None,
                        help="航向误差容许值，单位度")
    parser.add_argument("--control-period", type=float, default=None,
                        help="1202命令刷新周期，单位s，默认0.05")
    parser.add_argument("--require-route-idle", action="store_true",
                        help="严格要求TABLE 0x211=0；默认手动1202模式不因残留值阻塞")
    parser.add_argument("--allow-high-speed", action="store_true",
                        help="兼容旧参数；当前默认已允许最高1.50 m/s")
    parser.add_argument("--quick-return", action="store_true",
                        help="仅空载默认 +180° 对照测试，确认停稳后以 0.24 回舵")
    parser.add_argument("--fast-turn", dest="fast_turn", action="store_true",
                        help="快速模式：起步补偿 + 0x20闭环反推刹车 + 高频0x20停稳快回舵（默认开启）")
    parser.add_argument("--no-fast-turn", dest="fast_turn", action="store_false",
                        help="关闭快速模式，回退到旧版保守停车逻辑")
    parser.set_defaults(fast_turn=None)
    parser.add_argument("--brake-xvel", type=float, default=None,
                        help="配合 --fast-turn 使用，主动反推刹车幅值（m/s，默认0.35，设0可关闭反推）")
    parser.add_argument("--boost-xvel", type=float, default=None,
                        help="配合 --fast-turn 使用，起步超前补偿幅值（m/s，默认0.90，设0可关闭）")
    args = parser.parse_args()
    if args.quick_return and (args.angle not in (None, 180.) or args.target_yaw is not None
            or args.speed not in (None, 0.60) or args.slow_down_angle is not None
            or args.steering_angle is not None or args.steering_speed is not None
            or args.drive_polarity != 1 or args.hold_position):
        parser.error("--quick-return 仅用于默认空载逆时针 180° 测试")

    try:
        ws = websocket.create_connection(args.table_url, timeout=5)
    except Exception as exc:
        raise SystemExit(
            "无法连接 TABLE 地址 %s：%s。请确认机器人 IP、6060 服务和网络连通性。"
            % (args.table_url, exc)
        )
    try:
        kwargs = {"drive_url": args.drive_url, "drive_polarity": args.drive_polarity}
        if args.quick_return:
            kwargs.update(quick_return=True, require_route_idle=True, hold_position=False)
            print("[原地掉头] 快速回舵对照测试，确认停稳后回舵给定 0.24", flush=True)
        if args.fast_turn is not None:
            kwargs["fast_turn"] = args.fast_turn
        if args.brake_xvel is not None:
            kwargs["brake_xvel"] = args.brake_xvel
        if args.boost_xvel is not None:
            kwargs["boost_xvel"] = args.boost_xvel
        use_fast = (not args.quick_return) and (CONFIG["rotate_in_place"].get("fast_turn_enabled", False) if args.fast_turn is None else args.fast_turn)
        if use_fast:
            print("[原地掉头] 快速模式（0x20闭环反推刹车 + 高频停稳快回舵）", flush=True)
        if args.require_route_idle:
            kwargs["require_route_idle"] = True
        if args.allow_high_speed:
            kwargs["allow_high_speed"] = True
        if args.speed is not None:
            kwargs["speed"] = args.speed
        if args.min_speed is not None:
            kwargs["min_speed"] = args.min_speed
        if args.steering_angle is not None:
            kwargs["steering_angle"] = args.steering_angle
        if args.steering_speed is not None:
            kwargs["steering_speed"] = args.steering_speed
        if args.steering_timeout is not None:
            kwargs["steering_timeout"] = args.steering_timeout
        if args.max_position_drift is not None:
            kwargs["max_position_drift"] = args.max_position_drift
        if args.hold_position is not None:
            kwargs["hold_position"] = args.hold_position
        if args.position_tolerance is not None:
            kwargs["position_tolerance"] = args.position_tolerance
        if args.position_correction_speed is not None:
            kwargs["position_correction_speed"] = args.position_correction_speed
        if args.position_correction_timeout is not None:
            kwargs["position_correction_timeout"] = args.position_correction_timeout
        if args.timeout is not None:
            kwargs["timeout"] = args.timeout
        if args.yaw_tolerance is not None:
            kwargs["yaw_tolerance"] = math.radians(args.yaw_tolerance)
        if args.control_period is not None:
            kwargs["control_period"] = args.control_period
        if args.slow_down_angle is not None:
            # route_control 内部使用弧度；命令行为了易读使用度。
            kwargs["slow_down_angle"] = math.radians(args.slow_down_angle)
        if args.target_yaw is not None:
            kwargs["target_yaw"] = args.target_yaw
        else:
            kwargs["angle"] = 180.0 if args.angle is None else args.angle
        # 与正式控制器共用同一套减速和滑行参数。
        cfg = CONFIG["rotate_in_place"]
        try:
            result = rotate_in_place_to_yaw(ws, **kwargs)
        except TimeoutError as exc:
            # 控制层已执行异常停车流程。独立命令保留失败退出码，不打印调用栈。
            if str(exc).startswith("STOP_HOLD"):
                raise SystemExit("[原地掉头] 未确认停稳，未回舵，已退出。") from None
            raise SystemExit(f"[原地掉头] 超时退出，{exc}") from None
        tol = cfg["yaw_tolerance_deg"] if args.yaw_tolerance is None else args.yaw_tolerance
        if abs(result["yaw_error_deg"]) > tol:
            print("[原地掉头] 航向超出 %.2f° 容差，未自动补转，请核对现场。" % tol)
        else:
            print("原地掉头完成：")
        print("  停车提前角： %.2f°，发零速时剩余 %.2f°，停稳等待 %.2f s"
              % (result["stop_lead_angle_deg"], result["remaining_at_zero_deg"], result["stop_hold_elapsed_s"]))
        if result["coast_speed_m_s"] is not None:
            print("  估算滑行使用的轮速： %.3f m/s" % result["coast_speed_m_s"])
        print("  准备转舵 %.2f s，驱动 %.2f s，零速至回舵 %.2f s，回舵动作 %.2f s"
              % (result["prepare_elapsed_s"], result["drive_elapsed_s"],
                 result["stop_hold_elapsed_s"], result["steer_return_elapsed_s"]))
        if result.get("fast_turn"):
            print("  [快速模式] 实测峰值0x20轮速 %.3f m/s，反推刹车时长 %.2f s，撤反推时轮速 %s，停稳最低轮速 %s"
                  % (result["peak_wheel_speed_m_s"], result["active_brake_elapsed_s"],
                     "%.3f m/s" % result["brake_released_speed_m_s"] if result["brake_released_speed_m_s"] is not None else "N/A",
                     "%.3f m/s" % result["min_hold_wheel_speed_m_s"] if result["min_hold_wheel_speed_m_s"] is not None else "N/A"))
        if not result["steer_home_confirmed"]:
            print("  舵角反馈未确认回正，回舵计时仅供参考")
        path = _record_timing(result)
        if path:
            print("  计时记录", path)
        print("  起始位姿：", result["start_pose"])
        print("  目标yaw： %.3f°" % result["target_yaw_deg"])
        print("  最终位姿：", result["final_pose"])
        print("  最终实际角度： %.3f°" % result["final_yaw_deg"])
        print("  yaw误差： %.3f°" % result["yaw_error_deg"])
        print("  目标与实际差值： %.3f°" % result["angle_difference_deg"])
        print("  位置漂移： %.3f m" % result["position_drift"])
        print("  回位前漂移： %.3f m" % result.get("position_drift_before_correction", result["position_drift"]))
        print("  回位后漂移： %.3f m" % result.get("position_drift_after_correction", result["position_drift"]))
        print("  回位状态：", result.get("position_correction_reason", "disabled"))
        print("  TABLE地址：", args.table_url)
        print("  运动控制地址：", args.drive_url)
        print("  角度方向：", "逆时针" if result["rotation_direction"] == "counterclockwise" else "顺时针")
        print("  最大xvel： %.3f m/s" % result["requested_speed_m_s"])
        print("  实际发送峰值xvel： %.3f m/s" % result["peak_drive_speed_m_s"])
        print("  0x224限速参考：", result.get("table_224_speed_limit_m_s"))
        print("  花费时间： %.3f s" % result["elapsed"])
    finally:
        ws.close()


if __name__ == "__main__":
    main()
