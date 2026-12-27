"""当前点到节点28或返回原出发点的直线测试，按步骤调用现有函数。"""

import argparse
import json
import math
import time

import websocket

from .config import TABLE_TIMEOUT
from .control.motion import MotionProfile, apply_motion_profile
from .control.route_builder import add_node_speed
from .fixed_config import (
    MOTION_PARAMETER_READBACK_TIMEOUT,
    MOTION_PARAMETER_READBACK_TOLERANCE,
    ROUTE_PARAMETERS,
    ROUTE_STRAIGHT,
    ROUTE_TIMEOUT_SECONDS,
)
from .route_control import build_route, start_route, wait_until_route_idle, wait_until_stopped2
from .table_api import (
    get_control_state,
    read_car_pose_from_ws,
    read_float_from_table,
    read_fork_height,
    table_set,
    wait_for_emergency_release,
    write_table_float,
)


# 两端坐标统一维护，首程、后续往返和离线预览使用同一组点位。
NODE_2_POSE = (-9.12397, 3.53232, 0.0413902)
NODE_28_POSE = (1.56805, 3.50767, -0.030706)
SPEED_SAMPLE_TOLERANCE = 0.01  # 采样对比阈值，不代表厂家精度指标。


def check_speed_limit(ws, expected, stage, *, required=False):
    """验证全局220的当前值，不将其等同于节点属性或实车速度。"""
    try:
        actual = read_float_from_table(ws, "220", timeout=MOTION_PARAMETER_READBACK_TIMEOUT)
        if not math.isfinite(actual):
            raise ValueError("回读不是有限数值")
    except Exception as exc:
        print(f"{stage}0x220核验：目标={expected:.9g}，回读失败：{exc}")
        if required:
            raise RuntimeError(f"{stage}0x220无法核验，不发送本程路线") from exc
        return {"stage": stage, "actual": None, "matched": None}
    matched = math.isfinite(expected) and math.isclose(
        actual, expected, rel_tol=0.0, abs_tol=MOTION_PARAMETER_READBACK_TOLERANCE,
    )
    print(f"{stage}0x220核验：目标={expected:.9g}，回读={actual:.9g}，"
          f"差值={actual - expected:+.9g}，{'一致' if matched else '不一致'}"
          f"（参数容差{MOTION_PARAMETER_READBACK_TOLERANCE:g}）。")
    if required and not matched:
        raise RuntimeError(f"{stage}0x220回读不一致，不发送本程路线")
    return {"stage": stage, "actual": actual, "matched": matched}


def speed_sample_summary(samples, target):
    """只描述采样证据；最高值不能证明持续巡航或参数写入。"""
    if not samples:
        return "无有效采样，无法判断"
    peak = max(abs(value) for value in samples)
    near_count = sum(abs(abs(value) - target) <= SPEED_SAMPLE_TOLERANCE for value in samples)
    if peak > target + SPEED_SAMPLE_TOLERANCE:
        result = "采样峰值超过目标容差"
    elif near_count:
        result = "采样到接近目标"
    else:
        result = "未采样到接近目标"
    return (f"最高={peak:.4f}m/s，峰值与目标差={peak - target:+.4f}m/s，"
            f"目标±{SPEED_SAMPLE_TOLERANCE:g}m/s内{near_count}/{len(samples)}次；{result}")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("websocket_url", nargs="?", default="ws://192.168.31.7:6060")
    parser.add_argument("--dry-run", action="store_true", help="只查看配置，不连接车辆")
    node_speed_mode = parser.add_mutually_exclusive_group()
    node_speed_mode.add_argument(
        "--node-speed", type=float,
        help="临时覆盖配置中的节点速度，每个节点251前写2F0，例如1.0；不修改配置文件",
    )
    node_speed_mode.add_argument(
        "--no-node-speed", action="store_true",
        help="本次不写2F0，用于原始对照；不清零控制器残留值，不修改配置文件",
    )
    parameter_mode = parser.add_mutually_exclusive_group()
    parameter_mode.add_argument(
        "--inspect-parameters", action="store_true",
        help="只读取当前十项参数、0x40速度及外部限速，不写参数或发送路线",
    )
    parameter_mode.add_argument(
        "--keep-controller-parameters", action="store_true",
        help="保留控制器当前参数并执行测试路线，用于对比手动写入后的效果",
    )
    parameter_mode.add_argument(
        "--rewrite-register",
        type=lambda value: value.strip().upper().removeprefix("0X"),
        choices=("220", "224", "600", "604", "608", "60C", "610", "614", "618", "61C"),
        help="仅重写指定寄存器当前值，其他九项不写，用于定位写入副作用",
    )
    parameter_mode.add_argument(
        "--force-rewrite-all", action="store_true",
        help="强制重写全部十项return参数，复现原来的写入行为",
    )
    parameter_mode.add_argument(
        "--write-parameters", nargs="+", metavar="ADDRESS=VALUE",
        help="仅将指定参数放在同一个TABLE报文中写入，例如220=1.0 224=0.6",
    )
    parameter_mode.add_argument(
        "--write-profile", action="store_true",
        help="完整逐项写入本阶段十项参数并核对，再额外单写220并核对后发路线",
    )
    parameter_mode.add_argument(
        "--prepare-profile", action="store_true",
        help="只逐项写入其余九项return参数并核对，然后关闭连接；不写220、不发送路线",
    )
    parser.add_argument(
        "--parameter-settle-seconds", type=float, default=0.0,
        help="指定参数写入成功后等待的秒数，范围0到60；仅用于--write-parameters",
    )
    parser.add_argument(
        "--profile-name", choices=tuple(ROUTE_PARAMETERS), default="return",
        help="--write-profile写入或--keep-controller-parameters对照显示的定点参数组，默认return",
    )
    parser.add_argument(
        "--return", dest="return_to_start", action="store_true",
        help="从当前位姿返回原出发点，车头保持原朝向倒车返回",
    )
    parser.add_argument("--timeout", type=float, default=ROUTE_TIMEOUT_SECONDS)
    parser.add_argument(
        "--round-trips", type=int, default=0,
        help="连续往返次数（1到5）；只在开始写一次参数，同一连接内每程记录最高速度",
    )
    args = parser.parse_args(argv)
    node_speed_source = "命令行 --node-speed"
    if args.node_speed is not None and (args.inspect_parameters or args.prepare_profile):
        parser.error("--node-speed不能与只读或准备参数模式同时使用")
    if args.no_node_speed:
        args.node_speed = None
        node_speed_source = "命令行 --no-node-speed禁用"
    elif args.inspect_parameters or args.prepare_profile:
        args.node_speed = None
        node_speed_source = "只读/准备参数模式不发送路线"
    elif args.node_speed is None:
        args.node_speed = ROUTE_PARAMETERS[args.profile_name].get("节点速度")
        node_speed_source = f'配置 fixed_config.ROUTE_PARAMETERS["{args.profile_name}"]["节点速度"]'
    if args.node_speed is not None:
        if isinstance(args.node_speed, bool):
            parser.error("节点速度必须为有限正数，不能为布尔值")
        try:
            args.node_speed = float(args.node_speed)
        except (TypeError, ValueError):
            parser.error("节点速度必须为有限正数")
        if not math.isfinite(args.node_speed) or args.node_speed <= 0:
            parser.error("节点速度必须为有限正数")
    if not 0 <= args.round_trips <= 5:
        parser.error("--round-trips必须在0到5之间，0表示默认单程")
    if args.round_trips and (args.inspect_parameters or args.prepare_profile):
        parser.error("只读或准备参数模式不支持--round-trips")
    if args.profile_name != "return" and not (args.write_profile or args.keep_controller_parameters):
        parser.error("其他--profile-name需与--write-profile或--keep-controller-parameters一起使用")

    # 1. 定义起点编号、终点编号和终点坐标；起点坐标运行时读取。
    start_node_id = 2
    target_node_id = 28
    target_pose = NODE_28_POSE
    if args.return_to_start:
        start_node_id = 28
        target_node_id = 2
        target_pose = NODE_2_POSE

    # 2. 定义运动参数，直接使用定点配置里的return。
    return_parameters = dict(ROUTE_PARAMETERS[args.profile_name])
    expected_parameters = MotionProfile.from_mapping(return_parameters).as_table_values()
    selected_parameters = {}
    for assignment in args.write_parameters or []:
        try:
            address, value = assignment.split("=", 1)
            address = address.strip().upper().removeprefix("0X")
            value = float(value)
        except ValueError:
            parser.error(f"参数格式应为ADDRESS=VALUE：{assignment}")
        if address not in expected_parameters:
            parser.error(f"不支持的运动参数地址：{address}")
        if address in selected_parameters:
            parser.error(f"参数地址重复：{address}")
        if not math.isfinite(value) or value < 0:
            parser.error(f"0x{address}参数必须为有限非负数")
        selected_parameters[address] = value
    if not math.isfinite(args.parameter_settle_seconds) or not 0 <= args.parameter_settle_seconds <= 60:
        parser.error("--parameter-settle-seconds必须在0到60秒之间")
    if args.parameter_settle_seconds and not selected_parameters:
        parser.error("--parameter-settle-seconds需与--write-parameters一起使用")
    speed_target = expected_parameters["220"]
    limit_fields = (
        "current_max_autonav_v", "current_max_fv", "current_max_bv",
        "current_max_target_v", "io_area_stop_actived", "collisionWarning",
        "collisionwarning", "collision_shutdown_", "collision_type",
        "min_obs_slow_down_vel", "freedetect", "nav_model", "newpathget",
        "pathid", "result_index", "currentnodeindex", "currentpathsize",
        "error_theta", "error_y", "stop_reason", "stop_value", "stop_vel_pub",
    )
    print(f"路线：当前点{start_node_id}->{target_node_id}，直线类型0")
    print(f"终点坐标：{target_pose}")
    print(f"{args.profile_name}运动参数：{return_parameters}")
    if args.inspect_parameters:
        print("参数模式：只读检查。")
    elif args.keep_controller_parameters:
        print("参数模式：保留控制器当前参数。")
    elif args.rewrite_register:
        print(f"参数模式：只重写0x{args.rewrite_register}当前值，不更改参数数值。")
    elif args.force_rewrite_all:
        print("参数模式：强制重写全部十项return参数。")
    elif selected_parameters:
        print(f"参数模式：一个TABLE报文只写入{len(selected_parameters)}项：{selected_parameters}")
        print(f"写入成功后额外等待：{args.parameter_settle_seconds:g}s；其他参数不写。")
    elif args.write_profile:
        print("参数模式：完整逐项写十项并回读，最后单独写0x220并回读，共11次参数写入，无固定等待。")
    elif args.prepare_profile:
        print("参数模式：只准备其余九项return参数，不写0x220，不发送路线，结束后关闭连接。")
    else:
        print("参数模式：仅写入与return配置不同的参数，相同值跳过写入。")
    print("行驶期间读取0x40控制输出速度（float，m/s）；倒车按速度绝对值统计。")
    print("每程计时：调用路线下发至程序确认路线结束；含下发、启动确认及中途暂停，"
          "不含此前参数设置和结束后的回读；轮询会带来检测延迟。")
    print(f"节点速度来源：{node_speed_source}")
    if args.node_speed is not None:
        print(f"2F0实验：每程每节点（含终点）251前写{args.node_speed:g}，暂按float/4字节/m/s；定义待厂商确认。")
        print("实验同时读取0x20反馈速度，与0x40分别统计；两次读取存在时间差。")
    else:
        print("本次不向节点写入2F0；不代表清零控制器已有值。")
    if args.round_trips:
        print(f"连续往返：{args.round_trips}个来回，共{args.round_trips * 2}程；参数仅开始写一次，不换连接。")
        for leg_index in range(args.round_trips * 2):
            reverse = args.return_to_start != bool(leg_index % 2)
            print(f"第{leg_index + 1}程：{'28->2' if reverse else '2->28'}，直线类型0")
    if args.dry_run:
        if args.node_speed is not None:
            preview_start = NODE_2_POSE if start_node_id == 2 else NODE_28_POSE
            preview = build_route(
                [(start_node_id, preview_start, ROUTE_STRAIGHT),
                 (target_node_id, target_pose, ROUTE_STRAIGHT)],
                fork_height=0.0, verbose=False,
            )
            print("首程TABLE预览：起点使用示例坐标，货叉高度0仅为占位；后续每程同样逐节点插入2F0。")
            print(json.dumps({"cmd": "table", "command": "set",
                              "writes": add_node_speed(preview, args.node_speed)},
                             ensure_ascii=False, indent=2))
        print("干运行未连接车辆；起点坐标和货叉高度在实际运行时读取。")
        return

    ws = websocket.create_connection(args.websocket_url, timeout=TABLE_TIMEOUT)
    try:
        print("控制器现有参数（尚未写入）：")
        original_parameters = {}
        for address, requested in expected_parameters.items():
            actual = read_float_from_table(
                ws, address, timeout=MOTION_PARAMETER_READBACK_TIMEOUT,
            )
            original_parameters[address] = actual
            print(f"0x{address}：当前={actual:g}，{args.profile_name}配置={requested:g}")
        if args.inspect_parameters:
            speed = read_float_from_table(ws, "40", timeout=1.0)
            print(f"0x40当前速度：{speed:+.4f}m/s")
            state = get_control_state(ws, timeout=1.0)
            print(f"外部限速/控制状态：{ {key: state.get(key, '未提供') for key in limit_fields} }")
            print("只读检查完成：未写参数、未发送路线。")
            return

        wait_until_route_idle(ws, pause_on_emergency=True)
        wait_for_emergency_release(ws)

        if args.node_speed is not None:
            effective_limit = expected_parameters["220"]
            if args.keep_controller_parameters or args.rewrite_register:
                effective_limit = original_parameters["220"]
            elif selected_parameters:
                effective_limit = selected_parameters.get("220", original_parameters["220"])
            if not math.isfinite(effective_limit):
                raise RuntimeError("0x220当前参数不是有限值，未写参数、未发路线")

        if args.prepare_profile:
            for address, requested in expected_parameters.items():
                if address == "220":
                    continue
                wait_for_emergency_release(ws)
                write_table_float(ws, address, requested)
                actual = read_float_from_table(
                    ws, address, timeout=MOTION_PARAMETER_READBACK_TIMEOUT,
                )
                print(f"准备0x{address}：写入={requested:.9g}，回读={actual:.9g}")
                if not math.isfinite(actual) or not math.isclose(
                    actual, requested, rel_tol=0.0,
                    abs_tol=MOTION_PARAMETER_READBACK_TOLERANCE,
                ):
                    raise RuntimeError(f"0x{address}准备参数回读不一致")
            print("九项参数准备完成：未写0x220、未下发路线；关闭连接。")
            return

        # 3. 写入return参数，并核对控制器回读值。
        speed_written_this_run = False
        if args.keep_controller_parameters:
            speed_target = original_parameters["220"]
            print(f"保留控制器现有十项参数，本次不写{args.profile_name}参数；接下来仍会发送测试路线。")
        elif args.rewrite_register:
            speed_target = original_parameters["220"]
            address = args.rewrite_register
            original = read_float_from_table(
                ws, address, timeout=MOTION_PARAMETER_READBACK_TIMEOUT,
            )
            if not math.isfinite(original):
                raise RuntimeError(f"0x{address}当前参数不是有限值，不执行重写或路线")
            wait_for_emergency_release(ws)
            write_table_float(ws, address, original)
            speed_written_this_run = address == "220"
            actual = read_float_from_table(
                ws, address, timeout=MOTION_PARAMETER_READBACK_TIMEOUT,
            )
            print(f"单项重写0x{address}：原值={original:.9g}，写入={original:.9g}，回读={actual:.9g}")
            if not math.isclose(
                actual, original, rel_tol=0.0,
                abs_tol=MOTION_PARAMETER_READBACK_TOLERANCE,
            ):
                raise RuntimeError(f"0x{address}单项重写回读不一致")
            print("其余九项参数保持控制器当前值；接下来发送测试路线。")
        elif selected_parameters:
            if not all(math.isfinite(value) for value in original_parameters.values()):
                raise RuntimeError("控制器当前参数不是有限值，不执行写入或路线")
            expected_readback = {**original_parameters, **selected_parameters}
            speed_target = expected_readback["220"]
            writes = [
                {"address": address, "len": 4, "type": "float", "cmd": "write", "data": [value]}
                for address, value in selected_parameters.items()
            ]
            wait_for_emergency_release(ws)
            table_set(ws, writes)
            speed_written_this_run = "220" in selected_parameters
            print(f"TABLE写入成功：一个报文，{len(writes)}项参数。")
            if args.parameter_settle_seconds:
                print(f"等待{args.parameter_settle_seconds:g}s后核对参数并发送路线。")
                time.sleep(args.parameter_settle_seconds)
            for address, requested in expected_readback.items():
                wait_for_emergency_release(ws)
                actual = read_float_from_table(
                    ws, address, timeout=MOTION_PARAMETER_READBACK_TIMEOUT,
                )
                print(f"0x{address}参数核对：预期={requested:.9g}，回读={actual:.9g}")
                if not math.isclose(
                    actual, requested, rel_tol=0.0,
                    abs_tol=MOTION_PARAMETER_READBACK_TOLERANCE,
                ):
                    raise RuntimeError(f"0x{address}参数回读不一致")
        elif args.write_profile:
            from .fixed_main import _profile
            verification = _profile(ws, args.profile_name)
            speed_written_this_run = True
            for address, requested in verification["requested"].items():
                actual = verification["readback"][address]
                print(f"0x{address}参数核对：配置={requested:.9g}，回读={actual:.9g}")
            print(f"参数完整写入顺序：{verification['full_write_order']}")
            print(f"额外单写0x220核对：{verification['speed_refresh']}")
            print(f"参数准备耗时：{verification['preparation_duration_s']:.3f}s")
            print("定点参数核对完成：完整写十项后额外单写0x220；接下来只发送测试路线。")
        else:
            written_addresses = []

            def write_changed_parameter(connection, address, requested):
                wait_for_emergency_release(connection)
                current = read_float_from_table(
                    connection, address, timeout=MOTION_PARAMETER_READBACK_TIMEOUT,
                )
                if not math.isfinite(current):
                    raise RuntimeError(f"0x{address}当前参数不是有限值，不执行写入或路线")
                if not args.force_rewrite_all and math.isclose(
                    current, requested, rel_tol=0.0,
                    abs_tol=MOTION_PARAMETER_READBACK_TOLERANCE,
                ):
                    print(f"0x{address}：当前={current:.9g}，与配置一致，跳过写入")
                    return
                write_table_float(connection, address, requested)
                written_addresses.append(address)
                print(f"0x{address}：原值={current:.9g}，写入={requested:.9g}")

            profile = apply_motion_profile(
                ws, "return",
                config={"fixed_route_parameters": {"return": return_parameters}},
                writer=write_changed_parameter,
            )
            for address, requested in profile.as_table_values().items():
                wait_for_emergency_release(ws)
                actual = read_float_from_table(
                    ws, address, timeout=MOTION_PARAMETER_READBACK_TIMEOUT,
                )
                print(f"0x{address}参数核对：配置={requested:.9g}，回读={actual:.9g}")
                if not math.isclose(
                    actual, requested, rel_tol=0.0,
                    abs_tol=MOTION_PARAMETER_READBACK_TOLERANCE,
                ):
                    raise RuntimeError(f"0x{address}参数回读不一致")
            print(f"本次实际写入{len(written_addresses)}项参数：{written_addresses}")
            speed_written_this_run = "220" in written_addresses

        print("全局最大速度0x220：" + (
            "本次写入已收到成功回执并通过参数回读核对。" if speed_written_this_run
            else "本次沿用控制器已有值，未写入0x220；不能称为本次写入成功。"
        ))
        motion_target = min(speed_target, args.node_speed) if args.node_speed is not None else speed_target
        print(f"速度采样对比目标：{motion_target:g}m/s，采样容差±{SPEED_SAMPLE_TOLERANCE:g}m/s；"
              "参数回读与速度采样使用不同容差。")

        leg_count = args.round_trips * 2 if args.round_trips else 1
        leg_results = []
        leg_durations = []
        verification_results = []
        for leg_index in range(leg_count):
            if leg_index:
                start_node_id, target_node_id = target_node_id, start_node_id
                target_pose = NODE_28_POSE if target_node_id == 28 else NODE_2_POSE
            if args.round_trips:
                print(f"========== 第{leg_index + 1}/{leg_count}程：{start_node_id}->{target_node_id} ==========")
            wait_for_emergency_release(ws)
            pose = read_car_pose_from_ws(ws, context=f"{start_node_id}->{target_node_id}测试起点")
            start_pose = (pose["x"], pose["y"], pose["yaw"])
            fork_height = read_fork_height(ws)
            points = [
                (start_node_id, start_pose, ROUTE_STRAIGHT),
                (target_node_id, target_pose, ROUTE_STRAIGHT),
            ]
            print(f"起点{start_node_id}：{start_pose}")
            print(f"终点{target_node_id}：{target_pose}")
            print(f"保持当前货叉高度：{fork_height:.3f}m")
            print(f"本次最大速度设置：{speed_target:g}m/s")
            limit_checks = [check_speed_limit(ws, speed_target, "发路线前", required=True)]
            route = build_route(points, fork_height=fork_height, verbose=True)
            if args.node_speed is not None:
                route = add_node_speed(route, args.node_speed)
                print("2F0实验路线报文：" + json.dumps(
                    {"cmd": "table", "command": "set", "writes": route}, ensure_ascii=False,
                ))
            leg_started_at = time.monotonic()
            try:
                start_route(ws, route, pause_on_emergency=True, use_table_state=True)
            except (Exception, KeyboardInterrupt):
                elapsed = time.monotonic() - leg_started_at
                print(f"{start_node_id}->{target_node_id}启动未确认，已用时={elapsed:.3f}s；不计为完成用时。", flush=True)
                raise
            if args.node_speed is not None:
                print(f"本程含2F0={args.node_speed:g}的整包路线已获成功回执并启动；"
                      "尚无逐节点速度查询接口，不能据此证明每节点2F0内部值或实际采用情况。")
            speed_samples = []
            speed_read_failures = 0
            feedback_samples = []
            feedback_read_failures = 0
            sampling_started = time.monotonic()
            last_limit_read = None

            def record_speed(connection):
                nonlocal speed_read_failures, feedback_read_failures, last_limit_read
                if args.node_speed is not None:
                    try:
                        feedback = read_float_from_table(connection, "20", timeout=0.3)
                        if not math.isfinite(feedback):
                            raise ValueError("反馈速度不是有限数值")
                    except Exception as exc:
                        feedback_read_failures += 1
                        print(f"0x20反馈速度读取失败：{exc}")
                    else:
                        feedback_samples.append(feedback)
                        print(f"t={time.monotonic() - sampling_started:.2f}s，0x20反馈速度：{feedback:+.4f}m/s")
                try:
                    speed = read_float_from_table(connection, "40", timeout=0.3)
                    if not math.isfinite(speed):
                        raise ValueError("速度读数不是有限数值")
                except Exception as exc:
                    speed_read_failures += 1
                    print(f"0x40速度读取失败：{exc}")
                    return
                speed_samples.append(speed)
                print(
                    f"t={time.monotonic() - sampling_started:.2f}s，"
                    f"0x40当前速度：{speed:+.4f}m/s，"
                    f"采样最高速度：{max(abs(value) for value in speed_samples):.4f}m/s"
                )
                now = time.monotonic()
                if last_limit_read is None or now - last_limit_read >= 1.0:
                    try:
                        if last_limit_read is None:
                            actual = read_float_from_table(connection, "224", timeout=0.3)
                            print(f"路线启动后0x224：{actual:g}")
                        check = check_speed_limit(connection, speed_target, "路线启动后" if last_limit_read is None else "行驶中")
                        limit_checks.append(check)
                        if check["actual"] is not None:
                            print(f"路线启动后0x220：{check['actual']:g}")
                        state = get_control_state(connection, timeout=0.3)
                        print(f"行驶中外部限速/控制状态：{ {key: state.get(key, '未提供') for key in limit_fields} }")
                    except Exception as exc:
                        print(f"限速诊断读取失败：{exc}")
                    last_limit_read = time.monotonic()

            try:
                wait_until_stopped2(
                    ws, args.timeout, pause_on_emergency=True, route_started=True,
                    on_poll=record_speed,
                )
            except (Exception, KeyboardInterrupt):
                elapsed = time.monotonic() - leg_started_at
                print(f"{start_node_id}->{target_node_id}路线未确认完成，已用时={elapsed:.3f}s；不计为完成用时。", flush=True)
                raise
            leg_duration = time.monotonic() - leg_started_at
            leg_durations.append(leg_duration)
            print(f"{start_node_id}->{target_node_id}路线用时={leg_duration:.3f}s"
                  "（含路线下发和启动确认，至程序确认路线结束）。", flush=True)
            maximum_speed = max((abs(value) for value in speed_samples), default=None)
            if maximum_speed is not None:
                if maximum_speed >= motion_target:
                    speed_result = f"已采样到达到{motion_target:g}m/s"
                elif maximum_speed >= motion_target - SPEED_SAMPLE_TOLERANCE:
                    speed_result = f"已采样到接近{motion_target:g}m/s（与目标差值≤0.01m/s）"
                else:
                    speed_result = f"未采样到达到{motion_target:g}m/s"
                print(
                    f"速度统计：{len(speed_samples)}次有效采样，"
                    f"最高速度={maximum_speed:.4f}m/s；{speed_result}。"
                )
            else:
                print(f"没有有效的0x40速度采样，无法判断是否达到{motion_target:g}m/s。")
            leg_results.append((start_node_id, target_node_id, maximum_speed))
            if args.node_speed is not None:
                feedback_peak = max((abs(value) for value in feedback_samples), default=None)
                feedback_text = "无有效采样" if feedback_peak is None else f"最高速度={feedback_peak:.4f}m/s"
                print(f"本程0x40以上为控制输出统计；0x20反馈统计：{len(feedback_samples)}次有效采样，{feedback_text}；读取失败{feedback_read_failures}次。")
            if speed_read_failures:
                print(f"0x40读取失败{speed_read_failures}次，未读到的时段不计入统计。")
            print("速度为轮询采样，启动确认前及两次采样间的短时峰值可能未被记录。")
            for address, requested in expected_parameters.items():
                try:
                    actual = read_float_from_table(
                        ws, address, timeout=MOTION_PARAMETER_READBACK_TIMEOUT,
                    )
                    print(f"路线完成后0x{address}：当前={actual:g}，{args.profile_name}配置={requested:g}")
                except Exception as exc:
                    print(f"路线完成后0x{address}回读失败：{exc}")
            limit_checks.append(check_speed_limit(ws, speed_target, "路线完成后"))
            matched_count = sum(check["matched"] is True for check in limit_checks)
            mismatch_count = sum(check["matched"] is False for check in limit_checks)
            missing_count = sum(check["matched"] is None for check in limit_checks)
            parameter_result = (f"一致{matched_count}次、不一致{mismatch_count}次、读取失败{missing_count}次"
                                "（仅代表已读取时刻）")
            control_result = speed_sample_summary(speed_samples, motion_target)
            feedback_result = (speed_sample_summary(feedback_samples, motion_target)
                               if args.node_speed is not None else "未采集；本次只有0x40控制输出证据")
            verification_results.append((parameter_result, control_result, feedback_result))
            print(f"本程0x220核验汇总：{parameter_result}")
            print(f"本程0x40控制输出核验：{control_result}")
            print(f"本程0x20反馈核验：{feedback_result}")
            pose = read_car_pose_from_ws(ws, context=f"{start_node_id}->{target_node_id}测试完成")
            print(f"路线完成，实际位姿：{(pose['x'], pose['y'], pose['yaw'])}")
        if args.round_trips:
            print("========== 连续往返速度汇总 ==========")
            for leg_index, (start_id, target_id, peak) in enumerate(leg_results, start=1):
                peak_text = "无有效采样" if peak is None else f"最高速度={peak:.4f}m/s"
                print(f"第{leg_index}程 {start_id}->{target_id}：{peak_text}；用时={leg_durations[leg_index - 1]:.3f}s")
            print(f"已完成各程用时合计={sum(leg_durations):.3f}s（不含程间准备和回读）。")
            print("========== 参数与速度核验汇总 ==========")
            for leg_index, (parameter_result, control_result, feedback_result) in enumerate(verification_results, start=1):
                print(f"第{leg_index}程 0x220：{parameter_result}")
                print(f"  0x40控制输出：{control_result}")
                print(f"  0x20反馈：{feedback_result}")
    finally:
        ws.close()


if __name__ == "__main__":
    main()
