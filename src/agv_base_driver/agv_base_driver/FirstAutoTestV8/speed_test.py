# -*- coding: utf-8 -*-
"""独立三点速度验证，兼容 Python 3.7+。

    python speed_test.py --dry-run                 # 查看点位和速度参数
    python speed_test.py --inspect-parameters      # 只读取车辆现有参数
    python speed_test.py                           # 实车运行一次 30 -> 31 -> 32
    python speed_test.py --url ws://192.168.31.7:6060

复用板卡上 FirstAutoTestV8 已有的 websocket 依赖，使用同一个 Python 环境即可，无需重复安装。
启动前把车停在30点附近；本程序不自动驶往起点。
30->31为直线，31->32为直线圆弧混合，31是中间点，一次下发整段路线。
坐标/距离单位m，线速度m/s，yaw弧度；保持读取到的当前货叉高度。
速度/参数协议参考 FirstAutoTestV8 和 nav_fixed_pickup，不依赖这两个项目。
0x40是实际线速度；0x224=0.65是最大舵角时的线速度上限，并非混合段恒速。
运行记录保存到本文件旁的logs目录，包含CSV速度采样及JSONL参数/状态/汇总。
"""

import argparse
import csv
import json
import math
import re
import sys
import time
from datetime import datetime
from pathlib import Path


DEFAULT_URL = "ws://192.168.31.7:6060"
RETURN_PARAMETERS = {
    "最大速度": 1.5, "最大转向角时线速度": 0.65,
    "基本加速度": 2.0, "基本减速度": 2.0,
    "舵轮加速度": 1.0, "最大减速距离": 1.2,
    "一级减速距离": 1.2, "一级减速速度": 0.5,
    "二级减速距离": 0.3, "二级减速速度": 0.0,
}
PARAMETER_REGISTERS = (
    ("最大速度", "220"), ("最大转向角时线速度", "224"),
    ("基本加速度", "600"), ("基本减速度", "604"),
    ("舵轮加速度", "608"), ("最大减速距离", "60C"),
    ("一级减速距离", "610"), ("一级减速速度", "614"),
    ("二级减速距离", "618"), ("二级减速速度", "61C"),
)
# 路线类型写在出边起点：0=直线，2=直线圆弧混合；末点类型无出边。
POINTS = (
    (30, (-14.449, -0.893744, 0.0121285), 0),
    (31, (-3.80241, -0.600219, 0.00718174), 2),
    (32, (0.263848, 3.55571, 1.53764), 0),
)
PARAMETER_TOLERANCE = 1e-5
PRE_SPEED_SETTLE_SECONDS = 2.0
POST_SPEED_SETTLE_SECONDS = 2.0
START_TIMEOUT_SECONDS = 8.0
START_POSITION_TOLERANCE_M = 0.30
START_YAW_TOLERANCE_RAD = math.radians(10.0)
STOP_SPEED_TOLERANCE_M_S = 0.03
LIMIT_FIELDS = (
    "current_max_autonav_v", "current_max_fv", "current_max_bv",
    "current_max_target_v", "io_area_stop_actived", "collisionWarning",
    "collisionwarning", "error_theta", "error_y", "stop_reason",
)


def address_key(address):
    if isinstance(address, int) and not isinstance(address, bool):
        return address
    text = str(address).strip().lower()
    if text.startswith("0x"):
        text = text[2:]
    if text.endswith("h"):
        text = text[:-1]
    try:
        return int(text, 16)
    except ValueError:
        return None


def check_result(reply, operation, required=False):
    success_seen = False
    for key in ("code", "status"):
        if key in reply:
            value = reply[key]
            success = not isinstance(value, bool) and value in (0, "0")
            success_seen = success_seen or success
            if value not in (None, "") and not success:
                raise RuntimeError("{}失败：{}".format(operation, reply))
    if required and not success_seen:
        raise RuntimeError("{}没有明确的成功回执：{}".format(operation, reply))


class TableClient:
    """一个串行连接；写请求仅发送一次，只对明确的读取code=-1有限重试。"""

    def __init__(self, url, timeout=1.0):
        self.url, self.timeout, self.ws = url, timeout, None

    def open(self):
        try:
            import websocket
        except ImportError as exc:
            raise RuntimeError("当前Python环境无法导入websocket，请使用板卡上运行FirstAutoTestV8的同一个Python解释器") from exc
        self.ws = websocket.create_connection(self.url, timeout=self.timeout)

    def close(self):
        if self.ws is not None:
            self.ws.close()
            self.ws = None

    def request(self, payload, matches, timeout=None):
        timeout = self.timeout if timeout is None else timeout
        deadline = time.monotonic() + timeout
        self.ws.settimeout(timeout)
        self.ws.send(json.dumps(payload, ensure_ascii=False))
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("等待{}响应超时".format(payload.get("cmd")))
            self.ws.settimeout(remaining)
            raw = self.ws.recv()
            if not raw:
                raise ConnectionError("WebSocket连接已关闭")
            try:
                reply = json.loads(raw)
            except (ValueError, TypeError):
                continue
            if isinstance(reply, dict) and matches(reply):
                return reply

    def read_values(self, address, length, value_type):
        wanted = address_key(address)

        def matches(reply):
            if reply.get("cmd") != "table_reads_result":
                return False
            rows = reply.get("data", [])
            keys = [address_key(row.get("address")) for row in rows
                    if isinstance(row, dict)] if isinstance(rows, list) else []
            return wanted in keys or not keys

        payload = {"cmd": "table", "command": "get", "reads": [
            {"address": address, "len": length, "type": value_type, "cmd": "read"}
        ]}
        deadline = time.monotonic() + self.timeout
        for attempt in range(4):
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("读取0x{}超时".format(address))
            reply = self.request(payload, matches, remaining)
            if reply.get("code") in (-1, "-1") and attempt < 3:
                continue
            check_result(reply, "读取0x{}".format(address), required=True)
            rows = reply.get("data", [])
            for row in rows if isinstance(rows, list) else []:
                if isinstance(row, dict) and address_key(row.get("address")) == wanted:
                    values = row.get("value", row.get("data"))
                    if isinstance(values, (list, tuple)) and values:
                        return values
            raise RuntimeError("读取0x{}返回空值或缺少目标地址：{}".format(address, reply))

    def read_float(self, address):
        value = float(self.read_values(address, 4, "float")[0])
        if not math.isfinite(value):
            raise RuntimeError("0x{}返回非有限值".format(address))
        return value

    def read_u8(self, address):
        raw = self.read_values(address, 1, "uint8")[0]
        value = int(raw)
        if isinstance(raw, bool) or float(raw) != value or not 0 <= value <= 255:
            raise RuntimeError("0x{}返回无效uint8：{}".format(address, raw))
        return value

    def read_pose(self):
        values = self.read_values("100", 12, "float")
        if len(values) < 3:
            raise RuntimeError("0x100位姿数据不完整")
        pose = tuple(float(value) for value in values[:3])
        if not all(math.isfinite(value) for value in pose):
            raise RuntimeError("0x100位姿包含非有限值")
        return pose

    def read_state(self, control=False, timeout=None):
        command = "getControlState" if control else "getAgvStatus"
        result = "controlState_result" if control else "agvStatus_result"
        reply = self.request({"cmd": command}, lambda item: item.get("cmd") == result, timeout)
        check_result(reply, command)
        data = reply.get("data")
        if not isinstance(data, dict) or not data:
            raise RuntimeError("{}返回无效状态：{}".format(command, reply))
        return data

    def write(self, writes):
        reply = self.request({"cmd": "table", "command": "set", "writes": writes},
                             lambda item: item.get("cmd") in (
                                 "table_write_result", "table_writes_result", "table_set_result"
                             ) or item.get("type") == "table_set_result")
        check_result(reply, "TABLE写入", required=True)

    def write_float(self, address, value):
        self.write([{"address": address, "len": 4, "type": "float",
                     "cmd": "write", "data": [float(value)]}])

    def emergency_stop(self):
        reply = self.request({"cmd": "softScram", "data": True},
                             lambda item: item.get("cmd") == "softScram_result")
        check_result(reply, "软急停", required=True)


def build_route(fork_height):
    writes = []
    for index, (node_id, pose, route_type) in enumerate(POINTS):
        point_type = 0 if index == 0 else (3 if index == len(POINTS) - 1 else 1)
        # 24c的len=32以及每点最后提交251，均沿用两个参考项目的编码。
        writes.extend([
            {"address": "24c", "len": 32, "type": "int32", "data": [node_id]},
            {"address": "260", "len": 16, "type": "float", "data": list(pose) + [fork_height]},
            {"address": "257", "len": 1, "type": "int8", "data": [6]},
            {"address": "256", "len": 1, "type": "int8", "data": [point_type]},
            {"address": "253", "len": 1, "type": "int8", "data": [route_type]},
            {"address": "290", "len": 16, "type": "string", "data": [""]},
            {"address": "251", "len": 1, "type": "int8", "data": [index]},
        ])
    return writes


def error_info(status):
    """沿用nav_fixed_pickup的状态解析，未知错误文本也阻止运动。"""
    codes, unknown = set(), []

    def collect(value):
        if value is None or value is False or value == {}:
            return
        if isinstance(value, (list, tuple)):
            for item in value:
                collect(item)
        elif isinstance(value, (int, float)) and not isinstance(value, bool):
            if math.isfinite(value) and value == int(value):
                if value != 0:
                    codes.add(int(value))
            else:
                unknown.append(repr(value))
        elif isinstance(value, str):
            text = value.strip()
            if not text or text in ("None", "null"):
                return
            try:
                decoded = json.loads(text)
            except ValueError:
                decoded = text
            if not isinstance(decoded, str) or decoded != text:
                collect(decoded)
            elif re.fullmatch(r"[\d\s,;\[\]+-]+", text):
                codes.update(int(item) for item in re.findall(r"[+-]?\d+", text) if int(item))
            else:
                unknown.append(text)
        else:
            unknown.append(repr(value))

    collect(status.get("errorcode"))
    collect(status.get("errcode"))
    return codes, unknown


def flag(value):
    return value is True or str(value).strip().lower() in ("true", "1")


def pose_error(actual, target):
    return (math.hypot(actual[0] - target[0], actual[1] - target[1]),
            abs(math.atan2(math.sin(actual[2] - target[2]), math.cos(actual[2] - target[2]))))


class RunLog:
    def __init__(self):
        directory = Path(__file__).resolve().parent / "logs"
        directory.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        self.path = directory / (stamp + ".jsonl")
        self.csv_path = directory / (stamp + "_speed.csv")
        self.file = self.path.open("w", encoding="utf-8")
        try:
            self.csv_file = self.csv_path.open("w", newline="", encoding="utf-8-sig")
        except Exception:
            self.file.close()
            raise
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow(["elapsed_s", "speed_m_s", "abs_speed_m_s", "peak_m_s"])
        self.count, self.peak, self.first_t, self.last_t = 0, None, None, None
        self.max_sample_gap = 0.0
        self.started_at = None

    def record(self, event, **values):
        values.update(event=event, time=datetime.now().isoformat(timespec="milliseconds"))
        self.file.write(json.dumps(values, ensure_ascii=False) + "\n")
        self.file.flush()

    def message(self, message):
        print(message, flush=True)
        self.record("message", text=message)

    def sample(self, speed):
        elapsed = time.monotonic() - self.started_at
        self.count += 1
        self.peak = max(self.peak or 0.0, abs(speed))
        if self.first_t is None:
            self.first_t = elapsed
        if self.last_t is not None:
            self.max_sample_gap = max(self.max_sample_gap, elapsed - self.last_t)
        self.last_t = elapsed
        self.csv_writer.writerow(["{:.6f}".format(elapsed), speed, abs(speed), self.peak])
        self.csv_file.flush()
        self.record("speed", elapsed_s=elapsed, speed_m_s=speed, peak_m_s=self.peak)
        print("t={:.2f}s  实际速度={:+.4f}m/s  采样最高={:.4f}m/s".format(
            elapsed, speed, self.peak), flush=True)

    def summarize(self, completed, error=None):
        target = RETURN_PARAMETERS["最大速度"]
        if self.peak is None:
            result = "没有有效速度采样"
        elif self.peak >= target - PARAMETER_TOLERANCE:
            result = "已采样到达到设置速度{}m/s".format(target)
        elif self.peak >= target - 0.01:
            result = "已采样到接近{}m/s（差值不超过0.01m/s）".format(target)
        else:
            result = "未采样到达到{}m/s".format(target)
        print("路线{}；{}。有效采样{}次，最高速度={}m/s。".format(
            "完成" if completed else "未完成", result, self.count,
            "无" if self.peak is None else "{:.4f}".format(self.peak)), flush=True)
        print("速度为轮询采样，短时峰值可能漏记；参数回读一致不代表实车已达到设置速度。", flush=True)
        self.record("summary", route_completed=completed, error=error,
                    sample_count=self.count, peak_m_s=self.peak, target_m_s=target,
                    first_sample_elapsed_s=self.first_t, max_sample_gap_s=self.max_sample_gap,
                    speed_result=result)

    def close(self):
        try:
            self.file.close()
        finally:
            self.csv_file.close()


class SpeedTest:
    def __init__(self, client, log, interval, timeout):
        self.client, self.log, self.interval, self.timeout = client, log, interval, timeout
        self.route_may_run = False
        self.ever_running = False

    def ready_status(self):
        status = self.client.read_state()
        paused_at = None
        while True:
            codes, unknown = error_info(status)
            emergency = (flag(status.get("emgstop")) or flag(status.get("emgStop"))
                         or bool(codes & {10001, 10003}))
            if not emergency:
                break
            if paused_at is None:
                paused_at = time.monotonic()
                self.log.message("检测到急停，暂停等待计时；解除后等待控制器的原任务恢复。")
            time.sleep(self.interval)
            status = self.client.read_state()
        paused = 0.0 if paused_at is None else time.monotonic() - paused_at
        if paused:
            self.log.message("急停已解除，继续检查原任务。")
        if unknown or (codes and (codes != {60001} or self.ever_running)):
            raise RuntimeError("控制器错误状态：{}".format(status))
        if any(flag(status.get(key)) for key in ("wheellock", "wheelLock", "issoftpause")):
            raise RuntimeError("控制器轮锁或软暂停：{}".format(status))
        return status, paused

    def check_deviation(self):
        value = self.client.read_u8("212")
        if value != 0:
            raise RuntimeError("路线脱离：0x212={}".format(value))

    def ensure_idle(self):
        deadline = time.monotonic() + START_TIMEOUT_SECONDS
        while time.monotonic() < deadline:
            _, paused = self.ready_status()
            deadline += paused
            self.check_deviation()
            if self.client.read_u8("211") == 0:
                return
            time.sleep(self.interval)
        raise TimeoutError("上一条路线未结束，未修改参数或覆盖路线")

    def check_start(self):
        pose = self.client.read_pose()
        distance, angle = pose_error(pose, POINTS[0][1])
        speed = self.client.read_float("40")
        self.log.record("start_check", actual_pose=pose, distance_m=distance,
                        yaw_error_rad=angle, speed_m_s=speed)
        if (distance > START_POSITION_TOLERANCE_M or angle > START_YAW_TOLERANCE_RAD
                or abs(speed) > STOP_SPEED_TOLERANCE_M_S):
            raise RuntimeError("请先将车停在30点附近：距离{:.3f}m（允许0.30m），"
                               "航向差{:.1f}°（允许10°），速度{:.3f}m/s".format(
                                   distance, math.degrees(angle), speed))

    def settle(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            _, paused = self.ready_status()
            deadline += paused
            time.sleep(min(self.interval, max(0.0, deadline - time.monotonic())))

    def read_parameters(self, event):
        values = {}
        for name, address in PARAMETER_REGISTERS:
            actual = self.client.read_float(address)
            values[address] = actual
            self.log.message("{} 0x{}：当前={:.9g}，设定={:g}".format(
                name, address, actual, RETURN_PARAMETERS[name]))
        self.log.record(event, registers=values)
        return values

    def apply_parameters(self, current):
        expected = {address: RETURN_PARAMETERS[name] for name, address in PARAMETER_REGISTERS}

        def verify(address):
            self.ready_status()
            actual = self.client.read_float(address)
            self.log.record("parameter_readback", address=address,
                            expected=expected[address], actual=actual)
            if not math.isclose(actual, expected[address], rel_tol=0.0, abs_tol=PARAMETER_TOLERANCE):
                raise RuntimeError("参数0x{}回读不一致：设定{}，实际{}".format(
                    address, expected[address], actual))

        changed = []
        for _, address in PARAMETER_REGISTERS[1:]:
            self.ready_status()
            if math.isclose(current[address], expected[address], rel_tol=0.0,
                            abs_tol=PARAMETER_TOLERANCE):
                continue
            self.client.write_float(address, expected[address])
            self.log.record("parameter_written", address=address, value=expected[address])
            verify(address)
            changed.append(address)
        if changed:
            self.settle(PRE_SPEED_SETTLE_SECONDS)
        self.ready_status()
        # 最大速度始终最后单独写入，避免重复写入其他相同参数影响速度对照。
        self.client.write_float("220", expected["220"])
        self.log.record("parameter_written", address="220", value=expected["220"])
        self.settle(POST_SPEED_SETTLE_SECONDS)
        for _, address in PARAMETER_REGISTERS:
            verify(address)
        self.log.message("十项速度参数全部回读一致；更新其他参数{}项，最后单独写220=1.5。".format(len(changed)))

    def limit_diagnostic(self):
        try:
            state = self.client.read_state(control=True, timeout=min(self.client.timeout, 0.3))
        except Exception as exc:
            self.log.record("limit_read_failed", error=str(exc))
            return
        self.log.record("control_state", elapsed_s=None if self.log.started_at is None else
                        time.monotonic() - self.log.started_at, state=state)
        self.log.message("外部限速/控制状态：{}".format(
            {key: state.get(key, "未提供") for key in LIMIT_FIELDS}))

    def run(self):
        self.ensure_idle()
        self.check_start()
        current = self.read_parameters("parameters_before")
        self.apply_parameters(current)
        self.ensure_idle()
        self.check_start()
        fork_height = self.client.read_float("28")
        if fork_height < 0:
            raise RuntimeError("读取的货叉高度为负数，未发送路线")
        writes = build_route(fork_height)
        self.log.record("route", points=POINTS, fork_height_m=fork_height, writes=writes)
        self.limit_diagnostic()
        self.ready_status()
        self.client.write(writes)
        self.ready_status()
        self.log.message("下发30→31→32，保持货叉高度{:.3f}m；开始采集0x40实际速度。".format(fork_height))
        self.log.started_at = time.monotonic()
        # 在启动写入之前置位：启动已执行但回执丢失时，也必须尝试停车。
        self.route_may_run = True
        self.client.write([{"address": "250", "len": 1, "type": "int8", "data": [1]}])
        start_deadline = self.log.started_at + START_TIMEOUT_SECONDS
        route_deadline = self.log.started_at + self.timeout
        running_seen = False
        last_diagnostic = self.log.started_at
        last_pose_read = self.log.started_at
        last_motion = None
        while time.monotonic() < route_deadline:
            loop_started = time.monotonic()
            status, paused = self.ready_status()
            if paused:
                route_deadline += paused
                start_deadline = time.monotonic() + START_TIMEOUT_SECONDS
                running_seen = False
            self.log.sample(self.client.read_float("40"))
            self.check_deviation()
            motion = self.client.read_u8("211")
            if motion != last_motion:
                self.log.record("motion_state", value=motion, status=status)
                last_motion = motion
            if motion != 0:
                if not running_seen:
                    self.log.message("已确认路线运行：0x211={}。".format(motion))
                running_seen = self.ever_running = True
            elif running_seen:
                _, paused = self.ready_status()
                if paused:
                    route_deadline += paused
                    start_deadline = time.monotonic() + START_TIMEOUT_SECONDS
                    running_seen = False
                    continue
                self.check_deviation()
                # 终点和诊断读取也属于运行核对，期间急停不能被判为成功。
                self.limit_diagnostic()
                self.read_parameters("parameters_after")
                actual_pose = self.client.read_pose()
                final_speed = self.client.read_float("40")
                self.log.sample(final_speed)
                _, paused = self.ready_status()
                if paused:
                    route_deadline += paused
                    start_deadline = time.monotonic() + START_TIMEOUT_SECONDS
                    running_seen = False
                    continue
                self.check_deviation()
                if self.client.read_u8("211") != 0 or abs(final_speed) > STOP_SPEED_TOLERANCE_M_S:
                    time.sleep(self.interval)
                    continue
                distance, angle = pose_error(actual_pose, POINTS[-1][1])
                self.log.record("arrival", actual_pose=actual_pose, target_pose=POINTS[-1][1],
                                position_error_m=distance, yaw_error_rad=angle)
                self.log.message("路线运行后回到0x211=0；32点位置误差{:.3f}m，航向误差{:.2f}°。".format(
                    distance, math.degrees(angle)))
                self.route_may_run = False
                return
            if not running_seen and time.monotonic() >= start_deadline:
                raise TimeoutError("未观察到0x211非0，路线未确认启动/恢复")
            now = time.monotonic()
            if now - last_pose_read >= 0.5:
                self.log.record("pose", elapsed_s=now - self.log.started_at, pose=self.client.read_pose())
                last_pose_read = time.monotonic()
            if now - last_diagnostic >= 1.0:
                self.limit_diagnostic()
                last_diagnostic = time.monotonic()
            time.sleep(max(0.0, self.interval - (time.monotonic() - loop_started)))
        raise TimeoutError("在{}秒有效等待时间内路线未完成".format(self.timeout))


def best_effort_record(log, event, **values):
    """失败清理阶段的日志错误不覆盖原异常，也不影响停车命令。"""
    if log is not None:
        try:
            log.record(event, **values)
        except Exception as exc:
            print("错误处理期间记录日志失败：{}".format(exc), file=sys.stderr, flush=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description="独立速度验证：30→31直线，31→32直线圆弧混合，只跑一趟")
    parser.add_argument("--url", default=DEFAULT_URL, help="TABLE WebSocket地址")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--dry-run", action="store_true", help="查看配置和路线，不连接车辆")
    modes.add_argument("--inspect-parameters", action="store_true", help="只读参数/速度/位姿，不发路线")
    parser.add_argument("--timeout", type=float, default=120.0, help="路线超时秒数，不计急停暂停时间，默认120")
    parser.add_argument("--interval", type=float, default=0.1, help="采样轮询最小周期秒数，默认0.1；实际周期受查询耗时影响")
    parser.add_argument("--request-timeout", type=float, default=1.0, help="单次请求超时秒数，默认1")
    args = parser.parse_args(argv)
    for name in ("timeout", "interval", "request_timeout"):
        value = getattr(args, name)
        if not math.isfinite(value) or value <= 0:
            parser.error("{}必须为有限正数".format(name))
    if args.timeout < START_TIMEOUT_SECONDS:
        parser.error("--timeout必须至少为8秒")
    print("路线：30→31直线（0），31→32直线圆弧混合（2）；一次下发，不在31结束任务。")
    for node_id, pose, route_type in POINTS:
        print("点{}：{}，出边路型={}".format(node_id, pose, route_type))
    print("return速度参数：{}".format(RETURN_PARAMETERS))
    print("连接地址：{}".format(args.url))
    if args.dry_run:
        print("预览完成，未连接车辆。")
        return 0

    client = TableClient(args.url, args.request_timeout)
    log, test, completed, error, exit_code = None, None, False, None, 0
    try:
        log = RunLog()
        log.record("configuration", url=args.url, points=POINTS, parameters=RETURN_PARAMETERS,
                   interval_s=args.interval, route_timeout_s=args.timeout,
                   mode="inspect" if args.inspect_parameters else "run")
        client.open()
        test = SpeedTest(client, log, args.interval, args.timeout)
        if args.inspect_parameters:
            test.read_parameters("parameters_inspected")
            log.record("inspection", speed_m_s=client.read_float("40"), pose=client.read_pose(),
                       status=client.read_state())
            test.limit_diagnostic()
            log.message("只读检查完成，未写参数、未发送路线；当前速度/位姿已保存到JSONL。")
        else:
            test.run()
            completed = True
    except (Exception, KeyboardInterrupt) as exc:
        error = "Ctrl+C中断" if isinstance(exc, KeyboardInterrupt) else str(exc)
        exit_code = 130 if isinstance(exc, KeyboardInterrupt) else 1
        print("测试中止：{}".format(error), file=sys.stderr, flush=True)
        if test is not None and test.route_may_run:
            try:
                client.emergency_stop()
            except Exception as stop_exc:
                print("软急停未确认：{}；请现场确认车辆已停止。".format(stop_exc), file=sys.stderr, flush=True)
                best_effort_record(log, "soft_stop_unconfirmed", error=str(stop_exc))
            else:
                print("软急停已收到成功回执，本次路线测试结束。", flush=True)
                best_effort_record(log, "soft_stop_acknowledged")
        best_effort_record(log, "failure", error=error)
    finally:
        try:
            client.close()
        except Exception as close_exc:
            print("关闭连接失败：{}".format(close_exc), file=sys.stderr, flush=True)
            exit_code = exit_code or 1
        if log is not None:
            try:
                if not args.inspect_parameters:
                    log.summarize(completed, error)
            except Exception as log_exc:
                print("保存速度汇总失败：{}".format(log_exc), file=sys.stderr, flush=True)
                exit_code = exit_code or 1
            finally:
                try:
                    log.close()
                except Exception as close_exc:
                    print("关闭日志失败：{}".format(close_exc), file=sys.stderr, flush=True)
                    exit_code = exit_code or 1
                print("状态/参数/汇总：{}\n速度CSV：{}".format(log.path, log.csv_path))
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
