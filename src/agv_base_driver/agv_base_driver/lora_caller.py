#!/usr/bin/env python3
"""AW-P43RE Modbus RTU 通讯；直接使用 9600/8N1、接收器站号 1。

协议来源：LoRa接收器P43RE使用手册 V1.4，第 6–7 页。
运行：sudo /usr/bin/python3 lora_caller.py --once
默认 /dev/ttyS5，GPIO136：1发送、0接收。
默认只轮询，不修改设备参数、不写按钮、不触发底盘运动。
"""

import argparse
import array
from collections import Counter
from dataclasses import asdict, dataclass, replace
import errno
import fcntl
import json
import math
import os
import select
import struct
import sys
import termios
import threading
import time
from datetime import datetime
from zoneinfo import ZoneInfo

BAUDRATE = 9600
STATION = 1
DEFAULT_CALLER = 2  # 现场无线呼叫器ID；与接收器Modbus站号1相互独立。
PORT = '/dev/ttyS5'
DIRECTION_GPIO = '/sys/class/gpio/gpio136/value'
FRAME_GAP_S = 3.5 * 11 / BAUDRATE


class ProtocolError(IOError):
    """响应帧与请求或 Modbus RTU 校验不一致。"""


class ModbusException(ProtocolError):
    def __init__(self, function, exception_code):
        self.function = function
        self.exception_code = exception_code
        super().__init__(f'Modbus 异常：功能码 0x{function:02X}，异常码 0x{exception_code:02X}')


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def rtu_frame(payload):
    # 标准 RTU 线上顺序是 CRC 低字节在前；手册示例也遵循此顺序。
    return payload + struct.pack('<H', crc16(payload))


def _integer(value, minimum, maximum, label):
    if isinstance(value, bool) or not isinstance(value, int) or not minimum <= value <= maximum:
        raise ValueError(f'{label} 必须为 {minimum}–{maximum} 的整数')
    return value


def _span(address, count, maximum):
    _integer(address, 0, 65535, '寄存器地址')
    _integer(count, 1, maximum, '寄存器数量')
    if address + count > 65536:
        raise ValueError('寄存器范围超过 65535')


class SerialPort:
    """Linux 原生串口，无需安装 pyserial；打开时即设为 9600/8N1。"""

    def __init__(self, port):
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        self._saved = None
        try:
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            self._saved = termios.tcgetattr(self.fd)
            attrs = termios.tcgetattr(self.fd)
            attrs[:6] = [0, 0, termios.CLOCAL | termios.CREAD | termios.CS8,
                         0, termios.B9600, termios.B9600]
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        except BaseException:
            self.close()
            raise

    def discard_input(self):
        termios.tcflush(self.fd, termios.TCIFLUSH)

    def write(self, data, deadline):
        self._write_started = time.monotonic()
        self._write_size = len(data)
        while data:
            remaining = deadline - time.monotonic()
            if remaining <= 0 or not select.select([], [self.fd], [], remaining)[1]:
                raise TimeoutError('串口发送超时')
            try:
                count = os.write(self.fd, data)
            except BlockingIOError:
                continue
            if count <= 0:
                raise ConnectionError('串口发送失败')
            data = data[count:]

    def drain(self, deadline):
        # DW APB UART 支持读取 TEMT：等FIFO和移位寄存器都空后立即切回接收。
        # 收发切换以硬件状态为准，不在发送完成后额外 sleep。
        pending = array.array('i', [0])
        status = array.array('i', [0])
        # 8字节请求约8.33ms：前段让出CPU，仅末尾检查TEMT。
        # 此等待只是降低CPU占用，真正完成仍必须由硬件TEMT确认。
        now = time.monotonic()
        wire_time = getattr(self, '_write_size', 0) * 10 / BAUDRATE
        early_wait = wire_time - 0.0023 - (now - getattr(self, '_write_started', now))
        if early_wait > 0:
            time.sleep(min(early_wait, max(0, deadline - time.monotonic())))
        spin_until = time.monotonic() + 0.02
        while time.monotonic() < deadline:
            fcntl.ioctl(self.fd, termios.TIOCOUTQ, pending, True)
            if pending[0] == 0:
                try:
                    fcntl.ioctl(self.fd, termios.TIOCSERGETLSR, status, True)
                except OSError as exc:
                    if exc.errno not in (errno.ENOTTY, errno.EINVAL):
                        raise
                    # 伪终端/不提供LSR的串口采用标准 drain。RK3576不走此分支。
                    termios.tcdrain(self.fd)
                    return
                if status[0] & termios.TIOCSER_TEMT:
                    return
            # RK3576实测短sleep会被调度拉长到数毫秒，导致丢失响应帧头。
            # 仅在发送末尾的20ms窗口内紧密检查TEMT；超出窗口再让出CPU。
            if time.monotonic() >= spin_until:
                time.sleep(0.0001)
        raise TimeoutError('等待串口发送完成超时')

    def read_some(self, deadline):
        remaining = deadline - time.monotonic()
        if remaining <= 0 or not select.select([self.fd], [], [], remaining)[0]:
            return b''
        try:
            data = os.read(self.fd, 512)
        except BlockingIOError:
            return b''
        if not data:
            raise ConnectionError('串口已断开')
        return data

    def close(self):
        if self.fd is not None:
            try:
                if self._saved is not None:
                    termios.tcsetattr(self.fd, termios.TCSANOW, self._saved)
            except (OSError, termios.error):
                pass
            finally:
                os.close(self.fd)
                self.fd = None


class DirectionGPIO:
    """GPIO136：1发送，0接收；复用已打开的句柄缩短切换延迟。"""

    def __init__(self, path):
        direction = os.path.join(os.path.dirname(path), 'direction')
        with open(direction, encoding='ascii') as stream:
            if stream.read().strip() != 'out':
                raise ValueError(f'{direction} 必须已配置为 out')
        self.fd = os.open(path, os.O_WRONLY)
        try:
            self.set_transmit(False)
        except BaseException:
            os.close(self.fd)
            self.fd = None
            raise

    def set_transmit(self, enabled):
        os.lseek(self.fd, 0, os.SEEK_SET)
        if os.write(self.fd, b'1' if enabled else b'0') != 1:
            raise IOError('GPIO136 收发方向切换失败')

    def close(self):
        if self.fd is not None:
            try:
                self.set_transmit(False)
            finally:
                os.close(self.fd)
                self.fd = None


@dataclass(frozen=True)
class ButtonState:
    number: int
    value: int       # 0 未按下，1 短按，2 长按
    light: int       # 0 熄灭，1 常亮，2 闪烁


@dataclass(frozen=True)
class CallerState:
    caller: int
    device_id: int
    online: bool
    battery_percent: int
    buttons: tuple


class LoRaCaller:
    """接收器站号固定为 1；caller 是独立的呼叫器编号。"""

    def __init__(self, port=PORT, *, timeout=1.0, direction_gpio=DIRECTION_GPIO, read_retries=2, gpio_prepare=None):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('timeout 必须是正的有限数值')
        _integer(read_retries, 0, 10, '读重试次数')
        self.timeout = timeout
        self.read_retries = read_retries
        self.stats = Counter()
        self.last_trace = {}
        self.last_attempts = []
        self._lock = threading.Lock()
        self._last_activity = time.monotonic()
        self.serial = SerialPort(port)
        self.direction = None
        try:
            if direction_gpio is not None:
                if gpio_prepare is not None:
                    gpio_prepare(direction_gpio)
                self.direction = DirectionGPIO(direction_gpio)
        except BaseException:
            self.serial.close()
            raise

    def _receive(self, function, body, expected_count, deadline):
        buffer = bytearray()
        received = bytearray()
        last_error = None
        discarded = 0
        checked = set()
        while True:
            # 从噪声/残帧中重新找完整匹配帧；仅接受站号、功能、长度、CRC均正确的响应。
            for start in range(max(0, len(buffer) - 1)):
                if start in checked:
                    continue
                if buffer[start] != STATION or buffer[start + 1] not in (function, function | 0x80):
                    continue
                exception = buffer[start + 1] == function | 0x80
                if exception:
                    length = 5
                elif function == 0x03:
                    if len(buffer) <= start + 2:
                        continue
                    if buffer[start + 2] != expected_count * 2:
                        last_error = '响应寄存器数量不符'
                        continue
                    length = 5 + expected_count * 2
                else:
                    length = 8
                if len(buffer) < start + length:
                    continue
                checked.add(start)
                response = bytes(buffer[start:start + length])
                if crc16(response[:-2]) != int.from_bytes(response[-2:], 'little'):
                    self.stats['crc_rejected'] += 1
                    last_error = '响应 CRC 校验失败'
                    continue
                if not exception and function != 0x03 and response[2:6] != body[:4]:
                    last_error = '写入响应地址或数值/数量不符'
                    continue
                self.last_trace['rx'] = received.hex(' ')
                self.last_trace['discarded_bytes'] = discarded + start
                self.stats['discarded_bytes'] += discarded + start
                if exception:
                    raise ModbusException(function, response[2])
                if function == 0x03:
                    return struct.unpack('>' + 'H' * expected_count, response[3:-2])
                return None
            part = self.serial.read_some(deadline)
            if part:
                buffer.extend(part)
                received.extend(part)
                if len(buffer) > 1024:
                    discarded += len(buffer) - 260
                    del buffer[:-260]
                    checked.clear()
                continue
            self.last_trace['rx'] = received.hex(' ')
            if time.monotonic() < deadline:
                continue
            if last_error:
                raise ProtocolError(last_error)
            if received:
                raise ProtocolError('响应不完整或站号/功能码不匹配')
            raise TimeoutError('接收超时：未收到响应')

    def _exchange(self, function, body, expected_count=None):
        request = rtu_frame(bytes((STATION, function)) + body)
        with self._lock:
            time.sleep(max(0, FRAME_GAP_S - (time.monotonic() - self._last_activity)))
            self.serial.discard_input()
            deadline = time.monotonic() + self.timeout
            started = time.monotonic()
            self.last_trace = {'tx': request.hex(' ')}
            self.stats['requests'] += 1
            try:
                try:
                    if self.direction is not None:
                        self.direction.set_transmit(True)
                    self.serial.write(request, deadline)
                    self.serial.drain(deadline)
                finally:
                    if self.direction is not None:
                        self.direction.set_transmit(False)
                self.last_trace['tx_ms'] = (time.monotonic() - started) * 1000
                result = self._receive(function, body, expected_count, deadline)
                self.stats['responses'] += 1
                return result
            except (OSError, ValueError) as exc:
                self.last_trace['error'] = str(exc)
                self.stats['failures'] += 1
                raise
            finally:
                self._last_activity = time.monotonic()
                self.last_trace['elapsed_ms'] = (self._last_activity - started) * 1000

    def read_registers(self, address, count=1):
        _span(address, count, 125)
        self.last_attempts = []
        for attempt in range(self.read_retries + 1):
            try:
                return self._exchange(0x03, struct.pack('>HH', address, count), count)
            except ModbusException:
                raise
            except (TimeoutError, ProtocolError):
                if attempt == self.read_retries:
                    raise
                self.stats['read_retries'] += 1
                # 等上一帧残余字节到齐，再由下一次事务清理；写操作绝不自动重发。
                time.sleep(max(0.05, FRAME_GAP_S))
            finally:
                self.last_attempts.append(dict(self.last_trace))

    def write_register(self, address, value):
        _span(address, 1, 1)
        _integer(value, 0, 65535, '寄存器值')
        self._exchange(0x06, struct.pack('>HH', address, value))

    def write_registers(self, address, values):
        values = tuple(values)
        _span(address, len(values), 123)
        for value in values:
            _integer(value, 0, 65535, '寄存器值')
        body = struct.pack('>HHB', address, len(values), 2 * len(values))
        body += struct.pack('>' + 'H' * len(values), *values)
        self._exchange(0x10, body)

    def read_caller(self, caller=DEFAULT_CALLER):
        _integer(caller, 1, 1023, '呼叫器编号')
        # 手册使用十进制地址；1号占20–29，2号占30–39，不做40001偏移。
        registers = self.read_registers(20 + (caller - 1) * 10, 10)
        return CallerState(
            caller=caller, device_id=registers[0] >> 6,
            online=(registers[1] >> 8) == 1, battery_percent=registers[1] & 0xFF,
            buttons=tuple(ButtonState(i, value >> 8, value & 0xFF)
                          for i, value in enumerate(registers[2:], 1)),
        )

    def clear_button(self, number, caller=DEFAULT_CALLER):
        """发送按钮=0、灯=0；需另行回读，串口回显不代表实体灯已熄灭。"""
        _integer(caller, 1, 1023, '呼叫器编号')
        _integer(number, 1, 8, '按钮编号')
        self.write_register(20 + (caller - 1) * 10 + 1 + number, 0)

    def close(self):
        with self._lock:
            try:
                if self.direction is not None:
                    self.direction.close()
            finally:
                self.serial.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


class StatePrinter:
    """只报告状态变化；启动时的保留值不会被当成新按键。"""

    def __init__(self, emit):
        self.emit = emit
        self.previous = None

    def update(self, state):
        old = self.previous
        self.previous = state
        if old is None or (old.online, old.battery_percent) != (state.online, state.battery_percent):
            status = '在线' if state.online else '离线'
            self.emit('status', f'呼叫器ID={state.device_id} {status}，电量{state.battery_percent}%',
                      caller=state.caller, online=state.online, battery=state.battery_percent)
        if state.device_id != state.caller:
            if old is None or old.device_id != state.device_id:
                self.emit('warning', '读回ID与目标呼叫器不符，禁止测试回发')
            return []
        fresh = []
        for button in state.buttons:
            before = next((b for b in old.buttons if b.number == button.number), None) if old else None
            if before == button:
                continue
            if before is None:
                if button.value or button.light:
                    self.emit('baseline', f'启动保留状态：按钮{button.number} 值={button.value} 灯={button.light}（不算新按键）')
                continue
            if not state.online:
                continue
            if not old.online or old.device_id != state.caller:
                self.emit('baseline', f'重新在线：按钮{button.number} 值={button.value}（不算新按键）')
                continue
            if button.value in (1, 2) and button.value != before.value:
                action = '短按' if button.value == 1 else '长按'
                self.emit('button', f'收到{action}：呼叫器ID={state.device_id}，按钮{button.number}，板卡已收到',
                          caller=state.caller, button=button.number, value=button.value, light=button.light)
                fresh.append(button)
            elif (button.value, button.light) != (before.value, before.light):
                self.emit('state', f'按钮{button.number} 状态：值={button.value}，灯={button.light}')
        return fresh

    def confirm_cleared(self, number):
        """仅复位已回读为零的按钮基线，不吞掉其他按钮的新状态。"""
        if self.previous is not None:
            buttons = tuple(ButtonState(b.number, 0, 0) if b.number == number else b
                            for b in self.previous.buttons)
            self.previous = replace(self.previous, buttons=buttons)


def send_off(receiver, caller, number, emit, timeout=2.0):
    """写一次后仅轮询确认，写入结果不明时不盲目重发。"""
    address = 20 + (caller - 1) * 10 + 1 + number
    emit('send', f'板卡回发：呼叫器ID={caller}，按钮{number}关灯并复位（寄存器{address}=0x0000）',
         caller=caller, button=number, address=address)
    receiver.clear_button(number, caller)
    emit('write_ack', '接收器已确认写入，等待回读；实体灯状态需现场观察',
         trace=dict(receiver.last_trace))
    deadline = time.monotonic() + timeout
    while True:
        value = receiver.read_registers(address)[0]
        if value == 0:
            emit('off_readback', f'回读确认：按钮{number}值=0，灯值=0；请观察实体按钮灯是否熄灭',
                 caller=caller, button=number, register=value, trace=dict(receiver.last_trace))
            return
        if time.monotonic() >= deadline:
            raise ProtocolError(f'关灯复位回读未确认：寄存器{address}=0x{value:04X}；未自动重发')
        time.sleep(0.1)


def main(argv=None):
    actual_args = list(sys.argv[1:] if argv is None else argv)
    if any(arg == '--button' or arg.startswith('--button=') for arg in actual_args):
        # New button-specific test is backed by the same reusable receiver API.
        sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        from agv_base_driver.caller_receiver import main as receiver_main
        return receiver_main(actual_args)
    parser = argparse.ArgumentParser(description='LoRa接收器：Modbus RTU，9600/8N1，站号1')
    parser.add_argument('--port', default=PORT, help='接收器串口，默认 /dev/ttyS5')
    parser.add_argument('--caller', type=int, default=DEFAULT_CALLER,
                        help='无线呼叫器编号，现场默认2；接收器站号仍为1')
    parser.add_argument('--once', action='store_true', help='读取一次后退出')
    parser.add_argument('--interval', type=float, default=0.5, help='轮询间隔秒，默认0.5')
    parser.add_argument('--count', type=int, default=0, help='轮询次数；默认0表示持续轮询')
    parser.add_argument('--debug', action='store_true', help='在stderr打印原始收发帧和统计')
    parser.add_argument('--json', action='store_true', help='保留原来的逐轮JSON状态输出')
    parser.add_argument('--test', action='store_true', help='收到新的按键后回发关灯并复位，仅用于收发测试')
    parser.add_argument('--off-delay', type=float, default=1.0, help='测试模式收到按键后等待几秒回发，默认1')
    parser.add_argument('--off', type=int, metavar='BUTTON', help='仅发送指定按钮关灯复位，回读后退出')
    parser.add_argument('--log', help='将测试事件和收发帧保存到JSONL文件')
    args = parser.parse_args(argv)
    if not math.isfinite(args.interval) or args.interval <= 0:
        parser.error('--interval 必须是正的有限数值')
    if not 1 <= args.caller <= 1023:
        parser.error('--caller 必须在 1–1023 之间')
    if args.count < 0:
        parser.error('--count 不能为负数')
    if not math.isfinite(args.off_delay) or not 0 <= args.off_delay <= 10:
        parser.error('--off-delay 必须在0–10秒之间')
    if args.off is not None and not 1 <= args.off <= 8:
        parser.error('--off 必须为1–8的按钮编号')
    if args.off is not None and args.test:
        parser.error('--off 和 --test 不能同时使用')
    if args.json and args.test:
        parser.error('--test 使用简明输出，不能同时指定 --json')
    failed = 0
    polls = 0
    logfile = None

    def emit(event, message, **fields):
        stamp = datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%H:%M:%S')
        row = {'time': time.time(), 'event': event, 'message': message, **fields}
        print(f'[{stamp}] {message}', file=sys.stderr if args.json else sys.stdout, flush=True)
        if logfile is not None:
            logfile.write(json.dumps(row, ensure_ascii=False) + '\n')
            logfile.flush()

    try:
        if args.log:
            logfile = open(args.log, 'a', encoding='utf-8')
        with LoRaCaller(args.port) as receiver:
            emit('start', f'串口 {args.port}，9600/8N1，站号1，GPIO136收发控制，呼叫器{args.caller}')
            printer = StatePrinter(emit)
            if args.off is not None:
                state = receiver.read_caller(args.caller)
                if not state.online or state.device_id != args.caller:
                    raise ProtocolError('目标呼叫器未在线或ID不匹配，未发送关灯')
                send_off(receiver, args.caller, args.off, emit)
                return 0
            if args.test:
                emit('mode', f'收发测试：新按键收到后等待{args.off_delay:g}秒，自动回发关灯并复位；不执行导航')
                initial = receiver.read_caller(args.caller)
                printer.update(initial)
                if initial.online and initial.device_id == args.caller:
                    for button in initial.buttons:
                        if button.value or button.light:
                            emit('prepare', f'测试准备：清除按钮{button.number}的启动保留状态，不计为本次新按键')
                            send_off(receiver, args.caller, button.number, emit)
                            printer.confirm_cleared(button.number)
            emit('waiting', '等待按键；无变化时不刷屏。Ctrl+C退出。')
            while True:
                try:
                    state = receiver.read_caller(args.caller)
                    if args.json:
                        print(json.dumps(asdict(state), ensure_ascii=False), flush=True)
                        fresh = []
                    else:
                        fresh = printer.update(state)
                    if logfile is not None:
                        logfile.write(json.dumps({'time': time.time(), 'event': 'sample',
                                                  'state': asdict(state), 'attempts': receiver.last_attempts},
                                                 ensure_ascii=False) + '\n')
                        logfile.flush()
                    if args.test:
                        for button in fresh:
                            time.sleep(args.off_delay)
                            send_off(receiver, args.caller, button.number, emit)
                            printer.confirm_cleared(button.number)
                except (TimeoutError, ProtocolError) as exc:
                    failed += 1
                    emit('error', f'LoRa 通讯未确认：{exc}')
                polls += 1
                if args.debug:
                    print(json.dumps({'poll': polls, 'trace': receiver.last_trace,
                                      'attempts': receiver.last_attempts,
                                      'stats': dict(receiver.stats)}, ensure_ascii=False),
                          file=sys.stderr, flush=True)
                if args.once or (args.count and polls >= args.count):
                    return 1 if failed else 0
                time.sleep(args.interval)
    except KeyboardInterrupt:
        emit('stop', '测试/监听已停止')
        return 0
    except (OSError, ValueError) as exc:
        hint = '（端口正被其他程序占用）' if getattr(exc, 'errno', None) in (errno.EAGAIN, errno.EBUSY) else ''
        print(f'LoRa 通讯失败：{exc}{hint}', file=sys.stderr)
        return 1
    finally:
        if logfile is not None:
            logfile.close()


if __name__ == '__main__':
    sys.exit(main())
