"""Exclusive, event-driven access to a LoRa caller; no vehicle interfaces."""
from dataclasses import dataclass
import math
import os
import queue
import threading
import time
import uuid
import argparse
import select
import sys
import json
from datetime import datetime
from zoneinfo import ZoneInfo
from .lora_caller import LoRaCaller, ButtonState, DEFAULT_CALLER, PORT, DIRECTION_GPIO


@dataclass(frozen=True)
class CallerEvent:
    event_id: str
    caller_id: int
    button: int
    action: str
    received_at: float


def prepare_gpio(path):
    parent = os.path.dirname(path)
    if not os.path.isdir(parent):
        with open('/sys/class/gpio/export', 'w', encoding='ascii') as f:
            f.write('136')
        with open(os.path.join(parent, 'direction'), 'w', encoding='ascii') as f:
            f.write('low')
    with open(os.path.join(parent, 'direction'), encoding='ascii') as f:
        if f.read().strip() != 'out':
            raise RuntimeError('GPIO136已存在但方向不是out，请检查接线与配置')


class CallerReceiver:
    def __init__(self, caller=DEFAULT_CALLER, button=1, *, port=PORT,
                 direction_gpio=DIRECTION_GPIO, interval=0.5, receiver_factory=None):
        if not 1 <= caller <= 1023 or not 1 <= button <= 8 or not math.isfinite(interval) or interval <= 0:
            raise ValueError('呼叫器、按钮或轮询间隔无效')
        self.caller, self.button, self.interval = caller, button, interval
        self.port, self.direction_gpio = port, direction_gpio
        self.factory = receiver_factory or (lambda: LoRaCaller(port, direction_gpio=direction_gpio,
                                                                gpio_prepare=prepare_gpio))
        self._events, self._commands = queue.Queue(), queue.Queue()
        self._mutex = threading.RLock()
        self._stop, self._started = threading.Event(), threading.Event()
        self._thread = None
        self._state = {'running': False, 'online': False, 'battery_percent': None,
                       'baseline': None, 'pending_event': None, 'reset_result': None,
                       'error': None, 'ready': False, 'flash_state': None}
        self._initial_error = None
        self._flash_deadline = None

    def start(self):
        if self._thread is not None:
            raise RuntimeError('接收器不能重复启动')
        self._thread = threading.Thread(target=self._run, name='caller-receiver', daemon=True)
        self._thread.start()
        if not self._started.wait(10):
            self._stop.set()
            raise TimeoutError('接收器启动超时')
        if self._initial_error:
            self._thread.join(5)
            raise RuntimeError('接收器启动失败: '+str(self._initial_error)) from self._initial_error
        return self

    def __enter__(self):
        return self.start()

    def __exit__(self, *args):
        self.close()

    def status(self):
        with self._mutex:
            return dict(self._state)

    def get_event(self, timeout=None):
        try:
            return self._events.get(timeout=timeout)
        except queue.Empty:
            return None

    def _command(self, kind, event_id=None):
        if self._thread is None or not self._thread.is_alive() or self._stop.is_set():
            raise RuntimeError('接收器未运行')
        answer = queue.Queue(maxsize=1)
        self._commands.put((kind, event_id, answer))
        while True:
            try:
                result = answer.get(timeout=.5)
                break
            except queue.Empty:
                if not self._thread.is_alive():
                    raise RuntimeError('接收线程已退出，复位状态未知')
        if isinstance(result, Exception):
            raise result
        return result

    def acknowledge(self, event_id):
        return self._command('ack', event_id)

    def acknowledge_busy(self, event_id):
        """Confirm the event and request approximately three seconds of fast flashing."""
        return self._command('busy', event_id)

    def reset_baseline(self):
        return self._command('baseline')

    def close(self):
        self._stop.set()
        if self._thread:
            self._thread.join(10)
            if self._thread.is_alive():
                raise TimeoutError('接收线程未退出；串口仍由线程持有')

    def _read(self, receiver):
        state = receiver.read_caller(self.caller)
        if state.device_id != self.caller:
            raise RuntimeError('呼叫器ID不匹配')
        if not state.online:
            raise RuntimeError('呼叫器离线')
        with self._mutex:
            self._state.update(online=True, battery_percent=state.battery_percent)
            if self._state['reset_result'] != 'unknown':
                self._state['error'] = None
        return state.buttons[self.button-1]

    def _reset(self, receiver):
        # Write once; an uncertain write is followed only by reads.
        self._read(receiver)
        error = None
        try:
            receiver.clear_button(self.button, self.caller)
        except Exception as exc:
            error = str(exc)
        deadline = time.monotonic()+2.0
        while time.monotonic() < deadline:
            try:
                button = self._read(receiver)
                if button.value == 0 and button.light == 0:
                    return {'confirmed': True, 'write_error': error}
            except Exception as exc:
                error = error or str(exc)
            time.sleep(.1)
        raise RuntimeError('复位结果未确认，不自动重发: '+str(error))

    def _write_light_once(self, receiver, value, expected_value):
        # High byte is button state. The register has no atomic compare-and-swap;
        # read immediately before writing, and never retry an uncertain write.
        before = self._read(receiver)
        if before.value != expected_value:
            raise RuntimeError('Button state changed; refusing lamp write')
        error = None
        try:
            receiver.write_register(20 + (self.caller - 1) * 10 + 1 + self.button, value)
        except Exception as exc:
            error = str(exc)
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            try:
                current = self._read(receiver)
                if current.value == 0 and current.light == value:
                    return {'confirmed': True, 'write_error': error}
                if current.value:
                    raise RuntimeError('A press appeared after lamp write; result unknown')
            except RuntimeError:
                raise
            except Exception as exc:
                error = error or str(exc)
            time.sleep(.1)
        raise RuntimeError('Lamp write not confirmed; no retry: ' + str(error))

    def _run(self):
        receiver = None
        try:
            receiver = self.factory()
            initial = self._read(receiver)
            with self._mutex:
                self._state.update(running=True, baseline=initial if initial.value or initial.light else None,
                                   ready=not (initial.value or initial.light))
            previous, was_online = initial, True
            self._started.set()
            while not self._stop.is_set():
                try:
                    kind, event_id, answer = self._commands.get_nowait()
                except queue.Empty:
                    kind = None
                if kind:
                    try:
                        with self._mutex:
                            pending = self._state['pending_event']
                            if kind in ('ack', 'busy') and (pending is None or pending.event_id != event_id):
                                raise ValueError('事件不存在或不匹配')
                            if kind == 'baseline' and (pending is not None or self._state['baseline'] is None):
                                raise ValueError('没有可复位的启动残留')
                            if self._state['reset_result'] == 'unknown':
                                raise RuntimeError('上次复位结果未知，禁止自动重复写入')
                            self._state.update(ready=False, reset_result='pending')
                        if kind == 'busy':
                            expected = 1 if pending.action == 'short' else 2
                            result = self._write_light_once(receiver, 2, expected)
                            self._flash_deadline = time.monotonic() + 3.0
                            with self._mutex:
                                self._state['flash_state'] = 'active'
                            light = 2
                        else:
                            result = self._reset(receiver)
                            if self._flash_deadline is not None:
                                with self._mutex:
                                    self._state['flash_state'] = 'complete'
                            self._flash_deadline = None
                            light = 0
                        with self._mutex:
                            self._state.update(pending_event=None, baseline=None, reset_result=result, ready=True)
                        previous = ButtonState(self.button, 0, light)
                        answer.put(result)
                    except Exception as exc:
                        with self._mutex:
                            self._state.update(ready=False, reset_result='unknown', error=str(exc))
                        answer.put(exc)
                try:
                    current = self._read(receiver)
                    with self._mutex:
                        if not was_online:
                            self._state.update(baseline=current if current.value or current.light else None,
                                               ready=not (current.value or current.light) and self._state['pending_event'] is None and self._state['reset_result'] != 'unknown')
                        elif (self._state['ready'] and previous is not None and current.value in (1,2)
                              and current.value != previous.value):
                            event = CallerEvent(uuid.uuid4().hex, self.caller, self.button,
                                                'short' if current.value == 1 else 'long', time.time())
                            self._state.update(pending_event=event, ready=False)
                            self._events.put(event)
                    previous, was_online = current, True
                    if self._flash_deadline is not None and time.monotonic() >= self._flash_deadline:
                        with self._mutex:
                            can_turn_off = self._state['pending_event'] is None and current.value == 0
                        if can_turn_off:
                            try:
                                result = self._write_light_once(receiver, 0, 0)
                                self._flash_deadline = None
                                previous = ButtonState(self.button, 0, 0)
                                with self._mutex:
                                    self._state.update(reset_result=result, flash_state='complete')
                            except Exception as exc:
                                self._flash_deadline = None
                                with self._mutex:
                                    self._state.update(ready=False, reset_result='unknown', flash_state='unknown', error=str(exc))
                except Exception as exc:
                    with self._mutex:
                        self._state.update(online=False, ready=False, error=str(exc))
                    was_online = False
                self._stop.wait(self.interval)
        except Exception as exc:
            self._initial_error = exc
            self._started.set()
        finally:
            if receiver:
                receiver.close()
            with self._mutex:
                self._state.update(running=False, ready=False)
            self._started.set()
            while True:
                try:
                    _, _, reply = self._commands.get_nowait()
                    reply.put(RuntimeError('接收器已停止'))
                except queue.Empty:
                    break


def main(argv=None):
    parser = argparse.ArgumentParser(description='呼叫器接收测试，不控制车辆')
    parser.add_argument('--caller', type=int, default=DEFAULT_CALLER)
    parser.add_argument('--button', type=int, default=1)
    parser.add_argument('--port', default=PORT)
    parser.add_argument('--interval', type=float, default=.5)
    parser.add_argument('--test', action='store_true', help='新事件自动确认并复位；启动残留需要输入r')
    parser.add_argument('--log', help='追加JSONL事件记录')
    parser.add_argument('--busy-aware', action='store_true', help='Use six-box state for busy flash')
    args = parser.parse_args(argv)
    if args.busy_aware and not args.test:
        parser.error('--busy-aware requires --test')
    if args.busy_aware and not args.log:
        from .task_busy import DEFAULT_PATH
        DEFAULT_PATH.parent.mkdir(parents=True, exist_ok=True)
        args.log = str(DEFAULT_PATH.parent / 'logs' / 'caller_events.jsonl')
        os.makedirs(os.path.dirname(args.log), exist_ok=True)
    log = open(args.log, 'a', encoding='utf8') if args.log else None
    def report(message, **data):
        stamp = datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(timespec='seconds')
        print(f'[{stamp}] {message}', flush=True)
        if log:
            log.write(json.dumps({'time':stamp, 'message':message, **data}, ensure_ascii=False)+'\n')
            log.flush()
    count = 0
    try:
        with CallerReceiver(args.caller, args.button, port=args.port, interval=args.interval) as receiver:
            last = None
            report('监听启动；Ctrl+C退出；启动残留需在终端输入 r 后回车复位；不发送车辆命令')
            while True:
                state = receiver.status()
                summary = (state['online'], state['ready'], state['error'], bool(state['baseline']), str(state['reset_result']), state['flash_state'])
                if summary != last:
                    if state['baseline']:
                        report('启动或重连残留：请核对后输入 r 回车明确复位', baseline=str(state['baseline']))
                    elif state['ready']:
                        report('可以按键；每次等待复位确认后再按', battery=state['battery_percent'])
                    if state['flash_state'] == 'complete' and (last is None or last[-1] != 'complete'):
                        report('Fast flash finished; lamp-off register confirmed; inspect physical lamp')
                    if state['error']:
                        report('通讯异常：'+str(state['error']))
                    last = summary
                if state['baseline'] and sys.stdin.isatty() and select.select([sys.stdin], [], [], 0)[0]:
                    if sys.stdin.readline().strip().lower() == 'r':
                        try:
                            result = receiver.reset_baseline()
                            report('残留回读确认复位；实体灯请现场观察', result=result)
                        except Exception as exc:
                            report('残留复位未确认：'+str(exc))
                event = receiver.get_event(timeout=.2)
                if event:
                    report(f'收到{event.action}：呼叫器{event.caller_id} 按钮{event.button}',
                           event_id=event.event_id, received_at=event.received_at)
                    if args.test:
                        try:
                            report('复位中，请勿再次按键')
                            if args.busy_aware:
                                from .task_busy import read_state
                                task = read_state()
                                report('six-box task state: %s (%s)' % (task.get('busy'), task.get('reason')), task_state=task)
                                if task.get('busy') != 0:
                                    report('Busy or unknown: ignoring call; fast flash for about 3 seconds')
                                    result = receiver.acknowledge_busy(event.event_id)
                                else:
                                    result = receiver.acknowledge(event.event_id)
                            else:
                                result = receiver.acknowledge(event.event_id)
                            count += 1
                            report(f'回读确认复位，已确认{count}次；请观察实体灯', result=result)
                        except Exception as exc:
                            report('复位未确认，禁止自动重试：'+str(exc))
    except KeyboardInterrupt:
        report('监听已停止')
        return 0
    except Exception as exc:
        report('启动或运行失败：'+str(exc))
        return 1
    finally:
        if log:
            log.close()


if __name__ == '__main__':
    raise SystemExit(main())
