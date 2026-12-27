"""Use a pseudo terminal as the receiver; never open vehicle hardware."""

import os
import pty
import select
import struct
import termios
import time
from concurrent.futures import ThreadPoolExecutor

import pytest

from agv_base_driver import lora_caller as lora


@pytest.fixture
def receiver():
    master, slave = pty.openpty()
    client = lora.LoRaCaller(os.ttyname(slave), timeout=0.15,
                             direction_gpio=None, read_retries=0)
    try:
        yield client, master
    finally:
        client.close()
        os.close(slave)
        os.close(master)


def transact(receiver, operation, expected, response):
    client, master = receiver

    def emulate():
        actual = bytearray()
        deadline = time.monotonic() + 1
        while len(actual) < len(expected):
            assert select.select([master], [], [], max(0, deadline - time.monotonic()))[0]
            actual.extend(os.read(master, len(expected) - len(actual)))
        assert bytes(actual) == expected
        # Split responses to verify that partial serial reads are assembled.
        for part in (response[:1], response[1:3], response[3:]):
            if part:
                os.write(master, part)
                time.sleep(0.002)

    with ThreadPoolExecutor(max_workers=1) as pool:
        future = pool.submit(emulate)
        try:
            return operation(client)
        finally:
            future.result(timeout=2)


def test_defaults_and_serial_settings(receiver):
    client, _ = receiver
    settings = termios.tcgetattr(client.serial.fd)
    assert lora.BAUDRATE == 9600
    assert lora.STATION == 1
    assert lora.DEFAULT_CALLER == 2
    assert settings[4:6] == [termios.B9600, termios.B9600]
    assert settings[2] & termios.CSIZE == termios.CS8
    assert not settings[2] & (termios.PARENB | termios.CSTOPB)


def test_manual_read_single_button(receiver):
    # Caller manual V1.3, p11: button=1, light=2 (flashing).
    assert transact(receiver, lambda c: c.read_registers(22),
                    bytes.fromhex('01 03 00 16 00 01 65 CE'),
                    bytes.fromhex('01 03 02 01 02 38 15')) == (0x0102,)


def test_manual_read_two_buttons(receiver):
    # Receiver manual V1.4, p6.
    assert transact(receiver, lambda c: c.read_registers(22, 2),
                    bytes.fromhex('01 03 00 16 00 02 25 CF'),
                    bytes.fromhex('01 03 04 00 00 00 00 FA 33')) == (0, 0)


@pytest.mark.parametrize('multiple,request_hex,response_hex', [
    (False, '01 06 00 16 02 01 A8 AE', '01 06 00 16 02 01 A8 AE'),
    (True, '01 10 00 16 00 02 04 02 01 02 01 E2 51', '01 10 00 16 00 02 A0 0C'),
])
def test_manual_writes(receiver, multiple, request_hex, response_hex):
    def operation(c):
        return c.write_registers(22, [0x0201, 0x0201]) if multiple else c.write_register(22, 0x0201)
    assert transact(receiver, operation, bytes.fromhex(request_hex), bytes.fromhex(response_hex)) is None


def test_decode_second_caller(receiver):
    registers = (17 << 6, 0x015B, 0x0102, 0x0200, 0x0001, 0, 0, 0, 0, 0)
    request = lora.rtu_frame(bytes.fromhex('01 03 00 1E 00 0A'))
    response = lora.rtu_frame(bytes((1, 3, 20)) + struct.pack('>10H', *registers))
    state = transact(receiver, lambda c: c.read_caller(2), request, response)
    assert (state.caller, state.device_id, state.online, state.battery_percent) == (2, 17, True, 91)
    assert len(state.buttons) == 8
    assert state.buttons[:3] == (lora.ButtonState(1, 1, 2), lora.ButtonState(2, 2, 0),
                                 lora.ButtonState(3, 0, 1))


@pytest.mark.parametrize('response,error', [
    (bytes.fromhex('01 03 02 01 02 00 00'), 'CRC'),
    (lora.rtu_frame(bytes.fromhex('02 03 02 01 02')), '站号'),
    (lora.rtu_frame(bytes.fromhex('01 04 02 01 02')), '功能码'),
    (lora.rtu_frame(bytes.fromhex('01 03 04 00 00 00 00')), '数量'),
])
def test_reject_invalid_responses(receiver, response, error):
    with pytest.raises(lora.ProtocolError, match=error):
        transact(receiver, lambda c: c.read_registers(22),
                 bytes.fromhex('01 03 00 16 00 01 65 CE'), response)


def test_modbus_exception(receiver):
    with pytest.raises(lora.ModbusException) as caught:
        transact(receiver, lambda c: c.read_registers(22),
                 bytes.fromhex('01 03 00 16 00 01 65 CE'),
                 lora.rtu_frame(bytes.fromhex('01 83 02')))
    assert caught.value.exception_code == 2


@pytest.mark.parametrize('response,error', [
    (b'', TimeoutError),
    (bytes.fromhex('01 03 02 01'), lora.ProtocolError),
])
def test_timeout_and_truncated_frames(receiver, response, error):
    with pytest.raises(error):
        transact(receiver, lambda c: c.read_registers(22),
                 bytes.fromhex('01 03 00 16 00 01 65 CE'), response)


def test_reject_write_acknowledging_wrong_register(receiver):
    with pytest.raises(lora.ProtocolError, match='地址'):
        transact(receiver, lambda c: c.write_register(22, 0x0201),
                 bytes.fromhex('01 06 00 16 02 01 A8 AE'),
                 lora.rtu_frame(bytes.fromhex('01 06 00 17 02 01')))


def test_invalid_arguments_never_send(receiver):
    client, master = receiver
    operations = [lambda: client.read_registers(-1), lambda: client.read_registers(0, 126),
                  lambda: client.read_registers(65535, 2), lambda: client.read_caller(0),
                  lambda: client.write_register(22, 65536), lambda: client.write_registers(22, []),
                  lambda: client.write_registers(22, [True])]
    for operation in operations:
        with pytest.raises(ValueError):
            operation()
    assert not select.select([master], [], [], 0)[0]


def test_port_is_locked(receiver):
    client, _ = receiver
    with pytest.raises(BlockingIOError):
        lora.LoRaCaller(os.ttyname(client.serial.fd))


@pytest.mark.parametrize('prefix', [
    b'\xff\x00\x81', bytes.fromhex('01 03 02 01 02 00 00'),
    bytes.fromhex('01 03 04'), bytes.fromhex('01 03 02 01'),
])
def test_resynchronize_after_noise_and_broken_frame(receiver, prefix):
    response = prefix + bytes.fromhex('01 03 02 01 02 38 15')
    assert transact(receiver, lambda c: c.read_registers(22),
                    bytes.fromhex('01 03 00 16 00 01 65 CE'), response) == (0x0102,)
    assert receiver[0].last_trace['discarded_bytes'] == len(prefix)


def test_gpio_switches_only_after_transmitter_empty(receiver, monkeypatch):
    client, _ = receiver
    events = []

    class GPIO:
        def set_transmit(self, enabled):
            events.append(('direction', enabled))

        def close(self):
            pass
    client.direction = GPIO()
    drain = client.serial.drain

    def observed_drain(deadline):
        events.append(('drain', None))
        drain(deadline)
    monkeypatch.setattr(client.serial, 'drain', observed_drain)
    transact(receiver, lambda c: c.read_registers(22),
             bytes.fromhex('01 03 00 16 00 01 65 CE'),
             bytes.fromhex('01 03 02 01 02 38 15'))
    assert events == [('direction', True), ('drain', None), ('direction', False)]


def test_gpio_returns_to_receive_if_write_fails(receiver, monkeypatch):
    client, _ = receiver
    events = []

    class GPIO:
        def set_transmit(self, enabled):
            events.append(enabled)

        def close(self):
            pass
    client.direction = GPIO()

    def fail(*_):
        raise OSError('test send failure')
    monkeypatch.setattr(client.serial, 'write', fail)
    with pytest.raises(OSError, match='test send failure'):
        client.read_registers(22)
    assert events == [True, False]


def test_drain_waits_for_fifo_and_shift_register(receiver, monkeypatch):
    client, _ = receiver
    events = []
    pending = iter([2, 0, 0])
    status = iter([0, termios.TIOCSER_TEMT])

    def ioctl(fd, operation, value, mutate):
        events.append(operation)
        value[0] = next(pending if operation == termios.TIOCOUTQ else status)
    monkeypatch.setattr(lora.fcntl, 'ioctl', ioctl)
    client.serial.drain(time.monotonic() + 0.1)
    assert events == [termios.TIOCOUTQ, termios.TIOCOUTQ, termios.TIOCSERGETLSR,
                      termios.TIOCOUTQ, termios.TIOCSERGETLSR]


def test_gpio_file_returns_to_receive_on_close(tmp_path):
    (tmp_path / 'direction').write_text('out\n')
    value = tmp_path / 'value'
    value.write_text('0')
    gpio = lora.DirectionGPIO(str(value))
    gpio.set_transmit(True)
    assert value.read_text() == '1'
    gpio.close()
    assert value.read_text() == '0'


def test_read_retries_bounded_but_modbus_exception_not_retried(receiver, monkeypatch):
    client, _ = receiver
    client.read_retries = 2
    attempts = []

    def exchange(*_):
        attempts.append(1)
        if len(attempts) == 1:
            raise TimeoutError('truncated')
        return (73,)
    monkeypatch.setattr(client, '_exchange', exchange)
    assert client.read_registers(20) == (73,)
    assert len(attempts) == 2
    assert client.stats['read_retries'] == 1
    attempts.clear()

    def reject(*_):
        attempts.append(1)
        raise lora.ModbusException(3, 2)
    monkeypatch.setattr(client, '_exchange', reject)
    with pytest.raises(lora.ModbusException):
        client.read_registers(20)
    assert len(attempts) == 1


def test_cli_one_shot(receiver, monkeypatch, capsys):
    client, master = receiver
    monkeypatch.setattr(lora, 'LoRaCaller', lambda port: client)
    registers = (137, 0x0136, 0x0102, 0, 0, 0, 0, 0, 0, 0)
    response = lora.rtu_frame(bytes((1, 3, 20)) + struct.pack('>10H', *registers))
    assert transact((client, master), lambda c: lora.main(['--port', 'test', '--once', '--json']),
                    lora.rtu_frame(bytes.fromhex('01 03 00 1E 00 0A')), response) == 0
    captured = capsys.readouterr()
    assert '9600/8N1，站号1' in captured.err
    assert '"online": true' in captured.out
    assert '"caller": 2, "device_id": 2' in captured.out
    assert '"value": 1, "light": 2' in captured.out


def state(value=0, light=0, online=True, device_id=2):
    return lora.CallerState(2, device_id, online, 54, (lora.ButtonState(1, value, light),))


def test_state_printer_baseline_quiet_and_repeated_short_press():
    events = []
    printer = lora.StatePrinter(lambda event, message, **fields: events.append((event, fields)))
    assert printer.update(state(1, 2)) == []
    assert not any(e[0] == 'button' for e in events)
    events.clear()
    assert printer.update(state(1, 2)) == []
    assert events == []
    printer.update(state())
    assert printer.update(state(1, 2)) == [lora.ButtonState(1, 1, 2)]
    assert printer.update(state(1, 2)) == []
    printer.update(state())
    assert printer.update(state(1, 2)) == [lora.ButtonState(1, 1, 2)]
    assert sum(e[0] == 'button' for e in events) == 2


@pytest.mark.parametrize('bad', [state(1, 2, online=False), state(1, 2, device_id=3)])
def test_state_printer_never_returns_offline_or_wrong_device_buttons(bad):
    printer = lora.StatePrinter(lambda *a, **kw: None)
    printer.update(state())
    assert printer.update(bad) == []


def test_state_printer_reconnect_is_not_new_press():
    events = []
    printer = lora.StatePrinter(lambda event, *a, **kw: events.append(event))
    printer.update(state(online=False))
    assert printer.update(state(1, 2)) == []
    assert 'button' not in events


def test_clear_second_caller_first_button_exact_frame(receiver):
    packet = lora.rtu_frame(bytes.fromhex('01 06 00 20 00 00'))
    assert transact(receiver, lambda c: c.clear_button(1), packet, packet) is None


def test_send_off_ack_then_readback(receiver):
    client, master = receiver
    events = []
    packet = lora.rtu_frame(bytes.fromhex('01 06 00 20 00 00'))
    read_packet = lora.rtu_frame(bytes.fromhex('01 03 00 20 00 01'))
    response = lora.rtu_frame(bytes.fromhex('01 03 02 00 00'))

    def emulate():
        for expected, reply in [(packet, packet), (read_packet, response)]:
            actual = bytearray()
            while len(actual) < len(expected):
                assert select.select([master], [], [], 1)[0]
                actual.extend(os.read(master, len(expected) - len(actual)))
            assert bytes(actual) == expected
            os.write(master, reply)

    with ThreadPoolExecutor(max_workers=1) as pool:
        future = pool.submit(emulate)
        lora.send_off(client, 2, 1, lambda event, *a, **kw: events.append(event))
        future.result(timeout=2)
    assert events == ['send', 'write_ack', 'off_readback']


def test_failed_send_off_does_not_claim_readback_or_repeat_write():
    events = []
    writes = []

    class Receiver:
        def clear_button(self, *args):
            writes.append(args)
            raise TimeoutError('write ack missing')

    with pytest.raises(TimeoutError):
        lora.send_off(Receiver(), 2, 1, lambda event, *a, **kw: events.append(event))
    assert writes == [(1, 2)]
    assert events == ['send']


def test_failed_off_readback_is_reported_without_resending():
    events = []
    writes = []

    class Receiver:
        last_trace = {}

        def clear_button(self, *args):
            writes.append(args)

        def read_registers(self, address):
            return (0x0102,)

    with pytest.raises(lora.ProtocolError, match='未确认'):
        lora.send_off(Receiver(), 2, 1, lambda event, *a, **kw: events.append(event), timeout=0)
    assert len(writes) == 1
    assert events == ['send', 'write_ack']


def test_cli_default_quiet_output_and_jsonl_log(monkeypatch, capsys, tmp_path):
    class Receiver:
        last_trace = {}
        last_attempts = []
        stats = {}

        def __enter__(self):
            return self

        def __exit__(self, *args):
            pass

        def read_caller(self, caller):
            return state()

    monkeypatch.setattr(lora, 'LoRaCaller', lambda port: Receiver())
    path = tmp_path / 'events.jsonl'
    assert lora.main(['--once', '--log', str(path)]) == 0
    out = capsys.readouterr().out
    assert '等待按键' in out and '在线' in out
    assert '"buttons"' not in out
    import json
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    assert [r['event'] for r in rows] == ['start', 'waiting', 'status', 'sample']


def test_cli_test_mode_two_short_presses_each_get_one_clear(monkeypatch, capsys):
    samples = iter([state(), state(1, 2), state(1, 2)])
    writes = []

    class Receiver:
        last_trace = {}
        last_attempts = []
        stats = {}

        def __enter__(self):
            return self

        def __exit__(self, *args):
            pass

        def read_caller(self, caller):
            return next(samples)

        def clear_button(self, button, caller):
            writes.append((button, caller))

        def read_registers(self, address):
            return (0,)

    monkeypatch.setattr(lora, 'LoRaCaller', lambda port: Receiver())
    monkeypatch.setattr(lora.time, 'sleep', lambda _: None)
    assert lora.main(['--test', '--count', '2', '--off-delay', '0']) == 0
    out = capsys.readouterr().out
    assert out.count('收到短按') == 2
    assert out.count('回读确认') == 2
    assert writes == [(1, 2), (1, 2)]


def test_confirm_cleared_does_not_swallow_other_button_event():
    printer = lora.StatePrinter(lambda *a, **kw: None)
    initial = lora.CallerState(2, 2, True, 54,
                               (lora.ButtonState(1, 1, 2), lora.ButtonState(2, 0, 0)))
    printer.update(initial)
    printer.confirm_cleared(1)
    following = lora.CallerState(2, 2, True, 54,
                                 (lora.ButtonState(1, 0, 0), lora.ButtonState(2, 1, 2)))
    assert printer.update(following) == [lora.ButtonState(2, 1, 2)]
    assert printer.previous == following


def test_correct_device_after_wrong_id_is_baseline():
    printer = lora.StatePrinter(lambda *a, **kw: None)
    printer.update(state(device_id=3))
    assert printer.update(state(1, 2)) == []
