import socket
import struct

import pytest

from agv_base_driver.FirstAutoTestV8.diagnostics.lidar_clock_report import report


def capture(path, kinds, *, future=.44, vlan=False, nanos=False):
    magic = 0xa1b23c4d if nanos else 0xa1b2c3d4
    output = bytearray(struct.pack('<IHHIIII', magic, 2, 4, 0, 0, 128, 1))
    for seq, kind in enumerate(kinds):
        stamp = 1000 + seq + future if kind else 10 + seq
        payload = bytearray(36)
        payload[11] = kind
        struct.pack_into('<Q', payload, 28, round(stamp*1e9))
        ip = bytearray(20)
        ip[0], ip[9] = 0x45, 17
        ip[12:16] = socket.inet_aton('192.168.1.143')
        eth = b'\0'*12 + (b'\x81\x00\0\x01\x08\x00' if vlan else b'\x08\x00')
        frame = eth + ip + struct.pack('!HHHH', 56300, 56301, 44, 0) + payload
        output.extend(struct.pack('<IIII', 1000+seq, 0, len(frame), 1200))
        output.extend(frame)
    path.write_bytes(output)


@pytest.mark.parametrize('vlan,nanos', [(False, False), (True, False), (False, True)])
def test_ptp_flag_does_not_hide_future_device_clock(tmp_path, vlan, nanos):
    path = tmp_path/'clock.pcap'
    capture(path, [1]*8, vlan=vlan, nanos=nanos)
    r = report(path)
    device = r['devices']['192.168.1.143']
    assert not r['eligible']
    assert device['device_ahead_over_20ms']
    assert device['last_5s_receive_minus_device']['median_s'] == pytest.approx(-.44)


def test_nosync_is_not_an_epoch_measurement(tmp_path):
    path = tmp_path/'clock.pcap'
    capture(path, [0]*8)
    device = report(path)['devices']['192.168.1.143']
    assert device['last_5s_receive_minus_device'] is None
    assert device['receive_minus_device_by_10s'] == {}


def test_good_receive_difference_still_cannot_qualify_motion(tmp_path):
    path = tmp_path/'clock.pcap'
    capture(path, [1]*8, future=-.001)
    r = report(path)
    assert not r['eligible']
    assert not r['devices']['192.168.1.143']['device_ahead_over_20ms']


def test_tail_distinguishes_return_to_nosync(tmp_path):
    path = tmp_path/'clock.pcap'
    capture(path, [1]*8+[0]*8)
    d = report(path)['devices']['192.168.1.143']
    assert d['time_type_counts'] == {'0': 8, '1': 8}
    assert d['last_5s_time_type_counts'] == {'0': 6}


def test_incomplete_capture_rejected(tmp_path):
    path = tmp_path/'clock.pcap'
    capture(path, [1])
    path.write_bytes(path.read_bytes()[:-1])
    with pytest.raises(ValueError, match='Truncated'):
        report(path)
