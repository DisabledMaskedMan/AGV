"""Tests of the portable public turn function without driving a vehicle."""
import importlib.util
from pathlib import Path

import pytest

from agv_base_driver.FirstAutoTestV8.api import rotation as api


@pytest.mark.parametrize('arguments,expected', [
    ({}, {'angle': 180.0}),
    ({'angle': -90}, {'angle': -90.0}),
    ({'target_yaw': 0}, {'target_yaw': 0.0}),
])
def test_public_function_passes_angles_and_closes(monkeypatch, arguments, expected):
    class Connection:
        closed = False
        def close(self):
            self.closed = True
    conn = Connection()
    calls = []
    monkeypatch.setattr(api.websocket, 'create_connection', lambda *a, **k: conn)
    def run(ws, **kwargs):
        calls.append((ws, kwargs))
        return {'final_yaw_deg': 4.0}
    monkeypatch.setattr(api, 'rotate_in_place_to_yaw', run)
    assert api.rotate(**arguments) == {'final_yaw_deg': 4.0}
    assert calls == [(conn, {'drive_url': 'ws://192.168.31.7:1202', **expected})]
    assert conn.closed


def test_invalid_angle_combination_never_connects(monkeypatch):
    monkeypatch.setattr(api.websocket, 'create_connection', lambda *a, **k: pytest.fail('connected'))
    with pytest.raises(ValueError):
        api.rotate(angle=10, target_yaw=30)


def test_connection_closed_if_controller_fails(monkeypatch):
    class Connection:
        closed = False
        def close(self):
            self.closed = True
    conn = Connection()
    monkeypatch.setattr(api.websocket, 'create_connection', lambda *a, **k: conn)
    def fail(*a, **k):
        raise RuntimeError('controller failed')
    monkeypatch.setattr(api, 'rotate_in_place_to_yaw', fail)
    with pytest.raises(RuntimeError):
        api.rotate(angle=10)
    assert conn.closed
