"""Offline tests for the six-box 0x480 switch. No chassis connection."""
import pytest

from FirstAutoTestV8 import table_api
from FirstAutoTestV8.control.door_motion import LaserProtection
from FirstAutoTestV8.core.door_zone import DoorZone
from FirstAutoTestV8.core.loading_safety import LoadingSafetyError
from FirstAutoTestV8.transport import table_client


@pytest.mark.parametrize("frame,entry,exit_distance", [
    ("global_map", 2.1, 1.1),
    ("batch_map", 2.1, 2.1),
    ("global_map", 1.4, 1.8),
])
def test_directional_switch(monkeypatch, frame, entry, exit_distance):
    cfg = {"laser_switch_distances": {frame: {"entry_m": entry, "exit_m": exit_distance}}}
    laser = LaserProtection(None, None, config=cfg, frame=frame)
    zone = DoorZone((5., 0.), (0., 1.), (-1., 0.), 2., 1., 1.)
    writes = []

    def write(ws, rows):
        assert len(rows) == 1 and rows[0]["address"] == "480"
        writes.append(rows[0]["data"][0])

    monkeypatch.setattr(table_api, "table_set", write)
    monkeypatch.setattr(table_client, "read_table_u8", lambda *a, **kw: 0)
    monkeypatch.setattr(table_client.TableClient, "read", lambda *a: [writes[-1]])

    def sample(depth, returning):
        laser.switch_at_boundary((4., depth, 0.), zone, returning=returning)

    sample(entry + .01, False)
    assert not writes
    sample(entry, False)
    assert writes == [2]
    sample(-1., False)
    sample(exit_distance - .01, True)
    assert writes == [2]
    sample(exit_distance, True)
    sample(exit_distance + .01, True)
    assert writes == [2, 0]
    monkeypatch.setattr(table_client.TableClient, "read", lambda *a: [0])
    with pytest.raises(LoadingSafetyError):
        sample(entry, False)
    assert laser.selection == 0


@pytest.mark.parametrize("key", ["entry_m", "exit_m"])
@pytest.mark.parametrize("bad", [None, True, 0, -1, float("nan"), float("inf"), "1.1"])
def test_invalid_distance_rejected(key, bad):
    values = {"entry_m": 2.1, "exit_m": 1.1, key: bad}
    with pytest.raises(ValueError, match=key):
        LaserProtection(None, None, config={"laser_switch_distances": {"global_map": values}},
                        frame="global_map")
