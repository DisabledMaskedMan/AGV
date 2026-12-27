import json
import time
import pytest
from agv_base_driver import task_busy
from agv_base_driver.caller_receiver import CallerReceiver
from test_caller_receiver import Fake, wait_for

class LampFake(Fake):
    def __init__(self):
        super().__init__()
        self.values = []
        self.lose_reply = False
        self.ignore_write = False
    def write_register(self, address, value):
        assert address == 32
        self.values.append(value)
        if not self.ignore_write:
            self.value, self.light = value >> 8, value & 255
        if self.lose_reply: raise TimeoutError("reply lost")


def test_state_lifecycle_and_recovery(tmp_path):
    path = tmp_path / 'state.json'; lock = tmp_path / 'lock'
    assert task_busy.read_state(path)['busy'] is None
    with pytest.raises(RuntimeError): task_busy.begin(path)
    task_busy.manual_reset(path, lock)
    run = task_busy.begin(path)
    assert task_busy.read_state(path)['busy'] == 1
    with pytest.raises(RuntimeError): task_busy.begin(path)
    with pytest.raises(RuntimeError): task_busy.complete('wrong', path)
    assert task_busy.read_state(path)['busy'] == 1
    task_busy.complete(run, path)
    assert task_busy.read_state(path)['busy'] == 0
    path.write_text('{bad', encoding='utf8')
    assert task_busy.read_state(path)['busy'] is None


def test_busy_flash_and_new_press():
    fake = LampFake()
    with CallerReceiver(interval=.01, receiver_factory=lambda: fake) as c:
        fake.value = 1
        event = c.get_event(timeout=1)
        assert c.acknowledge_busy(event.event_id)['confirmed']
        assert fake.values == [2] and fake.light == 2
        fake.value = 1
        event2 = c.get_event(timeout=1)
        assert event2 and event2.event_id != event.event_id
        assert c.acknowledge_busy(event2.event_id)['confirmed']
        wait_for(lambda: fake.values == [2, 2, 0], timeout=4)
        assert fake.light == 0


def test_busy_lost_ack_readback_or_unknown():
    fake = LampFake(); fake.lose_reply = True
    with CallerReceiver(interval=.01, receiver_factory=lambda: fake) as c:
        fake.value = 1; event = c.get_event(timeout=1)
        assert c.acknowledge_busy(event.event_id)['write_error']
    fake = LampFake(); fake.lose_reply = fake.ignore_write = True
    with CallerReceiver(interval=.01, receiver_factory=lambda: fake) as c:
        fake.value = 1; event = c.get_event(timeout=1)
        with pytest.raises(RuntimeError): c.acknowledge_busy(event.event_id)
        with pytest.raises(RuntimeError): c.acknowledge_busy(event.event_id)
        assert fake.values == [2]


def test_never_turn_off_while_unacknowledged_event():
    fake = LampFake()
    with CallerReceiver(interval=.01, receiver_factory=lambda: fake) as c:
        fake.value = 1; event = c.get_event(timeout=1); c.acknowledge_busy(event.event_id)
        fake.value = 1; assert c.get_event(timeout=1)
        time.sleep(3.2)
        assert fake.values == [2]
