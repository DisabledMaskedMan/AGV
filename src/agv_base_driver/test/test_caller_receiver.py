import time
from types import SimpleNamespace
import pytest
from agv_base_driver.caller_receiver import CallerReceiver
from agv_base_driver.lora_caller import ButtonState


class Fake:
    def __init__(self, value=0, light=0):
        self.value, self.light, self.online, self.device_id = value, light, True, 2
        self.writes, self.closed, self.fail_write, self.clear_effect = 0, False, False, True
    def read_caller(self, caller):
        return SimpleNamespace(device_id=self.device_id, online=self.online, battery_percent=77,
                               buttons=(ButtonState(1,self.value,self.light),))
    def clear_button(self, number, caller):
        assert (number,caller)==(1,2)
        self.writes += 1
        if self.clear_effect: self.value=self.light=0
        if self.fail_write: raise TimeoutError('lost ack')
    def close(self): self.closed=True


def wait_for(predicate, timeout=2):
    deadline=time.monotonic()+timeout
    while time.monotonic()<deadline:
        if predicate(): return
        time.sleep(.01)
    raise AssertionError('condition not met')


def test_repeated_buttons_and_ack():
    fake=Fake()
    with CallerReceiver(interval=.01,receiver_factory=lambda:fake) as client:
        fake.value=1
        event=client.get_event(timeout=1)
        assert (event.caller_id,event.button,event.action)==(2,1,'short')
        assert client.get_event(timeout=.05) is None
        assert client.acknowledge(event.event_id)['confirmed']
        fake.value=2
        event=client.get_event(timeout=1)
        assert event.action=='long'
        assert client.acknowledge(event.event_id)['confirmed']
        assert fake.writes==2
    assert fake.closed


def test_startup_retained_requires_reset():
    fake=Fake(1,1)
    with CallerReceiver(interval=.01,receiver_factory=lambda:fake) as client:
        assert client.status()['baseline']
        assert client.get_event(timeout=.05) is None
        assert fake.writes==0
        assert client.reset_baseline()['confirmed']
        fake.value=1
        assert client.get_event(timeout=1).action=='short'


def test_uncertain_write_readback_and_no_blind_retry():
    fake=Fake(); fake.fail_write=True; fake.clear_effect=False
    with CallerReceiver(interval=.01,receiver_factory=lambda:fake) as client:
        fake.value=1; event=client.get_event(timeout=1)
        with pytest.raises(RuntimeError): client.acknowledge(event.event_id)
        with pytest.raises(RuntimeError): client.acknowledge(event.event_id)
        assert fake.writes==1
        assert not client.status()['ready']


def test_lost_reply_but_zero_readback_confirms():
    fake=Fake(); fake.fail_write=True
    with CallerReceiver(interval=.01,receiver_factory=lambda:fake) as client:
        fake.value=1; event=client.get_event(timeout=1)
        result=client.acknowledge(event.event_id)
        assert result['confirmed'] and result['write_error']
        assert fake.writes==1


def test_reconnect_nonzero_is_baseline():
    fake=Fake()
    with CallerReceiver(interval=.01,receiver_factory=lambda:fake) as client:
        fake.online=False
        wait_for(lambda:not client.status()['online'])
        fake.value=1; fake.online=True
        wait_for(lambda:client.status()['online'])
        assert client.status()['baseline']
        assert client.get_event(timeout=.05) is None


def test_invalid_id_fails_start_and_closes():
    fake=Fake();fake.device_id=3
    with pytest.raises(RuntimeError,match='ID'):
        CallerReceiver(interval=.01,receiver_factory=lambda:fake).start()
    assert fake.closed
