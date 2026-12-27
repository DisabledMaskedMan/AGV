import json
import threading
import time
import pytest
from agv_base_driver.FirstAutoTestV8.control import entry_voice as v

class FakeVoice:
    def __init__(self, response=0): self.sent=[]; self.closed=False; self.response=response
    def send(self, data): self.sent.append(json.loads(data))
    def recv(self): return json.dumps({"cmd":"table_writes_result","code":self.response})
    def settimeout(self, value): pass
    def close(self): self.closed=True

def test_request_and_isolation(monkeypatch):
    voice=FakeVoice(); calls=[]
    monkeypatch.setattr(v.websocket,'create_connection',lambda url,timeout:(calls.append((url,timeout)) or voice))
    class Main: url='ws://test.invalid:6060'
    v._send_warning(Main(),threading.Event())
    assert voice.closed and calls[0][0]==Main.url
    assert voice.sent == [{"cmd":"table","command":"set","writes":[{"address":"350","len":16,"type":"string","cmd":"write","data":["be_safe.mp3"]}]}]

def test_repeat_and_stop_on_exception(monkeypatch):
    calls=[];first=threading.Event()
    def send(ws,event): calls.append(time.monotonic());first.set()
    monkeypatch.setattr(v,'_send_warning',send)
    monkeypatch.setitem(v.CONFIG,'entry_voice_interval_s',0.03)
    with pytest.raises(RuntimeError):
        with v.entry_warning(None):
            assert first.wait(1)
            time.sleep(.08)
            raise RuntimeError('test')
    n=len(calls);time.sleep(.08)
    assert n>=2 and len(calls)==n

def test_failure_nonfatal(monkeypatch,capsys):
    def fail(*args,**kwargs): raise OSError('offline')
    monkeypatch.setattr(v.websocket,'create_connection',fail)
    v._send_warning(None,threading.Event())
    assert 'offline' in capsys.readouterr().out

def test_invalid_interval_does_not_block(monkeypatch):
    monkeypatch.setitem(v.CONFIG,'entry_voice_interval_s',0)
    with v.entry_warning(None): pass
