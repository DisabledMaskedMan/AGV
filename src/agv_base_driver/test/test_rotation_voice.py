import json
import pytest
from agv_base_driver.FirstAutoTestV8.control import rotation as r

class FakeVoice:
    def __init__(self, response=None, error=None):
        self.response=response; self.error=error; self.sent=[]; self.closed=False
    def send(self, data): self.sent.append(json.loads(data))
    def settimeout(self, timeout): self.timeout=timeout
    def recv(self):
        if self.error: raise self.error
        return json.dumps(self.response)
    def close(self): self.closed=True

@pytest.mark.parametrize("response,error,accepted", [
    ({"cmd":"table_writes_result","code":0},None,True),
    ({"cmd":"table_writes_result","code":3},None,False),
    (None,TimeoutError("timeout"),False),
    ({"cmd":"table_writes_result"},None,False),
])
def test_voice_isolated_response(response,error,accepted,capsys):
    voice=FakeVoice(response,error); calls=[]
    class Main: url="ws://example.test:6060"
    r._announce_rotation(Main(),{},lambda url,timeout: (calls.append((url,timeout)) or voice))
    assert calls[0][0]==Main.url and len(voice.sent)==1 and voice.closed
    assert voice.sent[0]=={"cmd":"table","command":"set","writes":[{"address":"350","len":16,"type":"string","cmd":"write","data":["turn.mp3"]}]}
    assert ("\u5df2\u53d7\u7406" in capsys.readouterr().out)==accepted

def test_connect_failure_does_not_raise(capsys):
    def fail(*a,**k): raise OSError("offline")
    r._announce_rotation(object(),{},fail)
    assert "offline" in capsys.readouterr().out

def test_voice_precedes_motion_and_failure_does_not_block():
    events=[]
    class Clock:
        def __init__(self): self.t=0
        def monotonic(self): self.t+=0.1; return self.t
        def sleep(self,x): self.t+=x
    class Drive:
        def close(self): events.append("close")
    def voice(*a,**k): events.append("voice"); raise OSError("offline")
    def drive(*a,**k): events.append("drive"); return Drive()
    def send(*args): events.append("command"); raise RuntimeError("stop-test")
    services=r.RotationServices(config={"rotate_in_place":{}},clock=Clock(),connect=drive,voice_connect=voice,
        read_pose=lambda *a,**k:{"x":0,"y":0,"yaw":0},get_status=lambda *a,**k:{"movement":0},
        read_steering=lambda *a,**k:0,send=send,wait_idle=lambda *a,**k:None)
    with pytest.raises(RuntimeError,match="stop-test"):
        r._rotate_in_place_1202(object(),angle=30,_services=services)
    assert events.index("voice") < events.index("drive") < events.index("command")
    assert events.count("voice")==1
