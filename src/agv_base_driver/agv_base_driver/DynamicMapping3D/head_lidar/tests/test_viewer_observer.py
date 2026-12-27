import time
from DynamicMapping3D.head_lidar.dashboard_server import LiveObserver


def wait_for(predicate, timeout=3):
    end=time.monotonic()+timeout
    while time.monotonic()<end:
        if predicate(): return
        time.sleep(.02)
    assert predicate()


def test_observer_closes_subscription_before_task(monkeypatch):
    active=[False]; subscribers=[]
    class Fake:
        def __init__(self): self.closed=False;self.n=0
        def read_packet(self):
            self.n+=1
            return {"frame_id":str(self.n),"scan_received_at":time.monotonic(),"scan":[1000],"angle_start":0,"increment":1,"range_min":.01,"range_max":10}
        def close(self): self.closed=True
    def factory(*args,**kwargs):
        s=Fake();subscribers.append(s);return s
    live=LiveObserver(active=lambda:active[0],factory=factory)
    try:
        live.request();wait_for(lambda:len(subscribers)>0 and live.request()["state"]=="receiving")
        active[0]=True;live.suspend()
        assert all(s.closed for s in subscribers)
        assert live.request()["state"]=="task_active"
        assert live.request()["points"]==[]
        active[0]=False;live.request()
        wait_for(lambda:len(subscribers)>1 and live.request()["state"]=="receiving")
    finally: live.close()


def test_observer_unavailable_does_not_display_old_points():
    class Broken:
        def read_packet(self):raise ValueError("broken test scan")
        def close(self):pass
    live=LiveObserver(active=lambda:False,factory=lambda *a,**kw:Broken())
    try:
        live.request();wait_for(lambda:live.request()["state"]=="unavailable")
        assert live.request()["points"]==[]
    finally:live.close()
