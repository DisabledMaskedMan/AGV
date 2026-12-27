#!/usr/bin/python3
"""No live writes: exercise preflight with fake services and retired selection."""
import importlib.util
from unittest.mock import patch
spec=importlib.util.spec_from_file_location('preflight','scripts/preflight_second_box_dynamic.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
started=[]
def request(url,*args,**kwargs):
    if url.endswith('/api/readiness'):return {'ready':True}
    if url.endswith('/state'):return {'selected':{'3d':True,'2d':True}}
    raise AssertionError(url)
with patch.object(m,'ensure_services',side_effect=lambda services=m.SERVICES:started.extend(services) or []),patch.object(m,'request',side_effect=request),patch.object(m,'driver_processes',return_value=[123]):
    try:m.main()
    except SystemExit as e:assert e.code!=0
assert 'mid360-live-scan2d.service' not in started
print('Preflight rejects retired selection without starting 2D backend.')

# A newly created DDS node initially sees zero publishers even with a live driver.
class FakeClock:
    def __init__(self):self.now=0.
    def __call__(self):return self.now
class FakeExecutor:
    def __init__(self,clock):self.clock=clock
    def spin_once(self,timeout_sec):self.clock.now+=timeout_sec
class FakeNode:
    def __init__(self,clock,count):self.clock,self.count=clock,count
    def count_publishers(self,topic):return self.count(topic,self.clock.now)

clock=FakeClock();executor=FakeExecutor(clock)
node=FakeNode(clock,lambda topic,now: int(now >= (.4 if topic=='/a' else .8)))
counts=m.wait_for_publishers(node,executor,{'a':'/a','b':'/b'},clock=clock)
assert counts=={'a':1,'b':1} and 1.05 <= clock.now < 3.
for count in (0,2):
    clock=FakeClock();executor=FakeExecutor(clock);node=FakeNode(clock,lambda topic,now:count)
    counts=m.wait_for_publishers(node,executor,{'a':'/a'},clock=clock)
    assert counts=={'a':count} and clock.now >= 3.
print('DDS discovery 0→1 waits; missing and duplicate publishers remain rejected.')
