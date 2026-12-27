import copy
import json
import math
import threading
import time

import pytest

from agv_base_driver.FirstAutoTestV8.second_box_native import NativeBuffer, NativeEstimator, NativeSampler
from agv_base_driver.FirstAutoTestV8.second_box_motion import MotionMonitor, analyze


def header(t, frame, sequence=1):
    sec=math.floor(t)
    return dict(frame_id=frame,seq=sequence,stamp=dict(secs=sec,nsecs=round((t-sec)*1e9)))


def transform(t, x=0., yaw=0.):
    return dict(op='publish',topic='/tf',msg=dict(transforms=[dict(
        header=header(t,'map'),child_frame_id='odom',transform=dict(
            translation=dict(x=x,y=0.,z=0.),
            rotation=dict(x=0.,y=0.,z=math.sin(yaw/2),w=math.cos(yaw/2))))]))


def odom(t, x=0., speed=-.05, seq=1, yaw=math.pi):
    return dict(op='publish',topic='/odom',msg=dict(header=header(t,'odom',seq),child_frame_id='base_link',
        pose=dict(pose=dict(position=dict(x=x,y=0.,z=0.),orientation=dict(x=0.,y=0.,z=math.sin(yaw/2),w=math.cos(yaw/2)))),
        twist=dict(twist=dict(linear=dict(x=speed,y=0.,z=0.),angular=dict(x=0.,y=0.,z=0.)))))


def feed(b,t,x=0.,speed=-.05,seq=1,tx=0.,yaw=math.pi):
    b.feed(transform(t,tx),t+.01,t)
    return b.feed(odom(t,x,speed,seq,yaw),t+.011,t+.001)


def sample(native, map_id='6:map'):
    return dict(native=native,map_id=map_id,status=dict(pos=dict(x=.3,y=0.)))


def test_startup_cache_dropped_and_future_tf_not_applied():
    b=NativeBuffer()
    assert b.feed(odom(10.),100.,100.) is None
    assert b.stale_dropped==1
    b.feed(transform(100.05,1.),100.01,100.01)
    assert b.feed(odom(100.,seq=2),100.02,100.02) is None
    n=b.feed(odom(100.05,x=.1,seq=3),100.06,100.06)
    assert n['position'][0]==pytest.approx(1.1)
    assert n['source_sequence']==3


def test_stale_after_start_is_fault_and_not_silently_discarded():
    b=NativeBuffer();feed(b,100.)
    with pytest.raises(ValueError,match='过期消息'):
        b.feed(odom(99.,seq=2),100.05,100.04)


@pytest.mark.parametrize('kind', ['backwards','gap','reset','sequence','frame','clock','duplicate'])
def test_native_input_failures(kind):
    b=NativeBuffer();feed(b,100.)
    t=100.05;rx=t+.011;mono=t+.001
    b.feed(transform(t),t+.01,t)
    m=odom(t,seq=2)
    if kind=='backwards':m=odom(99.99,seq=2)
    if kind=='gap':m=odom(100.2,seq=2);rx=100.211;mono=100.201
    if kind=='reset':m=odom(t,x=2.,seq=2)
    if kind=='sequence':m=odom(t,seq=0)
    if kind=='frame':m['msg']['child_frame_id']='wrong'
    if kind=='clock':rx+=.1
    if kind=='duplicate':m=odom(100.,x=.1,seq=1)
    with pytest.raises(ValueError):b.feed(m,rx,mono)


def test_tf_restatement_does_not_enter_tracking_and_turning_can_recover():
    b=NativeBuffer();e=NativeEstimator((1.,0.,math.pi),'6:map')
    for i in range(6):
        n=feed(b,100+i*.05,x=.2,seq=i+1,yaw=math.pi-.2 if i<2 else math.pi)
        v=e.update(sample(n))
    assert v['stage']=='waiting'
    for i in range(6,9):
        n=feed(b,100+i*.05,x=.2,seq=i+1,tx=(i-5)*.0001)
        v=e.update(sample(n))
    assert v['stage']=='tracking' and not v['qualified']
    assert v['map_time_basis']=='controller_tf_broadcast_unverified'
    assert v['timing_error_s']<0


def test_same_source_time_zero_twist_displacement_is_warning_not_freeze():
    b=NativeBuffer();e=NativeEstimator((1.,0.,math.pi),'6:map')
    a=e.update(sample(feed(b,100.,speed=0.)))
    z=e.update(sample(feed(b,100.05,x=.016,speed=0.,seq=2)))
    assert z['estimated_remaining']==pytest.approx(a['estimated_remaining']-.016)
    assert z['stopped_displacement_m']==pytest.approx(.016)
    assert z['diagnostic_warning'] and not z['qualified']


def test_reverse_and_signed_overshoot_and_stationary_stability():
    b=NativeBuffer();e=NativeEstimator((1.,0.,math.pi),'6:map')
    values=[]
    for i,x in enumerate((.98,.99,1.,1.01,1.,1.)):
        n=feed(b,100+i*.05,x=x,seq=i+1,tx=0.)
        values.append(e.update(sample(n)))
    assert values[2]['predicted_max_x']==pytest.approx(1.52)
    assert values[3]['predicted_max_x']==pytest.approx(1.51)
    assert values[-1]['predicted_max_x']==values[-2]['predicted_max_x']


def test_map_change_latches_fault():
    b=NativeBuffer();e=NativeEstimator((1.,0.,math.pi),'6:map')
    n=feed(b,100.)
    with pytest.raises(ValueError,match='地图绑定变化'):e.update(sample(n,'6:new'))
    with pytest.raises(ValueError):e.update(sample(n))


def test_no_table_report_or_mode_can_enable_native_on(monkeypatch):
    for mode,evidence in [('on',None),('on',{'eligible':True}),('shadow',{'eligible':True})]:
        with pytest.raises(ValueError,match='仅支持shadow'):
            MotionMonitor('unused',(1.,0.,math.pi),'6:map',motion_input='native',mode=mode,evidence=evidence)


def test_native_log_cannot_enter_table_qualification(tmp_path):
    path=tmp_path/'native.jsonl';path.write_text(json.dumps({'sample':{'native':{'stamp':1}}})+'\n')
    with pytest.raises(ValueError,match='不能生成TABLE'):analyze(path)


def test_native_sampler_does_not_wait_for_slow_status_request(monkeypatch):
    stop=threading.Event();sampler=NativeSampler('unused',stop,'unused')
    # A previously received valid status remains usable while its owning
    # thread waits on the next reply. Motion performs no synchronous request.
    sampler.status=dict(value=dict(statuCode=6,pos=dict(mapname='map',x=0.,y=0.)),
                        timing=dict(end=time.monotonic()))
    sampler.samples.put(dict(monotonic=time.monotonic(),stamp=time.time()))
    start=time.monotonic();s=sampler.read_motion()
    assert time.monotonic()-start<.1 and s['map_id']=='6:map'


def test_monitor_publishes_native_fields_without_table_motion_read(monkeypatch):
    import agv_base_driver.FirstAutoTestV8.second_box_native as native
    class Sampler:
        def __init__(self,*args):self.i=0
        def start(self):pass
        def read_motion(self):
            self.i+=1
            return sample(feed(NativeBuffer(),100+self.i*.05,x=.2,seq=self.i))
        def close(self):pass
    monkeypatch.setattr(native,'NativeSampler',Sampler)
    monkeypatch.setattr(threading.Thread,'start',lambda self:None)
    values=[]
    m=MotionMonitor('unused',(1.,0.,math.pi),'6:map',motion_input='native',publish=values.append)
    def publish(v):
        values.append(v)
        if len(values)==3:m.stopping.set()
    m.publish=publish;m.run()
    assert len(values)==3
    assert all(v['valid'] and v['input_source']=='native_odom_tf' and not v['qualified'] for v in values)
