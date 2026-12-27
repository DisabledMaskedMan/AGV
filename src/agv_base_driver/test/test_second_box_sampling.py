"""Timing and backpressure checks, without a controller or vehicle writes."""
import json
import math
import struct
import threading
import time

import pytest

from agv_base_driver.FirstAutoTestV8.second_box_sampling import (
    ControllerSampler, InputsNotReady, ObservationTimes, AsyncMotionLog, validate_status,
)
from agv_base_driver.FirstAutoTestV8.second_box_motion import MotionMonitor, Estimator
from agv_base_driver.FirstAutoTestV8.second_box_ros import decode_cloud_timing


class Peer:
    def __init__(self):
        self.motion_times, self.commands, self.sockets = [], [], []
        self.motion_reads = []
        self.lock = threading.Lock()

    def connect(self, url, timeout):
        peer = self

        class Socket:
            pending = None
            kind = None

            def send(self, text):
                assert self.pending is None, 'two outstanding requests'
                p = json.loads(text)
                assert p.get('cmd') in ('getAgvStatus', 'table')
                if p['cmd'] == 'getAgvStatus':
                    kind = 'status'
                    data = dict(statuCode=6, pos=dict(mapname='map'), movement=0,
                                agvSpeed=dict(x=0., t=0.))
                    self.pending = dict(cmd='agvStatus_result', data=data, time='12:00:00')
                else:
                    assert p['command'] == 'get' and all(r['cmd'] == 'read' for r in p['reads'])
                    kind = 'motion' if any(r['address']=='60' for r in p['reads']) else 'parameters'
                    values = {'100':[0.,0.,math.pi], '60':[0.,0.,0.], '20':[0.], '40':[0.,0.,0.,0.]}
                    self.pending = dict(cmd='table_reads_result', data=[dict(address=r['address'],
                        value=values.get(r['address'],[.1])) for r in p['reads']])
                assert self.kind in (None, kind), 'channel sharing'
                self.kind = kind
                with peer.lock:
                    peer.commands.append(kind)
                    if kind == 'motion':
                        peer.motion_times.append(time.monotonic())
                        peer.motion_reads.append([r['address'] for r in p['reads']])

            def settimeout(self, value):
                pass

            def recv(self):
                if self.kind == 'status':
                    time.sleep(.25)
                r, self.pending = self.pending, None
                return json.dumps(r)

            def close(self, timeout=0):
                pass

        ws = Socket()
        self.sockets.append(ws)
        return ws


def test_250ms_status_query_does_not_block_20hz_motion_channel():
    peer, stop = Peer(), threading.Event()
    sampler = ControllerSampler('unused', stop, peer.connect)
    sampler.start()
    samples = []
    try:
        until = time.monotonic()+1.15
        while time.monotonic()<until:
            start = time.monotonic()
            try:
                samples.append(sampler.read_motion())
            except InputsNotReady:
                pass
            stop.wait(max(0., .05-(time.monotonic()-start)))
    finally:
        sampler.close()
    gaps = [b-a for a,b in zip(peer.motion_times,peer.motion_times[1:])]
    assert len(peer.motion_times)>=20 and max(gaps)<.15
    assert samples and samples[-1]['sources']['status']['raw_time']=={'time':'12:00:00'}
    assert samples[-1]['sources']['wheel']['source_stamp'] is None
    assert samples[-1]['sources']['map']['internal_delay_bound_s'] is None
    assert samples[-1]['status_timing']['end']-samples[-1]['status_timing']['start']>=.25
    assert {s.kind for s in peer.sockets}=={'motion','status','parameters'}


@pytest.mark.parametrize('status',[None,{}, {'statuCode':6,'pos':None},
    {'statuCode':6,'pos':{'mapname':'  '}}, {'statuCode':6,'pos':{'mapname':123}},
    {'statuCode':6.,'pos':{'mapname':'map'}}])
def test_invalid_localization_status_has_a_consistent_error(status):
    with pytest.raises(ValueError,match='地图或定位状态无效'):
        validate_status({'data':status})


@pytest.mark.parametrize('failure',['invalid_map','malformed_position','timeout'])
def test_status_poll_does_not_mask_invalid_localization_as_a_transport_retry(failure):
    stop=threading.Event()
    class Socket:
        reads=0
        def send(self,payload):
            assert json.loads(payload)=={'cmd':'getAgvStatus'}
        def settimeout(self,value):pass
        def recv(self):
            self.reads+=1
            if self.reads==1:
                return json.dumps(dict(cmd='agvStatus_result',data=dict(
                    statuCode=6,pos=dict(mapname='map'),movement=0,
                    agvSpeed=dict(x=0.,t=0.))))
            stop.set()
            if failure=='timeout':raise TimeoutError('injected transient timeout')
            return json.dumps(dict(cmd='agvStatus_result',data=dict(
                statuCode=0 if failure=='invalid_map' else 6,
                pos=None if failure=='malformed_position' else dict(mapname='map'))))
        def close(self,timeout=0):pass
    ws=Socket()
    sampler=ControllerSampler('unused',stop,lambda *a,**kw:ws)
    sampler._poll('status',0.)
    assert ws.reads==2
    if failure=='timeout':
        assert sampler.status is not None and sampler.status_error is None
        assert sampler.status['metadata']['sequence']==1
    else:
        assert sampler.status is None
        assert '地图或定位状态无效' in sampler.status_error


def test_repeated_cache_preserves_first_observation_interval():
    t=ObservationTimes()
    def reply(a):return dict(start=a,end=a+.01,wall_start=1000+a,wall_end=1000+a+.01,raw_time={})
    a=t.record('map',[1.,0.,0.],reply(0),1)
    b=t.record('map',[1.,0.,0.],reply(.05),2)
    c=t.record('map',[1.1,0.,0.],reply(.1),3)
    assert not b['changed'] and a['first_observed_interval']==b['first_observed_interval']
    assert c['cache_change_observation_interval']==[1000.05,1000.11]
    assert c['source_stamp'] is None and c['internal_delay_bound_s'] is None


def test_slow_log_observations_do_not_block_producer_and_loss_is_reported(tmp_path):
    def slow():time.sleep(.08);return {}
    path=tmp_path/'motion.jsonl'
    log=AsyncMotionLog(path,slow,capacity=2)
    start=time.monotonic()
    for i in range(30):log.submit(dict(sequence=i))
    assert time.monotonic()-start<.1 and log.dropped>0 and not log.complete
    log.close()
    summary=json.loads(path.read_text().splitlines()[-1])
    assert summary['kind']=='log_summary' and not summary['logging_complete']
    assert summary['dropped_records']==log.dropped


def test_log_failure_is_reported_even_without_queue_overflow(tmp_path):
    def broken():raise OSError('test disk/observer failure')
    p=tmp_path/'broken.jsonl';log=AsyncMotionLog(p,broken)
    log.submit({});log.close()
    assert not log.complete and 'failure' in log.error
    assert not json.loads(p.read_text().splitlines()[-1])['logging_complete']


def cloud_raw(endian='<', span=98000000):
    raw=bytearray(b'\x00\x01\x00\x00' if endian=='<' else b'\x00\x00\x00\x00')
    frame=b'livox_frame\0'
    raw+=struct.pack(endian+'iII',1000,20,len(frame))+frame
    while (len(raw)-4)%8:raw+=b'\0'
    raw+=struct.pack(endian+'QI',1000000000020,2)+b'\0'*4+struct.pack(endian+'I',2)
    for i,offset in enumerate((0,span)):
        if i:raw+=b'\0'
        raw+=struct.pack(endian+'IfffBBB',offset,1.,0.,0.,0,0,0)
    return raw


@pytest.mark.parametrize('endian',['<','>'])
def test_raw_cloud_timing_preserves_header_timebase_and_frame_span(endian):
    value=decode_cloud_timing(cloud_raw(endian))
    assert value['span_s']==pytest.approx(.098) and value['header_timebase_agree']
    assert value['clock_basis']=='driver_clock_unverified'
    with pytest.raises(ValueError):decode_cloud_timing(cloud_raw(endian)[:-5])


def test_unknown_status_times_do_not_claim_physical_stopped_drift():
    from test_second_box_motion import sample
    e=Estimator((2.,0.,math.pi),'6:map',diagnostic_only=True)
    for i in range(5):
        s=sample(i*.05,i*.004,moving=False)
        for key in ('wheel_stamp','feedback_stamp','status_stamp'):s.pop(key)
        v=e.update(s)
    assert not v['feedback_alignment_valid'] and v['stopped_displacement_m']==0
    assert not v['diagnostic_warnings_seen']
    assert '反馈时序不确定' in v['reason'] and not v['qualified']


def test_past_stopped_status_is_matched_to_past_wheel_not_current_movement():
    from test_second_box_motion import sample, evidence
    e=Estimator((2.,0.,math.pi),'6:map',evidence=evidence())
    for i in range(3):e.update(sample(i*.05,0.,moving=False))
    # Status describes t=.1, while both wheel and TABLE20 already move at .15.
    s=sample(.15,.01);s['status_stamp']=1000.1
    s['status'].update(movement=0,agvSpeed=dict(x=0.,t=0.))
    v=e.update(s)
    assert v['feedback_alignment_valid'] and not v['diagnostic_warnings_seen']
    assert not e.stopped or e.stop_displacement==0


def test_timestamped_status_outside_history_is_explicitly_uncertain():
    from test_second_box_motion import sample, evidence
    e=Estimator((2.,0.,math.pi),'6:map',evidence=evidence())
    s=sample(0);s['status_stamp']=999.9
    with pytest.raises(ValueError,match='反馈时序不确定'):e.update(s)


def test_first_motion_read_failure_is_logged_without_unbound_locals(tmp_path,monkeypatch):
    from agv_base_driver.FirstAutoTestV8 import second_box_motion as motion
    class FailedSampler:
        def __init__(self,url,stop):self.stop=stop
        def start(self):pass
        def read_motion(self):
            self.stop.set()
            raise ValueError('injected motion failure')
        def close(self):pass
    monkeypatch.setattr(motion,'ControllerSampler',FailedSampler)
    path=tmp_path/'failure.jsonl'
    monitor=MotionMonitor('unused',(2.,0.,math.pi),'6:map',output=path)
    monitor.thread.join(timeout=2)
    monitor.close()
    rows=[json.loads(line) for line in path.read_text().splitlines()]
    assert rows[0]['sample'] is None and rows[0]['expected_parameters'] is None
    assert rows[0]['estimate']['reason']=='injected motion failure'
    assert rows[-1]['logging_complete']


def test_timing_report_marks_missing_legacy_metadata_and_log_loss(tmp_path):
    from test_second_box_motion import dataset
    from agv_base_driver.FirstAutoTestV8.second_box_timing_report import timing_report
    p,_=dataset(tmp_path)
    with p.open('a') as f:
        f.write(json.dumps(dict(kind='log_summary',schema=2,logging_complete=False,dropped_records=7))+'\n')
    report=timing_report(p)
    assert not report['eligible'] and not report['logging_complete']
    assert report['dropped_records']==7 and report['cloud_span_s']['maximum']==pytest.approx(.098)
    assert any('旧日志' in x for x in report['unresolved'])


def test_detection_readback_rejects_latched_snapshot_from_another_task():
    from agv_base_driver.FirstAutoTestV8.second_box_ros import TestRos
    ros=object.__new__(TestRos)
    ros.dynamic=dict(session_id='new',target_version=2,map_id='map')
    ros.detection_snapshot=dict(valid=True,session_id='old',target_version=1,
                                map_id='map',cloud_stamp=time.time(),max_x=1.6)
    ros._attach_detection()
    assert ros.dynamic['detection_snapshot'] is None
    ros.detection_snapshot.update(session_id='new',target_version=2)
    ros._attach_detection()
    assert ros.dynamic['detection_snapshot']['max_x']==1.6
    assert ros.dynamic['detection_snapshot']['age_s']<.1
