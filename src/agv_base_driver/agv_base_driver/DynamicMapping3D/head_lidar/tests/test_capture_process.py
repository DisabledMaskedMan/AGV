"""Cross-process capture must preserve raw scans and stop on receiver failure."""
import json
import multiprocessing
import time
import numpy as np
import pytest

from DynamicMapping3D.head_lidar.capture import ProcessCaptureService,_receive_process
from DynamicMapping3D.head_lidar.config import load,motion_config
from DynamicMapping3D.head_lidar.mapping import HeadMotionController
from DynamicMapping3D.head_lidar.recording import ProcessRunRecorder
from DynamicMapping3D.head_lidar.tests.test_recording_dashboard import packet


class StaticSubscriber:
    """Only synthetic scans; never opens a socket."""
    def __init__(self,url,cfg,*,decoder,on_packet):
        self.on_packet=on_packet;self.frame=0
    def read_packet(self):
        time.sleep(.02);self.frame+=1
        p=packet(self.frame)
        p['scan_received_at']=p['message_received_at']=time.monotonic()
        self.on_packet(p)
        return p
    def close(self):pass

class CallbackErrorSwallowingSubscriber(StaticSubscriber):
    def read_packet(self):
        time.sleep(.02);self.frame+=1
        p=packet(self.frame);p['scan_received_at']=time.monotonic()
        try:self.on_packet(p)
        except RuntimeError:pass  # Reader errors can be overwritten by a later frame.
        return p


class LargeSingleSubscriber(StaticSubscriber):
    def read_packet(self):
        time.sleep(.02)
        if not hasattr(self,'packet'):
            self.packet=packet(1)
            self.packet['scan']=list(range(40000))  # Exceeds the queue pipe buffer.
            self.on_packet(self.packet)
        return self.packet


def test_receiver_flushes_complete_fit_message_before_exit():
    """Stopping a sender must not strand the fitter inside a partial pickle."""
    ctx=multiprocessing.get_context('spawn')
    packets=ctx.Queue(2);logs=ctx.Queue(2);results=ctx.Queue(8);stop=ctx.Event()
    errors,child=ctx.Pipe(duplex=False)
    worker=ctx.Process(target=_receive_process,args=('synthetic://no-network',load()['side_wall'],
        packets,logs,results,child,stop,LargeSingleSubscriber))
    worker.start();child.close()
    try:
        raw=logs.get(timeout=8)
        assert len(raw['packet']['scan'])==40000
        time.sleep(.1)  # Sender is now blocked flushing the large fit request.
        stop.set();worker.join(timeout=.2)
        assert worker.is_alive(), 'sender abandoned an in-flight fit message'
        assert len(packets.get(timeout=2)['scan'])==40000
        worker.join(timeout=3)
        assert worker.exitcode==0
    finally:
        stop.set()
        if worker.is_alive():worker.terminate();worker.join()
        errors.close()
        for q in (packets,logs,results):q.cancel_join_thread();q.close()


def make_capture(tmp_path):
    cfg=load();settings=motion_config(cfg)
    c=HeadMotionController(None,settings,side_config=cfg['side_wall'],scan_url='synthetic://no-network')
    rec=ProcessRunRecorder(tmp_path,cfg,settings);c.diagnostics_recorder=rec
    cap=ProcessCaptureService(c,rec,subscriber_factory=StaticSubscriber)
    return c,rec,cap


@pytest.mark.parametrize('packed', [False, True])
def test_receiver_and_fit_processes_flush_all_independent_raw_frames(tmp_path,packed):
    c,rec,cap=make_capture(tmp_path);cap.start()
    try:
        deadline=time.monotonic()+10
        while time.monotonic()<deadline:
            now=time.monotonic()
            poses=[
                {'received_at':now-1.,'x':0.,'y':0.,'yaw':0.,'path_m':0.},
                {'received_at':now,'x':0.,'y':0.,'yaw':0.,'path_m':0.}]
            if packed:
                poses=np.array([[p['x'],p['y'],p['yaw'],p['received_at'],p['path_m'],i]
                                for i,p in enumerate(poses)])
            cap.update_context({'issued_at':now,'feedback_timeout_s':1.,'poses':poses})
            snap=cap.read()
            if snap.get('scan_ok') and snap.get('front') is not None:break
            time.sleep(.02)
        assert snap.get('scan_ok') and snap['front'].distance_m==pytest.approx(3)
        assert snap['walls'].valid
        assert cap.receive_worker.pid!=cap.fit_worker.pid
        time.sleep(.1)
    finally:
        cap.close();rec.close('completed')
    rec.check()
    saved=[json.loads(line) for line in (tmp_path/'timeline.jsonl').read_text().splitlines()]
    scans=[row for row in saved if row['kind']=='scan']
    ids=[int(row['frame_id']) for row in scans]
    assert len(ids)>=3 and ids==list(range(1,len(ids)+1))
    assert all(len(row['packet']['scan'])==1440 for row in scans)
    raw_ids={row['frame_id'] for row in scans}
    assert all(row['frame_id'] in raw_ids for row in saved if row['kind']=='observation')
    assert cap.receive_worker.exitcode==cap.fit_worker.exitcode==0


def test_receiver_death_trips_recording_interlock_before_nonzero_command(tmp_path,monkeypatch):
    c,rec,cap=make_capture(tmp_path);cap.start();sent=[]
    monkeypatch.setattr('FirstAutoTestV8.route_control.remoteControl',lambda ws,speed,*args:sent.append(speed))
    try:
        cap.receive_worker.terminate();cap.receive_worker.join(timeout=3)
        deadline=time.monotonic()+3
        while not rec.error and time.monotonic()<deadline:time.sleep(.02)
        with pytest.raises(RuntimeError,match='记录失败'):c._send(.2,0)
        assert sent==[0.]
    finally:
        cap.close();rec.close('failed')


def test_receiver_raw_queue_overflow_is_reported_as_fatal():
    ctx=multiprocessing.get_context('spawn')
    packets=ctx.Queue(2);logs=ctx.Queue(1);results=ctx.Queue(8);stop=ctx.Event()
    errors,child=ctx.Pipe(duplex=False)
    logs.put({'kind':'blocked_writer_fixture'})
    worker=ctx.Process(target=_receive_process,args=('synthetic://no-network',load()['side_wall'],
        packets,logs,results,child,stop,CallbackErrorSwallowingSubscriber))
    worker.start();child.close()
    try:
        assert errors.poll(8)
        assert 'bounded log queue overflow' in errors.recv()
        worker.join(timeout=3)
        assert worker.exitcode==0
    finally:
        if worker.is_alive():worker.terminate();worker.join()
        errors.close()
        for q in (packets,logs,results):q.cancel_join_thread();q.close()
