"""Recording interlock, exact geometry, raw retention and read-only replay."""
import copy
import json
import math
from pathlib import Path
import socket
import threading
import time
from urllib.request import urlopen
import numpy as np
import pytest
from DynamicMapping3D.head_lidar.config import load,SIDE_DEFAULTS
from DynamicMapping3D.head_lidar.capture import CaptureService
from DynamicMapping3D.head_lidar.dashboard_server import LogIndex,ViewerServer,ensure_viewer
from DynamicMapping3D.head_lidar.recording import RunRecorder
from DynamicMapping3D.head_lidar.geometry import WallDetector
from DynamicMapping3D.head_lidar.front_diagnostics import estimate_front_wall
from DynamicMapping3D.head_lidar.scans import ScanDecoder,points_from_packet
from DynamicMapping3D.head_lidar.tests.test_mapping_integration import SimController,FakeWorld
from FirstAutoTestV8.workflows.mapping_wall import estimate_front_wall as original_front


def packet(frame=1,front=3.,walls=True,yaw=0,entry=1,count=1440):
    """Synthetic parallel walls and closed end; no robot connections."""
    start=-math.pi;step=2*math.pi/count;scan=[]
    for i in range(count):
        a=start+i*step+yaw;c,s=math.cos(a),math.sin(a);distances=[]
        if entry*c>.01: distances.append(front/(entry*c))
        if walls and abs(s)>.001: distances.append(1.05/abs(s))
        r=min(distances) if distances else math.inf
        scan.append(r*1000 if r<15 else math.inf)
    return {'scan':scan,'angle_start':start,'increment':step,'range_min':.05,'range_max':15.,
            'laser_offset':{'x':0,'y':0,'yaw':yaw},'frame_id':str(frame),'scan_received_at':float(frame),
            'message_received_at':float(frame),'scan_freshness_basis':'synthetic_sequence',
            'source_header':{'seq':frame,'stamp':{'sec':frame}},'source_topic':'/scan','source_frame':'scan_link'}


def rows(path): return [json.loads(x) for x in (path/'timeline.jsonl').read_text().splitlines()]


def test_background_recorder_preserves_full_ranges_and_special_values(tmp_path):
    recorder=RunRecorder(tmp_path,load(),{},capacity=8)
    p=packet();recorder.put('scan',frame_id='1',packet=p)
    recorder.put('command',frame_id='1',speed_m_s=0,steering_rad=0)
    recorder.close('completed')
    saved=rows(tmp_path)
    assert len(saved[1]['packet']['scan'])==1440
    assert saved[1]['packet']['source_header']==p['source_header']
    assert recorder.error is None
    assert json.loads((tmp_path/'manifest.json').read_text())['status']=='completed'


def test_queue_overflow_is_nonblocking_and_stops_before_another_nonzero_command(tmp_path):
    release=threading.Event();entered=threading.Event()
    class BlockedFile:
        def write(self,text): entered.set();release.wait(3)
        def flush(self): pass
        def close(self): pass
    rec=RunRecorder(tmp_path,load(),{},capacity=2,opener=lambda p:BlockedFile())
    assert entered.wait(1)
    rec.put('scan',packet=packet());rec.put('scan',packet=packet(2))
    started=time.perf_counter();assert not rec.put('scan',packet=packet(3))
    assert time.perf_counter()-started<.1
    world=FakeWorld(1);controller=SimController(world);controller.diagnostics_recorder=rec
    with pytest.raises(RuntimeError,match='记录失败'): controller._send(.2,0)
    assert controller.command_ws.sent[-1]['msg']['xvel']==0
    controller._send(0,0)  # Stop remains possible after logger failure.
    release.set();rec.close('failed')
    assert rec.error=='bounded log queue overflow'
    assert json.loads((tmp_path/'manifest.json').read_text())['status']=='recording_failed'


def test_disk_failure_is_reported_and_blocks_motion(tmp_path):
    class Broken:
        def write(self,text): raise OSError('disk full')
        def close(self): pass
    rec=RunRecorder(tmp_path,load(),{},opener=lambda p:Broken())
    rec.thread.join(1)
    with pytest.raises(RuntimeError,match='disk full'): rec.check()
    rec.close('failed')
    assert 'disk full' in rec.manifest['recording_error']


@pytest.mark.parametrize('entry',[1,-1])
@pytest.mark.parametrize('yaw',[0,.14])
def test_side_diagnostic_points_are_exact_actual_subsets(entry,yaw):
    cfg=copy.deepcopy(SIDE_DEFAULTS);cfg['max_points']=160
    p=packet(entry=entry,yaw=yaw);points=points_from_packet(p)
    points=np.vstack([points,[[np.nan,1],[0,0],[.1,.15],[.1,-.15]]])
    detector=WallDetector(cfg);diag={};wall=detector.estimate(points,frame_id='a',timestamp=0,diagnostics=diag)
    finite=points[np.isfinite(points).all(axis=1)]
    finite=finite[np.abs(finite[:,1])<=cfg['max_lateral_distance_m']]
    actual=finite[np.linspace(0,len(finite)-1,160,dtype=int)]
    assert np.array_equal(diag['fit_points'],actual)
    assert np.array_equal(diag['left_points'],actual[actual[:,1]>.15])
    assert np.array_equal(diag['right_points'],actual[actual[:,1]<-.15])
    assert diag['roi']['longitudinal_clip'] is None and wall.valid
    for side in ('left','right'):
        line=diag['selected'][side];chosen=np.array(line['points'])
        assert all(any(np.array_equal(point,p) for p in actual) for point in chosen)
        assert len(chosen)==getattr(wall,side+'_inliers')
        assert len(line['support'])==2


def test_rejected_pair_retains_candidates_and_reason():
    p=packet();points=points_from_packet(p);points[:,1]*=1.3
    diag={};w=WallDetector(SIDE_DEFAULTS).estimate(points,frame_id='x',timestamp=0,diagnostics=diag)
    assert not w.valid and w.reason=='width_or_parallel_mismatch'
    assert diag['candidates']['left'] and diag['candidates']['right']
    assert 'selected' not in diag


@pytest.mark.parametrize('selector',['patch_plane','sector_line','center_ray'])
def test_front_diagnostic_copy_matches_original_scalar_algorithm(selector):
    p=packet(count=3600);cfg={'front_wall_selector':selector,'sector_half_angle_deg':5}
    diag={};new=estimate_front_wall(p,config=cfg,diagnostics=diag)
    old=original_front(p,config=cfg)
    assert new.as_dict()==old.as_dict()
    assert len(diag['inliers'])==new.point_count
    assert all(abs(math.atan2(y,x))<=math.radians(5)+1e-8 for x,y in diag['points'])


@pytest.mark.parametrize('entry',[1,-1])
def test_capture_retains_unused_raw_frames_and_direction_roi(tmp_path,entry):
    world=FakeWorld(entry);controller=SimController(world)
    controller.control['front_wall_selector']='patch_plane'
    rec=RunRecorder(tmp_path,load(),controller.config)
    cap=CaptureService(controller,rec)
    a=packet(1,entry=entry,yaw=.11);b=packet(2,entry=entry,yaw=.11)
    cap._raw(a);cap._raw(a);cap._raw(b);snap=cap.consume(b)
    assert snap['front'].distance_m==pytest.approx(3)
    rec.close('completed');saved=rows(tmp_path)
    assert [r['frame_id'] for r in saved if r['kind']=='scan']==['1','2']
    obs=next(r for r in saved if r['kind']=='observation')
    assert obs['frame_id']=='2' and obs['front_diagnostics']['entry_direction']==entry
    assert all(x*entry>0 for x,y in obs['front_diagnostics']['points'])
    assert len(obs['front_diagnostics']['inliers'])==snap['front'].point_count
    assert snap['fit_ms']>0


def test_decoder_source_identity_records_full_original_header_and_array():
    cfg=load()['side_wall'];p=packet()
    raw={'op':'publish','topic':'/scan','msg':{'ranges':[1,float('inf'),2],
        'header':{'frame_id':'scan_link','stamp':{'sec':1,'nanosec':9}},
        'angle_min':-1,'angle_increment':1,'range_min':.05,'range_max':30}}
    decoded=ScanDecoder(cfg).decode(raw)
    assert decoded['source_raw']['ranges']==raw['msg']['ranges']
    assert decoded['source_header']==raw['msg']['header']
    assert len(decoded['scan'])==3 and math.isinf(decoded['scan'][1])


def test_incremental_replay_joins_actual_commands_and_tolerates_torn_tail(tmp_path):
    rec=RunRecorder(tmp_path,load(),{})
    rec.put('scan',frame_id='a',packet=packet())
    rec.put('observation',frame_id='a',points=[[1,1]],walls={'valid':True})
    rec.put('control',frame_id='a',speed_m_s=.2,steering_rad=.1,side={'speed':.2})
    rec.put('command',frame_id='a',speed_m_s=.03,steering_rad=.02)
    rec.put('command',frame_id='a',speed_m_s=0.,steering_rad=0.)
    rec.close('completed')
    idx=LogIndex(tmp_path);idx.update();frame=idx.frame(len(idx.rows)-1)
    assert frame['command']['speed_m_s']==0
    assert frame['control']['side']['speed']==.2
    assert idx.frame(len(idx.rows)-2)['command']['speed_m_s']==.03
    assert frame['points']==[[1,1]]
    before=len(idx.rows)
    with (tmp_path/'timeline.jsonl').open('ab') as f: f.write(b'{"kind":"scan"')
    idx.update();assert len(idx.rows)==before and '残缺' in idx.warning
    assert idx.frame(before-1)['command']['speed_m_s']==0


@pytest.mark.parametrize('tolerance', [.1, .02, .01])
def test_replay_preserves_recorded_center_tolerance(tmp_path, tolerance):
    cfg=load();cfg['side_wall']['center_tolerance_m']=tolerance
    rec=RunRecorder(tmp_path,cfg,{})
    rec.put('control',speed_m_s=0.,steering_rad=0.)
    rec.close('completed')
    manifest_before=(tmp_path/'manifest.json').read_bytes()
    timeline_before=(tmp_path/'timeline.jsonl').read_bytes()
    idx=LogIndex(tmp_path);idx.update()
    assert idx.frame(len(idx.rows)-1)['manifest']['config']['side_wall']['center_tolerance_m']==tolerance
    assert (tmp_path/'manifest.json').read_bytes()==manifest_before
    assert (tmp_path/'timeline.jsonl').read_bytes()==timeline_before


def test_old_geometry_not_presented_as_current_raw_frame(tmp_path):
    rec=RunRecorder(tmp_path,load(),{})
    rec.put('scan',frame_id='a',packet=packet())
    rec.put('observation',frame_id='a',points=[[1,1]],walls={'valid':True})
    rec.put('scan',frame_id='b',packet=packet(2))
    rec.close('completed');idx=LogIndex(tmp_path);idx.update();f=idx.frame(len(idx.rows)-1)
    assert f['observation'] is None and f['previous_observation']['frame_id']=='a'
    assert len(f['points'])>1


def test_viewer_reuses_only_same_root_and_never_has_control_endpoints(tmp_path):
    run=tmp_path/'run';RunRecorder(run,load(),{}).close('completed')
    server=ViewerServer(('127.0.0.1',0),tmp_path)
    thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
    port=server.server_port;root='http://127.0.0.1:%d'%port
    try:
        assert ensure_viewer(tmp_path,port)==root+'/'
        with pytest.raises(RuntimeError,match='占用'): ensure_viewer(tmp_path/'other',port)
        with urlopen(root+'/api/runs') as response: assert json.load(response)[0]['id']=='run'
        with urlopen(root+'/api/identity') as response: assert json.load(response)['read_only']
        from urllib.error import HTTPError
        with pytest.raises(HTTPError): urlopen(root+'/api/control')
        with pytest.raises(HTTPError): urlopen(root+'/api/frame?run=../outside')
    finally: server.shutdown();server.server_close();thread.join()


@pytest.mark.parametrize('entry',[1,-1])
def test_full_fake_trip_records_preparation_wait_loss_recovery_and_final_stop(tmp_path,entry):
    from DynamicMapping3D.head_lidar.tests.diagnostic_fake import generate
    controller,rec=generate(tmp_path,entry)
    saved=rows(tmp_path)
    assert len(controller.completed_legs)==2
    events=[r for r in saved if r['kind']=='event']
    assert any(r.get('phase')=='WAITING_AT_A' for r in events)
    assert any(r.get('reason')=='missing_side_wall' for r in events)
    scans=[r for r in saved if r['kind']=='scan']
    observations=[r for r in saved if r['kind']=='observation']
    assert len(scans)==len(observations)>60
    waiting=next(r['t'] for r in events if r.get('phase')=='WAITING_AT_A')
    returning=next(r['t'] for r in events if r.get('phase')=='RETURNING_TO_S')
    assert sum(waiting<r['t']<returning for r in scans)>=10
    cmds=[r for r in saved if r['kind']=='command']
    assert max(abs(r['speed_m_s']) for r in cmds)==pytest.approx(.2)
    assert any(0<abs(r['speed_m_s'])<.1 for r in cmds)
    assert cmds[-1]['speed_m_s']==0
    assert {math.copysign(1,r['speed_m_s']) for r in cmds if r['speed_m_s']}=={-1,1}
    assert all(len(r['packet']['scan'])==1440 for r in scans)
    assert all(r['frame_id'] in {s['frame_id'] for s in scans} for r in observations)
    idx=LogIndex(tmp_path);idx.update();f=idx.frame(len(idx.rows)-1)
    assert f['command']['speed_m_s']==0 and f['phase']=='COMPLETED'


@pytest.mark.parametrize('failure',['stale','front_missing'])
def test_zero_wait_is_replayable_after_capture_fault(tmp_path,failure):
    from DynamicMapping3D.head_lidar.tests.diagnostic_fake import LoggedFakeController,FakeCapture
    world=FakeWorld(1);c=LoggedFakeController(world);c.control['front_wall_selector']='patch_plane'
    c.control['segment_timeout_s']=.8
    rec=RunRecorder(tmp_path,load(),c.config,clock=lambda:world.now)
    c.diagnostics_recorder=rec;cap=FakeCapture(c,rec)
    if failure=='stale': cap.stale=True
    else: cap.missing_front=True
    c.snapshot_reader=cap.read
    with pytest.raises(TimeoutError): c.run_segment('mapping_s_to_a',direction=1)
    rec.close('failed');saved=rows(tmp_path)
    controls=[r for r in saved if r['kind']=='control']
    commands=[r for r in saved if r['kind']=='command']
    assert controls and all(c['wait_reason']=='front_unavailable' for c in controls)
    assert commands and all(c['speed_m_s']==0 for c in commands)
    idx=LogIndex(tmp_path);idx.update();assert idx.frame(len(idx.rows)-1)['command']['speed_m_s']==0


def test_shared_capture_keeps_raw_receive_hook_across_fitting_and_closes(tmp_path):
    import queue
    world=FakeWorld(1);c=SimController(world);c.control['front_wall_selector']='patch_plane'
    rec=RunRecorder(tmp_path,load(),c.config)
    ready=threading.Event();closed=threading.Event();packets=queue.Queue();calls=[]
    class FakeSubscriber:
        def read_packet(self):
            try: return packets.get(timeout=.1)
            except queue.Empty: raise TimeoutError('fake end')
        def close(self): closed.set()
    def subscribe(url,cfg,*,decoder,on_packet):
        calls.append(url)
        for i in range(1,6):
            p=packet(i);on_packet(p)
            if i==5: packets.put(p)  # latest-only fit skips first 4 frames
        ready.set();return FakeSubscriber()
    cap=CaptureService(c,rec,subscriber_factory=subscribe)
    cap.start();assert ready.wait(1)
    deadline=time.monotonic()+2
    while time.monotonic()<deadline and not cap.read().get('front'): time.sleep(.01)
    cap.close();rec.close('completed')
    saved=rows(tmp_path)
    assert len([r for r in saved if r['kind']=='scan'])==5
    assert any(r['kind']=='observation' and r['frame_id']=='5' for r in saved)
    assert closed.is_set() and not cap.thread.is_alive()


def test_viewer_exit_cannot_stop_recording_or_change_controller_decisions(tmp_path):
    rec=RunRecorder(tmp_path/'run',load(),{})
    server=ViewerServer(('127.0.0.1',0),tmp_path)
    thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
    with urlopen('http://127.0.0.1:%d/api/runs'%server.server_port) as response: assert json.load(response)
    server.shutdown();server.server_close();thread.join()
    assert rec.put('scan',frame_id='after_browser_server_exit',packet=packet())
    rec.check();rec.close('completed')
    assert any(r.get('frame_id')=='after_browser_server_exit' for r in rows(tmp_path/'run'))


def test_compact_point_identity_round_trips_and_nonfinite_strings_are_untouched():
    from DynamicMapping3D.head_lidar.recording import compact_observation,expand_observation,safe_dumps
    points=points_from_packet(packet()).tolist();diag={}
    WallDetector(SIDE_DEFAULTS).estimate(points,frame_id='x',timestamp=0,diagnostics=diag)
    row={'kind':'observation','points':points,'side_diagnostics':diag}
    packed=compact_observation(row)
    assert 'fit_indices' in packed['side_diagnostics'] and 'fit_points' not in packed['side_diagnostics']
    restored=expand_observation(json.loads(safe_dumps(packed)))
    assert restored['side_diagnostics']==diag
    tricky={'text':'NaN Infinity -Infinity "escaped \\" and unicode 雷达','data':[math.nan,math.inf,-math.inf]}
    saved=json.loads(safe_dumps(tricky))
    assert saved['text']==tricky['text'] and saved['data']==['NaN','Infinity','-Infinity']


@pytest.mark.parametrize('failure',['original_scan_failed','required_capture_missing'])
def test_startup_failure_preserves_original_capture_and_never_prealigns(tmp_path,monkeypatch,failure):
    from types import SimpleNamespace
    from DynamicMapping3D.head_lidar.startup import worker
    from FirstAutoTestV8 import main,runtime,config
    settings={'angle_start':-1.2,'increment':.005,'range_min':.1,'range_max':15,
              'carriage_model':{'roi_angle_min_deg':-30,'roi_angle_max_deg':30,
                                'roi_range_min_m':.5,'roi_range_max_m':15}}
    monkeypatch.setattr(config,'CONFIG',settings)
    monkeypatch.setattr(runtime,'carriage_model_diagnostics',None)
    socket=SimpleNamespace(closed=False)
    socket.close=lambda:setattr(socket,'closed',True)
    monkeypatch.setattr('websocket.create_connection',lambda *a,**kw:socket)
    monkeypatch.setattr(main,'ensure_fork_lowered_before_scan',lambda ws:None)
    monkeypatch.setattr(main,'read_car_pose_from_ws',lambda *a,**kw:{'x':0,'y':0,'yaw':0})
    def scan(ws):
        if failure=='required_capture_missing': return SimpleNamespace()
        directory=tmp_path/'scan_captures';directory.mkdir()
        path=directory/'original_failure.json'
        path.write_text(json.dumps({'frames':[],'diagnostics':{'reason':'original failed'}}))
        runtime.carriage_model_diagnostics={'reason':'original failed','scan_capture_path':str(path)}
        raise RuntimeError('original failed')
    monkeypatch.setattr(main,'scan_carriage',scan)
    monkeypatch.setattr('FirstAutoTestV8.route_control.rotate_in_place_to_yaw',
                        lambda *a,**kw:pytest.fail('alignment on failed startup'))
    request=tmp_path/'request.json';output=tmp_path/'startup.json'
    request.write_text(json.dumps({'log_dir':str(tmp_path),'websocket_url':'ws://fake',
                                  'mapping_config':{},'entry_direction':1,'align':True,
                                  'startup_run_id':'failed_startup_test'}))
    with pytest.raises(RuntimeError): worker(request,output)
    saved=json.loads(output.read_text())
    assert saved['status']=='failed' and saved['startup_source']=='legacy_getLaser'
    assert saved['startup_roi_config']['roi_angle_min_deg']==-30
    if failure=='original_scan_failed':
        assert saved['scan_capture_path'].endswith('original_failure.json')
        assert saved['scan_diagnostics']['reason']=='original failed'
    else: assert saved['scan_capture_path'] is None
    assert socket.closed


def test_process_writer_flushes_and_reports_child_failure(tmp_path):
    from DynamicMapping3D.head_lidar.recording import ProcessRunRecorder
    rec=ProcessRunRecorder(tmp_path/'good',load(),{},capacity=16)
    for i in range(5):assert rec.put('scan',frame_id=str(i),packet=packet(i))
    rec.close('completed');rec.check()
    assert len([r for r in rows(tmp_path/'good') if r['kind']=='scan'])==5
    rec=ProcessRunRecorder(tmp_path/'broken',load(),{},capacity=16)
    rec.thread.terminate();rec.thread.join()
    with pytest.raises(RuntimeError,match='exited'):rec.check()
    rec.close('failed')


def test_process_writer_ignores_terminal_sigint_and_flushes_accepted_rows(tmp_path):
    import os,signal,time
    from DynamicMapping3D.head_lidar.recording import ProcessRunRecorder
    rec=ProcessRunRecorder(tmp_path,load(),{},capacity=16)
    try:
        assert rec.put('event',event='ready')
        deadline=time.monotonic()+5
        while time.monotonic()<deadline:
            p=tmp_path/'timeline.jsonl'
            if p.exists() and 'ready' in p.read_text():break
            time.sleep(.01)
        else:pytest.fail('writer not ready')
        os.kill(rec.thread.pid,signal.SIGINT)
        for i in range(5):assert rec.put('scan',frame_id=str(i),packet=packet(i))
    finally:
        rec.close('cancelled')
    rec.check()
    assert rec.thread.exitcode==0
    assert len([r for r in rows(tmp_path) if r['kind']=='scan'])==5
    assert json.loads((tmp_path/'manifest.json').read_text())['status']=='cancelled'


def test_separate_fit_process_preserves_results_and_has_no_motion_socket(tmp_path):
    from DynamicMapping3D.head_lidar.capture import _fit_process
    import multiprocessing
    context=multiprocessing.get_context('spawn')
    packets=context.Queue(2);results=context.Queue(8);stop=context.Event()
    cfg=load();settings={'wall_distance_control':{'front_wall_selector':'patch_plane','sector_half_angle_deg':5}}
    worker=context.Process(target=_fit_process,args=(settings,cfg['side_wall'],1,packets,results,stop))
    worker.start()
    try:
        p=packet(1);packets.put(p)
        kind,snap,row=results.get(timeout=5)
        assert kind=='observation' and row['frame_id']=='1'
        assert snap['front'].distance_m==pytest.approx(3)
        assert snap['walls'].valid and row['front_diagnostics']['inliers']
        assert row['point_encoding']=='indices_into_points'
        from DynamicMapping3D.head_lidar.recording import compact_observation,expand_observation
        stored={'kind':'observation',**row}
        assert compact_observation(stored)==stored
        restored=expand_observation(stored)
        assert restored['side_diagnostics']['selected']['left']['points']
    finally:
        stop.set();worker.join(timeout=3)
        if worker.is_alive():worker.terminate();worker.join()
        for q in (packets,results):q.close()
    assert worker.exitcode==0
