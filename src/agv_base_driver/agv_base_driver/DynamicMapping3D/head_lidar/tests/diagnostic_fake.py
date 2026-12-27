"""Deterministic fake hardware for tests/screenshots, never opens robot sockets."""
import copy
import json
import math
from pathlib import Path
from .test_mapping_integration import FakeWorld,SimController,SimulationIO
from .test_recording_dashboard import packet
from ..capture import CaptureService
from ..mapping import HeadMotionController
from ..motion import run_motion_trip
from ..recording import RunRecorder
from ..config import load


class LoggedFakeController(SimController):
    def _mapping_status(self):
        return {'movement':bool(self.world.speed),'agvSpeed':{'x':self.world.speed,'t':0}}
    def _sample(self,now,summary,**payload):
        self.samples.append(payload)
        HeadMotionController._sample(self,now,summary,**payload)


class FakeCapture(CaptureService):
    """Pump independent scans also during preparation and A-point wait."""
    def __init__(self,controller,recorder):
        super().__init__(controller,recorder);self.world=controller.world;self.number=0
        self.missing_front=False;self.stale=False
    def start(self): pass
    def read(self):
        self.recorder.check();self.number+=1
        truth=self.world.snapshot();front=truth['front'].distance_m
        p=packet(self.number,front=front,walls=truth['walls'].valid,entry=self.world.entry)
        p['scan_received_at']=self.world.now-(self.controller.side_cfg['max_scan_age_s']+.1 if self.stale else 0)
        p['message_received_at']=self.world.now
        self._raw(p)
        snap=self.consume(p)
        if self.missing_front: snap['front']=None;snap['front_error']='synthetic front dropout'
        # Real time pacing only lets the asynchronous writer drain, not fake odometry.
        return snap
    def close(self): pass


class Journal:
    def __init__(self,recorder): self.recorder=recorder
    def say(self,text): print(text,flush=True)
    def update(self,**kw): self.recorder.put('event',event='journal_phase',**kw)
    def record_event(self,event,**kw): self.recorder.put('event',event=event,**kw)


def generate(directory,entry=1,*,terminal=True):
    directory=Path(directory)
    if directory.exists() and any(directory.iterdir()): raise FileExistsError('use a new empty synthetic run directory')
    world=FakeWorld(entry);c=LoggedFakeController(world)
    c.control['front_wall_selector']='patch_plane'
    # Fake scene is 0.7m long: front 1.2m at S, 0.5m at A.
    cfg=load();cfg['entry_direction']=entry;cfg['log_dir']=str(Path(directory).resolve())
    cfg['simulation']=True
    rec=RunRecorder(directory,cfg,c.config,capacity=512,clock=lambda:world.now)
    c.diagnostics_recorder=rec;cap=FakeCapture(c,rec);c.snapshot_reader=cap.read
    def startup():
        for _ in range(5): world.sleep(.1);cap.read()
        # A clearly separate original-startup fixture, not a head frame.
        path=Path(directory)/'scan_captures'/'synthetic_startup.json';path.parent.mkdir(parents=True,exist_ok=True)
        p=packet(1,front=1.2)
        result={'width_m':2.1,'length_m':4.2,'left_wall_yaw':0,'target_yaw':0,
                'scan_capture_path':str(path.resolve()),'startup_source':'synthetic_legacy_getLaser',
                'startup_scan_geometry':{k:p[k] for k in ('angle_start','increment','range_min','range_max')}}
        path.write_text(json.dumps({'format':'FirstAutoTestV8.scan_capture.v1',
            'config':{'carriage_model':{'roi_angle_min_deg':-30,'roi_angle_max_deg':30,'roi_range_min_m':.5,'roi_range_max_m':15}},
            'frames':[{'laser':{k:v for k,v in p.items() if k in ('scan','angle_start','increment','range_min','range_max')},'pose':{'x':0,'y':0,'yaw':0}}],
            'scan_result':result},allow_nan=True))
        (Path(directory)/'startup.json').write_text(json.dumps(result))
        return result
    def confirm():
        assert world.speed==0
        for _ in range(15): world.sleep(.1);cap.read()
    try:
        run_motion_trip(c,startup,confirm,Journal(rec))
    finally:
        c.stop();c._close();cap.close();rec.close('completed' if len(c.completed_legs)==2 else 'failed')
    rec.check()
    return c,rec


if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser(description='离线假硬件日志样本；不连接车辆')
    p.add_argument('--output',required=True);p.add_argument('--entry',type=int,choices=(-1,1),default=1)
    a=p.parse_args();generate(a.output,a.entry)
