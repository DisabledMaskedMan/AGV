"""Saved synthetic geometry for browser checks; never connects to the vehicle."""
import json
import math
from pathlib import Path
from ..capture import CaptureService
from ..config import load,motion_config
from ..mapping import HeadMotionController
from ..recording import RunRecorder
from ..front_diagnostics import estimate_front_wall
from ..geometry import WallDetector
from ..scans import points_from_packet
from .test_recording_dashboard import packet


def generate(root):
    root=Path(root);root.mkdir(parents=True,exist_ok=True)
    cfg=load();cfg['simulation']=True
    controller=HeadMotionController(None,motion_config(cfg),side_config=cfg['side_wall'])
    now=[1000.];cfg['log_dir']=str(root/'fusion_synthetic')
    rec=RunRecorder(root/'fusion_synthetic',cfg,controller.config,clock=lambda:now[0])
    cap=CaptureService(controller,rec);choices={};position=0.;speed=0.
    try:
        for i in range(95):
            now[0]=1000+i*.25;position+=speed*.25;t=now[0]
            p=packet(i+1,front=math.inf if 12<=i<=15 or i>=75 else 4.2-position)
            p['scan_received_at']=p['message_received_at']=t
            if i in (8,9):
                for j,raw in enumerate(p['scan']):
                    a=p['angle_start']+j*p['increment']
                    if math.isfinite(raw) and math.sin(a)>0 and abs(raw/1000*math.sin(a)-1.05)<1e-6:
                        p['scan'][j]=math.inf
            poses=[dict(received_at=t+d,x=position,y=0.,yaw=0.,path_m=position) for d in (-.01,.01)]
            cap.update_context({'poses':poses,'issued_at':t+.01,'feedback_timeout_s':1.})
            cap._raw(p);snap=cap.consume(p)
            measured=controller.front_tracker.update(snap,t,1.)
            allowed,mode,usable=controller._entry_front_mode(snap,front=measured,
                pose=poses[-1],scan_ok=True,entry_ready=controller.front_tracker.anchor is not None,target=2.1)
            speed=.1 if allowed else 0.
            source=snap['front_fusion'].get('corridor_source')
            label=('near' if mode=='front_near_target_wait' else
                   'reference' if source=='reference_assisted' and measured is not None else
                   'measured' if measured is not None else 'missing' if 12<=i<=15 else 'confirming')
            choices.setdefault(label,i*3+2)
            rec.put('control',frame_id=p['frame_id'],segment_name='mapping_s_to_a',
                front_wall_m=measured,front_prediction_m=controller.front_tracker.predicted,
                front_mode=mode,front_source=controller._diagnostic_context.get('front_source'),
                front_requires_measurement=controller._front_requires_measurement,
                front_length_check='consistent' if measured is not None else 'unknown',
                front_estimated_length_m=measured+position if measured is not None else None,
                speed_m_s=speed,remaining_m=usable-2.1 if usable is not None else None,
                side={'state':'WALL_TRACKING' if speed else 'WAIT_WALL','target_left_m':1.05},
                wheel_pose=poses[-1])
    finally:rec.close('completed')
    # Genuine legacy fitter with the old field shape, saved separately.
    now[0]=2000.;legacy_cfg={**cfg,'front_wall':{'mode':'legacy'},'log_dir':str(root/'legacy_synthetic')}
    rec=RunRecorder(root/'legacy_synthetic',legacy_cfg,{},clock=lambda:now[0])
    p=packet(1,front=4.2);p['scan_received_at']=2000.
    points=points_from_packet(p);sd={};fd={}
    wall=WallDetector(cfg['side_wall']).estimate(points,frame_id='1',timestamp=2000.,diagnostics=sd)
    front=estimate_front_wall(p,config={'front_wall_selector':'patch_plane'},diagnostics=fd)
    rec.put('scan',frame_id='1',packet=p)
    rec.put('observation',frame_id='1',points=points.tolist(),walls=wall.as_dict(),
            side_diagnostics=sd,front=front.as_dict(),front_diagnostics=fd)
    rec.put('control',frame_id='1',front_wall_m=front.distance_m,side={})
    rec.close('completed')
    # Resolve indexes from the actual recorder, whose initial manifest is a row.
    rows=[json.loads(x) for x in (root/'fusion_synthetic/timeline.jsonl').read_text().splitlines()]
    resolved={}
    for k,index in choices.items():
        frame=str((index-2)//3+1)
        resolved[k]=next(j for j,r in enumerate(rows) if r.get('kind')=='control' and r.get('frame_id')==frame)
    (root/'choices.json').write_text(json.dumps(resolved))
    return resolved


if __name__=='__main__':
    import sys
    print(generate(sys.argv[1]))
