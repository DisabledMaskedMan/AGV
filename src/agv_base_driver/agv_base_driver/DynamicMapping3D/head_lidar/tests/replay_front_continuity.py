"""Counterfactual gates on recorded entry scans/poses; never sends commands."""
import argparse
import bisect
import importlib.util
import json
import math
from collections import Counter
from pathlib import Path
import time

import numpy as np

from ..config import load, motion_config
from ..front_fusion import FrontFusionFitter
from ..geometry import WallDetector
from ..mapping import HeadMotionController
from ..scans import points_from_packet


def replay(directory, previous_module, step=.2):
    directory=Path(directory)
    poses=[];origin=None;end=math.inf;previous=None;path=0.
    with (directory/'timeline.jsonl').open() as source:
        for line in source:
            if '"wheel_pose"' not in line and 'head_motion_start_reference' not in line and 'mapping_segment_completed' not in line:
                continue
            row=json.loads(line)
            if row.get('segment_name') not in (None,'mapping_s_to_a'):continue
            if row.get('event')=='head_motion_start_reference':origin=row['wheel_origin']
            if row.get('event')=='mapping_segment_completed':end=min(end,row['t'])
            if row.get('kind')!='control' or row.get('segment_name')!='mapping_s_to_a':continue
            p=row.get('wheel_pose') or {}
            if not all(k in p for k in ('x','y','yaw','received_at')):continue
            if previous and p['received_at']<=previous['received_at']:continue
            if previous:path+=math.hypot(p['x']-previous['x'],p['y']-previous['y'])
            poses.append(dict(p,path_m=path));previous=p
    if not poses:return {'run':directory.name,'error':'no entry wheel reception poses'}
    origin=origin or poses[0]
    stamps=[p['received_at'] for p in poses]
    manifest=json.loads((directory/'manifest.json').read_text())
    cfg=load();entry=manifest.get('config',{}).get('entry_direction',1)
    settings=motion_config(cfg)
    c=HeadMotionController(None,settings,side_config=cfg['side_wall'],entry_direction=entry)
    c.side.hold_yaw=origin['yaw'];c._diagnostic_context={}
    old=previous_module.FrontMeasurementTracker(c.wheel['radar_stable_samples'],c.wheel['radar_jump_gate_m'])
    detector=WallDetector(cfg['side_wall'])
    fitter=FrontFusionFitter(cfg['side_wall'],cfg['front_wall'],entry)
    cases=[];next_at=-math.inf;pose_cursor=0
    with (directory/'timeline.jsonl').open() as source:
        for line in source:
            if not ('"kind":"scan"' in line[:120] or '"kind": "scan"' in line[:120]):continue
            row=json.loads(line);packet=row['packet'];stamp=packet['scan_received_at']
            if not stamps[0]<=stamp<=min(stamps[-1],end) or stamp<next_at:continue
            next_at=stamp+step
            hi=bisect.bisect_left(stamps,stamp)
            pose=poses[min(hi,len(poses)-1)];now=pose['received_at']
            while pose_cursor<len(poses) and poses[pose_cursor]['received_at']<=now:
                c.side.history.add(poses[pose_cursor]);pose_cursor+=1
            lo=max(0,bisect.bisect_left(stamps,stamp-4.))
            history=poses[lo:min(len(poses),hi+2)]
            ctx={'poses':history,'issued_at':history[-1]['received_at'],'feedback_timeout_s':1.}
            points=points_from_packet(packet);sd={};fd={};fit_begin=time.perf_counter()
            wall=detector.estimate(points,frame_id=packet['frame_id'],timestamp=stamp,diagnostics=sd)
            try:
                front=fitter.estimate(points,wall,sd,packet,ctx,fd);error=None
            except Exception as exc:front=None;error=str(exc)
            fit_ms=(time.perf_counter()-fit_begin)*1000
            snap={'scan_ok':True,'timestamp':stamp,'frame_id':packet['frame_id'],
                'front':front,'front_pose':fd.get('associated_pose'),'front_error':error,
                'front_fusion':fd,'laser_offset':packet.get('laser_offset')}
            progress=entry*((pose['x']-origin['x'])*math.cos(origin['yaw'])+(pose['y']-origin['y'])*math.sin(origin['yaw']))
            side=c.side.step(wall,now=now,yaw=pose['yaw'],progress=progress,direction=entry,
                phase='entry',pose=pose,laser_offset=packet.get('laser_offset'),scan_ok=True)
            t=time.perf_counter();old_front=old.update(snap,now,1.)
            old_ms=(time.perf_counter()-t)*1000
            t=time.perf_counter();actual=c._front_distance(snap,now,traveled_m=pose['path_m'])
            allowed,mode,usable=c._entry_front_mode(snap,front=actual,pose=pose,scan_ok=True,
                entry_ready=c.reference_anchor is not None,target=2.1)
            new_ms=(time.perf_counter()-t)*1000
            cases.append(dict(frame_id=packet['frame_id'],timestamp=stamp,progress_m=progress,
                measured_m=actual,prediction_m=c.front_tracker.predicted,geometry_error=error,
                old_wait=old_front is None or side.speed==0,new_wait=not allowed or side.speed==0,
                old_front_wait=old_front is None,new_front_wait=not allowed,
                side_wait=side.speed==0,side_state=side.state,side_steering_rad=side.steering,
                mode=mode,fit_ms=fit_ms,old_logic_ms=old_ms,new_logic_ms=new_ms,
                old_total_ms=fit_ms+old_ms,new_total_ms=fit_ms+new_ms))
    def episodes(key):
        return sum(bool(row[key]) and (i==0 or not cases[i-1][key]) for i,row in enumerate(cases))
    def p95(key):return float(np.percentile([r[key] for r in cases],95)) if cases else None
    summary=dict(run=directory.name,frames=len(cases),sample_interval_s=step,
        old_wait_episodes=episodes('old_wait'),new_wait_episodes=episodes('new_wait'),
        old_front_wait_episodes=episodes('old_front_wait'),new_front_wait_episodes=episodes('new_front_wait'),
        removed_wait_samples=sum(r['old_wait'] and not r['new_wait'] for r in cases),
        prediction_while_side_driving_samples=sum(r['mode']=='odometry_prediction' and not r['side_wait'] for r in cases),
        new_modes=dict(Counter(r['mode'] for r in cases)),new_logic_p95_ms=p95('new_logic_ms'),
        old_total_p95_ms=p95('old_total_ms'),new_total_p95_ms=p95('new_total_ms'),
        fixed_recorded_trajectory=True,human_labels_available=False,commands_sent=False,
        note='Counterfactual gates on recorded poses; not a closed-loop drive or accuracy labels.')
    if cases:summary['total_p95_ratio']=summary['new_total_p95_ms']/summary['old_total_p95_ms']
    return {'summary':summary,'cases':cases}


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('runs',nargs='+')
    p.add_argument('--baseline',required=True);p.add_argument('--output',required=True)
    a=p.parse_args()
    spec=importlib.util.spec_from_file_location('DynamicMapping3D.head_lidar._previous_front',a.baseline)
    previous=importlib.util.module_from_spec(spec);spec.loader.exec_module(previous)
    result=[replay(run,previous) for run in a.runs]
    Path(a.output).write_text(json.dumps(result,ensure_ascii=False,indent=2))
    print(json.dumps([r.get('summary',r) for r in result],ensure_ascii=False,indent=2))
