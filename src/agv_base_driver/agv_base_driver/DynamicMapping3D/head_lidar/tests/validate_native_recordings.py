"""Alternating on-board parity/performance using saved inputs; no actuation.

Outputs are comparisons, not manually verified front-wall accuracy labels.
"""
import argparse
import bisect
import json
import math
from pathlib import Path
import resource
import socket
import time
import numpy as np
from .. import compute
from ..config import load, motion_config
from ..front_fusion import FrontFusionFitter
from ..geometry import WallDetector
from ..scans import points_from_packet
from ..mapping import HeadMotionController


def forbid(*args, **kwargs):
    raise RuntimeError('network forbidden in offline native validation')


def stats(values):
    return dict(median=float(np.percentile(values,50)), p95=float(np.percentile(values,95)),
                maximum=float(max(values)), count=len(values))


def inputs(directory, spacing=.2):
    poses=[];packets=[];next_at=-math.inf;last=None;path=0.
    with (directory/'timeline.jsonl').open() as source:
        for line in source:
            if '"wheel_pose"' not in line and '"kind":"scan"' not in line[:120]:continue
            row=json.loads(line)
            if row.get('kind')=='scan':
                p=row['packet'];t=p['scan_received_at']
                if t>=next_at:packets.append(p);next_at=t+spacing
            elif row.get('kind')=='control':
                p=row.get('wheel_pose') or {}
                if 'received_at' not in p or (last and p['received_at']<=last['received_at']):continue
                if last:path+=math.hypot(p['x']-last['x'],p['y']-last['y'])
                poses.append(dict(p,path_m=path));last=p
    stamps=[p['received_at'] for p in poses];result=[]
    for packet in packets:
        stamp=packet['scan_received_at'];i=bisect.bisect_left(stamps,stamp)
        if not 0<i<len(poses):continue
        history=poses[max(0,i-30):i+2]
        result.append((packet,dict(poses=history,issued_at=history[-1]['received_at'],feedback_timeout_s=1.)))
    return result


def geometry(rows, backend):
    cfg=load();cfg['compute_backend']=backend
    detector=WallDetector(cfg['side_wall'],backend)
    fitter=FrontFusionFitter(cfg['side_wall'],cfg['front_wall'],1,backend)
    controller=HeadMotionController(None,motion_config(cfg),side_config=cfg['side_wall'])
    out=[];timings=[]
    start_cpu=time.process_time()
    for packet,ctx in rows:
        start=time.perf_counter();sd={};fd={}
        points=points_from_packet(packet,backend);t1=time.perf_counter()
        wall=detector.estimate(points,frame_id=packet['frame_id'],timestamp=packet['scan_received_at'],diagnostics=sd);t2=time.perf_counter()
        try:
            front=fitter.estimate(points,wall,sd,packet,ctx,fd);error=None
        except compute.ComputeError:raise
        except Exception as exc:front=None;error=str(exc)
        t3=time.perf_counter()
        snap=dict(scan_ok=True,timestamp=packet['scan_received_at'],frame_id=packet['frame_id'],
                  laser_offset=packet.get('laser_offset'),front=front,front_error=error,
                  front_pose=fd.get('associated_pose'),front_fusion=fd)
        now=ctx['poses'][-2]['received_at'];pose=ctx['poses'][-2]
        actual=controller._front_distance(snap,now,traveled_m=pose['path_m'])
        allowed,mode,usable=controller._entry_front_mode(snap,front=actual,pose=pose,scan_ok=True,
            entry_ready=controller.reference_anchor is not None,target=2.1)
        out.append(dict(wall=wall.as_dict(),side=sd,front=front.as_dict() if front else None,
                        error=error,fd=fd,allowed=allowed,mode=mode,actual=actual))
        timings.append(dict(points=(t1-start)*1000,side=(t2-t1)*1000,front=(t3-t2)*1000,total=(t3-start)*1000))
    return out,dict(timing={key:stats([t[key] for t in timings]) for key in timings[0]},
                    cpu_seconds=time.process_time()-start_cpu,rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)


def compare(a,b):
    assert len(a)==len(b)
    maxdist=maxangle=0.;fronts=0
    for i,(x,y) in enumerate(zip(a,b)):
        for key in ('error','allowed','mode'):
            assert x[key]==y[key],(i,key,x[key],y[key])
        assert (x['wall']['valid'],x['wall']['reason'])==(y['wall']['valid'],y['wall']['reason']),(i,'wall validity')
        for key in ('left_m','right_m','width_m','rms_m'):
            delta=abs(x['wall'][key]-y['wall'][key]);maxdist=max(maxdist,delta);assert delta<=1e-5,(i,key,delta)
        for key in ('left_yaw','right_yaw'):
            delta=abs(x['wall'][key]-y['wall'][key]);maxangle=max(maxangle,delta);assert delta<=1e-5,(i,key,delta)
        assert (x['front'] is None)==(y['front'] is None),(i,'front presence')
        if x['front'] is not None:
            fronts+=1
            for key in ('distance_m','angle_error_rad'):
                delta=abs(x['front'][key]-y['front'][key]);assert delta<=1e-5,(i,key,delta)
                if key=='distance_m':maxdist=max(maxdist,delta)
                else:maxangle=max(maxangle,delta)
            assert np.shape(x['fd']['inliers'])==np.shape(y['fd']['inliers']) and np.allclose(x['fd']['inliers'],y['fd']['inliers'],rtol=0,atol=1e-12),(i,'front selected points')
        for label in ('left','right'):
            cx=x['side']['candidates'][label];cy=y['side']['candidates'][label]
            assert [c['reason'] for c in cx]==[c['reason'] for c in cy],(i,label,'candidate reasons')
            for one,two in zip(cx,cy):
                assert np.shape(one['points'])==np.shape(two['points']) and np.allclose(one['points'],two['points'],rtol=0,atol=1e-12),(i,label,'candidate points')
    return dict(frames=len(a),accepted_fronts=fronts,max_distance_delta_m=maxdist,max_angle_delta_rad=maxangle,
                same_gate_decisions=True,same_selected_points=True)


def startup(path,repeats):
    from ..bootstrap import legacy_path
    legacy_path()
    from FirstAutoTestV8.diagnostics.compare_captures import compare_capture
    from FirstAutoTestV8.core import carriage_model as core
    from FirstAutoTestV8 import main, lidar
    from FirstAutoTestV8.config import CONFIG
    model=json.loads(path.read_text())['config']['carriage_model'];results={};timings={'python':[],'cpp':[]}
    # Imported helpers hold aliases; replace only within this offline process.
    import FirstAutoTestV8.diagnostics.compare_captures as comparison
    original_voxel=comparison.voxel_downsample
    original_scan=main.scan_to_xy
    payload=json.loads(path.read_text());laser=payload['frames'][0]['laser']
    for key in ('angle_start','increment','range_min','range_max'):CONFIG[key]=laser[key]
    original_points=original_scan(laser['scan'])
    for round in range(repeats):
        for backend in (('python','cpp') if round%2==0 else ('cpp','python')):
            restore=compute.install_startup(backend)
            comparison.voxel_downsample=core.voxel_downsample
            try:
                current=main.scan_to_xy(laser['scan'])
                assert [x['index'] for x in current]==[x['index'] for x in original_points]
                assert np.allclose([[x['x'],x['y']] for x in current],[[x['x'],x['y']] for x in original_points],rtol=0,atol=1e-12)
                t=time.perf_counter();result=compare_capture(path,model);elapsed=(time.perf_counter()-t)*1000
                results[backend]=result;timings[backend].append(elapsed)
                print('startup',path.parent.parent.name,backend,round,round_value(elapsed),flush=True)
            finally:
                comparison.voxel_downsample=original_voxel;restore()
    a,b=results['python'],results['cpp'];corner=float(np.max(np.abs(a['corner']-b['corner'])))
    assert corner<=.001,(path,'corner',corner)
    assert abs(a['yaw_deg']-b['yaw_deg'])<=.02,(path,'yaw')
    assert a['accepted_frames']==b['accepted_frames'] and a['fit_method']==b['fit_method']
    for key in ('width_m','length_m'):assert abs(a[key]-b[key])<=.001,(path,key,a[key],b[key])
    serial=lambda r:{k:v.tolist() if isinstance(v,np.ndarray) else str(v) if isinstance(v,Path) else v for k,v in r.items()}
    return dict(capture=str(path),python=serial(a),cpp=serial(b),max_corner_delta_m=corner,
                timing_ms={k:stats(v) for k,v in timings.items()},cold_ms={k:v[0] for k,v in timings.items()})


def round_value(value):return float('%.3f'%value)


def main():
    p=argparse.ArgumentParser();p.add_argument('runs',nargs='+',type=Path);p.add_argument('--output',required=True,type=Path);p.add_argument('--rounds',type=int,default=4)
    a=p.parse_args();socket.socket.connect=forbid;report=dict(real_logs=[],startup=[],commands_sent=False,human_labels=False)
    for directory in a.runs:
        rows=inputs(directory);outputs={};timings={'python':[],'cpp':[]}
        # Full sequence parity, followed by alternating warm measurements.
        for backend in ('python','cpp'):
            outputs[backend],timing=geometry(rows,backend);timings[backend].append(timing)
            print(directory.name,backend,'frames',len(rows),'fit',timing['timing']['total'],flush=True)
        parity=compare(outputs['python'],outputs['cpp'])
        for iteration in range(a.rounds):
            selected=rows[min(30,len(rows)//4):min(30,len(rows)//4)+64]
            for backend in (('cpp','python') if iteration%2==0 else ('python','cpp')):
                _,timing=geometry(selected,backend);timings[backend].append(timing)
        report['real_logs'].append(dict(run=directory.name,parity=parity,measurements=timings))
        captures=sorted((directory/'scan_captures').glob('*.json'))
        if captures:report['startup'].append(startup(captures[0],a.rounds))
        a.output.write_text(json.dumps(report,indent=2))
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
