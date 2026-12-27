"""Bounded read-only replay of existing logs; no network or chassis imports used."""
import argparse
import bisect
from collections import Counter
import json
import math
from pathlib import Path
import resource
import time
import numpy as np
from ..config import load,motion_config
from ..front_fusion import FrontFusionFitter
from ..geometry import WallDetector
from ..mapping import HeadMotionController
from ..scans import points_from_packet


def replay(directory,limit=300):
    cfg=load();settings=motion_config(cfg)
    manifest=json.loads((directory/'manifest.json').read_text())
    entry=manifest.get('config',{}).get('entry_direction',1)
    poses=[];path=0.;previous=None
    with (directory/'timeline.jsonl').open() as source:
        for line in source:
            if '"wheel_pose"' not in line:continue
            row=json.loads(line)
            if row.get('kind')!='control' or not row.get('wheel_pose'):continue
            p=row['wheel_pose']
            if not all(k in p for k in ('x','y','yaw','received_at')):continue
            if previous and p['received_at']<=previous['received_at']:continue
            if previous:path+=math.hypot(p['x']-previous['x'],p['y']-previous['y'])
            poses.append(dict(p,path_m=path));previous=p
    if not poses:return {'run':directory.name,'error':'no recorded wheel reception poses'}
    stamps=[p['received_at'] for p in poses]
    detector=WallDetector(cfg['side_wall'])
    fitter=FrontFusionFitter(cfg['side_wall'],cfg['front_wall'],entry)
    old=HeadMotionController(None,settings,side_config=cfg['side_wall'],entry_direction=entry)
    cases=[];reasons=Counter();start=time.perf_counter();cpu=time.process_time()
    with (directory/'timeline.jsonl').open() as source:
        for line in source:
            if not ('"kind":"scan"' in line[:120] or '"kind": "scan"' in line[:120]):continue
            row=json.loads(line);p=row['packet'];stamp=p['scan_received_at']
            if stamp<stamps[0] or stamp>stamps[-1]:continue
            hi=bisect.bisect_left(stamps,stamp)
            lo=max(0,bisect.bisect_left(stamps,stamp-4.))
            history=poses[lo:min(len(poses),hi+2)]
            context={'poses':history,'issued_at':history[-1]['received_at'],'feedback_timeout_s':1.}
            points=points_from_packet(p);sd={};t=time.perf_counter()
            wall=detector.estimate(points,frame_id=p['frame_id'],timestamp=stamp,diagnostics=sd)
            side_ms=(time.perf_counter()-t)*1000
            t=time.perf_counter();old_value=None
            try:old_value=old._front_estimate(p).distance_m
            except Exception:pass
            old_ms=(time.perf_counter()-t)*1000
            fd={};new_value=None;t=time.perf_counter()
            try:new_value=fitter.estimate(points,wall,sd,p,context,fd).distance_m;reason='ok'
            except Exception as exc:reason=str(exc)
            new_ms=(time.perf_counter()-t)*1000
            reasons[reason]+=1
            cases.append({'frame_id':p['frame_id'],'timestamp':stamp,'old_m':old_value,'new_m':new_value,
                'reason':reason,'side_ms':side_ms,'old_front_ms':old_ms,'new_front_ms':new_ms,
                'old_total_ms':side_ms+old_ms,'new_total_ms':side_ms+new_ms,
                'front_count':len(fd.get('inliers',[])),'coverage_m':fd.get('coverage_m'),
                'old_new_delta_m':abs(old_value-new_value) if old_value is not None and new_value is not None else None})
            if len(cases)>=limit:break
    metric=lambda key,pct:float(np.percentile([c[key] for c in cases],pct)) if cases else None
    summary={'run':directory.name,'samples':len(cases),'reasons':dict(reasons),
        'old_valid':sum(c['old_m'] is not None for c in cases),'new_valid':sum(c['new_m'] is not None for c in cases),
        'old_total_p95_ms':metric('old_total_ms',95),'new_total_p95_ms':metric('new_total_ms',95),
        'old_front_p95_ms':metric('old_front_ms',95),'new_front_p95_ms':metric('new_front_ms',95),
        'old_total_median_ms':metric('old_total_ms',50),'new_total_median_ms':metric('new_total_ms',50),
        'elapsed_s':time.perf_counter()-start,'cpu_s':time.process_time()-cpu,
        'max_rss_kib':resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
        'human_labels_available':False,'note':'Algorithm disagreement is not ground-truth accuracy.'}
    if cases:summary['p95_ratio']=summary['new_total_p95_ms']/summary['old_total_p95_ms']
    return {'summary':summary,'cases':cases}


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('runs',nargs='+');p.add_argument('--output',required=True)
    p.add_argument('--limit',type=int,default=300);a=p.parse_args()
    result=[replay(Path(name),a.limit) for name in a.runs]
    Path(a.output).write_text(json.dumps(result,ensure_ascii=False,indent=2))
    print(json.dumps([r.get('summary',r) for r in result],ensure_ascii=False,indent=2))
