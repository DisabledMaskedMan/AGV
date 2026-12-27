"""Synthetic process pipeline timing/CPU; never uses vehicle sockets."""
import json
from pathlib import Path
import time
import numpy as np
from ..config import load,motion_config
from ..mapping import HeadMotionController
from ..capture import ProcessCaptureService
from ..recording import ProcessRunRecorder
from .test_capture_process import StaticSubscriber


def proc(pid):
    values=Path('/proc/'+str(pid)+'/stat').read_text().split()
    return {'ticks':int(values[13])+int(values[14]),'rss_kib':int(values[23])*4}


def run(root,mode,duration=4.,backend="python"):
    cfg=load();cfg['compute_backend']=backend;cfg['front_wall']['mode']=mode;cfg['simulation']=True
    settings=motion_config(cfg);directory=Path(root)/mode
    c=HeadMotionController(None,settings,side_config=cfg['side_wall'],scan_url='synthetic://no-network')
    rec=ProcessRunRecorder(directory,cfg,settings)
    cap=ProcessCaptureService(c,rec,subscriber_factory=StaticSubscriber);cap.start()
    seen=set();ages=[];fits=[];transfers=[];context_ms=[]
    try:
        time.sleep(.5);pids={'receiver':cap.receive_worker.pid,'fitter':cap.fit_worker.pid,'writer':rec.thread.pid}
        before={k:proc(pid) for k,pid in pids.items()}
        start=time.monotonic()
        while time.monotonic()-start<duration:
            now=time.monotonic();t=time.perf_counter()
            cap.update_context({'issued_at':now,'feedback_timeout_s':1.,'poses':[
                dict(received_at=now-1.,x=0.,y=0.,yaw=0.,path_m=0.),
                dict(received_at=now,x=0.,y=0.,yaw=0.,path_m=0.)]})
            context_ms.append((time.perf_counter()-t)*1000)
            snap=cap.read()
            if snap.get('scan_ok') and snap['frame_id'] not in seen:
                seen.add(snap['frame_id']);ages.append(now-snap['timestamp'])
                fits.append(snap['fit_ms']);transfers.append(snap['result_transfer_s'])
            time.sleep(.02)
        elapsed=time.monotonic()-start
        after={k:proc(pid) for k,pid in pids.items()}
    finally:cap.close();rec.close('synthetic_benchmark')
    import os
    tick=os.sysconf('SC_CLK_TCK')
    stats=lambda values:{'median':float(np.percentile(values,50)),'p95':float(np.percentile(values,95)),'max':max(values)}
    with (directory/'timeline.jsonl').open() as source:
        raw_count=sum('"kind":"scan"' in line[:100] for line in source)
    return {'backend':backend,'mode':mode,'elapsed_s':elapsed,'independent_raw_scans':raw_count,'displayed_latest_results':len(seen),
        'scan_to_read_s':stats(ages),'fit_ms':stats(fits),'transfer_s':stats(transfers),
        'context_offer_ms':stats(context_ms),'workers':{
            k:{'cpu_core_percent':100*(after[k]['ticks']-before[k]['ticks'])/tick/elapsed,
               'rss_kib':after[k]['rss_kib']} for k in pids},'synthetic_only':True}


if __name__=='__main__':
    import sys
    root=Path(sys.argv[1]);root.mkdir(parents=True,exist_ok=True)
    result=[run(root,mode) for mode in ('legacy','side_guided')]
    (root/'report.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result,indent=2))
