"""Read-only preflight: subscribe and fit with full recording; no drive socket."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import statistics
import time
import sys
from ..config import load,motion_config
from ..mapping import HeadMotionController
from ..capture import ProcessCaptureService as CaptureService
from ..recording import ProcessRunRecorder as RunRecorder

def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--duration',type=float,default=20)
    args=parser.parse_args();sys.setswitchinterval(.0005);cfg=load();settings=motion_config(cfg)
    directory=Path(cfg['log_dir'])/('readonly_check_'+datetime.now().strftime('%Y%m%d_%H%M%S'))
    rec=RunRecorder(directory,cfg,settings,capacity=cfg['record_queue_size'])
    controller=HeadMotionController(None,settings,side_config=cfg['side_wall'],scan_url=cfg['websocket_url'])
    capture=CaptureService(controller,rec);capture.start();seen=set();samples=[];age=[];last_print=0
    print('[只读采集检查] 不打开速度接口，不发送任何运动指令。日志 '+str(directory),flush=True)
    try:
        end=time.monotonic()+args.duration
        while time.monotonic()<end:
            snap=capture.read();now=time.monotonic()
            if snap.get('scan_ok') and snap.get('frame_id') not in seen:
                seen.add(snap['frame_id']);sample={'fit_ms':snap['fit_ms'],'age_s':now-snap['timestamp'],
                    'front_m':snap['front'].distance_m if snap['front'] else None,
                    'side_reason':snap['walls'].reason,'timings_ms':snap.get('timings_ms')}
                samples.append(sample)
            if now-last_print>=1:
                last_print=now
                print(json.dumps(samples[-1] if samples else snap,ensure_ascii=False,default=str),flush=True)
            time.sleep(.02)
    finally:
        capture.close();rec.close('readonly_completed')
    rec.check()
    summary={'log_dir':str(directory),'duration_s':args.duration,'observations':len(samples),
       'fit_median_ms':statistics.median(s['fit_ms'] for s in samples) if samples else None,
       'fit_max_ms':max((s['fit_ms'] for s in samples),default=None),
       'age_median_s':statistics.median(s['age_s'] for s in samples) if samples else None,
       'age_max_s':max((s['age_s'] for s in samples),default=None),
       'fresh_observations':sum(0<=s['age_s']<=cfg['side_wall']['max_scan_age_s'] for s in samples),
       'front_valid':sum(s['front_m'] is not None for s in samples)}
    (directory/'readonly_summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2))
    print('[只读检查完成] '+json.dumps(summary,ensure_ascii=False),flush=True)

if __name__=='__main__': main()
