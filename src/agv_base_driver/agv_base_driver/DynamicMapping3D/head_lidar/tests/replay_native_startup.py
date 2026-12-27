"""Replay the actual startup scan orchestration with saved laser/pose replies.

No websocket object is constructed. All four scan/pose IO functions are
replaced before either orchestration is installed, and network is prohibited.
"""
import argparse
import contextlib
import copy
import io
import json
import math
from pathlib import Path
import socket
import time
import numpy as np
from .. import compute
from ..bootstrap import legacy_path
legacy_path()
from FirstAutoTestV8 import main, runtime
from FirstAutoTestV8.config import CONFIG


def run(path,backend):
    payload=json.loads(path.read_text());saved=copy.deepcopy(CONFIG)
    originals={k:getattr(main,k) for k in ('read_laser4_from_ws_filter','read_laser_from_ws_filter',
                                          'read_laser_packet_from_ws','read_car_pose_from_ws')}
    frames=sorted(payload.get('discarded_frames',[])+payload['frames'],key=lambda x:x['sample_number'])
    cursor=[-1]
    def packet(ws):
        cursor[0]+=1;laser=frames[cursor[0]]['laser'];offset=laser.get('laserOffset',laser.get('laser_offset'))
        if not isinstance(offset,dict):offset=dict(zip(('x','y','yaw'),offset))
        return dict(scan=laser['scan'],laser_offset=offset)
    def pose(*args,**kwargs):return dict(frames[cursor[0]]['pose'])
    CONFIG.update(copy.deepcopy(payload['config']))
    # Older captures stored repeated frames and no uniqueness setting.
    CONFIG['scan_require_unique_frames']=payload['config'].get('scan_require_unique_frames',False)
    CONFIG['carriage_model']['diagnostic_plots_enabled']=False
    first=frames[0]['laser']
    for key in ('angle_start','increment','range_min','range_max'):CONFIG[key]=first[key]
    main.read_laser4_from_ws_filter=lambda:None
    main.read_laser_from_ws_filter=lambda ws:None
    main.read_laser_packet_from_ws=packet
    main.read_car_pose_from_ws=pose
    restore=compute.install_startup(backend)
    stdout=io.StringIO()
    try:
        start=time.perf_counter()
        with contextlib.redirect_stdout(stdout):result=main._scan_carriage_fixed_model(None)
        elapsed=(time.perf_counter()-start)*1000
        return dict(result=vars(result),diagnostics=copy.deepcopy(runtime.carriage_model_diagnostics),
                    elapsed_ms=elapsed,stdout=stdout.getvalue(),frames_requested=cursor[0]+1)
    finally:
        restore();CONFIG.clear();CONFIG.update(saved)
        for k,fn in originals.items():setattr(main,k,fn)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('captures',nargs='+',type=Path);p.add_argument('--output',required=True,type=Path);a=p.parse_args()
    socket.socket.connect=lambda *args,**kwargs:(_ for _ in ()).throw(RuntimeError('offline startup network forbidden'))
    reports=[]
    for capture in a.captures:
        measurements={'python':[],'cpp':[]};latest={}
        for round in range(4):
            for backend in (('python','cpp') if round%2==0 else ('cpp','python')):
                result=run(capture,backend);latest[backend]=result;measurements[backend].append(result['elapsed_ms'])
                print(capture.name,backend,round,result['elapsed_ms'],flush=True)
        x,y=latest['python'],latest['cpp']
        for key in ('carriage_length','carriage_width'):
            assert abs(x['result'][key]-y['result'][key])<=.001,(key,x['result'][key],y['result'][key])
        assert abs(x['result']['carriage_angle']-y['result']['carriage_angle'])<=math.radians(.02)
        assert np.allclose(x['result']['point_20'][:2],y['result']['point_20'][:2],rtol=0,atol=.001)
        for key in ('successful_samples','raw_point_counts','roi_point_counts','frame_fit_count','unique_frame_count'):
            assert x['diagnostics'].get(key)==y['diagnostics'].get(key),(key,x['diagnostics'].get(key),y['diagnostics'].get(key))
        assert x['frames_requested']==y['frames_requested']==14
        report=dict(capture=str(capture),measurements_ms=measurements,python=x,cpp=y,commands_sent=False)
        reports.append(report);a.output.write_text(json.dumps(reports,ensure_ascii=False,indent=2))
