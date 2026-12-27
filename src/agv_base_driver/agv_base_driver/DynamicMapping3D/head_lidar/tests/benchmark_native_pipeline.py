"""Alternate isolated process pipelines, identical synthetic stream and logs."""
import json
from pathlib import Path
import socket
import sys
from .benchmark_front_pipeline import run

def forbidden(*args,**kwargs):raise RuntimeError('network prohibited in synthetic benchmark')

if __name__=='__main__':
    socket.socket.connect=forbidden
    root=Path(sys.argv[1]);root.mkdir(parents=True,exist_ok=True)
    reports=[]
    for repeat in range(3):
        for backend in (('python','cpp') if repeat%2==0 else ('cpp','python')):
            report=run(root/(str(repeat)+'_'+backend),'side_guided',duration=6.,backend=backend)
            reports.append(report);print(json.dumps(report),flush=True)
            (root/'report.json').write_text(json.dumps(reports,indent=2))
