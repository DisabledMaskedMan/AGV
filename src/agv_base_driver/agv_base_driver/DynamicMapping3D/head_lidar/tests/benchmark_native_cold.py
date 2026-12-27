"""New Python process startup timing on saved replies; not an OS cache reset."""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import time

CODE = '''import socket,json,sys
from pathlib import Path
def forbidden(*a,**k):raise RuntimeError('offline cold benchmark network forbidden')
socket.socket.connect=forbidden
from DynamicMapping3D.head_lidar.tests.replay_native_startup import run
r=run(Path(sys.argv[1]),sys.argv[2])
print(json.dumps(dict(compute_ms=r['elapsed_ms'],result=r['result'],frames_requested=r['frames_requested'])))
'''

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('capture',type=Path);p.add_argument('--output',required=True,type=Path);a=p.parse_args()
    rows=[]
    for repeat in range(3):
        for backend in (('python','cpp') if repeat%2==0 else ('cpp','python')):
            t=time.perf_counter()
            child=subprocess.run([sys.executable,'-B','-c',CODE,str(a.capture),backend],capture_output=True,text=True,check=True)
            row=dict(backend=backend,repeat=repeat,process_wall_ms=(time.perf_counter()-t)*1000,
                     **json.loads(child.stdout))
            rows.append(row);print(json.dumps(row),flush=True)
    a.output.write_text(json.dumps(dict(rows=rows,new_process_each_trial=True,os_cache_reset=False,
                                       commands_sent=False),indent=2))
