"""Offline recording overhead benchmark; all command sockets are fake."""
import argparse
import json
from pathlib import Path
import statistics
import tempfile
import time
from .diagnostic_fake import LoggedFakeController
from .test_mapping_integration import FakeWorld
from .test_recording_dashboard import packet
from ..capture import CaptureService
from ..config import load
from ..recording import RunRecorder

class NoLog:
    error=None
    def put(self,*a,**kw): return True
    def check(self): pass


def run(output):
    report={'source':'RK3576 offline fake hardware; no vehicle connections','samples':30}
    for enabled in (False,True):
        c=LoggedFakeController(FakeWorld(1));c.control['front_wall_selector']='patch_plane'
        with tempfile.TemporaryDirectory(prefix='head-log-benchmark-') as directory:
            rec=RunRecorder(directory,load(),c.config,capacity=512) if enabled else NoLog()
            c.diagnostics_recorder=rec;service=CaptureService(c,rec)
            fit=[];enqueue=[];command=[];observer=[]
            for i in range(32):
                p=packet(i+1);p['scan_received_at']=time.monotonic()
                start=time.perf_counter();service._raw(p);queued=time.perf_counter()
                snap=service.consume(p);observed=time.perf_counter()
                c._send(.2,0);sent=time.perf_counter()
                if i>=2:
                    enqueue.append(1000*(queued-start));fit.append(snap['fit_ms'])
                    observer.append(1000*(observed-start));command.append(1000*(sent-observed))
            c.stop();c._close()
            if enabled: rec.close('completed');rec.check()
        def stats(values):
            a=sorted(values);return {'median_ms':statistics.median(a),'p95_ms':a[int(.95*(len(a)-1))],'max_ms':max(a)}
        report['recording_on' if enabled else 'recording_off']={
            'fit':stats(fit),'raw_enqueue':stats(enqueue),'observer':stats(observer),'actual_send':stats(command)}
    Path(output).write_text(json.dumps(report,ensure_ascii=False,indent=2))
    print(json.dumps(report,ensure_ascii=False))

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);a=p.parse_args();run(a.output)
