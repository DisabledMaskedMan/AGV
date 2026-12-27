"""Bounded slow-client, sensor fault and reconnect tests on temporary board services."""
import argparse
import json
import math
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from tools.board_verify import Replay, request, stop, wait_ready
from tools.frp_stream_verify import events, free_port


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--binary',required=True)
    args=parser.parse_args()
    out=ROOT/'test-results/frp-stream'
    report={}
    scan=dict(rame_id='/scan4_link',name='fault_fixture',scan=[2000+(i%2)*100 for i in range(12000)],
              angle_start=-math.pi,increment=2*math.pi/12000,range_min=.03,range_max=30,timeoutSec=0)
    def record(item):
        return {'raw':json.dumps(dict(channel='ros',op='publish',topic='/scan',msg=[item])),'delay':.05}
    records=[record(scan)]
    for name,command in [('cpp',[args.binary]),('python',[sys.executable,'-m','scan_web'])]:
        replay=Replay(records)
        child=None
        with tempfile.TemporaryDirectory(prefix='scan-frp-fault-') as folder:
            config=Path(folder)/'scan.yaml';config.write_bytes((ROOT/'config/scan_web.yaml').read_bytes())
            port=free_port()
            with (out/f'fault-{name}.log').open('w') as log:
                try:
                    child=subprocess.Popen(command+['--port',str(port),'--config',str(config),
                        '--ws-url',f'ws://127.0.0.1:{replay.port}','--display-voxel-size','0'],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT)
                    wait_ready(port,child)
                    # Advertise a tiny receive window and stop reading the large identity stream.
                    slow=socket.socket();slow.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,1024)
                    slow.settimeout(3);slow.connect(('127.0.0.1',port))
                    slow.sendall(b'GET /api/events HTTP/1.1\r\nHost: localhost\r\nAccept-Encoding: identity\r\n\r\n')
                    time.sleep(6)
                    started=time.monotonic();assert request(port)['valid_count']==12000
                    latency=time.monotonic()-started
                    drained=0
                    try:
                        while True:
                            chunk=slow.recv(65536)
                            if not chunk:break
                            drained+=len(chunk)
                    finally:
                        slow.close()
                    assert latency<2
                    first=events(port,1)
                    assert first['samples'][0]['point_payload']
                    # Change configuration while the stream is open; new version must carry all ROI points.
                    changed=False
                    def update(state,points,elapsed):
                        nonlocal changed
                        if not changed and elapsed>.3:
                            request(port,'/api/config',{'min_x':-3,'max_x':3,'min_y':-3,'max_y':3})
                            changed=True
                        if state['status'] in ('clear','detected'):
                            c=state['config']
                            assert sum(c['min_x']<=x<=c['max_x'] and c['min_y']<=y<=c['max_y'] for x,y in points)==state['roi_count']
                    events(port,1.2,update)
                    bad=dict(scan,timeoutSec=60)
                    replay.records=[record(bad)]
                    deadline=time.monotonic()+4
                    while time.monotonic()<deadline:
                        state=request(port)
                        if state['error'] and state['largest_obstacle'] is None and not state['points']:break
                        time.sleep(.05)
                    else:raise AssertionError('sensor fault did not clear results')
                    invalid=events(port,.5)
                    assert all(s['display_count']==0 for s in invalid['samples'])
                    replay.records=records
                    wait_ready(port,child)
                    replay_port=replay.port;replay.close()
                    deadline=time.monotonic()+4
                    while time.monotonic()<deadline:
                        state=request(port)
                        if state['status'] not in ('clear','detected'):
                            assert state['points']==[] and state['largest_obstacle'] is None
                            break
                        time.sleep(.05)
                    else:raise AssertionError('disconnect did not clear results')
                    replay=Replay(records,replay_port)
                    recovered=wait_ready(port,child)
                    assert recovered['reconnects']>0
                    report[name]={'slow_client_closed':True,'drained_bytes':drained,'other_http_latency_s':latency,
                        'reconnect_full_snapshot':True,'concurrent_roi_versioning':True,'sensor_fault_clears':True,
                        'disconnect_clears':True,'source_reconnect_recovers':True}
                finally:
                    if child and child.poll() is None:stop(child)
                    replay.close()
    (out/'fault-verification.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report),flush=True)


if __name__=='__main__':main()
