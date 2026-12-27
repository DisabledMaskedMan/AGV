"""Compare HTTP polling and SSE through the same SSH/FRP tunnel, without changing deployment settings."""
import argparse
import json
from pathlib import Path
import subprocess
import threading
import time
from urllib.request import Request, urlopen
import zlib


def request(port, path='/api/state', changes=None):
    data = None if changes is None else json.dumps(changes).encode()
    with urlopen(Request(f'http://127.0.0.1:{port}{path}', data=data,
                         headers={'Content-Type':'application/json'}), timeout=8) as response:
        return response.read()


def summarize(samples, byte_count, duration):
    gaps = sorted(b['at']-a['at'] for a,b in zip(samples,samples[1:]))
    def percentile(values, fraction):
        values=sorted(values)
        return values[min(len(values)-1,int(len(values)*fraction))] if values else None
    return {'seconds':duration,'updates':len(samples),'body_bytes':byte_count,
            'kbps':byte_count*8/duration/1000,
            'hz':(len(samples)-1)/(samples[-1]['at']-samples[0]['at']) if len(samples)>1 else 0,
            'gap_p50_s':percentile(gaps,.5),'gap_p95_s':percentile(gaps,.95),
            'processing_p50_ms':percentile([s['processing_ms'] for s in samples],.5),
            'processing_p95_ms':percentile([s['processing_ms'] for s in samples],.95),
            'result_age_p95_s':percentile([s['age'] for s in samples if s['age'] is not None],.95),
            'samples':samples}


def measure(port, seconds, sse):
    started=time.monotonic();samples=[];byte_count=0
    def sample(state):
        samples.append({'at':time.monotonic()-started,'processing_ms':state['processing_ms'],
                        'age':state['processed_age_s'],'valid_count':state['valid_count'],
                        'roi_count':state['roi_count']})
    if sse:
        with urlopen(Request(f'http://127.0.0.1:{port}/api/events',headers={'Accept-Encoding':'gzip'}),timeout=8) as response:
            assert response.headers.get('Content-Encoding')=='gzip'
            decoder=zlib.decompressobj(31);pending=b''
            while time.monotonic()-started<seconds:
                raw=response.read1(65536);byte_count+=len(raw);pending+=decoder.decompress(raw)
                if not raw:raise RuntimeError('stream closed')
                while b'\n\n' in pending:
                    event,pending=pending.split(b'\n\n',1)
                    sample(json.loads(next(line[6:] for line in event.splitlines() if line.startswith(b'data: '))))
    else:
        while time.monotonic()-started<seconds:
            raw=request(port);byte_count+=len(raw);sample(json.loads(raw))
            time.sleep(.2)  # matches the previous frontend: request duration plus 200 ms
    return summarize(samples,byte_count,time.monotonic()-started)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--old-port',type=int,required=True)
    parser.add_argument('--new-port',type=int,required=True)
    parser.add_argument('--seconds',type=int,default=60)
    args=parser.parse_args()
    out=Path(__file__).resolve().parents[1]/'test-results/frp-stream'
    out.mkdir(parents=True,exist_ok=True)
    report={}
    for name,changes in [('original',{'min_x':.3,'max_x':5,'min_y':-1,'max_y':1}),('expanded',{'min_x':-30,'max_x':30,'min_y':-30,'max_y':30})]:
        if changes:
            for port in (args.old_port,args.new_port):request(port,'/api/config',changes)
        results={};errors=[]
        def run(label,port,sse):
            try:results[label]=measure(port,args.seconds,sse)
            except Exception as error:errors.append(repr(error))
        threads=[threading.Thread(target=run,args=('old_polling',args.old_port,False)),
                 threading.Thread(target=run,args=('new_sse',args.new_port,True))]
        for thread in threads:thread.start()
        for thread in threads:thread.join()
        if errors:raise RuntimeError(errors)
        report[name]=results
        print(json.dumps({name:{key:{k:v for k,v in value.items() if k!='samples'} for key,value in results.items()}}),flush=True)
        (out/'frp-comparison.json').write_text(json.dumps(report,indent=2),encoding='utf-8')


if __name__=='__main__':
    main()
