#!/usr/bin/python3
"""Bounded 10-minute read-only WebSocket and process stability sampling."""
import argparse,asyncio,json,os,time
from pathlib import Path
from aiohttp import ClientSession,WSMsgType
from benchmark_direct_pose_web import processes,snapshot
async def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--seconds',type=int,default=600);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    import urllib.request
    for attempt in range(50):
        try:
            with urllib.request.urlopen('http://127.0.0.1:8080/',timeout=1):break
        except OSError:await asyncio.sleep(.2)
    else:raise RuntimeError('web service not ready')
    pids=processes();start=time.monotonic();samples=[];metrics=[dict(frames=0,last_sequence=-1,age_max=0.,sequence_errors=0,max_gap=0.,last=None) for _ in range(3)]
    async def client(session,m):
        async with session.ws_connect('http://127.0.0.1:8080/ws') as state,session.ws_connect('http://127.0.0.1:8080/ws/cloud') as cloud:
            await cloud.send_json(dict(type='configure',public_mode=False,generation=0))
            async def control():
                async for message in state:pass
            async def point():
                meta=None
                async for message in cloud:
                    if message.type==WSMsgType.TEXT:
                        v=json.loads(message.data)
                        if v.get('type')=='cloud_frame':meta=v
                    elif message.type==WSMsgType.BINARY:
                        now=time.monotonic();m['frames']+=1;m['age_max']=max(m['age_max'],meta['source_age'])
                        m['sequence_errors']+=meta['sequence']<=m['last_sequence'];m['last_sequence']=meta['sequence']
                        if m['last'] is not None:m['max_gap']=max(m['max_gap'],now-m['last'])
                        m['last']=now
                        await cloud.send_json(dict(type='cloud_ack',sequence=meta['sequence'],generation=meta['generation']))
            await asyncio.gather(control(),point())
    async with ClientSession() as session:
        tasks=[asyncio.create_task(client(session,m)) for m in metrics]
        previous=snapshot(pids);last=time.monotonic()
        try:
            while time.monotonic()-start<a.seconds:
                await asyncio.sleep(min(30,a.seconds-(time.monotonic()-start)))
                now=time.monotonic();current=snapshot(pids)
                for t in tasks:
                    if t.done():t.result();raise RuntimeError('stream ended')
                rows={name:dict(cpu_percent=(current[name][0]-previous[name][0])/os.sysconf('SC_CLK_TCK')/(now-last)*100,rss_mib=current[name][1]/1048576) for name in pids}
                samples.append(dict(elapsed=now-start,processes=rows));previous,last=current,now
                print(json.dumps(samples[-1]),flush=True)
        finally:
            for t in tasks:t.cancel()
            await asyncio.gather(*tasks,return_exceptions=True)
    report=dict(seconds=time.monotonic()-start,samples=samples,clients=metrics)
    a.output.write_text(json.dumps(report,indent=2)+'\n')
    assert all(m['frames']>0 and m['sequence_errors']==0 for m in metrics)
if __name__=='__main__':asyncio.run(main())
