#!/usr/bin/python3
"""Measure board processes with zero, one and three read-only browser streams.

Clients reproduce the page's state and cloud sockets and acknowledge frames.
They never send configuration writes, detection commands or vehicle commands.
"""
import argparse
import asyncio
import json
import os
from pathlib import Path
import subprocess
import statistics
import time
from aiohttp import ClientSession, WSMsgType

SERVICES=('mid360-live-input.service','mid360-live-detector.service','mid360-live-web3d.service')


def processes():
    result={}
    for service in SERVICES:
        pid=int(subprocess.check_output(['systemctl','show','-p','MainPID','--value',service],text=True))
        if pid:result[service]=pid
    return result


def snapshot(pids):
    result={}
    for name,pid in pids.items():
        raw=(Path('/proc')/str(pid)/'stat').read_text()
        fields=raw[raw.rfind(')')+2:].split()
        result[name]=(int(fields[11])+int(fields[12]),int(fields[21])*os.sysconf('SC_PAGE_SIZE'))
    return result


async def client(session,url,metrics):
    async with session.ws_connect(url+'/ws') as control, session.ws_connect(url+'/ws/cloud') as cloud:
        await cloud.send_json(dict(type='configure',public_mode=False,generation=0))
        async def states():
            async for message in control:
                if message.type==WSMsgType.TEXT:
                    value=json.loads(message.data)
                    kind=value.get('type')
                    metrics[kind]=metrics.get(kind,0)+1
                    metrics['bytes']+=len(message.data.encode())
                    metrics.setdefault(kind+'_times',[]).append(time.monotonic())
        async def points():
            meta=None
            async for message in cloud:
                if message.type==WSMsgType.TEXT:
                    value=json.loads(message.data)
                    if value.get('type')=='cloud_frame':
                        meta=value;metrics.setdefault('source_ages_ms',[]).append(value.get('source_age',0)*1000)
                elif message.type==WSMsgType.BINARY:
                    metrics['clouds']+=1;metrics['bytes']+=len(message.data)
                    metrics.setdefault('cloud_times',[]).append(time.monotonic())
                    await cloud.send_json(dict(type='cloud_ack',sequence=meta['sequence'],generation=meta['generation']))
        await asyncio.gather(states(),points())


async def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url',default='http://127.0.0.1:8080')
    parser.add_argument('--seconds',type=float,default=60.)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--warmup',type=float,default=15.)
    parser.add_argument('--clients',type=int,nargs='+',default=[0,1,3])
    args=parser.parse_args()
    if args.seconds <= 0 or args.warmup < 0 or any(count < 0 for count in args.clients):
        parser.error('seconds must be positive; warmup and clients must be nonnegative')
    pids=processes();reports=[]
    async with ClientSession() as session:
        for count in args.clients:
            metrics=[dict(bytes=0,clouds=0) for _ in range(count)]
            tasks=[asyncio.create_task(client(session,args.url.rstrip('/'),m)) for m in metrics]
            try:
                await asyncio.sleep(args.warmup)
                for metric in metrics:
                    metric.clear();metric.update(bytes=0,clouds=0)
                before=snapshot(pids);started=time.monotonic()
                for index in range(3):
                    await asyncio.sleep(args.seconds/3)
                    for task in tasks:
                        if task.done():task.result()
                    print(json.dumps(dict(clients=count,elapsed_s=round(time.monotonic()-started,1))),flush=True)
                after=snapshot(pids);elapsed=time.monotonic()-started
                rows={name:dict(cpu_percent=round((after[name][0]-before[name][0])/os.sysconf('SC_CLK_TCK')/elapsed*100,2),
                    rss_mib=round(after[name][1]/1048576,2),rss_change_mib=round((after[name][1]-before[name][1])/1048576,2)) for name in pids}
                streams=[]
                for metric in metrics:
                    stream={key:value for key,value in metric.items() if not key.endswith('_times') and key!='source_ages_ms'}
                    ages=sorted(metric.get('source_ages_ms',[]))
                    if ages:stream['source_age_ms']=dict(median=statistics.median(ages),p95=ages[min(len(ages)-1,int(len(ages)*.95))],maximum=max(ages))
                    for key,times in metric.items():
                        if not key.endswith('_times') or len(times)<2:continue
                        intervals=sorted((b-a)*1000 for a,b in zip(times,times[1:]))
                        stream[key[:-6]+'_interval_ms']=dict(median=round(statistics.median(intervals),2),
                            p95=round(intervals[min(len(intervals)-1,int(len(intervals)*.95))],2),
                            maximum=round(max(intervals),2))
                    streams.append(stream)
                reports.append(dict(clients=count,seconds=elapsed,processes=rows,streams=streams))
                print(json.dumps(reports[-1]),flush=True)
            finally:
                for task in tasks:task.cancel()
                await asyncio.gather(*tasks,return_exceptions=True)
    result=dict(cpu_basis='100% = one CPU core',client_kind='read-only state/cloud WebSocket clients',
        warmup_seconds=args.warmup,runs=reports)
    args.output.write_text(json.dumps(result,ensure_ascii=False,indent=2))
    print('Report: '+str(args.output),flush=True)


if __name__=='__main__':asyncio.run(main())
