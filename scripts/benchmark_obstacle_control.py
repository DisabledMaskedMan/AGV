#!/usr/bin/python3
"""Read-only facade overhead sample. Never opens a program session or arms detection."""
import argparse
import asyncio
import json
from pathlib import Path
import os
import subprocess
import time

from aiohttp import ClientSession


def process_sample(pid):
    fields=Path('/proc/'+str(pid)+'/stat').read_text().split(') ',1)[1].split()
    return dict(ticks=int(fields[11])+int(fields[12]),rss_kib=int(fields[21])*os.sysconf('SC_PAGE_SIZE')/1024)


async def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--seconds',type=float,default=60)
    parser.add_argument('--output',default='docs/obstacle_control/performance.json')
    args=parser.parse_args()
    units=('mid360-live-workbench.service','global-obstacle-guard.service','mid360-live-input.service','mid360-live-detector.service')
    pids={u:int(subprocess.check_output(['systemctl','show',u,'-p','MainPID','--value'],text=True)) for u in units}
    results=[]
    async with ClientSession() as session:
        for count in (0,1,3):
            sockets=[await session.ws_connect('http://127.0.0.1:8090/api/obstacle-control/ws') for _ in range(count)]
            counts=[0]*count
            gaps=[[] for _ in sockets]
            last=[None]*count
            async def receive(index,ws):
                async for message in ws:
                    if message.type.name!='TEXT': continue
                    value=json.loads(message.data)
                    if value.get('type')!='status': continue
                    now=time.monotonic();counts[index]+=1
                    if last[index] is not None: gaps[index].append(now-last[index])
                    last[index]=now
            tasks=[asyncio.create_task(receive(i,ws)) for i,ws in enumerate(sockets)]
            await asyncio.sleep(5)
            before={u:process_sample(p) for u,p in pids.items()}
            started=time.monotonic()
            await asyncio.sleep(args.seconds)
            elapsed=time.monotonic()-started
            after={u:process_sample(p) for u,p in pids.items()}
            samples={u:dict(cpu_one_core_pct=100*(after[u]['ticks']-before[u]['ticks'])/os.sysconf('SC_CLK_TCK')/elapsed,
                            rss_kib=after[u]['rss_kib'],rss_delta_kib=after[u]['rss_kib']-before[u]['rss_kib']) for u in units}
            allgaps=sorted(x for rows in gaps for x in rows)
            row=dict(clients=count,elapsed_s=elapsed,processes=samples,status_counts=counts,
                     status_gap_p95_s=allgaps[int(.95*(len(allgaps)-1))] if allgaps else None)
            results.append(row)
            print(json.dumps(row),flush=True)
            for ws in sockets: await ws.close()
            await asyncio.gather(*tasks,return_exceptions=True)
    Path(args.output).write_text(json.dumps(dict(note='Read-only compact control sockets; not full 3D browser pages',results=results),indent=2))


if __name__=='__main__': asyncio.run(main())
