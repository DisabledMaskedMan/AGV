#!/usr/bin/python3
"""Read-only Chromium smoke check for the ROI page and visibility handling."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import tempfile
import time
import urllib.request
import websocket


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--url',default='http://127.0.0.1:8080/')
    parser.add_argument('--seconds',type=float,default=5.)
    parser.add_argument('--display',default=os.environ.get('DISPLAY',':97'))
    parser.add_argument('--workbench',action='store_true',help='Check the 8090 parent iframe and tab visibility')
    args=parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='roi-browser-') as directory:
        log=Path(directory)/'chromium.log'
        with log.open('w') as output:
            process=subprocess.Popen(['chromium','--ozone-platform=x11','--no-sandbox','--disable-dev-shm-usage',
                '--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader',
                '--remote-debugging-port=0','--remote-allow-origins=*','--user-data-dir='+directory,
                'about:blank'],stdout=output,stderr=output,env=dict(os.environ,DISPLAY=args.display))
            try:
                port_file=Path(directory)/'DevToolsActivePort'
                deadline=time.monotonic()+20
                while not port_file.exists():
                    if process.poll() is not None or time.monotonic()>deadline:
                        raise RuntimeError(log.read_text()[-3000:])
                    time.sleep(.1)
                port=port_file.read_text().splitlines()[0]
                with urllib.request.urlopen('http://127.0.0.1:'+port+'/json') as response:
                    tabs=json.load(response)
                ws=websocket.create_connection(tabs[0]['webSocketDebuggerUrl'],timeout=5)
                sequence=0;errors=[]
                def call(method,params=None):
                    nonlocal sequence
                    sequence+=1;current=sequence
                    ws.send(json.dumps(dict(id=current,method=method,params=params or {})))
                    while True:
                        value=json.loads(ws.recv())
                        if value.get('method')=='Runtime.exceptionThrown':errors.append(value['params'])
                        if value.get('method')=='Log.entryAdded' and value['params']['entry'].get('level')=='error':errors.append(value['params'])
                        if value.get('id')==current:
                            if 'error' in value:raise RuntimeError(value['error'])
                            return value.get('result',{})
                call('Runtime.enable');call('Page.enable');call('Log.enable')
                call('Page.navigate',dict(url=args.url))
                time.sleep(args.seconds)
                doc="document.getElementById('frame-lidar3d')?.contentDocument" if args.workbench else 'document'
                ready_until=time.monotonic()+40
                while time.monotonic()<ready_until:
                    ready=call('Runtime.evaluate',dict(expression=f"({doc})?.getElementById('connection')?.textContent",returnByValue=True))
                    if ready['result'].get('value')=='已连接板卡':break
                    time.sleep(.5)
                # Module bindings are intentionally private; inspect rendered DOM.
                expression="(()=>{const d="+doc+";return JSON.stringify({connection:d?.getElementById('connection')?.textContent,health:d?.getElementById('dynamic-health')?.textContent,applied:d?.getElementById('dynamic-applied')?.textContent,canvas:!!d?.querySelector('canvas')});})()"
                state=json.loads(call('Runtime.evaluate',dict(expression=expression,returnByValue=True))['result']['value'])
                hide="document.querySelector('[data-mode=\"2d\"]').click()" if args.workbench else "window.postMessage({type:'mid360_visibility',visible:false},location.origin)"
                show="document.querySelector('[data-mode=\"3d\"]').click()" if args.workbench else "window.postMessage({type:'mid360_visibility',visible:true},location.origin)"
                call('Runtime.evaluate',dict(expression=hide))
                time.sleep(.3)
                call('Runtime.evaluate',dict(expression=show))
                time.sleep(.5)
                call('Runtime.evaluate',dict(expression='true'))
                print(json.dumps(dict(page=state,exceptions=errors),ensure_ascii=False))
                if errors:print(log.read_text()[-2500:])
                if errors or not state['canvas'] or state['connection']!='已连接板卡':
                    raise RuntimeError('Browser smoke check failed')
                ws.close()
            finally:
                process.terminate()
                try:process.wait(timeout=5)
                except subprocess.TimeoutExpired:process.kill();process.wait()


if __name__=='__main__':main()
