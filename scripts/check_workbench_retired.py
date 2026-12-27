#!/usr/bin/python3
"""Read-only Chromium check: retired 2D, suspended views, visibility and reconnect."""
import argparse,json,os,signal,subprocess,tempfile,time,urllib.request
from pathlib import Path
import websocket

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--display',default=':0');p.add_argument('--url',default='http://127.0.0.1:8090/');a=p.parse_args()
    with tempfile.TemporaryDirectory(prefix='retired-browser-') as d:
        log=Path(d)/'browser.log'
        with log.open('w') as output:
            proc=subprocess.Popen(['chromium','--ozone-platform=x11','--no-sandbox','--disable-dev-shm-usage','--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader','--remote-debugging-port=0','--remote-allow-origins=*','--user-data-dir='+d,'about:blank'],stdout=output,stderr=subprocess.STDOUT,env=dict(os.environ,DISPLAY=a.display),start_new_session=True)
            ws=None
            try:
                file=Path(d)/'DevToolsActivePort';until=time.monotonic()+20
                while not file.exists():
                    if proc.poll() is not None or time.monotonic()>until:raise RuntimeError(log.read_text()[-2000:])
                    time.sleep(.1)
                with urllib.request.urlopen('http://127.0.0.1:'+file.read_text().splitlines()[0]+'/json') as r:tabs=json.load(r)
                ws=websocket.create_connection(tabs[0]['webSocketDebuggerUrl'],timeout=25);sequence=0;errors=[]
                def call(method,params=None):
                    nonlocal sequence
                    sequence+=1;current=sequence;ws.send(json.dumps(dict(id=current,method=method,params=params or {})))
                    while True:
                        v=json.loads(ws.recv())
                        if v.get('method')=='Runtime.exceptionThrown':errors.append(v['params'])
                        if v.get('id')==current:
                            if 'error' in v:raise RuntimeError(v['error'])
                            return v.get('result',{})
                def evaluate(expression):
                    r=call('Runtime.evaluate',dict(expression=expression,returnByValue=True))
                    if 'exceptionDetails' in r:raise RuntimeError(r['exceptionDetails'])
                    return r['result'].get('value')
                def disable_render(frame):
                    call('Runtime.evaluate',dict(expression=f"document.getElementById('{frame}').contentWindow.requestAnimationFrame=()=>0",returnByValue=True))
                def wait(expression):
                    until=time.monotonic()+30
                    while time.monotonic()<until:
                        if evaluate(expression):return
                        time.sleep(.2)
                    raise RuntimeError('Browser condition timeout: '+expression)
                call('Runtime.enable');call('Page.enable');call('Page.navigate',dict(url=a.url))
                wait("document.getElementById('frame-lidar3d')?.contentDocument?.getElementById('connection')?.textContent==='已连接板卡'")
                assert evaluate("!document.getElementById('guard-2d')&&!document.getElementById('frame-scan2d')&&!document.querySelector('#suspended-source option[value=scan2d]')")
                disable_render('frame-lidar3d')
                evaluate("document.querySelector('[data-mode=\"2d\"]').click()")
                wait("!!document.getElementById('frame-combined')?.contentDocument?.querySelector('canvas')")
                disable_render('frame-combined')
                evaluate("document.getElementById('suspended-source').value='suspended143';document.getElementById('suspended-source').dispatchEvent(new Event('change'))")
                wait("document.getElementById('frame-suspended143')?.contentDocument?.getElementById('connection')?.textContent==='已连接板卡'")
                disable_render('frame-suspended143')
                evaluate("document.getElementById('frame-suspended143').contentWindow.roiTestMarker='same-document'")
                evaluate("document.querySelector('[data-mode=\"3d\"]').click()")
                time.sleep(11)
                evaluate("document.querySelector('[data-mode=\"split\"]').click()")
                wait("document.getElementById('frame-lidar3d')?.contentDocument?.getElementById('connection')?.textContent==='已连接板卡'")
                assert evaluate("document.getElementById('frame-suspended143').contentWindow.roiTestMarker==='same-document'")
                evaluate("document.getElementById('suspended-source').value='suspended110';document.getElementById('suspended-source').dispatchEvent(new Event('change'))")
                wait("document.getElementById('frame-suspended110')?.contentDocument?.getElementById('connection')?.textContent==='已连接板卡'")
                disable_render('frame-suspended110')
                call('Network.enable');call('Network.emulateNetworkConditions',dict(offline=True,latency=0,downloadThroughput=-1,uploadThroughput=-1));time.sleep(2)
                call('Network.emulateNetworkConditions',dict(offline=False,latency=0,downloadThroughput=-1,uploadThroughput=-1))
                evaluate("document.getElementById('frame-lidar3d').contentWindow.location.reload()")
                wait("document.getElementById('frame-lidar3d')?.contentDocument?.getElementById('connection')?.textContent==='已连接板卡'")
                disable_render('frame-lidar3d')
                evaluate("document.getElementById('suspended-source').value='combined';document.getElementById('suspended-source').dispatchEvent(new Event('change'))")
                wait("!!document.getElementById('frame-combined')?.contentDocument?.querySelector('canvas')")
                evaluate("document.querySelector('[data-mode=\"3d\"]').click()")
                assert not errors,errors
                print(json.dumps(dict(retired_controls_absent=True,combined_and_both_suspended=True,hidden_resume_same_document=True,reconnected=True,exceptions=errors),ensure_ascii=False))
            finally:
                if ws:ws.close()
                try:os.killpg(proc.pid,signal.SIGTERM)
                except ProcessLookupError:pass
                try:proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGKILL);proc.wait()
                time.sleep(.3)
if __name__=='__main__':main()
