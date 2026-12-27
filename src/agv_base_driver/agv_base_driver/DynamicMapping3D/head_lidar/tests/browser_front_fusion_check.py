"""Chromium/CDP check on two synthetic logs; server never contacts the robot."""
import base64
import json
import os
from pathlib import Path
import subprocess
import time
from urllib.request import urlopen
import websocket


def check(root,output):
    root=Path(root).resolve();output=Path(output).resolve();output.mkdir(parents=True,exist_ok=True)
    choices=json.loads((root/'choices.json').read_text())
    server=browser=display=ws=None;serial=0
    log=(output/'browser.log').open('w')
    try:
        server=subprocess.Popen(['/usr/bin/python3','-B','-m','DynamicMapping3D.head_lidar.dashboard_server',
            '--log-dir',str(root),'--port','8773'],stdout=log,stderr=log)
        display=subprocess.Popen(['Xvfb',':97','-screen','0','1560x1220x24','-nolisten','tcp'],stdout=log,stderr=log)
        deadline=time.monotonic()+25
        while not Path('/tmp/.X11-unix/X97').exists():
            if time.monotonic()>deadline:raise TimeoutError('display startup')
            time.sleep(.1)
        browser=subprocess.Popen(['/usr/bin/chromium','--no-sandbox','--disable-dev-shm-usage',
            '--disable-gpu','--ozone-platform=x11','--no-first-run','--no-default-browser-check',
            '--window-size=1540,1160','--user-data-dir='+str(output/'profile'),
            '--remote-debugging-address=127.0.0.1','--remote-debugging-port=9227','about:blank'],
            env={**os.environ,'DISPLAY':':97'},stdout=log,stderr=log)
        while True:
            try:
                pages=json.load(urlopen('http://127.0.0.1:9227/json/list',timeout=1))
                target=next(p for p in pages if p['type']=='page')
                json.load(urlopen('http://127.0.0.1:8773/api/runs',timeout=1));break
            except Exception:
                if time.monotonic()>deadline:raise TimeoutError('browser/server startup')
                time.sleep(.1)
        ws=websocket.create_connection(target['webSocketDebuggerUrl'],timeout=30,suppress_origin=True)
        def command(method,**params):
            nonlocal serial
            serial+=1;ws.send(json.dumps({'id':serial,'method':method,'params':params}))
            while True:
                r=json.loads(ws.recv())
                if r.get('id')==serial:
                    if 'error' in r:raise RuntimeError(r['error'])
                    return r.get('result',{})
        def evaluate(expression):
            r=command('Runtime.evaluate',expression=expression,awaitPromise=True,returnByValue=True)
            if 'exceptionDetails' in r:raise RuntimeError(r['exceptionDetails'])
            return r.get('result',{}).get('value')
        command('Page.enable')
        command('Page.addScriptToEvaluateOnNewDocument',source="window.testErrors=[];addEventListener('error',e=>testErrors.push(e.message));")
        command('Page.navigate',url='http://127.0.0.1:8773/?run=fusion_synthetic')
        time.sleep(.5)
        evaluate("new Promise((ok,no)=>{let n=0;const tick=()=>{if(typeof state!=='undefined'&&state.rows.length)ok(true);else if(n++>150)no(Error(document.body.innerText+JSON.stringify(testErrors)));else setTimeout(tick,100)};tick()})")
        evaluate("selectRun('fusion_synthetic','history')")
        states={}
        for name,index in choices.items():
            evaluate('showFrame('+str(index)+')')
            states[name]=evaluate("({text:$('diagnostics').textContent,roi:$('roiText').textContent,reason:$('reason').textContent,front:state.frame.control.front_wall_m})")
            assert '前墙识别状态' in states[name]['text']
            assert '随车厢方向' in states[name]['roi'] or '沿车厢朝向' in states[name]['roi']
            if name=='reference':assert '参考辅助' in states[name]['text']
            if name=='missing':assert states[name]['front'] is None
            if name=='missing':
                assert '微调中，距离预测' in states[name]['text']
                assert evaluate('state.frame.control.speed_m_s')>0
                assert '前墙点数不足' not in states[name]['reason']
            if name=='near':
                assert '接近终点，等待前墙' in states[name]['text']
                assert evaluate('state.frame.control.speed_m_s')==0
            image=command('Page.captureScreenshot',format='png',captureBeyondViewport=True)['data']
            (output/(name+'.png')).write_bytes(base64.b64decode(image))
        # Force an old request to return after a new record has been selected.
        evaluate("window.originalFetch=window.fetch;window.fetch=(...args)=>String(args[0]).includes('/api/frame?run=fusion_synthetic')?new Promise(ok=>setTimeout(()=>originalFetch(...args).then(ok),300)):originalFetch(...args)")
        evaluate("(async()=>{const stale=showFrame(20);await selectRun('legacy_synthetic','history');await stale;return state.run})()")
        assert evaluate('state.run')=='legacy_synthetic'
        assert evaluate('state.frame.observation.front.selector')=='patch_plane'
        evaluate('window.fetch=window.originalFetch')
        for _ in range(4):
            evaluate("selectRun('fusion_synthetic','history')")
            evaluate("selectRun('legacy_synthetic','history')")
        evaluate("selectRun('fusion_synthetic','history')")
        evaluate('showFrame(3)')
        evaluate("$('next').click();$('prev').click()")
        evaluate("$('rate').value='8';$('rate').dispatchEvent(new Event('change'));$('play').click()")
        time.sleep(.4);evaluate("$('play').click()")
        evaluate("document.querySelector('#layers input').click();$('reset').click()")
        errors=evaluate('window.testErrors');assert not errors,errors
        resources=evaluate("performance.getEntriesByType('resource').map(x=>x.name)")
        assert all('/api/observe' not in r and r.startswith('http://127.0.0.1:8773/') for r in resources)
        report={'page_errors':errors,'states':states,'requests':len(resources),
                'checks':['fusion ROI and exclusions','moving prediction labels','near-target measured wait','real versus predicted labels','reference assist',
                          'missing front stays null','old logs','delayed request switching','rapid switching',
                          'step','play/pause','8x','layer','reset'],'synthetic_only':True}
        (output/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
        print(json.dumps({'page_errors':errors,'checks':report['checks']}))
    finally:
        if ws:ws.close()
        for process in (browser,display,server):
            if process:
                process.terminate()
                try:process.wait(timeout=5)
                except subprocess.TimeoutExpired:process.kill();process.wait(timeout=5)
        log.close()


if __name__=='__main__':
    import sys
    check(sys.argv[1],sys.argv[2])
