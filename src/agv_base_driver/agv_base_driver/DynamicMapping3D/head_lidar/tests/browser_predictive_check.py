"""Chromium/CDP acceptance of saved synthetic data; no browser dependencies."""
import argparse
import base64
import json
import os
from pathlib import Path
import subprocess
import time
from urllib.parse import urlencode
from urllib.request import urlopen
import websocket


def check(root, output, port=8771, debug_port=9226):
    root, output = Path(root).resolve(), Path(output).resolve()
    output.mkdir(parents=True, exist_ok=True)
    run = 'predictive_synthetic_20261105'
    rows = [json.loads(line) for line in (root/run/'timeline.jsonl').open()]
    choices = {}
    for i, r in enumerate(rows):
        if r['kind'] != 'control':
            continue
        s = r.get('side') or {}
        if s.get('state') == 'PREVIEW_TRACKING':
            choices.setdefault('preview', i)
        if s.get('tracking_source') == 'odometry_prediction' and not r['walls']['valid']:
            choices.setdefault('prediction', i)
        if s.get('state') == 'WALL_TRACKING':
            choices.setdefault('inside', i)
        if s.get('state') == 'WAIT_WALL':
            choices.setdefault('wait', i)
    assert len(choices) == 4, choices
    server = virtual = browser = ws = None
    logs = (output/'browser_processes.log').open('w')
    serial = 0
    try:
        server = subprocess.Popen(['/usr/bin/python3', '-B', '-m',
            'DynamicMapping3D.head_lidar.dashboard_server', '--log-dir', str(root), '--port', str(port)],
            stdout=logs, stderr=logs)
        virtual = subprocess.Popen(['Xvfb', ':96', '-screen', '0', '1560x1220x24', '-nolisten', 'tcp'],
                                   stdout=logs, stderr=logs)
        deadline = time.monotonic()+20
        while not Path('/tmp/.X11-unix/X96').exists():
            if time.monotonic() > deadline:
                raise TimeoutError('Xvfb startup')
            time.sleep(.05)
        while True:
            try:
                with urlopen(f'http://127.0.0.1:{port}/api/runs', timeout=1) as response:
                    json.load(response)
                break
            except Exception:
                if time.monotonic() > deadline:
                    raise TimeoutError('viewer startup')
                time.sleep(.1)
        browser = subprocess.Popen(['/usr/bin/chromium', '--no-sandbox', '--disable-dev-shm-usage',
            '--disable-gpu', '--ozone-platform=x11', '--no-first-run', '--no-default-browser-check',
            '--window-size=1540,1160', '--user-data-dir='+str(output/'chromium-profile'),
            '--remote-debugging-address=127.0.0.1', '--remote-debugging-port='+str(debug_port), 'about:blank'],
            env={**os.environ, 'DISPLAY': ':96'}, stdout=logs, stderr=logs)
        while True:
            try:
                pages = json.load(urlopen(f'http://127.0.0.1:{debug_port}/json/list', timeout=1))
                target = next(p for p in pages if p['type'] == 'page')
                break
            except Exception:
                if time.monotonic() > deadline:
                    raise TimeoutError('Chromium startup')
                time.sleep(.1)
        ws = websocket.create_connection(target['webSocketDebuggerUrl'], timeout=30, suppress_origin=True)
        def command(method, **params):
            nonlocal serial
            serial += 1
            ws.send(json.dumps({'id': serial, 'method': method, 'params': params}))
            while True:
                result = json.loads(ws.recv())
                if result.get('id') == serial:
                    if 'error' in result:
                        raise RuntimeError(result['error'])
                    return result.get('result', {})
        def evaluate(expression):
            result = command('Runtime.evaluate', expression=expression, awaitPromise=True, returnByValue=True)
            if 'exceptionDetails' in result:
                raise RuntimeError(result['exceptionDetails'])
            return result.get('result', {}).get('value')
        command('Page.enable')
        command('Page.addScriptToEvaluateOnNewDocument', source="window.testErrors=[];window.addEventListener('error',e=>testErrors.push(e.message));")
        address = f'http://127.0.0.1:{port}/?'+urlencode({'run': run})
        command('Page.navigate', url=address)
        time.sleep(.5)
        evaluate("""new Promise((resolve,reject)=>{let n=0;const tick=()=>{if(typeof state!=='undefined'&&Array.isArray(state.rows)&&state.rows.length)resolve(true);else if(n++>200)reject(Error('rows timeout: '+document.body.innerText+' errors '+JSON.stringify(window.testErrors)));else setTimeout(tick,100)};tick()})""")
        evaluate(f"selectRun({json.dumps(run)},'history')")
        report = {'source': 'synthetic saved observations and commands; no vehicle connection',
                  'states': {}, 'requests': [], 'screenshots': []}
        for name, index in choices.items():
            evaluate(f'showFrame({index})')
            data = evaluate("({state:document.querySelector('#state').textContent,diagnostics:document.querySelector('#diagnostics').textContent,side:state.frame.control.side})")
            assert '主机接收时间' in data['diagnostics'], data
            assert data['side']['reference']['stage'] == ('inside' if name in ('inside', 'wait') else 'before_entry')
            if name == 'prediction':
                assert '里程计预测' in data['diagnostics']
                assert evaluate('state.frame.observation.walls.valid') is False
            if name == 'wait':
                assert evaluate('state.frame.control.speed_m_s') == 0
                assert data['side']['reference']['active'] is False
            png = command('Page.captureScreenshot', format='png', captureBeyondViewport=True)['data']
            (output/(name+'.png')).write_bytes(base64.b64decode(png))
            report['states'][name] = data
            report['screenshots'].append(name+'.png')
        # Exercise actual UI handlers for stepping, layers, speed and playback.
        evaluate("document.querySelector('#prev').click()")
        time.sleep(.15)
        evaluate("document.querySelector('#next').click()")
        for rate in ('.25', '.5', '1', '2'):
            evaluate(f"document.querySelector('#rate').value={json.dumps(rate)};document.querySelector('#rate').dispatchEvent(new Event('change'))")
            assert evaluate('state.rate') == float(rate)
        evaluate("document.querySelector('#play').click()")
        time.sleep(.3)
        evaluate("document.querySelector('#play').click()")
        evaluate("Array.from(document.querySelectorAll('#layers input')).at(-1).click()")
        assert evaluate('state.layers.prediction') is False
        evaluate("Array.from(document.querySelectorAll('#layers input')).at(-1).click()")
        evaluate("document.querySelector('#reset').click()")
        errors = evaluate('window.testErrors')
        assert not errors, errors
        requests = evaluate("performance.getEntriesByType('resource').map(x=>x.name)")
        assert all(u.startswith(f'http://127.0.0.1:{port}/') and '/api/observe' not in u for u in requests)
        report.update(page_errors=errors, requests=requests,
                      checked=['preview', 'odometry-only prediction', 'inside tracking', 'wall loss zero speed',
                               'saved reference overlay', 'step', 'play/pause', 'rates', 'layer toggle', 'reset', 'charts'])
        (output/'report.json').write_text(json.dumps(report, ensure_ascii=False, indent=2))
        print(json.dumps({'screenshots': report['screenshots'], 'errors': errors, 'requests': len(requests)}))
    finally:
        if ws:
            ws.close()
        for process in (browser, virtual, server):
            if process:
                process.terminate()
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=5)
        logs.close()


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--log-dir', required=True)
    p.add_argument('--output', required=True)
    a = p.parse_args()
    check(a.log_dir, a.output)
