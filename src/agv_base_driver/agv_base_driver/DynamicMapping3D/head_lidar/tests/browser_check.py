"""Browser acceptance against local recorded fake hardware only."""
import argparse
import json
from pathlib import Path
import time
import subprocess
import os
from playwright.sync_api import sync_playwright
from DynamicMapping3D.head_lidar.dashboard_server import ensure_viewer


def run(root,output,port=8766):
    output=Path(output);output.mkdir(parents=True,exist_ok=True)
    address=ensure_viewer(root,port)
    # This board's Chromium build requires X11 even for offscreen testing.
    display=':97'
    virtual=subprocess.Popen(['Xvfb',display,'-screen','0','1600x1200x24','-nolisten','tcp'],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
    for _ in range(50):
        if Path('/tmp/.X11-unix/X97').exists(): break
        time.sleep(.05)
    with sync_playwright() as p:
        browser=p.chromium.launch(executable_path='/usr/bin/chromium',headless=False,env={**os.environ,'DISPLAY':display},
            args=['--no-sandbox','--disable-dev-shm-usage','--enable-unsafe-swiftshader','--ozone-platform=x11','--disable-gpu'])
        page=browser.new_page(viewport={'width':1540,'height':1120},device_scale_factor=1)
        errors=[];requests=[]
        page.on('pageerror',lambda e:errors.append(str(e)))
        page.on('request',lambda request:requests.append({'url':request.url,'method':request.method}))
        page.goto(address);page.wait_for_function("document.querySelector('#runs').options.length > 0")
        values=page.locator('#runs option').evaluate_all('(els)=>els.map(e=>e.value)')
        selected=next((v for v in values if 'synthetic_roundtrip' in v),values[0])
        page.select_option('#runs',selected)
        page.wait_for_function("document.querySelector('#frameLabel').textContent.includes('已拟合')",timeout=30000)
        page.screenshot(path=str(output/'live.png'),full_page=True)
        # Seek to a control sample with actual zero speed while side preview is .2.
        idx=page.evaluate("state.rows.findIndex(r=>r.kind==='control'&&r.plot?.error!==undefined)")
        controls=page.evaluate("state.rows.filter(r=>r.kind==='control').map(r=>r.index)")
        mid=controls[len(controls)//2]
        page.locator('#seek').evaluate('(el,index)=>{el.value=index;el.dispatchEvent(new Event("input"));}',mid)
        page.wait_for_function('(i)=>state.frame?.index===i',arg=mid)
        page.click('#prev');page.wait_for_timeout(100);page.click('#next')
        page.select_option('#rate','.25');page.click('#play');page.wait_for_timeout(500);page.click('#play')
        assert page.locator('#modeLabel').inner_text().startswith('历史回放')
        page.locator('#layers input').nth(2).check()
        scale_before=page.evaluate('state.scale')
        page.locator('#cloud').hover();page.mouse.wheel(0,-300)
        page.wait_for_timeout(100);assert page.evaluate('state.scale')>scale_before
        box=page.locator('#cloud').bounding_box()
        page.mouse.move(box['x']+100,box['y']+100);page.mouse.down();page.mouse.move(box['x']+130,box['y']+120);page.mouse.up()
        page.click('#reset')
        sample=controls[len(controls)//3]
        page.locator('#seek').evaluate('(el,index)=>{el.value=index;el.dispatchEvent(new Event("input"));}',sample)
        page.wait_for_function('(i)=>state.frame?.index===i',arg=sample)
        page.screenshot(path=str(output/'replay.png'),full_page=True)
        for rate in ['.5','1','2']: page.select_option('#rate',rate)
        page.select_option('#source','startup')
        page.wait_for_function("document.querySelector('#frameLabel').textContent.includes('原起点')")
        page.screenshot(path=str(output/'startup.png'),full_page=True)
        assert int(page.locator('#seek').get_attribute('max'))==0
        page.select_option('#source','head');page.click('#live')
        assert not errors,errors
        assert all(r['method']=='GET' and r['url'].startswith(address) for r in requests),requests
        report={'page_errors':errors,'requests':requests,'screenshot_source':'synthetic fake hardware, no real robot',
                'checked':['live/history','seek','step','play/pause','rates','zoom/pan/reset','layers','charts','startup source'],
                'run':selected,'url':address}
        (output/'browser_report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
        browser.close()
    virtual.terminate();virtual.wait(timeout=5)
    print(json.dumps({'screenshots':str(output),'browser_errors':errors,'requests':len(requests)},ensure_ascii=False))

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--log-dir',required=True)
    parser.add_argument('--output',required=True);parser.add_argument('--port',type=int,default=8766)
    args=parser.parse_args();run(args.log_dir,args.output,args.port)
