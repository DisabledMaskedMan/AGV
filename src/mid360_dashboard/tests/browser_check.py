import json
import os
from pathlib import Path
import time
from playwright.sync_api import sync_playwright

artifacts=Path(os.environ.get('DASHBOARD_ARTIFACTS', str(Path(__file__).parents[1]/'verification')))
artifacts.mkdir(exist_ok=True)
errors=[]
network={'binary_frames':0,'cloud_ack':0,'cloud_connections':0}
with sync_playwright() as playwright:
    browser=playwright.chromium.launch(executable_path='/usr/bin/chromium',headless=False,
                                       args=['--no-sandbox','--enable-unsafe-swiftshader','--use-gl=angle','--use-angle=swiftshader'])
    page=browser.new_page(viewport={'width':1800,'height':1050},device_scale_factor=1)
    page.on('pageerror',lambda error: errors.append(str(error)))
    def websocket(socket):
        if '/ws/cloud' not in socket.url: return
        network['cloud_connections']+=1
        def received(payload):
            if isinstance(payload,bytes): network['binary_frames']+=1
        def sent(payload):
            if isinstance(payload,str) and 'cloud_ack' in payload: network['cloud_ack']+=1
        socket.on('framereceived',received)
        socket.on('framesent',sent)
    page.on('websocket',websocket)
    page.goto(os.environ.get('DASHBOARD_URL','http://127.0.0.1:8090/'),wait_until='domcontentloaded')
    page.locator('#frame-lidar3d').wait_for()
    frame3=page.locator('#frame-lidar3d').content_frame
    frame3.locator('#connection').filter(has_text='已连接板卡').wait_for(timeout=20000)
    frame3.locator('#count').filter(has_text='等待点云').wait_for(state='hidden',timeout=20000)
    page.wait_for_function('document.querySelector("#status-lidar3d").textContent === "服务已连接"')
    assert page.locator('#frame-scan2d').count() == 0
    assert page.locator('#guard-2d').count() == 0
    assert page.locator('#suspended-source option[value=scan2d]').count() == 0
    page.screenshot(path=str(artifacts/'dashboard-3d.png'))
    page.locator('button[data-mode="2d"]').click()
    page.locator('#suspended-source').select_option('suspended143')
    frame2=page.locator('#frame-suspended143').content_frame
    frame2.locator('#fields input').first.wait_for(timeout=15000)
    child2=page.locator('#frame-suspended143').element_handle().content_frame()
    frame2.locator('#connection').filter(has_text='已连接板卡').wait_for(timeout=20000)
    # Longer than the original 10-second ACK deadline: hidden 3D must stay connected.
    connections_before=network['cloud_connections']
    page.wait_for_timeout(11500)
    assert network['cloud_connections']==connections_before,network
    # Edit draft only, without blur/submission, then switch views and verify same document.
    draft=frame2.locator('#fields input').first
    original=draft.input_value()
    draft.fill('-1.2345')
    child2.evaluate('window.dashboardTestMarker = "preserved"')
    child3=page.locator('#frame-lidar3d').element_handle().content_frame()
    child3.evaluate('window.dashboardTestMarker = "preserved"')
    view3=child3.evaluate('({x:document.querySelector("#viewport").clientWidth,y:document.querySelector("#viewport").clientHeight})')
    page.locator('button[data-mode="3d"]').click()
    page.locator('button[data-mode="split"]').click()
    assert child2.evaluate('window.dashboardTestMarker')=='preserved'
    assert child3.evaluate('window.dashboardTestMarker')=='preserved'
    assert draft.input_value()=='-1.2345'
    draft.fill(original)
    a=page.locator('#lidar3d').bounding_box(); b=page.locator('#scan2d').bounding_box()
    assert b['x']>a['x']+a['width']*.9 and abs(a['y']-b['y'])<2
    page.screenshot(path=str(artifacts/'dashboard-split.png'))
    page.set_viewport_size({'width':900,'height':1000})
    page.wait_for_timeout(500)
    a=page.locator('#lidar3d').bounding_box(); b=page.locator('#scan2d').bounding_box()
    assert b['y']>a['y'] and abs(a['x']-b['x'])<2
    page.screenshot(path=str(artifacts/'dashboard-narrow.png'))
    # Show one unavailable backend without disrupting the other live view.
    page.route('**/api/health',lambda route: route.fulfill(json={
        'lidar3d':{'available':True,'label':'三维 /livox/lidar','error':''},
        'scan2d':{'enabled':False,'available':False,'label':'已退役'},
        'suspended143':{'available':False,'label':'悬空 .143','error':'test outage'},
        'suspended110':{'available':True,'label':'悬空 .110'}}))
    page.locator('#warning-scan2d').wait_for(state='visible',timeout=10000)
    assert page.locator('#warning-lidar3d').is_hidden()
    page.unroute('**/api/health')
    page.locator('#warning-scan2d').wait_for(state='hidden',timeout=10000)
    page.locator('button[data-mode="2d"]').click()
    page.reload(wait_until='domcontentloaded')
    assert page.locator('#workspace').get_attribute('data-mode')=='2d'
    page.set_viewport_size({'width':1800,'height':1050})
    page.locator('button[data-mode="3d"]').click()
    page.wait_for_timeout(500)
    result={'page_errors':errors,'network':network,'hidden_cloud_connection_preserved':True,'draft_and_document_preserved':True,
            'wide_split':True,'narrow_stack':True,'saved_mode':True,'one_pane_outage_notice_and_recovery':True}
    assert not errors,errors
    assert network['binary_frames']>=2 and network['cloud_ack']>=2,network
    (artifacts/'browser-check.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(result,ensure_ascii=False,indent=2))
    browser.close()
