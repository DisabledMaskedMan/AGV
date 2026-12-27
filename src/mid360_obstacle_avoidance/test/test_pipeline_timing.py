"""Opt-in timing on real isolated input/detector/web nodes with fake controller."""
import asyncio,json,os,socket,subprocess,threading,time
from pathlib import Path
from aiohttp import web,ClientSession,WSMsgType
import pytest
from std_msgs.msg import String
from rclpy.qos import qos_profile_sensor_data
from mid360_obstacle_avoidance.msg import VehiclePoseInput
from test_obstacle_node import detector,line

@pytest.mark.parametrize('detector',[{'enable_web_editor':True,'timing_enabled':True}],indirect=True)
def test_timing_input_detector_web_without_vehicle(detector,tmp_path):
    h,_,_=detector;node=h.ros_node;events=[];poses=[];requests=[]
    for topic in ('/mid360_dynamic_input/timing','/mid360_obstacle_avoidance/timing','/timing_test_web/timing'):
        node.create_subscription(String,topic,lambda m:events.append(json.loads(m.data)),qos_profile_sensor_data)
    node.create_subscription(VehiclePoseInput,'/mid360_obstacle_avoidance/vehicle_pose',poses.append,10)
    loop=asyncio.new_event_loop();ready=threading.Event();endpoint={};stall=threading.Event()
    async def handler(request):
        socket=web.WebSocketResponse();await socket.prepare(request)
        async for message in socket:
            value=json.loads(message.data);requests.append(value)
            if value.get('cmd')=='getAgvStatus':
                await socket.send_json({'cmd':'agvStatus_result','data':{'statuCode':6,'pos':{'mapname':'test-map'}}})
            elif value.get('cmd')=='table':
                if stall.is_set():await asyncio.sleep(.35)
                try:await socket.send_json({'cmd':'table_reads_result','data':[{'address':'100','value':[.8,0.,0.]}]})
                except ConnectionError:break
            else:raise AssertionError(value)
        return socket
    app=web.Application();app.router.add_get('/',handler);runner=web.AppRunner(app)
    async def setup():
        await runner.setup();site=web.TCPSite(runner,'127.0.0.1',0);await site.start();endpoint['url']=f'ws://127.0.0.1:{site._server.sockets[0].getsockname()[1]}';ready.set()
    def run():asyncio.set_event_loop(loop);loop.run_until_complete(setup());loop.run_forever()
    thread=threading.Thread(target=run,daemon=True);thread.start();assert ready.wait(3)
    with socket.socket() as listener:listener.bind(('127.0.0.1',0));port=listener.getsockname()[1]
    root=Path(os.environ['MID360_WEB_SCRIPT']).resolve().parent;children=[];logs=[]
    try:
        for script,args in [('mid360_dynamic_input.py',['-p','controller_url:='+endpoint['url'],'-p','timing_enabled:=true']),('mid360_web_editor.py',['-r','__node:=timing_test_web','-p',f'web_port:={port}','-p','web_lazy_cloud:=true','-p','timing_enabled:=true'])]:
            log=(tmp_path/(script+'.log')).open('w');logs.append(log)
            children.append(subprocess.Popen(['/usr/bin/python3',str(root/script),'--ros-args',*args],stdout=log,stderr=subprocess.STDOUT))
        h.wait(lambda:any(v.get('stage')=='pose_input' and v['valid'] for v in events) and any(v.get('stage')=='pose_applied' for v in events))
        stall.set();h.wait(lambda:any(not p.valid and 'timed out' in p.reason.lower() for p in poses));stall.clear()
        h.wait(lambda:poses[-1].valid)
        connected=threading.Event();stop=threading.Event();client_errors=[]
        async def view():
            async with ClientSession() as session:
                for _ in range(50):
                    try:ws=await session.ws_connect(f'http://127.0.0.1:{port}/ws/cloud');break
                    except Exception:await asyncio.sleep(.1)
                try:
                    await ws.send_json(dict(type='configure',public_mode=False,generation=0));connected.set()
                    while not stop.is_set():
                        try:m=await ws.receive(timeout=.2)
                        except asyncio.TimeoutError:continue
                        if m.type==WSMsgType.TEXT:
                            value=json.loads(m.data)
                            if value.get('type')=='cloud_frame':meta=value
                        elif m.type==WSMsgType.BINARY:await ws.send_json(dict(type='cloud_ack',sequence=meta['sequence'],generation=0))
                finally:await ws.close()
        def client():
            try:asyncio.run(view())
            except Exception as exc:client_errors.append(str(exc));connected.set()
        browser=threading.Thread(target=client,daemon=True);browser.start();assert connected.wait(8);assert not client_errors
        h.send(line(1.2));h.wait(lambda:all(any(v.get('stage')==stage for v in events) for stage in ('web_received','web_decoded','web_sent','cloud_processed')))
        stop.set();browser.join(timeout=3);assert not client_errors
        inputs=[v for v in events if v.get('stage')=='pose_input' and v['valid']]
        assert all(v['cycle_started']<=v['request_started']<=v['response_received']<=v['published'] for v in inputs)
        assert all(v['at']>=v['started'] for v in events if 'started' in v)
        assert {r['cmd'] for r in requests}=={'table','getAgvStatus'}
        assert all(r['reads']==[{'address':'100','len':12,'type':'float','cmd':'read'}] for r in requests if r['cmd']=='table')
    finally:
        for child in children:child.terminate()
        for child in children:
            try:child.wait(timeout=5)
            except subprocess.TimeoutExpired:child.kill();child.wait()
        for log in logs:log.close()
        asyncio.run_coroutine_threadsafe(runner.cleanup(),loop).result(timeout=5);loop.call_soon_threadsafe(loop.stop);thread.join(timeout=3)
