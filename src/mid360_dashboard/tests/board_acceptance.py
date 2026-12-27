#!/usr/bin/python3
"""Isolated real 3D save/restart and retired-2D acceptance; no vehicle/driver starts."""
import asyncio,hashlib,json,os,signal,socket,subprocess,tempfile
from pathlib import Path
from aiohttp import ClientSession,web
import yaml
from mid360_dashboard.server import make_app
ROOT=Path('/home/neardi/ws_livox')
def port():
    with socket.socket() as s:s.bind(('127.0.0.1',0));return s.getsockname()[1]
async def main():
    original=ROOT/'src/mid360_obstacle_avoidance/config/obstacle.yaml';digest=hashlib.sha256(original.read_bytes()).hexdigest();cloud_port=port();children=[]
    guard=web.Application();guard.router.add_get('/state',lambda r:web.json_response(dict(armed=False,selected=dict.fromkeys(('2d','3d','suspended143','suspended110'),False))))
    gr=web.AppRunner(guard);await gr.setup();gs=web.TCPSite(gr,'127.0.0.1',0);await gs.start();guard_url=f'http://127.0.0.1:{gs._server.sockets[0].getsockname()[1]}'
    cloud_url=f'http://127.0.0.1:{cloud_port}';app=make_app(lidar_url=cloud_url,scan_url='http://127.0.0.1:1',guard_url=guard_url,suspended143_url=cloud_url,suspended110_url=cloud_url)
    runner=web.AppRunner(app);await runner.setup();site=web.TCPSite(runner,'127.0.0.1',0);await site.start();origin=f'http://127.0.0.1:{site._server.sockets[0].getsockname()[1]}'
    async def stop():
        for proc in children:
            if proc.poll() is None:proc.send_signal(signal.SIGINT)
        for proc in children:
            try:proc.wait(timeout=5)
            except subprocess.TimeoutExpired:proc.kill();proc.wait()
        children.clear()
    result={}
    try:
        with tempfile.TemporaryDirectory(prefix='roi-board-acceptance-') as d:
            directory=Path(d);config=directory/'obstacle.yaml';config.write_bytes(original.read_bytes())
            def start():
                commands=[[str(ROOT/'install/mid360_obstacle_avoidance/lib/mid360_obstacle_avoidance/mid360_obstacle_node'),'--ros-args','--params-file',str(config),'-p','enable_web_editor:=true','-p','enable_roi_editor:=false','-p','detection_enabled_on_start:=false','-p','input_topic:=/acceptance/no_lidar','-p','roi_config_file:='+str(config)],['/usr/bin/python3',str(ROOT/'src/mid360_obstacle_avoidance/scripts/mid360_web_editor.py'),'--ros-args','-p',f'web_port:={cloud_port}','-p','web_lazy_cloud:=true']]
                for cmd in commands:
                    with (directory/f'process-{len(children)}.log').open('a') as log:children.append(subprocess.Popen(cmd,env=dict(os.environ,ROS_DOMAIN_ID='231'),stdout=log,stderr=subprocess.STDOUT))
            async with ClientSession() as session:
                async def ready():
                    for _ in range(100):
                        try:
                            async with session.get(origin+'/api/readiness') as r:
                                if (await r.json())['ready']:return
                        except Exception:pass
                        await asyncio.sleep(.1)
                    raise RuntimeError('isolated readiness timeout')
                async def state(ws):
                    while True:
                        value=await ws.receive_json(timeout=5)
                        if value.get('type')=='state' and value.get('roi') and value.get('config'):return value
                async def command(ws,name,**extra):
                    await ws.send_json(dict(command=name,id=77,**extra))
                    while True:
                        value=await ws.receive_json(timeout=5)
                        if value.get('type')=='ack' and value.get('id')==77:assert value['success'],value;return value
                start();await ready()
                async with session.ws_connect(origin+'/lidar3d/ws') as ws:
                    current=await state(ws);target=current['roi']['min_x']+.02
                    await command(ws,'set',boundary='roi_min_x',value=target);await command(ws,'save')
                    assert yaml.safe_load(config.read_text())['mid360_obstacle_avoidance']['ros__parameters']['roi_min_x']==target
                result['three_dimensional_save']=True
                for url in ('/scan2d/','/scan2d/api/config','/scan2d/api/state'):
                    async with session.get(origin+url) as r:assert r.status==410
                result['retired_backend_not_required']=True
                await stop();start();await ready()
                async with session.ws_connect(origin+'/lidar3d/ws') as ws:assert abs((await state(ws))['roi']['min_x']-target)<1e-10
                result['saved_roi_survives_restart']=True
                rejection=subprocess.run(['ros2','launch','mid360_dashboard','dashboard.launch.py','start_2d:=true','start_3d:=false','start_driver:=false'],env=dict(os.environ,ROS_DOMAIN_ID='231'),capture_output=True,text=True,timeout=15)
                assert rejection.returncode!=0 and '退役' in rejection.stdout+rejection.stderr
                result['legacy_launch_rejected_before_start']=True
    finally:await stop();await runner.cleanup();await gr.cleanup()
    assert hashlib.sha256(original.read_bytes()).hexdigest()==digest;result['live_yaml_unchanged']=True
    print(json.dumps(result,ensure_ascii=False))
if __name__=='__main__':asyncio.run(main())
