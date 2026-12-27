"""Bounded lazy decoding and freshness, using real ROS bridge and HTTP sockets."""
import asyncio,importlib.util,json,os,struct,threading,time
from pathlib import Path
from unittest.mock import patch
import pytest,rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import PointCloud2,PointField
from aiohttp import ClientSession,web as aiohttp_web,WSMsgType
spec=importlib.util.spec_from_file_location('lazy_bridge',os.environ['MID360_WEB_SCRIPT']);web=importlib.util.module_from_spec(spec);spec.loader.exec_module(web)

def frame(stamp):
    return PointCloud2(height=1,width=1,point_step=16,row_step=16,
        fields=[PointField(name=n,offset=i*4,datatype=7,count=1) for i,n in enumerate(('x','y','z','obstacle'))],
        data=struct.pack('<ffff',float(stamp),1.,1.,1.))

def wait(check):
    until=time.monotonic()+3
    while time.monotonic()<until:
        if check():return
        time.sleep(.01)
    assert check()

@pytest.fixture
def bridge():
    rclpy.init(args=['--ros-args','-p','web_lazy_cloud:=true'])
    b=web.Bridge()
    try:yield b
    finally:b.close_cloud_worker();b.destroy_node();rclpy.shutdown()

def test_idle_latest_resume_shared_and_original_time(bridge):
    for i in range(1,31):bridge.on_cloud(frame(i))
    time.sleep(.12)
    assert bridge.decode_count==0 and bridge.raw_sequence==30 and bridge.cloud[0]==0
    received=bridge.state['cloud']['received'];a,b=object(),object()
    bridge.set_cloud_demand(a,True);bridge.set_cloud_demand(b,True)
    wait(lambda:bridge.cloud[0]==30)
    assert bridge.decode_count==1
    (_,payload),_,info=bridge.cloud_snapshot()
    assert struct.unpack('<fff',payload)[0]==30 and info['received']==received
    assert time.monotonic()-info['received']>=.12
    bridge.set_cloud_demand(a,False);bridge.set_cloud_demand(b,False)
    for i in range(31,61):bridge.on_cloud(frame(i))
    time.sleep(.15);assert bridge.decode_count==1
    bridge.set_cloud_demand(a,True);wait(lambda:bridge.cloud[0]==60)
    assert bridge.decode_count==2

def test_busy_decoder_has_one_latest_slot_and_matching_metadata(bridge):
    entered,release=threading.Event(),threading.Event();original=web.pack_frame
    def slow(msg):
        if struct.unpack_from('<f',msg.data)[0]==1:entered.set();assert release.wait(3)
        return original(msg)
    with patch.object(web,'pack_frame',side_effect=slow):
        bridge.set_cloud_demand('page',True);bridge.on_cloud(frame(1));assert entered.wait(2)
        for i in range(2,81):bridge.on_cloud(frame(i))
        received=bridge.state['cloud']['received'];release.set();wait(lambda:bridge.cloud[0]==80)
        assert bridge.decode_count==2 and bridge.raw_cloud[0]==80
        assert bridge.decoded_info['sequence']==80 and bridge.decoded_info['received']==received

def test_hidden_real_socket_resume_slow_ack_and_disconnect(bridge):
    async def run():
        assets=Path(os.environ['MID360_WEB_SCRIPT']).resolve().parent.parent/'web'
        runner=aiohttp_web.AppRunner(web.make_app(bridge,assets));await runner.setup()
        site=aiohttp_web.TCPSite(runner,'127.0.0.1',0);await site.start();url=f'http://127.0.0.1:{site._server.sockets[0].getsockname()[1]}'
        async def receive_frame(ws):
            while True:
                msg=await ws.receive(timeout=3)
                if msg.type==WSMsgType.TEXT:
                    v=json.loads(msg.data)
                    if v.get('type')=='cloud_frame':
                        binary=await ws.receive(timeout=3);assert binary.type==WSMsgType.BINARY
                        return v,binary.data
        try:
            async with ClientSession() as session:
                async with session.ws_connect(url+'/ws/cloud') as ws:
                    await ws.send_json(dict(type='visibility',visible=False));await ws.send_json(dict(type='configure',public_mode=False,generation=0))
                    bridge.on_cloud(frame(1));await asyncio.sleep(.15);assert bridge.decode_count==0
                    await ws.send_json(dict(type='visibility',visible=True))
                    await asyncio.sleep(.2)
                    bridge.on_cloud(frame(2));m,_=await receive_frame(ws);assert m['sequence']==2
                    first_count=bridge.decode_count
                    for i in range(3,31):bridge.on_cloud(frame(i))
                    await asyncio.sleep(.15);assert bridge.decode_count==first_count,'unacknowledged client must not request more decodes'
                    await ws.send_json(dict(type='cloud_ack',sequence=2,generation=0));m,payload=await receive_frame(ws)
                    assert m['sequence']==30 and struct.unpack_from('<f',payload)[0]==30
                    await ws.send_json(dict(type='visibility',visible=False));await ws.send_json(dict(type='cloud_ack',sequence=30,generation=0))
                    await asyncio.sleep(.1);bridge.on_cloud(frame(31));await asyncio.sleep(.15);assert bridge.decode_count==first_count+1
                    await ws.send_json(dict(type='visibility',visible=True))
                    await asyncio.sleep(.2)
                    bridge.on_cloud(frame(32));m,_=await receive_frame(ws);assert m['sequence']==32
                await asyncio.sleep(.1);assert not bridge.cloud_demand
        finally:await runner.cleanup()
    asyncio.run(run())

def test_raw_metadata_both_endian_and_worker_receipt(bridge):
    from rclpy.serialization import serialize_message
    for big in (False,True):
        msg=frame(11);msg.is_bigendian=big;msg.header.frame_id='livox_frame';msg.header.stamp.sec=123;msg.header.stamp.nanosec=456
        raw=serialize_message(msg)
        info,metadata=web.cloud_cdr_metadata(raw)
        assert info==dict(points=1,frame='livox_frame',sec=123,nanosec=456)
        assert metadata['is_bigendian']==big and metadata['fields'][3]['name']=='obstacle'
        assert metadata['data_bytes']==16 and metadata['row_step']==16
    bridge.on_cloud(serialize_message(frame(7)));received=bridge.state['cloud']['received'];time.sleep(.05)
    assert bridge.decode_count==0
    bridge.set_cloud_demand('raw-client',True);wait(lambda:bridge.decode_count==1)
    assert bridge.decoded_info['received']==received
    assert struct.unpack('<fff',bridge.cloud[1])[0]==7
    for invalid in (b'',b'\x00\x02'+b'\0'*40,raw[:18],raw[:-20]):
        with pytest.raises(ValueError):web.cloud_cdr_metadata(invalid)

def test_ros_value_conversion_matches_existing_diagnostics():
    import math
    from mid360_obstacle_avoidance.msg import DynamicRoiState,RoiCollection,RoiState,SecondBoxDetectionState
    from rosidl_runtime_py.convert import message_to_ordereddict
    for msg in (DynamicRoiState(remaining_distance=math.nan,pose_age=math.inf,effective_rois=RoiCollection(rois=[RoiState(max_x=2.2)])),SecondBoxDetectionState(remaining_distance=-math.inf),frame(9).header):
        assert web.config_dict(msg)==web.json_safe(dict(message_to_ordereddict(msg)))

def test_disappearing_client_during_decode_can_resume_without_new_raw(bridge):
    entered,release=threading.Event(),threading.Event();original=web.pack_frame
    def slow(msg):entered.set();assert release.wait(3);return original(msg)
    with patch.object(web,'pack_frame',side_effect=slow):
        bridge.set_cloud_demand('page',True);bridge.on_cloud(frame(4));assert entered.wait(2)
        bridge.set_cloud_demand('page',False);release.set();wait(lambda:bridge.cloud[0]==1)
        bridge.set_cloud_demand('page',True);time.sleep(.12)
        assert bridge.decode_count==1 and struct.unpack_from('<f',bridge.cloud[1])[0]==4
