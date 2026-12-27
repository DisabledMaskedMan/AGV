"""ROI preservation and real HTTP/WebSocket backpressure without a live ROS graph."""
import asyncio
import importlib.util
import json
import os
from pathlib import Path
import time

from aiohttp import ClientSession, WSMsgType, WSServerHandshakeError, web as aiohttp_web
import numpy as np
import pytest

spec = importlib.util.spec_from_file_location('public_bridge', os.environ['MID360_WEB_SCRIPT'])
web = importlib.util.module_from_spec(spec)
spec.loader.exec_module(web)

ROI = dict(min_x=0., max_x=2., min_y=-1., max_y=1., min_z=-.5, max_z=.5, revision=1)


def test_roi_lossless_and_background_budget():
    # Include all six faces, duplicates, and more ROI points than the entire budget.
    faces = np.array([(0,0,0), (2,0,0), (1,-1,0), (1,1,0), (1,0,-.5), (1,0,.5)], dtype='<f4')
    inside = np.vstack((faces, np.tile([[1., .25, .125]], (4000,1)))).astype('<f4')
    outside = np.column_stack((np.arange(3,10003), np.zeros(10000), np.zeros(10000))).astype('<f4')
    xyz = np.vstack((inside, outside))
    # Interleave the input to check preservation of coordinates and duplicate counts.
    xyz = xyz[np.random.default_rng(7).permutation(len(xyz))]
    for budget in (0, 1, 3000, 50000):
        packed, meta = web.display_cloud(xyz.tobytes(), ROI, True, budget)
        result = np.frombuffer(packed, dtype='<f4').reshape(-1,3)
        expected = xyz[xyz[:,0] <= 2]
        np.testing.assert_array_equal(result[result[:,0] <= 2], expected)
        assert meta['roi_points'] == 4006
        assert len(result) == 4006+min(budget,10000)
        assert meta['background_points'] == 10000
        assert meta['background_display_points'] == min(budget,10000)
        assert meta['roi_revision'] == 1
        if budget > 1 and budget < 10000:
            background = result[result[:,0] > 2]
            assert background[:,0].min() == 3 and background[:,0].max() == 10002
    assert web.display_cloud(xyz.tobytes(), ROI, False, 0)[0] == xyz.tobytes()
    assert web.display_cloud(xyz.tobytes(), None, True, 0)[0] == xyz.tobytes()
    empty, meta = web.display_cloud(b'', ROI, True, 0)
    assert empty == b'' and meta['roi_points'] == meta['display_points'] == 0
    # The detector casts ROI bounds to float32, preserving a point on the face.
    points = np.array([[.1, 0, 0], [1,0,0]], dtype='<f4').tobytes()
    _, meta = web.display_cloud(points, dict(ROI, max_x=.1), True, 0)
    assert meta['roi_points'] == 1


def test_multiple_roi_union_keeps_every_roi_point_once():
    rois = dict(revision=7, rois=[ROI, dict(ROI, min_x=1., max_x=4.)])
    xyz = np.array([[0,0,0], [1.5,0,0], [3,0,0], [5,0,0]], dtype='<f4')
    packed, meta = web.display_cloud(xyz.tobytes(), rois, True, 0)
    np.testing.assert_array_equal(np.frombuffer(packed, dtype='<f4').reshape(-1,3), xyz[:3])
    assert meta['roi_points'] == 3 and meta['background_points'] == 1
    assert meta['roi_revision'] == 7


def test_display_parameter_validation():
    web.validate_display_settings(False, 3., 3000)
    for settings in [(True, float('nan'), 1), (True, float('inf'), 1), (True, 0., 1),
                     (True, 11., 1), (True, True, 1), (True, 3, -1), (True, 3, 50001),
                     (True, 3, 1.5), (True, 3, True), ('true', 3, 3000)]:
        with pytest.raises(ValueError):
            web.validate_display_settings(*settings)


class FakeBridge:
    public_mode, public_fps, background_points = True, 3., 3

    def __init__(self):
        self.display_cache = {}
        self.binary_cache = {}
        self.full_json = None
        self.full_json_at = -1.0
        self.roi = dict(ROI)
        self.seq = 0
        self.push()

    def push(self):
        self.seq += 1
        xyz = np.vstack((np.tile([[1.,0.,0.]], (4000,1)),
                         np.column_stack((np.arange(3,103),np.zeros(100),np.zeros(100)))))
        self.cloud = (self.seq, xyz.astype('<f4').tobytes())
        self.info = dict(frame='livox_frame',sec=123,nanosec=self.seq,received=time.monotonic())

    state_json = web.Bridge.state_json
    display_frame = web.Bridge.display_frame
    binary_frame = web.Bridge.binary_frame
    def fast_snapshot(self): return 0, None

    def cloud_snapshot(self):
        return self.cloud, self.roi, self.info

    def snapshot(self):
        return dict(roi=self.roi, cloud=self.info, status={'data_valid':True}), self.cloud

    async def command(self, data):
        return dict(type='ack',id=data['id'],success=True)


async def next_frame(ws):
    while True:
        msg = await asyncio.wait_for(ws.receive(), 3)
        assert msg.type == WSMsgType.TEXT
        meta = json.loads(msg.data)
        if meta['type'] == 'cloud_frame':
            binary = await asyncio.wait_for(ws.receive(), 3)
            assert binary.type == WSMsgType.BINARY
            assert len(binary.data) == meta['display_points']*12
            return meta, binary.data


async def ack(ws, meta):
    await ws.send_json(dict(type='cloud_ack',sequence=meta['sequence'],generation=meta['generation']))


def test_two_channels_latest_frame_modes_and_limits():
    async def run():
        bridge = FakeBridge()
        assets = Path(os.environ['MID360_WEB_SCRIPT']).resolve().parent.parent/'web'
        runner = aiohttp_web.AppRunner(web.make_app(bridge, assets))
        await runner.setup()
        site = aiohttp_web.TCPSite(runner,'127.0.0.1',0)
        await site.start()
        port = site._server.sockets[0].getsockname()[1]
        url = f'http://127.0.0.1:{port}'
        try:
            async with ClientSession() as session:
                for route in ('/ws','/ws/cloud'):
                    with pytest.raises(WSServerHandshakeError):
                        await session.ws_connect(url+route,origin='http://unrelated.example')
                async with session.ws_connect(url+'/ws') as control, session.ws_connect(url+'/ws/cloud') as cloud:
                    await cloud.send_json(dict(type='configure',public_mode=True,generation=0))
                    first, data = await next_frame(cloud)
                    assert first['roi_points'] == 4000 and first['display_points'] == 4003
                    assert first['frame'] == 'livox_frame' and first['sec'] == 123
                    # No ACK: newer input must not produce another queued frame.
                    for _ in range(5):bridge.push()
                    with pytest.raises(asyncio.TimeoutError):
                        await asyncio.wait_for(cloud.receive(), .45)
                    await control.send_json(dict(command='save',id=9))
                    started = time.monotonic()
                    while True:
                        msg = await asyncio.wait_for(control.receive(),1)
                        assert msg.type == WSMsgType.TEXT, 'Control socket must never contain binary'
                        value = json.loads(msg.data)
                        if value['type'] == 'ack':
                            assert value['id'] == 9
                            break
                        assert value['display_defaults']['public_mode'] is True
                    assert time.monotonic()-started < 1
                    await ack(cloud,first)
                    latest, _ = await next_frame(cloud)
                    assert latest['sequence'] == bridge.seq
                    # Pending old frame survives a mode change; no new binary until ACK.
                    await cloud.send_json(dict(type='configure',public_mode=False,generation=1))
                    display = json.loads((await cloud.receive()).data)
                    assert display['type'] == 'display' and display['generation'] == 1
                    await ack(cloud,latest)
                    normal, full = await next_frame(cloud)
                    assert normal['generation'] == 1 and full == bridge.cloud[1]
                    # Another browser independently remains in public mode.
                    async with session.ws_connect(url+'/ws/cloud') as other:
                        await other.send_json(dict(type='configure',public_mode=True,generation=0))
                        independent,_ = await next_frame(other)
                        assert independent['display_points'] == 4003
                    await ack(cloud,normal)
                    bridge.roi = dict(ROI,max_x=103.,revision=2)
                    changed,_ = await next_frame(cloud)
                    assert changed['roi_revision'] == 2 and changed['roi_points'] == 4100
                    await ack(cloud,changed)
                    # Frame-rate limit includes ROI-only revision updates.
                    await cloud.send_json(dict(type='configure',public_mode=True,generation=2))
                    previous,_ = await next_frame(cloud)
                    timestamps = []
                    for _ in range(4):
                        await ack(cloud,previous)
                        bridge.push()
                        previous,_ = await next_frame(cloud)
                        timestamps.append(time.monotonic())
                    assert min(np.diff(timestamps)) >= .31
                    await ack(cloud,previous)
                    bridge.roi = None
                    unknown,_ = await next_frame(cloud)
                    assert not unknown['roi_available'] and unknown['display_points'] == 4100
                    # No ACK for ten seconds: only cloud channel closes.
                    # Keep receiving transport PING/PONG while withholding frame ACK.
                    closed = await asyncio.wait_for(cloud.receive(),12)
                    assert closed.type == WSMsgType.CLOSE
                    assert not control.closed
                    await control.send_json(dict(command='save',id=10))
                    while True:
                        msg = await asyncio.wait_for(control.receive(),1)
                        assert msg.type == WSMsgType.TEXT
                        if json.loads(msg.data).get('id') == 10:
                            break
                # Reconnect starts fresh, with the latest frame and independent mode.
                async with session.ws_connect(url+'/ws/cloud') as reconnected:
                    await reconnected.send_json(dict(type='configure',public_mode=False,generation=0))
                    frame,_ = await next_frame(reconnected)
                    assert frame['sequence'] == bridge.seq
                async with session.ws_connect(url+'/ws/cloud') as invalid:
                    await invalid.send_json(dict(type='configure',public_mode='true',generation=0))
                    assert (await invalid.receive()).type == WSMsgType.CLOSE
        finally:
            await runner.cleanup()
    asyncio.run(run())


def test_hidden_cloud_and_shared_serialization_cache():
    async def run():
        bridge=FakeBridge()
        assert bridge.state_json() is bridge.state_json()
        first=bridge.display_frame(bridge.seq,bridge.cloud[1],bridge.roi,True)
        second=bridge.display_frame(bridge.seq,bridge.cloud[1],bridge.roi,True)
        assert first[0] is second[0] and first[1] is not second[1]
        assets=Path(os.environ['MID360_WEB_SCRIPT']).resolve().parent.parent/'web'
        runner=aiohttp_web.AppRunner(web.make_app(bridge,assets));await runner.setup()
        site=aiohttp_web.TCPSite(runner,'127.0.0.1',0);await site.start()
        port=site._server.sockets[0].getsockname()[1]
        try:
            async with ClientSession() as session:
                async with session.ws_connect(f'http://127.0.0.1:{port}/ws/cloud') as cloud:
                    await cloud.send_json(dict(type='visibility',visible=False))
                    await cloud.send_json(dict(type='configure',public_mode=True,generation=0))
                    assert json.loads((await cloud.receive()).data)['type']=='display'
                    bridge.push()
                    with pytest.raises(asyncio.TimeoutError):await asyncio.wait_for(cloud.receive(),.5)
                    await cloud.send_json(dict(type='visibility',visible=True))
                    frame,_=await next_frame(cloud)
                    assert frame['sequence']==bridge.seq
                    await ack(cloud,frame)
        finally:await runner.cleanup()
    asyncio.run(run())


def test_fast_updates_skip_duplicates_and_cache_json(monkeypatch):
    import threading
    from types import SimpleNamespace
    from mid360_obstacle_avoidance.msg import DynamicRoiState, RoiState, RoiCollection
    bridge=SimpleNamespace(lock=threading.Lock(),state={},fast_key=None,fast_version=0,
        fast_json=None,fast_packet=None,fast_serialized_version=-1)
    roi=RoiState(min_x=.2,max_x=1.72,min_y=-.5,max_y=.5,min_z=-.1,max_z=.5,revision=1)
    msg=DynamicRoiState(session_id='s',target_version=1,config_revision=1,box_index=2,
        direct_pose=True,remaining_distance=.2,effective_max_x=1.72,
        effective_rois=RoiCollection(rois=[roi],revision=1))
    web.Bridge.on_dynamic(bridge,msg)
    version,packet=web.Bridge.fast_snapshot(bridge)
    msg.effective_sequence+=1
    web.Bridge.on_dynamic(bridge,msg)
    assert web.Bridge.fast_snapshot(bridge)[0]==version
    assert web.Bridge.fast_snapshot(bridge)[1] is packet
    msg.holding_pose=True;web.Bridge.on_dynamic(bridge,msg)
    assert web.Bridge.fast_snapshot(bridge)[0]==version+1
    value=json.loads(web.Bridge.fast_snapshot(bridge)[1])
    assert value['holding_pose'] and 'topics' not in value and 'cloud' not in value


def test_fast_stream_limited_and_hidden_page_skips_to_latest():
    class FastBridge(FakeBridge):
        def __init__(self):super().__init__();self.fast_version=0
        def fast_snapshot(self):
            self.fast_version+=1
            return self.fast_version,json.dumps(dict(type='roi_update',update_sequence=self.fast_version))
    async def run():
        bridge=FastBridge();assets=Path(os.environ['MID360_WEB_SCRIPT']).resolve().parent.parent/'web'
        runner=aiohttp_web.AppRunner(web.make_app(bridge,assets));await runner.setup()
        site=aiohttp_web.TCPSite(runner,'127.0.0.1',0);await site.start()
        port=site._server.sockets[0].getsockname()[1]
        try:
            async with ClientSession() as session:
                async with session.ws_connect(f'http://127.0.0.1:{port}/ws') as control:
                    times=[]
                    while len(times)<6:
                        msg=await asyncio.wait_for(control.receive(),2)
                        if json.loads(msg.data)['type']=='roi_update':times.append(time.monotonic())
                    assert min(np.diff(times))>=.06
                    await control.send_json(dict(command='visibility',visible=False))
                    # Drain the in-flight packet, then no high-frequency data.
                    await asyncio.sleep(.25)
                    until=time.monotonic()+.6;fast=0
                    while time.monotonic()<until:
                        try:msg=await asyncio.wait_for(control.receive(),until-time.monotonic())
                        except asyncio.TimeoutError:break
                        fast+=json.loads(msg.data)['type']=='roi_update'
                    assert fast<=1
                    await control.send_json(dict(command='visibility',visible=True))
                    while True:
                        msg=await asyncio.wait_for(control.receive(),2)
                        value=json.loads(msg.data)
                        if value['type']=='roi_update':break
                    assert value['update_sequence']==bridge.fast_version
        finally:await runner.cleanup()
    asyncio.run(run())
