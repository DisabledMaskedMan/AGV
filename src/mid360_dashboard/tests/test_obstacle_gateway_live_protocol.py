"""Production coordination + real SDK against loopback fake detectors/guard."""
import asyncio
import copy
import unittest
from aiohttp import web, WSMsgType
from aiohttp.test_utils import TestClient, TestServer
from agv_base_driver.obstacle_control import ObstacleClient, WebPaused
from mid360_dashboard.server import make_app


class ProtocolTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.enabled=False
        self.s=dict(armed=False,selected=dict.fromkeys(('2d','3d','suspended143','suspended110'),False),
                    state='off',soft_stop=False,owned=False,manual_hold=False,test_active=False)
        self.commands=[]
        async def state(request):
            sensors={k:dict(fresh=True,valid=self.enabled,obstacle=False) for k in self.s['selected']}
            return web.json_response(dict(self.s,sensors=sensors,detector_enabled=dict.fromkeys(('3d','suspended143','suspended110'),self.enabled)))
        async def control(request):
            v=await request.json();self.commands.append(v)
            if v['action']=='configure': self.s.update(armed=v['armed'],selected=v['selected'],state='clear' if v['armed'] else 'off')
            elif v['action']=='abort': self.s.update(soft_stop=True,owned=True)
            return web.json_response(self.s)
        async def socket(request):
            ws=web.WebSocketResponse();await ws.prepare(request)
            await ws.send_json({'type':'state','detection':{'enabled':self.enabled}})
            async for item in ws:
                if item.type!=WSMsgType.TEXT: continue
                v=item.json()
                if v.get('command')=='set_detection':
                    self.enabled=v['enabled']
                    await ws.send_json(dict(type='ack',id=v['id'],success=True,enabled=self.enabled))
            return ws
        guard=web.Application();guard.router.add_get('/state',state);guard.router.add_post('/control',control)
        backend=web.Application();backend.router.add_get('/ws',socket)
        self.g,self.b=TestServer(guard),TestServer(backend)
        await self.g.start_server();await self.b.start_server()
        burl=str(self.b.make_url('')).rstrip('/')
        self.client=TestClient(TestServer(make_app(lidar_url=burl,suspended143_url=burl,suspended110_url=burl,guard_url=str(self.g.make_url('')).rstrip('/'))))
        await self.client.start_server()
        url=str(self.client.make_url('/api/obstacle-control/ws')).replace('http:','ws:')
        self.sdk=ObstacleClient(url,timeout=10);self.session=None
    async def asyncTearDown(self):
        if self.session: await asyncio.to_thread(self.session.close)
        await self.client.close();await self.b.close();await self.g.close()
    async def test_open_web_stop_and_finish_preserves_manual_shutdown(self):
        s=self.session=await asyncio.to_thread(self.sdk.open,channels=['cargo'])
        self.assertTrue(self.s['armed']);self.assertTrue(self.enabled)
        response=await self.client.post('/api/global-safety',json=dict(action='configure',armed=False,selected=dict.fromkeys(self.s['selected'],False)))
        self.assertEqual(response.status,200)
        self.assertFalse(self.enabled);self.assertFalse(self.s['armed'])
        with self.assertRaises(WebPaused): await asyncio.to_thread(s.set_channels,{'cargo':True})
        await asyncio.to_thread(s.finish)
        self.assertFalse(self.enabled);self.assertFalse(self.s['armed'])
        self.assertFalse(any(v['action']=='abort' for v in self.commands))
    async def test_abort_uses_existing_guard_and_confirms_softstop(self):
        s=self.session=await asyncio.to_thread(self.sdk.open,channels=['cargo'])
        await asyncio.to_thread(s.abort,'fake workflow failed')
        self.assertTrue(self.s['soft_stop']);self.assertTrue(self.s['owned'])
        self.assertEqual(sum(v['action']=='abort' for v in self.commands),1)
