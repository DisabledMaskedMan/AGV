"""Real SDK socket/thread against an isolated aiohttp control endpoint."""
import asyncio
import unittest

from aiohttp import web
from aiohttp.test_utils import TestServer, TestClient
from mid360_dashboard.server import make_app
from mid360_dashboard.obstacle_control import ObstacleControl
from agv_base_driver.obstacle_control import ObstacleClient, TaskConflict, WebPaused
from test_obstacle_control import Backend, Dynamic


class SDKTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.b=Backend()
        def factory(**kwargs):
            self.c=self.b.control(dynamic_factory=Dynamic)
            return self.c
        # No test endpoint may fall back to the robot's live local services.
        offline='http://127.0.0.1:1'
        self.client=TestClient(TestServer(make_app(control_factory=factory,
            guard_url=offline,lidar_url=offline,scan_url=offline,
            suspended143_url=offline,suspended110_url=offline)))
        await self.client.start_server()
        self.url=str(self.client.make_url('/api/obstacle-control/ws')).replace('http:','ws:')
        self.sdk=ObstacleClient(self.url,timeout=3,mode='camera_example')
        self.session=None
    async def asyncTearDown(self):
        if self.session: await asyncio.to_thread(self.session.close)
        await self.client.close()
    async def open(self, **kwargs):
        self.session=await asyncio.to_thread(self.sdk.open,channels=['cargo'],**kwargs)
        return self.session
    async def test_real_socket_status_phase_finish(self):
        s=await self.open()
        self.assertEqual(s.status()['mode'],'camera_example')
        await asyncio.to_thread(s.bind_task,2,[0,0,0],[1,0,0],'6:test')
        await asyncio.to_thread(s.set_phase,'unloading')
        self.assertEqual(s.status()['task']['phase'],'unloading')
        await asyncio.to_thread(s.end_task)
        await asyncio.to_thread(s.finish)
        self.assertFalse(s.status()['active'])
        self.assertFalse(s._thread.is_alive())
        self.assertEqual(self.b.stops,[])
    async def test_concurrent_open_fails_without_touching_owner(self):
        s=await self.open()
        with self.assertRaises(TaskConflict):
            await asyncio.to_thread(self.sdk.open,channels=['suspended143'])
        self.assertTrue(s.status()['active'])
        self.assertEqual(self.b.stops,[])
        await asyncio.to_thread(s.finish)
    async def test_disconnect_aborts_once(self):
        s=await self.open()
        await asyncio.to_thread(s.close)
        await asyncio.sleep(.1)
        self.assertEqual(len(self.b.stops),1)
        self.assertFalse(self.c.status()['active'])
    async def test_status_reads_do_not_issue_requests(self):
        s=await self.open(monitor=False)
        calls=len(self.b.events)
        for _ in range(10000): s.status()
        self.assertEqual(calls,len(self.b.events))
        await asyncio.to_thread(s.finish)
    async def test_typed_web_pause_and_resume(self):
        s=await self.open()
        self.c.web_change(channels=['cargo'],shutdown=True)
        with self.assertRaises(WebPaused):
            await asyncio.to_thread(s.set_channels,{'cargo':True})
        await asyncio.to_thread(s.resume,channels=['cargo'])
        self.assertFalse(s.status()['paused'])
        await asyncio.to_thread(s.finish)
    async def test_unexpected_service_shutdown_aborts(self):
        await self.open()
        await self.client.close()
        self.assertEqual(len(self.b.stops),1)
    async def test_invalid_channels_make_no_socket_or_mutation(self):
        for names in ([],['unknown'],'cargo',['cargo','cargo']):
            with self.assertRaises(ValueError):
                await asyncio.to_thread(self.sdk.open,channels=names)
        self.assertEqual(self.b.events,[])
    async def test_context_finish_failure_releases_receiver_and_aborts(self):
        s=await self.open()
        async def fail(armed,selected): raise RuntimeError('cannot restore')
        self.c.configure_guard=fail
        with self.assertRaises(Exception):
            await asyncio.to_thread(s.__exit__,None,None,None)
        await asyncio.sleep(.1)
        self.assertFalse(s._thread.is_alive())
        self.assertEqual(len(self.b.stops),1)
    async def test_http_web_shutdown_pauses_real_sdk(self):
        s=await self.open()
        response=await self.client.post('/api/detector-selection',json={'name':'3d','enabled':False})
        # This test backend has no production HTTP detector; web intent is recorded before mutation.
        self.assertEqual(response.status,503)
        with self.assertRaises(WebPaused):
            await asyncio.to_thread(s.set_channels,{'cargo':True})
        await asyncio.to_thread(s.finish)
