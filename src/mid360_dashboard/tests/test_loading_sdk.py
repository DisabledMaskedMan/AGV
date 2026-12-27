"""New deferred RPCs over the real socket/receiver, with loopback fake devices."""
import asyncio
import unittest
from aiohttp.test_utils import TestClient,TestServer
from mid360_dashboard.server import make_app
from agv_base_driver.obstacle_control import ObstacleClient,CommunicationError,TaskConflict
from test_loading_gate import LiveBackend,PreparedDynamic


class LoadingSDKTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.b=LiveBackend()
        def factory(**kw):
            self.c=self.b.control(dynamic_factory=PreparedDynamic);return self.c
        offline='http://127.0.0.1:1'
        self.client=TestClient(TestServer(make_app(control_factory=factory,guard_url=offline,
            lidar_url=offline,scan_url=offline,suspended143_url=offline,suspended110_url=offline)))
        await self.client.start_server();self.session=None
        self.sdk=ObstacleClient(str(self.client.make_url('/api/obstacle-control/ws')).replace('http:','ws:'),timeout=3)
    async def asyncTearDown(self):
        if self.session:await asyncio.to_thread(self.session.close)
        await self.client.close()
    async def test_six_deferred_tasks_and_normal_finish(self):
        s=self.session=await asyncio.to_thread(self.sdk.open,channels=['cargo','suspended143','suspended110'],start_enabled=False)
        self.assertFalse(any(self.b.detectors.values()))
        for box in range(1,7):
            value=await asyncio.to_thread(s.prepare_task,box,[2.,0.,0.],[3.,0.,0.],'6:local')
            generation=value['task_generation']
            self.assertFalse(any(self.b.detectors.values()))
            await asyncio.to_thread(s.switch_loading,True,generation,timeout_s=1.)
            self.assertTrue(all(self.b.detectors.values()))
            await asyncio.to_thread(s.switch_loading,False,generation,timeout_s=1.)
            self.assertFalse(any(self.b.detectors.values()))
            await asyncio.to_thread(s.end_task)
        await asyncio.to_thread(s.finish)
        self.assertFalse(s.status()['active']);self.assertEqual(self.b.stops,[])
    async def test_old_generation_rejected_over_socket(self):
        s=self.session=await asyncio.to_thread(self.sdk.open,channels=['suspended143','suspended110'],start_enabled=False)
        await asyncio.to_thread(s.prepare_task,1,[2.,0.,0.],[3.,0.,0.],'6:global')
        with self.assertRaises(TaskConflict):await asyncio.to_thread(s.switch_loading,True,0)
        self.assertFalse(any(self.b.detectors.values()))
        await asyncio.to_thread(s.end_task);await asyncio.to_thread(s.finish)
    async def test_deadline_aborts_once_without_late_arm(self):
        s=self.session=await asyncio.to_thread(self.sdk.open,channels=['cargo'],start_enabled=False)
        v=await asyncio.to_thread(s.prepare_task,2,[2.,0.,0.],[3.,0.,0.],'6:local')
        original=self.c.set_detector
        async def slow(name,on):
            if on:await asyncio.sleep(.2)
            await original(name,on)
        self.c.set_detector=slow
        with self.assertRaises(CommunicationError):
            await asyncio.to_thread(s.switch_loading,True,v['task_generation'],timeout_s=.03)
        self.assertTrue(s.status()['aborted']);self.assertEqual(len(self.b.stops),1)
        self.assertFalse(self.b.detectors['3d'])
