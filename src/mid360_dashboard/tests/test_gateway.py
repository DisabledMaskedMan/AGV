import asyncio
import json
from pathlib import Path
import unittest
import zlib
from unittest.mock import patch

from aiohttp import WSMsgType, web
from aiohttp.test_utils import TestClient, TestServer

from mid360_dashboard.server import make_app


class GatewayTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.release_event = asyncio.Event()
        self.received = []

        def backend():
            app = web.Application()

            async def root(request):
                return web.Response(text='backend')

            async def config(request):
                origin = request.headers.get('Origin')
                if origin and origin != 'http://' + request.host:
                    raise web.HTTPForbidden()
                body = await request.json()
                self.received.append((request.path, body))
                return web.json_response({'saved': request.path.endswith('/save'), 'config': body})

            async def socket(request):
                if request.headers.get('Origin') != 'http://' + request.host:
                    raise web.HTTPForbidden()
                ws = web.WebSocketResponse()
                await ws.prepare(request)
                # Larger than the default WebSocket client limit, without capping ROI points.
                cloud = b'xyz\x00' * (1100 * 1024)
                await ws.send_json({'type': 'cloud_frame', 'sequence': 1, 'size': len(cloud)})
                await ws.send_bytes(cloud)
                message = await ws.receive_json()
                await ws.send_json({'type': 'ack_received', 'ack': message})
                await ws.close()
                return ws

            async def events(request):
                response = web.StreamResponse(headers={'Content-Type': 'text/event-stream',
                                                       'Content-Encoding': 'gzip'})
                await response.prepare(request)
                compressor = zlib.compressobj(wbits=31)
                await response.write(compressor.compress(b'event: state\ndata: {"version":1}\n\n')
                                     + compressor.flush(zlib.Z_SYNC_FLUSH))
                await self.release_event.wait()
                await response.write(compressor.compress(b'event: state\ndata: {"version":2}\n\n')
                                     + compressor.flush(zlib.Z_FINISH))
                await response.write_eof()
                return response

            async def redirect(request):
                raise web.HTTPFound('/next?test=1')

            app.router.add_get('/', root)
            app.router.add_post('/api/config/save', config)
            app.router.add_get('/ws/cloud', socket)
            app.router.add_get('/api/events', events)
            app.router.add_get('/redirect', redirect)
            return app

        self.make_backend = backend
        self.lidar = TestServer(backend())
        self.scan = TestServer(backend())
        guard_app = web.Application()
        guard_app.router.add_get('/state', lambda request: web.json_response(
            {'armed': False, 'selected': {'2d': False, '3d': False,
                                          'suspended143': False, 'suspended110': False}}))
        self.guard = TestServer(guard_app)
        await self.lidar.start_server()
        await self.scan.start_server()
        await self.guard.start_server()
        self.client = TestClient(TestServer(make_app(str(self.lidar.make_url('')).rstrip('/'),
                                                    str(self.scan.make_url('')).rstrip('/'),
                                                    guard_url=str(self.guard.make_url('')).rstrip('/'),
                                                    suspended143_url=str(self.scan.make_url('')).rstrip('/'),
                                                    suspended110_url=str(self.lidar.make_url('')).rstrip('/'))))
        await self.client.start_server()
        self.origin = str(self.client.make_url('')).rstrip('/')

    async def asyncTearDown(self):
        self.release_event.set()
        await self.client.close()
        await self.lidar.close()
        await self.scan.close()
        await self.guard.close()

    async def test_save_routes_and_origin(self):
        for prefix in ('lidar3d', 'suspended143'):
            response = await self.client.post('/'+prefix+'/api/config/save',
                                              headers={'Origin': self.origin}, json={'min_x': 0.4})
            self.assertEqual(response.status, 200)
            self.assertEqual(await response.json(), {'saved': True, 'config': {'min_x': 0.4}})
        self.assertEqual(len(self.received), 2)
        rejected = await self.client.post('/scan2d/api/config/save',
                                          headers={'Origin': 'http://unrelated.invalid'}, json={})
        self.assertEqual(rejected.status, 403)
        self.assertEqual(len(self.received), 2)

    async def test_binary_cloud_and_ack(self):
        ws = await self.client.ws_connect('/lidar3d/ws/cloud', headers={'Origin': self.origin}, max_msg_size=0)
        meta = await ws.receive_json(timeout=3)
        frame = await ws.receive(timeout=3)
        self.assertEqual(frame.type, WSMsgType.BINARY)
        self.assertEqual(frame.data, b'xyz\x00' * (1100 * 1024))
        self.assertEqual(len(frame.data), meta['size'])
        await ws.send_json({'type': 'cloud_ack', 'sequence': 1})
        ack = await ws.receive_json(timeout=3)
        self.assertEqual(ack['ack'], {'type': 'cloud_ack', 'sequence': 1})
        await ws.close()

    async def test_sse_gzip_stream_not_buffered(self):
        response = await self.client.get('/suspended143/api/events', headers={'Accept-Encoding': 'gzip'})
        self.assertEqual(response.headers['Content-Encoding'], 'gzip')
        first = await asyncio.wait_for(response.content.readuntil(b'\n\n'), timeout=1)
        self.assertIn(b'"version":1', first)
        self.assertFalse(self.release_event.is_set())
        self.release_event.set()
        second = await asyncio.wait_for(response.content.read(), timeout=1)
        self.assertIn(b'"version":2', second)

    async def test_one_backend_failure_and_recovery(self):
        port = self.scan.port
        await self.scan.close()
        health = await (await self.client.get('/api/health')).json()
        self.assertFalse(health['suspended143']['available'])
        self.assertTrue(health['lidar3d']['available'])
        self.assertEqual((await self.client.get('/lidar3d/')).status, 200)
        failed = await self.client.get('/suspended143/')
        self.assertEqual(failed.status, 502)
        self.assertIn('location.reload', await failed.text())
        self.scan = TestServer(self.make_backend(), port=port)
        await self.scan.start_server()
        health = await (await self.client.get('/api/health')).json()
        self.assertTrue(health['suspended143']['available'])

    async def test_prefix_redirect_assets_and_closed_routes(self):
        self.assertEqual((await self.client.get('/')).status, 200)
        response = await self.client.get('/lidar3d', allow_redirects=False)
        self.assertEqual(response.headers['Location'], '/lidar3d/')
        response = await self.client.get('/suspended143/redirect', allow_redirects=False)
        self.assertEqual(response.headers['Location'], '/suspended143/next?test=1')
        self.assertEqual((await self.client.get('/unknown/')).status, 404)

    async def test_readiness_reports_static_assets_and_backends(self):
        response = await self.client.get('/api/readiness')
        result = await response.json()
        self.assertEqual(response.status, 200)
        self.assertTrue(result['ready'])
        self.assertTrue(result['assets']['available'])
        self.assertTrue(result['guard']['available'])
        self.assertTrue(all(value['available'] for value in result['backends'].values() if value.get('enabled', True)))

    async def test_retired_2d_never_proxies_or_blocks_readiness(self):
        for path in ('/scan2d/', '/scan2d/api/state', '/scan2d/ws'):
            response = await self.client.get(path)
            self.assertEqual(response.status, 410)
        health = await (await self.client.get('/api/health')).json()
        self.assertFalse(health['scan2d']['enabled'])
        self.assertTrue((await (await self.client.get('/api/readiness')).json())['ready'])
        for path, body in [('/api/detector-selection', {'name':'2d','enabled':True}),
                           ('/api/global-safety', {'action':'configure','armed':True,
                             'selected':{'2d':True,'3d':False,'suspended143':False,'suspended110':False}})]:
            response = await self.client.post(path, headers={'Origin':self.origin}, json=body)
            self.assertEqual(response.status, 400)
            self.assertIn('退役', (await response.json())['error'])
        self.assertEqual(self.received, [])

    async def test_missing_static_asset_is_reported_instead_of_connection_drop(self):
        with patch('mid360_dashboard.server.ASSETS', Path('/nonexistent')):
            response = await self.client.get('/')
        self.assertEqual(response.status, 503)
        result = await response.json()
        self.assertIn('path', result)


class SafetyStatusTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.guard_state = {'armed': True, 'selected': {'2d': False, '3d': True},
                            'soft_stop': True, 'emergency': False,
                            'chassis_age': .02, 'chassis_timeout_s': 5.0}
        self.guard_up = True
        self.reads = []

        async def state(request):
            if not self.guard_up:
                raise web.HTTPServiceUnavailable()
            return web.json_response(self.guard_state)

        async def controller(request):
            ws = web.WebSocketResponse()
            await ws.prepare(request)
            value = await ws.receive_json()
            self.reads.append(value)
            await ws.send_json({'cmd': 'agvStatus_result',
                                'data': {'issoftpause': False, 'emgstop': True}})
            await ws.close()
            return ws

        guard_app, chassis_app = web.Application(), web.Application()
        guard_app.router.add_get('/state', state)
        chassis_app.router.add_get('/', controller)
        self.guard = TestServer(guard_app)
        self.chassis = TestServer(chassis_app)
        await self.guard.start_server()
        await self.chassis.start_server()
        self.client = TestClient(TestServer(make_app(
            controller_ws=str(self.chassis.make_url('/')).replace('http:', 'ws:'),
            guard_url=str(self.guard.make_url('')).rstrip('/'))))
        await self.client.start_server()

    async def asyncTearDown(self):
        await self.client.close()
        await self.guard.close()
        await self.chassis.close()

    async def test_fast_status_reuses_fresh_guard_without_chassis_connections(self):
        responses = await asyncio.gather(*[
            self.client.get('/api/soft-stop-status') for _ in range(10)])
        for response in responses:
            self.assertEqual(await response.json(),
                             {'available': True, 'soft_stop': True, 'emergency': False})
        self.assertEqual(self.reads, [])
        self.guard_state['soft_stop'] = False
        response = await self.client.get('/api/soft-stop-status')
        self.assertFalse((await response.json())['soft_stop'])

    async def test_guard_outage_shares_readonly_fallback_across_fast_callers(self):
        self.guard_up = False
        responses = await asyncio.gather(*[
            self.client.get('/api/soft-stop-status') for _ in range(10)])
        for response in responses:
            self.assertEqual(await response.json(),
                             {'available': True, 'soft_stop': False, 'emergency': True})
        self.assertEqual(self.reads, [{'cmd': 'getAgvStatus'}])

    async def test_stale_guard_status_does_not_report_old_stop(self):
        self.guard_state['chassis_age'] = 6.0
        response = await self.client.get('/api/soft-stop-status')
        self.assertFalse((await response.json())['soft_stop'])
        self.assertEqual(self.reads, [{'cmd': 'getAgvStatus'}])


if __name__ == '__main__':
    unittest.main()

class RetiredStopTests(unittest.IsolatedAsyncioTestCase):
    async def test_stop_all_skips_2d_and_preserves_false_key(self):
        calls=[];guard_calls=[]
        async def state(request):
            return web.json_response({'armed':False,'selected':dict.fromkeys(('2d','3d','suspended143','suspended110'),False)})
        async def control(request):
            body=await request.json();guard_calls.append(body);return web.json_response(body)
        async def ws(request):
            socket=web.WebSocketResponse();await socket.prepare(request)
            body=await socket.receive_json();calls.append(body)
            await socket.send_json({'type':'ack','id':body['id'],'success':True,'enabled':False})
            await socket.close();return socket
        guard=web.Application();guard.router.add_get('/state',state);guard.router.add_post('/control',control)
        backend=web.Application();backend.router.add_get('/ws',ws)
        async with TestServer(guard) as gs,TestServer(backend) as bs:
            url=str(bs.make_url('')).rstrip('/')
            app=make_app(lidar_url=url,scan_url='http://127.0.0.1:1',guard_url=str(gs.make_url('')).rstrip('/'),suspended143_url=url,suspended110_url=url)
            async with TestClient(TestServer(app)) as client:
                origin=str(client.make_url('')).rstrip('/')
                response=await client.post('/api/global-safety',headers={'Origin':origin},json={'action':'configure','armed':False,'selected':dict.fromkeys(('2d','3d','suspended143','suspended110'),False)})
                self.assertEqual(response.status,200,await response.text())
                self.assertEqual(len(calls),3)
                self.assertFalse(guard_calls[0]['selected']['2d'])
