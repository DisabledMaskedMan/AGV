"""Loopback gateway: stream existing HTTP, SSE and binary WebSocket protocols."""
import argparse
import asyncio
import json
import math
import os
import time
from .mounts import MountStore
from .relative_pose import RelativePoseStore
from .obstacle_control import ObstacleControl, ControlError, CHANNELS
from pathlib import Path
from urllib.parse import urlsplit

from aiohttp import ClientError, ClientSession, ClientTimeout, WSMsgType, web

HOP_HEADERS = {'connection', 'keep-alive', 'proxy-authenticate', 'proxy-authorization',
               'te', 'trailer', 'transfer-encoding', 'upgrade'}
_REQUIRED_ASSETS = ('index.html', 'app.js', 'style.css', 'combined.html',
                    'combined.js', 'combined.css', 'combined-math.mjs')


def find_assets_dir():
    module_dir = Path(__file__).resolve().parent
    candidates = (module_dir / 'static', Path.cwd() / 'src' / 'mid360_dashboard' /
                  'mid360_dashboard' / 'static')
    for candidate in candidates:
        if all((candidate / name).is_file() for name in _REQUIRED_ASSETS):
            return candidate
    return candidates[0]


ASSETS = find_assets_dir()
SESSION = web.AppKey('session', ClientSession)
SENSORS = ('2d', '3d', 'suspended143', 'suspended110')
CLOUD_BACKENDS = {'3d': 'lidar3d', 'suspended143': 'suspended143', 'suspended110': 'suspended110'}


def attach_motion_display(state, path=None):
    """Display sidecar also works with the already-running safety coordinator."""
    if state.get('test_active') is not True or not isinstance(state.get('test_data'), dict):
        return
    path = path or Path(os.environ.get('XDG_STATE_HOME', str(Path.home()/'.local/state'))) / 'second_box_dynamic/motion_display.json'
    try:
        value = json.loads(Path(path).read_text())
        motion = value['motion']
        if (value['session_id'] != state.get('test_session_id') or
                value['guard_instance'] != state.get('instance_id') or
                not 0 <= time.monotonic()-motion['received'] <= .3):
            return
        state['test_data']['motion'] = motion
    except (OSError, ValueError, TypeError, KeyError):
        return


def end_to_end(headers):
    excluded = HOP_HEADERS | {name.strip().lower() for name in headers.get('Connection', '').split(',')}
    return {name: value for name, value in headers.items() if name.lower() not in excluded}


def require_same_origin(request):
    origin = request.headers.get('Origin')
    if origin and origin != f'{request.scheme}://{request.host}':
        raise web.HTTPForbidden(text='只允许从当前工作台发起操作')


def make_app(lidar_url='http://127.0.0.1:8080', scan_url='http://127.0.0.1:8765',
             cloud_topic='/livox/lidar', scan_frame='scan4_link',
             controller_ws='ws://192.168.31.7:6060', guard_url='http://127.0.0.1:8777',
             suspended143_url='http://127.0.0.1:8081', suspended110_url='http://127.0.0.1:8082',
             mounts_path=None, relative_pose_path=None, control_factory=ObstacleControl):
    upstreams = {'lidar3d': lidar_url.rstrip('/'), 'scan2d': scan_url.rstrip('/'),
                 'suspended143': suspended143_url.rstrip('/'), 'suspended110': suspended110_url.rstrip('/')}
    labels = {'lidar3d': f'货箱 {cloud_topic}', 'scan2d': f'二维 {scan_frame.lstrip("/")}',
              'suspended143': 'MID-360 192.168.1.143', 'suspended110': 'MID-360 192.168.1.110'}
    for url in (*upstreams.values(), guard_url):
        parsed = urlsplit(url)
        if parsed.scheme != 'http' or parsed.hostname not in ('127.0.0.1', 'localhost', '::1') or parsed.path:
            raise ValueError('后端必须为板卡回环 HTTP 地址，且不能包含路径')
        if parsed.username or parsed.password or parsed.query or parsed.fragment:
            raise ValueError('后端地址不能包含凭据、查询或片段')
    app = web.Application(client_max_size=32768)
    mounts = MountStore(mounts_path or (Path.home() / '.config' / 'mid360_dashboard' / 'mounts.json'))
    relative_pose = RelativePoseStore(relative_pose_path or (Path.home() / '.config' / 'mid360_dashboard' / 'relative_pose.json'))
    sockets = set()
    safety_control_lock = asyncio.Lock()
    soft_status_lock = asyncio.Lock()
    soft_status_cache = None
    soft_status_at = 0.0
    detector_status_lock = asyncio.Lock()
    detector_status_cache = None
    detector_status_at = 0.0
    control_clients = set()
    control_poll = None

    async def lifecycle(application):
        # No decompression: compressed SSE bytes and Content-Encoding must stay consistent.
        async with ClientSession(auto_decompress=False,
                                 timeout=ClientTimeout(total=None, connect=3, sock_connect=3)) as session:
            application[SESSION] = session
            yield

    async def shutdown(application):
        await asyncio.gather(*(ws.close(code=1001, message=b'Gateway stopping') for ws in list(sockets)),
                             return_exceptions=True)
        if control.session and not control.session['ended']:
            async with safety_control_lock:
                await control.disconnect(control.session['owner'])
        if control_poll:
            control_poll.cancel()
            await asyncio.gather(control_poll, return_exceptions=True)

    app.cleanup_ctx.append(lifecycle)
    app.on_shutdown.append(shutdown)

    async def mount_settings(request):
        require_same_origin(request)
        try:
            if request.method == 'GET':
                return web.json_response(mounts.read(), headers={'Cache-Control': 'no-store'})
            data = await request.json()
            if not isinstance(data, dict):
                raise ValueError('请求格式无效')
            return web.json_response(mounts.write(data.get('name'), data.get('pose')))
        except (ValueError, TypeError, OSError, json.JSONDecodeError) as exc:
            return web.json_response({'error': str(exc)}, status=400)

    async def relative_pose_settings(request):
        require_same_origin(request)
        try:
            if request.method == 'GET':
                return web.json_response({'translation': relative_pose.read()}, headers={'Cache-Control':'no-store'})
            return web.json_response({'translation': relative_pose.write(await request.json())}, headers={'Cache-Control':'no-store'})
        except (ValueError, TypeError, OSError, json.JSONDecodeError) as exc:
            return web.json_response({'error': str(exc)}, status=400, headers={'Cache-Control':'no-store'})

    async def health(request):
        async def check(name, url):
            try:
                async with app[SESSION].get(url+'/', timeout=ClientTimeout(total=2)) as response:
                    await response.read()
                    available = response.status == 200
                    return name, dict(enabled=True, available=available, label=labels[name],
                                      error='' if available else f'HTTP {response.status}')
            except (ClientError, asyncio.TimeoutError) as error:
                return name, dict(enabled=True, available=False, label=labels[name], error=type(error).__name__)
        states = dict(await asyncio.gather(*(check(k, v) for k, v in upstreams.items() if k != 'scan2d')))
        states['scan2d'] = dict(enabled=False, available=False, label='旧二维避障已退役', error='retired')
        return web.json_response(states, headers={'Cache-Control': 'no-store'})

    async def readiness(request):
        assets = {name: (ASSETS / name).is_file() for name in _REQUIRED_ASSETS}
        backends = await health(request)
        backend_state = json.loads(backends.text)
        guard_ok = False
        guard_error = ''
        try:
            await guard_state()
            guard_ok = True
        except (ClientError, asyncio.TimeoutError, ValueError, TypeError) as exc:
            guard_error = type(exc).__name__
        ready = all(assets.values()) and all(v['available'] for v in backend_state.values() if v.get('enabled', True)) and guard_ok
        return web.json_response({
            'ready': ready,
            'assets': {'available': all(assets.values()), 'files': assets,
                       'directory': str(ASSETS),
                       'missing': [name for name, present in assets.items() if not present]},
            'backends': backend_state,
            'guard': {'available': guard_ok, 'error': guard_error},
        }, status=200 if ready else 503, headers={'Cache-Control': 'no-store'})

    async def soft_stop_status(request):
        # Reuse the guard's continuously refreshed read; browser polling must
        # not open ten new controller sockets per second per browser.
        nonlocal soft_status_cache, soft_status_at
        try:
            state = await guard_state()
            age = state.get('chassis_age')
            if (type(state.get('soft_stop')) is bool and isinstance(age, (int, float))
                    and 0 <= age <= state.get('chassis_timeout_s', 1.0)):
                return web.json_response({'available': True, 'soft_stop': state['soft_stop'],
                                          'emergency': state.get('emergency')},
                                         headers={'Cache-Control': 'no-store'})
        except (ClientError, asyncio.TimeoutError, ValueError, TypeError):
            pass
        # Preserve an independent read when the guard is unavailable. Share it
        # across callers and limit retries instead of flooding the controller.
        async with soft_status_lock:
            if soft_status_cache is None or time.monotonic() - soft_status_at >= .2:
                soft_status_cache = await read_soft_stop_status()
                soft_status_at = time.monotonic()
            return web.json_response(soft_status_cache, headers={'Cache-Control': 'no-store'})

    async def read_soft_stop_status():
        # Read-only: never send softScram or any motion command from the website.
        try:
            async with asyncio.timeout(2):
                async with app[SESSION].ws_connect(controller_ws, heartbeat=5) as ws:
                    await ws.send_json({'cmd': 'getAgvStatus'})
                    while True:
                        msg = await ws.receive()
                        if msg.type != WSMsgType.TEXT:
                            raise ValueError('controller connection closed')
                        value = json.loads(msg.data)
                        if not isinstance(value, dict) or value.get('cmd') != 'agvStatus_result':
                            continue
                        data = value.get('data')
                        if not isinstance(data, dict) or type(data.get('issoftpause')) is not bool:
                            raise ValueError('soft stop status unavailable')
                        emergency = data.get('emgstop')
                        if type(emergency) is not bool:
                            emergency = None
                        return {'available': True, 'soft_stop': data['issoftpause'],
                                'emergency': emergency}
        except (ClientError, asyncio.TimeoutError, ValueError, TypeError, json.JSONDecodeError):
            return {'available': False, 'soft_stop': None, 'emergency': None}

    async def set_detector(name, enabled):
        nonlocal detector_status_cache
        detector_status_cache = None
        if name == '2d':
            if enabled:
                raise ValueError('旧二维避障已退役')
            return
        elif name in CLOUD_BACKENDS:
            async with asyncio.timeout(6):
                async with app[SESSION].ws_connect(upstreams[CLOUD_BACKENDS[name]]+'/ws', heartbeat=10) as ws:
                    await ws.send_json({'command': 'set_detection', 'enabled': enabled, 'id': 901})
                    while True:
                        message = await ws.receive()
                        if message.type != WSMsgType.TEXT:
                            raise ValueError('三维检测连接中断')
                        reply = json.loads(message.data)
                        if isinstance(reply, dict) and reply.get('type') == 'ack' and reply.get('id') == 901:
                            if reply.get('success') is not True or reply.get('enabled') is not enabled:
                                raise ValueError('三维检测切换失败：' + str(reply.get('message', '未确认')))
                            break
        else:
            raise ValueError('未知雷达')

    async def set_cargo_y_limit(limited):
        async with asyncio.timeout(6):
            async with app[SESSION].ws_connect(upstreams[CLOUD_BACKENDS['3d']]+'/ws') as ws:
                await ws.send_json({'command': 'set_cargo_y_limit', 'limited': limited, 'id': 902})
                async for message in ws:
                    if message.type != WSMsgType.TEXT:
                        continue
                    reply = json.loads(message.data)
                    if reply.get('type') == 'ack' and reply.get('id') == 902:
                        if reply.get('success') is True:
                            return
                        raise ControlError('货箱 Y 上限切换失败：'+str(reply.get('message')))
        raise ControlError('货箱 Y 上限切换未确认')

    async def guard_state(compact=False):
        async with app[SESSION].get(guard_url.rstrip('/')+'/state'+('?compact=1' if compact else ''), timeout=ClientTimeout(total=2)) as response:
            if response.status != 200: raise ValueError('全局监控服务状态不可用')
            value = await response.json()
        if (not isinstance(value, dict) or type(value.get('armed')) is not bool or
                not isinstance(value.get('selected'), dict)):
            raise ValueError('全局监控状态无效')
        return value

    async def detector_states():
        # Read actual detector state without restarting or altering the safety guard.
        async def cloud(name):
            try:
                async with asyncio.timeout(1.5):
                    async with app[SESSION].ws_connect(upstreams[CLOUD_BACKENDS[name]]+'/ws') as ws:
                        async for message in ws:
                            if message.type == WSMsgType.TEXT:
                                value = json.loads(message.data)
                                if isinstance(value, dict) and value.get('type') == 'state':
                                    detection = value.get('detection') or {}
                                    result = detection.get('enabled')
                                    return result if type(result) is bool else None
            except (ClientError, asyncio.TimeoutError, ValueError, TypeError):
                return None
            return None
        values = [False, *(await asyncio.gather(*(cloud(name) for name in CLOUD_BACKENDS)))]
        return dict(zip(SENSORS, values))

    async def configure_guard(armed, selected, *, route_resume=False):
        async with app[SESSION].post(guard_url.rstrip('/')+'/control',
                json={'action':'configure', 'armed':armed, 'selected':selected, 'route_resume':route_resume},
                timeout=ClientTimeout(total=3)) as response:
            value = await response.json()
            if response.status != 200 or not isinstance(value, dict):
                raise ValueError('全局监控设置失败：' + str(value.get('error', response.status) if isinstance(value, dict) else response.status))
            return value

    async def cached_detector_states():
        nonlocal detector_status_cache, detector_status_at
        async with detector_status_lock:
            if detector_status_cache is None or time.monotonic() - detector_status_at >= .5:
                detector_status_cache = await detector_states()
                detector_status_at = time.monotonic()
            return dict(detector_status_cache)

    async def change_detector(name, enabled):
        if name not in SENSORS or type(enabled) is not bool:
            raise ValueError('雷达检测选项无效')
        if name == '2d':
            raise ValueError('旧二维避障已退役')
        state = await guard_state()
        selected = dict(state['selected'])
        if set(selected) != set(SENSORS) or any(type(v) is not bool for v in selected.values()):
            raise ValueError('全局监控选择状态无效')
        if enabled:
            await set_detector(name, True)
            await wait_selected_valid({key:key == name for key in SENSORS})
            selected[name] = True
            await configure_guard(state['armed'], selected)
        else:
            selected[name] = False
            # Deselect/disarm first: a deliberate detector stop is not a sensor fault.
            await configure_guard(state['armed'] and any(selected.values()), selected)
            try:
                await set_detector(name, False)
            except Exception as exc:
                raise ValueError('监控已取消该路；检测停止未确认，请检查页面：' + str(exc)) from exc
        return {'enabled':enabled}

    async def configure_all(armed, selected):
        if type(armed) is not bool or not isinstance(selected, dict) or set(selected) != set(SENSORS) or any(type(v) is not bool for v in selected.values()):
            raise ValueError('雷达选择无效')
        if selected['2d']:
            raise ValueError('旧二维避障已退役，请取消二维选择')
        state = await guard_state()
        if state['selected'].get('2d'):
            raise ValueError('监控仍选择了旧二维通道，请先按原流程关闭监控并取消选择')
        if armed:
            if not any(selected.values()): raise ValueError('请至少选择一路有效雷达')
            for name in SENSORS:
                if selected[name]: await set_detector(name, True)
            await wait_selected_valid(selected)
            result = await configure_guard(True, selected)
            disabled = [name for name in CLOUD_BACKENDS if not selected[name]]
        else:
            result = await configure_guard(False, dict.fromkeys(SENSORS, False))
            disabled = list(CLOUD_BACKENDS)
        errors = []
        for name in disabled:
            try: await set_detector(name, False)
            except Exception as exc: errors.append(name+': '+str(exc))
        if errors: raise ValueError('全局配置已更改，但部分检测未确认停止：' + '; '.join(errors))
        return result

    async def wait_selected_valid(selected):
        deadline = asyncio.get_running_loop().time() + 5
        while asyncio.get_running_loop().time() < deadline:
            async with app[SESSION].get(guard_url.rstrip('/')+'/state', timeout=ClientTimeout(total=2)) as response:
                if response.status != 200:
                    raise ValueError('全局监控服务状态不可用')
                value = await response.json()
            if not isinstance(value, dict) or not isinstance(value.get('sensors'), dict):
                raise ValueError('全局监控未返回雷达状态')
            sensors = value['sensors']
            if all(not enabled or (isinstance(sensors.get(name), dict) and
                                   sensors[name].get('fresh') is True and sensors[name].get('valid') is True)
                   for name, enabled in selected.items()):
                return
            await asyncio.sleep(.1)
        raise ValueError('所选雷达数据尚未有效；全局监控配置未更改，检测可能已启动，请检查各页面')

    async def abort_guard(reason):
        async with app[SESSION].post(guard_url.rstrip('/')+'/control',
                json={'action':'abort', 'reason':reason}, timeout=ClientTimeout(total=3)) as response:
            value = await response.json()
            if response.status != 200: raise ValueError('异常停车请求未确认：'+str(value))
        deadline = time.monotonic()+5
        while time.monotonic()<deadline:
            current = await guard_state(compact=True)
            if current.get('soft_stop') is True and current.get('owned') is True:
                return
            await asyncio.sleep(.1)
        raise ValueError('异常停车请求已提交，但底盘软急停尚未确认；请检查现场状态')

    async def compact_guard_state():
        return await guard_state(compact=True)

    async def stationary():
        # One read at lifecycle transitions only; never adds a coordinate poller.
        async with asyncio.timeout(2):
            async with app[SESSION].ws_connect(controller_ws) as ws:
                await ws.send_json({'cmd':'getAgvStatus'})
                async for message in ws:
                    if message.type != WSMsgType.TEXT: continue
                    value = json.loads(message.data)
                    if value.get('cmd') != 'agvStatus_result': continue
                    data = value.get('data', {})
                    speed = data.get('agvSpeed') or {}
                    if (data.get('movement') != 0 or data.get('emgstop') is not False or
                            any(type(speed.get(k)) not in (int,float) or not math.isfinite(speed[k]) or abs(speed[k]) > .005 for k in ('x','t'))):
                        raise ControlError('任务生命周期切换须车辆停稳')
                    return
        raise ControlError('底盘停稳状态未确认')

    control = control_factory(guard_state=compact_guard_state, detector_states=detector_states,
        set_detector=set_detector, configure_guard=configure_guard, wait_valid=wait_selected_valid,
        abort_guard=abort_guard, stationary=stationary, set_cargo_y_limit=set_cargo_y_limit)

    def web_detector(name, enabled):
        key = next(k for k,v in CHANNELS.items() if v == name)
        control.web_change(channels=[key], shutdown=enabled is False)
        if type(enabled) is bool: control.detectors[name] = enabled

    async def poll_control():
        while control_clients or control.roi_cleanup_pending():
            started = time.monotonic()
            # Do not race a lifecycle mutation or turn transitional states into a manual change.
            if not safety_control_lock.locked():
                async with safety_control_lock:
                    await control.retry_roi_cleanup()
                    await control.sample(observe=True)
            payload = json.dumps({'type':'status', 'state':control.status()}, ensure_ascii=False, allow_nan=False)
            async def send(ws):
                try:
                    async with asyncio.timeout(.15): await ws.send_str(payload)
                except (TimeoutError, ConnectionError, RuntimeError): await ws.close()
            await asyncio.gather(*(send(ws) for ws in list(control_clients)))
            await asyncio.sleep(max(.01, .2-(time.monotonic()-started)))

    async def obstacle_socket(request):
        nonlocal control_poll
        require_same_origin(request)
        ws = web.WebSocketResponse(heartbeat=10, max_msg_size=8192)
        await ws.prepare(request)
        sockets.add(ws)
        control_clients.add(ws)
        if control_poll is None or control_poll.done(): control_poll = asyncio.create_task(poll_control())
        try:
            async for message in ws:
                if message.type != WSMsgType.TEXT: continue
                value = {}
                try:
                    value = json.loads(message.data)
                    if not isinstance(value, dict): raise ControlError('请求须为对象')
                    async with safety_control_lock:
                        state = await control.command(ws, value)
                    reply = dict(type='reply', id=value.get('id'), success=True, state=state)
                except Exception as exc:
                    reply = dict(type='reply', id=value.get('id') if isinstance(value,dict) else None,
                        success=False, code=getattr(exc,'code','communication'), error=str(exc), state=control.status())
                async with asyncio.timeout(2): await ws.send_json(reply)
        finally:
            control_clients.discard(ws)
            sockets.discard(ws)
            async with safety_control_lock:
                try: await control.disconnect(ws)
                except Exception as exc: control.error = '异常停车未确认：'+str(exc)
            if control.roi_cleanup_pending() and (control_poll is None or control_poll.done()):
                control_poll = asyncio.create_task(poll_control())
        return ws

    async def detector_selection(request):
        require_same_origin(request)
        try:
            value = await request.json()
            if not isinstance(value, dict): raise ValueError('请求格式无效')
            if value.get('name') == '2d':
                return web.json_response({'error':'旧二维避障已退役'}, status=400)
            async with safety_control_lock:
                if value.get('name') in CLOUD_BACKENDS:
                    if type(value.get('enabled')) is bool: web_detector(value['name'], value['enabled'])
                result = await change_detector(value.get('name'), value.get('enabled'))
            return web.json_response(result, headers={'Cache-Control': 'no-store'})
        except (ClientError, asyncio.TimeoutError, ValueError, TypeError, json.JSONDecodeError) as exc:
            return web.json_response({'error': '操作未完成：' + (str(exc) or type(exc).__name__) +
                                      '；请检查检测和监控实际状态'}, status=503,
                                     headers={'Cache-Control': 'no-store'})

    async def global_safety(request):
        require_same_origin(request)
        target = guard_url.rstrip('/') + '/' + ('control' if request.method == 'POST' else 'state')
        try:
            body = await request.read()
            if request.method == 'GET':
                detectors = await cached_detector_states()
                # Sample the stop state after any slower detector lookup.
                state = await guard_state()
                state['detectors'] = detectors
                state['obstacle_control'] = control.status()
                attach_motion_display(state)
                return web.json_response(state, headers={'Cache-Control': 'no-store'})
            async with safety_control_lock:
                value = json.loads(body)
                if not isinstance(value, dict): raise ValueError('请求格式无效')
                if value.get('action') == 'configure':
                    if isinstance(value.get('selected'), dict) and value['selected'].get('2d'):
                        return web.json_response({'error':'旧二维避障已退役，请取消二维选择'}, status=400)
                    chosen = value.get('selected')
                    if (type(value.get('armed')) is bool and isinstance(chosen,dict) and
                            set(chosen) == set(SENSORS) and all(type(x) is bool for x in chosen.values())):
                        control.web_change(channels=list(CHANNELS), monitor=True, shutdown=value['armed'] is False)
                    result = await configure_all(value.get('armed'), value.get('selected'))
                    return web.json_response(result, headers={'Cache-Control': 'no-store'})
                async with app[SESSION].post(target, data=body, headers={'Content-Type': 'application/json'},
                                             timeout=ClientTimeout(total=3)) as reply:
                    return web.Response(status=reply.status, body=await reply.read(), content_type='application/json',
                                        headers={'Cache-Control': 'no-store'})
        except (ClientError, asyncio.TimeoutError, ValueError, TypeError, json.JSONDecodeError) as exc:
            return web.json_response({'error': '操作未完成：' + (str(exc) or type(exc).__name__) +
                                      '；请核对全局监控和各雷达实际状态'}, status=503,
                                     headers={'Cache-Control': 'no-store'})

    async def relay_websocket(request, url, headers):
        upstream = await app[SESSION].ws_connect(url, headers=headers, autoping=True,
                                                  heartbeat=15, compress=0, max_msg_size=0)
        downstream = web.WebSocketResponse(heartbeat=15, compress=False, max_msg_size=4096)
        tasks = []
        try:
            await downstream.prepare(request)
            sockets.add(downstream)

            async def pump(source, target):
                async for message in source:
                    if message.type == WSMsgType.TEXT:
                        if source is downstream and request.match_info.get('backend') in CLOUD_BACKENDS.values() and request.match_info.get('tail') == 'ws':
                            try: command = json.loads(message.data)
                            except (TypeError, json.JSONDecodeError): command = None
                            if isinstance(command, dict) and command.get('command') == 'set_detection':
                                try:
                                    async with safety_control_lock:
                                        sensor = next(k for k, v in CLOUD_BACKENDS.items() if v == request.match_info['backend'])
                                        if type(command.get('enabled')) is bool: web_detector(sensor, command['enabled'])
                                        result = await change_detector(sensor, command.get('enabled'))
                                    ack = {'type':'ack', 'id':command.get('id'), 'success':True,
                                           'enabled':result['enabled'], 'message':'检测和全局选择已同步'}
                                except (ClientError, asyncio.TimeoutError, ValueError, TypeError, json.JSONDecodeError) as exc:
                                    ack = {'type':'ack', 'id':command.get('id'), 'success':False,
                                           'message':'同步未完成：'+(str(exc) or type(exc).__name__)}
                                await asyncio.wait_for(downstream.send_json(ack), timeout=5)
                                continue
                            if isinstance(command, dict) and command.get('command') == 'set_cargo_y_limit':
                                await downstream.send_json(dict(type='ack', id=command.get('id'),
                                    success=False, message='货箱 Y 上限由六箱任务控制'))
                                continue
                            if isinstance(command, dict) and command.get('command') == 'set_dynamic_roi':
                                async with safety_control_lock:
                                    control.web_change(dynamic=True, shutdown=command.get('enabled') is False)
                                    # Finish the actual mode change under the same coordinator lock.
                                    async with app[SESSION].ws_connect(upstreams[request.match_info['backend']]+'/ws') as mode_ws:
                                        await mode_ws.send_json(command)
                                        async with asyncio.timeout(8):
                                            async for item in mode_ws:
                                                if item.type != WSMsgType.TEXT: continue
                                                ack = json.loads(item.data)
                                                if ack.get('type') == 'ack' and ack.get('id') == command.get('id'):
                                                    await downstream.send_json(ack)
                                                    break
                                            else: raise ValueError('动态切换未确认')
                                continue
                        await asyncio.wait_for(target.send_str(message.data), timeout=5)
                    elif message.type == WSMsgType.BINARY:
                        await asyncio.wait_for(target.send_bytes(message.data), timeout=5)
                    elif message.type == WSMsgType.ERROR:
                        break

            tasks = [asyncio.create_task(pump(upstream, downstream)),
                     asyncio.create_task(pump(downstream, upstream))]
            await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
        finally:
            for task in tasks:
                task.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)
            await upstream.close()
            await downstream.close()
            sockets.discard(downstream)
        return downstream

    async def unavailable(request):
        # Initial iframe load retries itself; already loaded clients use their native reconnect.
        if request.match_info['tail'] == '' and request.method == 'GET':
            return web.Response(status=502, content_type='text/html', text='''<!doctype html>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<style>body{background:#101821;color:#d8e6f4;font:16px system-ui;padding:32px}</style>
<h2>正在等待此路服务</h2><p>其他视图可以继续使用，3 秒后自动重试。</p>
<script>setTimeout(()=>location.reload(),3000)</script>''')
        return web.json_response({'error': '此路后端尚未连接，请稍后重试'}, status=502)

    async def proxy(request):
        require_same_origin(request)
        if request.match_info['backend'] == 'scan2d':
            return web.json_response({'error': '旧二维避障已退役', 'enabled': False}, status=410,
                                     headers={'Cache-Control': 'no-store'})
        target = upstreams[request.match_info['backend']]
        # Reuse the raw suffix so queries and percent-escaped paths survive forwarding.
        suffix = request.raw_path[len('/'+request.match_info['backend']):]
        url = target + suffix
        headers = end_to_end(request.headers)
        headers['Host'] = request.host  # Preserve Host + Origin for both existing origin checks.
        for key in list(headers):
            if key.lower().startswith('sec-websocket-'):
                headers.pop(key)
        downstream = None
        try:
            if request.headers.get('Upgrade', '').lower() == 'websocket':
                return await relay_websocket(request, url, headers)
            timeout = ClientTimeout(total=None if request.match_info['tail']=='api/events' else 15,
                                    connect=3, sock_read=8)
            async with app[SESSION].request(request.method, url, headers=headers,
                                               data=await request.read(), allow_redirects=False,
                                               timeout=timeout) as upstream:
                response_headers = end_to_end(upstream.headers)
                location = response_headers.get('Location')
                if location and location.startswith('/') and not location.startswith('//'):
                    response_headers['Location'] = '/'+request.match_info['backend']+location
                downstream = web.StreamResponse(status=upstream.status, headers=response_headers)
                await downstream.prepare(request)
                async for chunk in upstream.content.iter_any():
                    await asyncio.wait_for(downstream.write(chunk), timeout=5)
                await downstream.write_eof()
                return downstream
        except (ValueError, TypeError, json.JSONDecodeError) as exc:
            return web.json_response({'error':'检测与监控同步失败：'+str(exc)}, status=503)
        except (ClientError, asyncio.TimeoutError, ConnectionError):
            if downstream is not None and downstream.prepared:
                if request.transport:
                    request.transport.close()
                return downstream
            return await unavailable(request)

    async def asset(request):
        name = request.match_info.get('name') or 'index.html'
        if name not in ('index.html', 'app.js', 'style.css', 'combined.html', 'combined.js', 'combined.css', 'combined-math.mjs'):
            raise web.HTTPNotFound()
        path = ASSETS / name
        if not path.is_file():
            return web.json_response({'error': '网页静态资源不存在', 'path': str(path)}, status=503,
                                     headers={'Cache-Control': 'no-store'})
        return web.FileResponse(path, headers={'Cache-Control': 'no-cache'})

    async def redirect(request):
        raise web.HTTPPermanentRedirect('/'+request.match_info['backend']+'/')

    app.router.add_get('/api/health', health)
    app.router.add_get('/api/obstacle-control/ws', obstacle_socket)
    app.router.add_get('/api/readiness', readiness)
    app.router.add_get('/api/soft-stop-status', soft_stop_status)
    app.router.add_get('/api/global-safety', global_safety)
    app.router.add_get('/api/mounts', mount_settings)
    app.router.add_post('/api/mounts', mount_settings)
    app.router.add_get('/api/relative-pose', relative_pose_settings)
    app.router.add_post('/api/relative-pose', relative_pose_settings)
    app.router.add_post('/api/global-safety', global_safety)
    app.router.add_post('/api/detector-selection', detector_selection)
    app.router.add_get('/', asset)
    app.router.add_get('/{name:app.js|style.css|combined.html|combined.js|combined.css|combined-math.mjs}', asset)
    app.router.add_route('*', '/{backend:lidar3d|scan2d|suspended143|suspended110}/{tail:.*}', proxy)
    app.router.add_get('/{backend:lidar3d|scan2d|suspended143|suspended110}', redirect)
    return app


def main():
    parser = argparse.ArgumentParser(description='三维点云与二维扫描统一工作台')
    parser.add_argument('--host', choices=['127.0.0.1', 'localhost', '::1'], default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8090)
    parser.add_argument('--lidar-url', default='http://127.0.0.1:8080')
    parser.add_argument('--scan-url', default='http://127.0.0.1:8765')
    parser.add_argument('--cloud-topic', default='/livox/lidar')
    parser.add_argument('--scan-frame', default='scan4_link')
    args = parser.parse_args()
    missing = [name for name in _REQUIRED_ASSETS if not (ASSETS / name).is_file()]
    if missing:
        raise RuntimeError(f'工作台静态资源不完整：目录={ASSETS}，缺少={", ".join(missing)}')
    web.run_app(make_app(args.lidar_url, args.scan_url, args.cloud_topic, args.scan_frame),
                host=args.host, port=args.port, access_log=None, shutdown_timeout=5)


if __name__ == '__main__':
    main()
