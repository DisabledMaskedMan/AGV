"""Board-only integration and bounded FRP benchmark; temporary YAMLs and test topics only."""
import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import threading
import time
from urllib.request import Request, urlopen
import zlib

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tools.board_verify import Replay, request, stop, wait_ready, process_stats, percentile
from scan_web.detection import DetectionConfig
from scan_web.protocol import parse_scan


def events(port, seconds, callback=None, encoding='gzip'):
    started = time.monotonic()
    with urlopen(Request(f'http://127.0.0.1:{port}/api/events',
                         headers={'Accept-Encoding': encoding}), timeout=6) as response:
        compressed = response.headers.get('Content-Encoding') == 'gzip'
        assert compressed == (encoding == 'gzip')
        decoder = zlib.decompressobj(31) if compressed else None
        pending, samples, wire = b'', [], 0
        points, version = None, None
        while time.monotonic() - started < seconds:
            chunk = response.read1(65536)
            if not chunk:
                raise AssertionError('SSE ended early')
            wire += len(chunk)
            pending += decoder.decompress(chunk) if decoder else chunk
            while b'\n\n' in pending:
                event, pending = pending.split(b'\n\n', 1)
                state = json.loads(next(line[6:] for line in event.splitlines() if line.startswith(b'data: ')))
                has_points = 'points' in state
                if has_points:
                    points, version = state['points'], state['display']['version']
                else:
                    assert version == state['display']['version'] and points is not None
                assert len(points) == state['display']['point_count']
                samples.append({'at': time.monotonic() - started, 'point_payload': has_points,
                                'valid_count': state['valid_count'], 'display_count': len(points),
                                'roi_count': state['roi_count'], 'status': state['status'],
                                'processing_ms': state['processing_ms'], 'result_age_s': state['processed_age_s']})
                if callback:
                    callback(state, points, time.monotonic() - started)
        gaps = [b['at'] - a['at'] for a, b in zip(samples, samples[1:])]
        return {'seconds': time.monotonic() - started, 'events': len(samples), 'compressed_bytes': wire,
                'hz': (len(samples)-1)/(samples[-1]['at']-samples[0]['at']) if len(samples)>1 else 0,
                'gap_p50_s': percentile(gaps, .5), 'gap_p95_s': percentile(gaps, .95),
                'samples': samples}


def free_port():
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        return sock.getsockname()[1]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--binary', required=True)
    parser.add_argument('--standalone', required=True)
    parser.add_argument('--serve-seconds', type=int, default=240)
    args = parser.parse_args()
    out = ROOT / 'test-results/frp-stream'
    out.mkdir(parents=True, exist_ok=True)
    ready = out / 'ready.json'
    ready.unlink(missing_ok=True)
    (out / 'stop').unlink(missing_ok=True)
    children, logs, replays = [], [], []
    report = {}
    with tempfile.TemporaryDirectory(prefix='scan-frp-verify-') as folder:
        config = Path(folder) / 'scan.yaml'
        config.write_bytes((ROOT / 'config/scan_web.yaml').read_bytes())

        def launch(binary, source, frame='scan4_link', ros=True, topic='/mid360_test/frp_stream'):
            port = free_port()
            command = binary + ['--port', str(port), '--config', str(config), '--ws-url', source, '--frame', frame]
            if ros:
                command += ['--ros-args', '-r', f'__node:=mid360_frp_test_{port}', '-p', f'obstacle_topic:={topic}']
            log = (out / f'backend-{port}.log').open('w')
            child = subprocess.Popen(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
            logs.append(log); children.append(child)
            wait_ready(port, child)
            return child, port

        try:
            # Synthetic moving scan covers candidates, full-resolution ROI and coordinate deltas.
            scan = dict(rame_id='/scan4_link', name='synthetic', scan=[0]*6000, angle_start=-math.pi,
                        increment=2*math.pi/6000, range_min=.03, range_max=50, timeoutSec=0)
            for angle, radius, count in ((0, 2000, 40), (.65, 3000, 70), (-.65, 2000, 45)):
                center = round((angle+math.pi)/scan['increment'])
                for i in range(-count, count+1):
                    scan['scan'][center+i] = radius + (100 if i%2 else 0)
            raw = json.dumps(dict(channel='ros', op='publish', topic='/scan', msg=[scan]))
            synthetic = Replay([{'raw': raw, 'delay': .02}]); replays.append(synthetic)
            source = f'ws://127.0.0.1:{synthetic.port}'
            synthetic_results = {}
            for name, command, ros in [('cpp', [args.standalone], False), ('python', [sys.executable, '-m', 'scan_web'], False)]:
                child, port = launch(command, source, ros=ros)
                initial = request(port)
                first_events = events(port, 1)
                assert first_events['samples'][0]['point_payload']
                assert any(not s['point_payload'] for s in first_events['samples'][1:])
                request(port, '/api/config', {'min_x': -4, 'max_x': 4, 'min_y': -4, 'max_y': 4})
                time.sleep(.2)
                expanded = request(port)
                assert expanded['roi_count'] == expanded['valid_count'] and len(expanded['objects']) == 3
                full_events = events(port, 1, encoding='gzip;q=0')
                assert full_events['samples'][0]['display_count'] == expanded['valid_count']
                assert initial['valid_count'] == expanded['valid_count']
                # Saving touches only the temporary YAML.
                saved = request(port, '/api/config/save', {'min_x': -3.9})
                assert saved['min_x'] == -3.9
                synthetic_results[name] = {'initial': initial['objects'], 'expanded': expanded['objects'],
                                           'sse': first_events, 'reconnect_full': True, 'save': True}
                stop(child); children.remove(child)
            cpp_boxes, py_boxes = synthetic_results['cpp']['expanded'], synthetic_results['python']['expanded']
            assert len(cpp_boxes) == len(py_boxes)
            for cpp_box, py_box in zip(cpp_boxes, py_boxes):
                assert cpp_box.keys() == py_box.keys()
                for key in cpp_box:
                    assert math.isclose(cpp_box[key], py_box[key], rel_tol=1e-10, abs_tol=1e-10), (key,cpp_box[key],py_box[key])
            report['synthetic'] = synthetic_results

            config.write_bytes((ROOT / 'config/scan_web.yaml').read_bytes())
            # Real-source acceptance with ROS subscription, using a dedicated topic and temporary config.
            child, port = launch([args.binary], 'ws://192.168.31.7:6060')
            import rclpy
            from mid360_suspended_object_detection.msg import LargestObstacle
            from rosidl_runtime_py.convert import message_to_ordereddict
            rclpy.init()
            node = rclpy.create_node('mid360_frp_verifier')
            received, ros_times, cache_messages = {}, [], []
            def key(msg):
                return (msg['header']['stamp']['sec'], msg['header']['stamp']['nanosec'])
            def receive(msg):
                value = message_to_ordereddict(msg)
                received[key(value)] = value
                ros_times.append(time.monotonic())
            subscription = node.create_subscription(LargestObstacle, '/mid360_test/frp_stream', receive, 100)
            executor = rclpy.executors.SingleThreadedExecutor()
            executor.add_node(node)
            ros_worker = threading.Thread(target=executor.spin, daemon=True); ros_worker.start()
            expanded = False
            cpu_before = process_stats(child.pid)[0]
            def check_live(state, points, elapsed):
                nonlocal expanded
                if not expanded and elapsed > 20:
                    request(port, '/api/config', {'min_x': -30, 'max_x': 30, 'min_y': -30, 'max_y': 30})
                    expanded = True
                if state['status'] in ('clear', 'detected'):
                    c = state['config']
                    inside = sum(c['min_x'] <= x <= c['max_x'] and c['min_y'] <= y <= c['max_y'] for x,y in points)
                    assert inside == state['roi_count'], 'ROI points were downsampled'
                message = state['ros_publication']['message']
                if message:
                    cache_messages.append(message)
            try:
                live = events(port, 60, check_live)
                time.sleep(.3)
                matched = 0
                for msg in cache_messages:
                    if key(msg) in received:
                        assert received[key(msg)] == msg, 'Web/ROS message mismatch'
                        matched += 1
                assert matched > 100 and max(s['roi_count'] for s in live['samples']) > 0
                cpu, rss = process_stats(child.pid)
                live.update(ros_hz=(len(ros_times)-1)/(ros_times[-1]-ros_times[0]), ros_messages=len(ros_times),
                            matched_messages=matched, cpu_percent=(cpu-cpu_before)/live['seconds']*100, rss_mib=rss)
                report['live'] = live
                (out/'board-verification.json').write_text(json.dumps(report,indent=2))
            finally:
                executor.shutdown(); ros_worker.join(3); node.destroy_node(); rclpy.shutdown()
                stop(child); children.remove(child)

            config.write_bytes((ROOT / 'config/scan_web.yaml').read_bytes())
            # Record once, replay unchanged for both versions; no normalization of timeout metadata.
            import websocket
            records, previous_at = [], time.monotonic()
            ws = websocket.create_connection('ws://192.168.31.7:6060', timeout=5)
            try:
                ws.send(json.dumps({'channel':'ros','op':'subscribe_scan','topic':'/scan'}))
                started = time.monotonic()
                while time.monotonic()-started < 6:
                    raw = ws.recv(); now = time.monotonic()
                    if parse_scan(json.loads(raw), 'scan4_link'):
                        records.append({'raw':raw,'delay':max(.001,now-previous_at)}); previous_at=now
            finally:
                ws.close()
            assert records
            (out/'replay.json').write_text(json.dumps(records))
            replay = Replay(records); replays.append(replay)
            old, old_port = launch([str(out/'baseline_scan_web_server')], f'ws://127.0.0.1:{replay.port}', topic='/mid360_test/frp_old')
            new, new_port = launch([args.binary], f'ws://127.0.0.1:{replay.port}', topic='/mid360_test/frp_new')
            # Distinct topics prevent cross-publication during the benchmark.
            report['benchmark_servers'] = {'old_port':old_port,'new_port':new_port,'old_pid':old.pid,'new_pid':new.pid}
            (out/'board-verification.json').write_text(json.dumps(report,indent=2))
            ready.write_text(json.dumps(report['benchmark_servers']))
            print(json.dumps({'ready':report['benchmark_servers']}),flush=True)
            initial_stats = {str(p.pid):process_stats(p.pid)[0] for p in (old,new)}
            started = time.monotonic()
            while time.monotonic()-started < args.serve_seconds and not (out/'stop').exists():
                time.sleep(.2)
            duration = time.monotonic()-started
            report['benchmark_resource_window'] = {'seconds':duration,'processes':{
                str(p.pid):dict(cpu_percent=(process_stats(p.pid)[0]-initial_stats[str(p.pid)])/duration*100,
                                rss_mib=process_stats(p.pid)[1]) for p in (old,new)}}
            (out/'board-verification.json').write_text(json.dumps(report,indent=2))
        finally:
            for child in children:
                if child.poll() is None:
                    stop(child)
            for replay in replays:
                replay.close()
            for log in logs:
                log.close()
            ready.unlink(missing_ok=True)
            print('Temporary backends stopped; saved deployment YAML untouched.',flush=True)


if __name__ == '__main__':
    main()
