"""Read and report guard stops without participating in motion or release."""
from datetime import datetime, timedelta, timezone
import json
import math
import threading
import time
from urllib.error import URLError
from urllib.request import urlopen


def _finite(values):
    return all(type(value) in (int, float) and math.isfinite(value) for value in values)


def format_stop(event, phase, route):
    timestamp = datetime.fromtimestamp(event['triggered_at'], timezone(timedelta(hours=8)))
    timestamp = timestamp.strftime('%H:%M:%S.%f')[:-3]
    pose = event.get('chassis_pose') or {}
    coordinates = [pose.get(key) for key in ('x', 'y', 'yaw')]
    if not pose:
        position = '地图位置缺失'
    elif not pose.get('fresh'):
        position = f"地图位置过期（距触发 {pose['age_s']:.2f} s）"
    elif not pose.get('map') or not _finite(coordinates):
        position = '地图位置不完整'
    else:
        x, y, yaw = coordinates
        position = (f"地图 {pose['map']} X={x:.3f} m Y={y:.3f} m "
                    f"航向={math.degrees(yaw):.2f}°（反馈距触发 {pose['age_s'] * 1000:.0f} ms）")
    acknowledgement = '停车指令已确认' if event.get('acknowledged') else '停车指令未确认'
    lines = [f"[软急停 {timestamp} 北京时间] {phase}｜路线 {route or '无活动路线'}｜{position}｜"
             f"{event['reason']}｜{acknowledgement}"]
    sources = {**event.get('missing_sources', {}), **event.get('sources', {})}
    for channel, source in sources.items():
        stamp = source.get('frame_stamp')
        diagnostic = source.get('diagnostics') or {}
        matched = bool(stamp) and list(stamp) == [diagnostic.get('stamp_sec'), diagnostic.get('stamp_nanosec')]
        rois = [roi for roi in diagnostic.get('rois', []) if roi.get('accepted_points')]
        if not source.get('valid') or not source.get('obstacle'):
            lines.append(f"  {channel}｜{source.get('detail') or '状态异常'}")
        elif not matched or not rois:
            lines.append(f"  {channel}｜{source.get('detail') or '有障碍'}｜缺少触发帧点簇明细")
        else:
            sensor = diagnostic.get('sensor') or channel
            threshold = diagnostic.get('min_obstacle_points')
            threshold_text = f'{threshold} 点/簇' if threshold else '未收到门槛'
            for roi in rois:
                bounds = roi.get('bounds', [])
                clusters = [c for c in roi.get('clusters', []) if
                            len(c.get('min', [])) == len(c.get('max', [])) == 3
                            and _finite([*c['min'], *c['max']])]
                prefix = f"  {sensor} / {roi['index']}号框｜{roi['accepted_points']} 点，门槛 {threshold_text}"
                if len(bounds) != 6 or not _finite(bounds) or not clusters:
                    lines.append(prefix + '｜缺少完整坐标或边界')
                    continue
                low = [min(c['min'][i] for c in clusters) for i in range(3)]
                high = [max(c['max'][i] for c in clusters) for i in range(3)]
                points = '、'.join(f'{axis} {low[i]:.3f}～{high[i]:.3f}' for i, axis in enumerate('XYZ'))
                box = '、'.join(f'{axis} {bounds[2*i]:.3f}～{bounds[2*i+1]:.3f}'
                               for i, axis in enumerate('XYZ'))
                gaps = [(abs(low[i] - bounds[2*i]), f'{axis}下沿', bounds[2*i])
                        for i, axis in enumerate('XYZ')]
                gaps += [(abs(high[i] - bounds[2*i+1]), f'{axis}上沿', bounds[2*i+1])
                         for i, axis in enumerate('XYZ')]
                near = ''
                for distance, edge, boundary in sorted(gaps):
                    if distance <= .03:
                        if edge == 'X下沿' and bounds[0] < 0:
                            edge = '负X远端'
                        near += f'｜距{edge} {boundary:.3f} m 最近 {distance * 100:.1f} cm'
                truncated = '（点簇范围为已记录部分）' if roi.get('clusters_truncated') else ''
                lines.append(f'{prefix}｜雷达坐标 {points} m{truncated}｜落在框 {box} m 内{near}')
    return '\n'.join(lines)


class StopReporter:
    def __init__(self, recorder):
        self.recorder = recorder
        self.cursor = time.monotonic()
        self.done = threading.Event()
        self.thread = None
        self.records = []

    def start(self):
        self.thread = threading.Thread(target=self._run, name='soft-stop-report', daemon=True)
        self.thread.start()

    def _poll(self):
        with urlopen(f'http://127.0.0.1:8777/stop-events?after={self.cursor}', timeout=.35) as response:
            events = json.load(response)
        for event in events:
            self.cursor = event['event_at']
            token = self.recorder.active_route or {}
            phase = token.get('phase') or self.recorder.stop_phase
            if not token and phase == '六箱执行':
                relevant = next((entry for entry in reversed(self.recorder.data['events'])
                                 if entry['event_type'] in ('pickup_request_intent', 'pickup_acknowledged')), None)
                if relevant and relevant['event_type'] == 'pickup_request_intent':
                    phase = f"第{relevant['box_index']}箱取货等待"
            elif token.get('box_index'):
                phase = f"第{token['box_index']}箱 {phase}" 
            route = token.get('route') or ''
            summary = format_stop(event, phase, route)
            self.records.append((phase, route, summary, event))
            print(summary, flush=True)

    def _run(self):
        while not self.done.wait(.15):
            try:
                self._poll()
            except (OSError, URLError, ValueError):
                continue

    def close(self):
        if self.thread is None:
            return
        self.done.set()
        self.thread.join()
        # Include a last event near shutdown, after the frame-diagnostic grace period.
        time.sleep(.2)
        try:
            self._poll()
        except (OSError, URLError, ValueError):
            pass
        for phase, route, summary, event in self.records:
            self.recorder.record_event('soft_stop_diagnostic', phase=phase, route_nodes=route,
                                       message=summary, stop_event=event)
