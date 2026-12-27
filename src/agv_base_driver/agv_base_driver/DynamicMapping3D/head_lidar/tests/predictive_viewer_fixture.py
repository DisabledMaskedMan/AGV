"""Generate clearly labelled synthetic preview/entry/wait records, no sockets."""
import copy
import math
from pathlib import Path
from ..config import load
from ..mapping import HeadMotionController
from ..capture import CaptureService
from ..recording import RunRecorder


def generate(directory):
    directory = Path(directory)
    if directory.exists():
        raise FileExistsError(directory)
    cfg = load()
    cfg.update(simulation=True, log_dir=str(directory.resolve()))
    now = [100.]
    c = HeadMotionController(None, {}, side_config=cfg['side_wall'], clock=lambda: now[0])
    c._terminal.emit = lambda text: None
    recorder = RunRecorder(directory, cfg, c.config, clock=lambda: now[0])
    c.diagnostics_recorder = recorder
    capture = CaptureService(c, recorder)
    x, y, yaw = 0., .1, .03
    c.side.hold_yaw = yaw
    indices = {}
    try:
        recorder.put('event', event='phase', phase='ENTERING')
        for i in range(150):
            now[0] = 100+i*.1
            # Omit sides briefly before entry and once inside. This represents
            # missing measurements, not a fabricated valid wall observation.
            hide = 22 <= i < 30 or 132 <= i < 138
            count = 720
            ranges = []
            for k in range(count):
                a = -math.pi+k*2*math.pi/count+yaw
                dx, dy = math.cos(a), math.sin(a)
                hits = []
                if dx > .001:
                    r = (6-x)/dx
                    if r > 0 and abs(y+r*dy) <= 1.05:
                        hits.append(r)
                if not hide and abs(dy) > .001:
                    for side in (-1.05, 1.05):
                        r = (side-y)/dy
                        if r > 0 and 2. <= x+r*dx <= 6.:
                            hits.append(r)
                ranges.append(1000*min(hits) if hits else math.inf)
            packet = {'scan': ranges, 'angle_start': -math.pi, 'increment': 2*math.pi/count,
                      'range_min': .05, 'range_max': 15., 'laser_offset': {'x': 0., 'y': 0., 'yaw': 0.},
                      'frame_id': str(i), 'scan_received_at': now[0], 'message_received_at': now[0],
                      'scan_freshness_basis': 'synthetic_sequence', 'source_header': {'seq': i},
                      'source_topic': '/scan', 'source_frame': 'scan_link'}
            capture._raw(packet)
            snap = capture.consume(packet)
            p = {'x': x, 'y': y, 'yaw': yaw, 'received_at': now[0]}
            d = c.side.step(snap['walls'], now=now[0], pose=p, yaw=yaw, progress=x,
                            direction=1, phase='entry', laser_offset=packet['laser_offset'])
            c._diagnostic_context.update(frame_id=str(i), target_wall_m=2.1,
                                         scan_age_s=0., fit_ms=snap['fit_ms'], front_mode='measured')
            c._sample(now[0], False, segment_name='mapping_s_to_a', wheel_pose=p,
                      remaining_m=6-x-2.1, front_wall_m=6-x, walls=snap['walls'].as_dict(),
                      side=d.as_dict(), speed_m_s=d.speed, steering_rad=d.steering,
                      wait_reason=d.reason if d.speed == 0 else None)
            recorder.put('command', speed_m_s=d.speed, steering_rad=d.steering,
                         frame_id=str(i), source='synthetic_control', stop_reason=d.reason if not d.speed else None)
            if d.state == 'PREVIEW_TRACKING' and 'preview' not in indices:
                indices['preview'] = i
            if d.tracking_source == 'odometry_prediction' and not snap['walls'].valid:
                indices.setdefault('prediction', i)
            if d.state == 'WALL_TRACKING':
                indices.setdefault('inside', i)
            if d.state == 'WAIT_WALL':
                indices.setdefault('wait', i)
            x += d.speed*math.cos(yaw)*.1
            y += d.speed*math.sin(yaw)*.1
            yaw += d.speed*math.tan(d.steering)/1.2*.1
        recorder.put('command', speed_m_s=0., steering_rad=0., frame_id=str(i),
                     source='synthetic_final_stop', stop_reason='fixture_complete')
    finally:
        recorder.close('completed')
    recorder.check()
    if set(indices) != {'preview', 'prediction', 'inside', 'wait'}:
        raise AssertionError(indices)
    return indices


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    print(generate(args.output))
