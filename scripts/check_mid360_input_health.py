#!/usr/bin/env python3
"""Read-only MID360 input audit. Source the ROS/workspace setup before running."""
import argparse
import json
import math
import os
from pathlib import Path
import statistics
import struct
import time


def receive_sockets():
    """Keep the kernel socket inode so a restart cannot hide a drop-counter reset."""
    entries = {}
    for line in Path('/proc/net/udp').read_text().splitlines()[1:]:
        fields = line.split()
        entries[fields[9]] = dict(inode=fields[9], port=int(fields[1].split(':')[1], 16),
                                  drops=int(fields[-1]))
    result = []
    for process in Path('/proc').iterdir():
        if not process.name.isdigit():
            continue
        try:
            args = (process / 'cmdline').read_bytes().split(b'\0')
            if not args or Path(os.fsdecode(args[0])).name not in (
                    'livox_ros_driver2_node', 'mid360_obstacle_node'):
                continue
            name = next((os.fsdecode(a).split(':=', 1)[1] for a in args
                         if a.startswith(b'__node:=')), Path(os.fsdecode(args[0])).name)
            for descriptor in (process / 'fd').iterdir():
                target = os.readlink(descriptor)
                if target.startswith('socket:[') and target[8:-1] in entries:
                    result.append(dict(entries[target[8:-1]], pid=int(process.name), node=name))
        except (OSError, ValueError):
            continue
    return result


def percentile(values, fraction):
    if not values:
        return None
    values = sorted(values)
    return values[min(len(values)-1, math.ceil(len(values)*fraction)-1)]


def main():
    parser = argparse.ArgumentParser(description='只读采样两路点云、检测状态及内核UDP丢包，不启停检测或车辆')
    parser.add_argument('--duration', type=float, default=60.)
    parser.add_argument('--output', type=Path, help='保存JSON报告')
    args = parser.parse_args()
    if not math.isfinite(args.duration) or not 1 <= args.duration <= 3600:
        parser.error('duration must be between 1 and 3600 seconds')
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from livox_ros_driver2.msg import CustomMsg
    from mid360_obstacle_avoidance.msg import ObstacleStatus
    context = Context()
    rclpy.init(context=context)
    node = rclpy.create_node('mid360_read_only_input_audit', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    samples = {name: [] for name in ('143', '110')}
    statuses = {name: [] for name in samples}
    previous = {}
    errors = []

    def cloud(raw, name):
        received = time.monotonic()
        try:
            # Header is the first field in CustomMsg. Read only its CDR stamp,
            # avoiding Python allocation/deserialization of ~20,000 points.
            if len(raw) < 12 or raw[:2] not in (b'\x00\x00', b'\x00\x01'):
                raise ValueError('unsupported CustomMsg CDR encoding')
            sec, nanosec = struct.unpack_from('<iI' if raw[1] == 1 else '>iI', raw, 4)
            if nanosec >= 1000000000:
                raise ValueError('invalid cloud nanosecond stamp')
            stamp = sec + nanosec / 1e9
            samples[name].append(dict(gap=received-previous.get(name, received),
                                      age=time.time()-stamp, size=len(raw)))
            previous[name] = received
        except (ValueError, struct.error) as exc:
            errors.append(str(exc))

    def status(message, name):
        statuses[name].append(dict(received=time.monotonic(), valid=message.data_valid,
                                   stop=message.stop_required))

    live = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    for name, topic in (('143', '/livox/lidar'), ('110', '/livox/lidar_192_168_1_110')):
        node.create_subscription(CustomMsg, topic, lambda raw, n=name: cloud(raw, n), live, raw=True)
        node.create_subscription(ObstacleStatus, '/suspended_'+name+'/status',
                                 lambda message, n=name: status(message, n), latched)
    before = receive_sockets()
    started = time.monotonic()
    try:
        while time.monotonic()-started < args.duration:
            executor.spin_once(timeout_sec=.05)
        after = receive_sockets()
    finally:
        executor.shutdown(timeout_sec=2.)
        node.destroy_node()
        context.shutdown()
    old = {item['inode']: item for item in before}
    drops = [dict(item, delta=item['drops']-old[item['inode']]['drops'])
             for item in after if item['inode'] in old]
    report = dict(duration_s=time.monotonic()-started, sampled_at_unix=time.time(),
                  rmem_max=int(Path('/proc/sys/net/core/rmem_max').read_text()),
                  rmem_default=int(Path('/proc/sys/net/core/rmem_default').read_text()),
                  sockets_before=before, sockets_after=after, socket_drop_deltas=drops,
                  parser_errors=errors, streams={})
    for name, rows in samples.items():
        states = statuses[name]
        report['streams'][name] = dict(
            clouds=len(rows), max_receive_gap_s=max((r['gap'] for r in rows), default=None),
            median_stamp_age_s=statistics.median(r['age'] for r in rows) if rows else None,
            p95_stamp_age_s=percentile([r['age'] for r in rows], .95),
            max_stamp_age_s=max((r['age'] for r in rows), default=None),
            median_cloud_bytes=statistics.median(r['size'] for r in rows) if rows else None,
            status_samples=len(states), invalid_status_samples=sum(not s['valid'] for s in states),
            max_status_gap_s=max((b['received']-a['received'] for a, b in zip(states, states[1:])), default=None))
    text = json.dumps(report, ensure_ascii=False, indent=2)
    if args.output:
        args.output.write_text(text+'\n')
    print(text)


if __name__ == '__main__':
    main()
