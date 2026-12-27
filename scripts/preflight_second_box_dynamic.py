#!/usr/bin/python3
"""Prepare/read-only checks for the second-box test entry point."""
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import urllib.error
import urllib.request


SERVICES = (
    'mid360-live-driver.service',
    'mid360-live-detector.service',
    'mid360-live-input.service',
    'mid360-live-web3d.service',
    'global-obstacle-guard.service',
    'mid360-live-workbench.service',
)


def request(url, timeout=2):
    with urllib.request.urlopen(url, timeout=timeout) as response:
        return json.loads(response.read())


def ensure_services(services=SERVICES):
    started = []
    for service in services:
        active = subprocess.run(['systemctl', 'is-active', '--quiet', service],
                                check=False, timeout=2).returncode == 0
        if active:
            continue
        result = subprocess.run(['systemctl', 'start', service], text=True,
                                capture_output=True, timeout=12)
        if result.returncode:
            detail = (result.stderr or result.stdout).strip()
            raise RuntimeError(f'{service} 未运行且启动失败：{detail or "systemctl start 失败"}')
        started.append(service)
    return started


def driver_processes():
    found = []
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit():
            continue
        try:
            argv = (proc / 'cmdline').read_bytes().split(b'\0')
        except OSError:
            continue
        if any(Path(arg.decode(errors='replace')).name == 'livox_ros_driver2_node'
               for arg in argv if arg):
            found.append(int(proc.name))
    return sorted(found)


def wait_for_publishers(node, executor, topics, timeout=3., settle=.25, clock=time.monotonic):
    """Allow DDS discovery before checking a fresh node's publisher counts."""
    deadline = clock() + timeout
    ready_since = None
    while True:
        counts = {name: node.count_publishers(topic) for name, topic in topics.items()}
        now = clock()
        if all(count == 1 for count in counts.values()):
            if ready_since is None:
                ready_since = now
            if now - ready_since >= settle:
                return counts
        else:
            ready_since = None
        if now >= deadline:
            return counts
        executor.spin_once(timeout_sec=min(.05, deadline - now))


def read_clouds(topics, duration=8):
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from livox_ros_driver2.msg import CustomMsg

    context = Context()
    rclpy.init(context=context)
    node = rclpy.create_node('second_box_dynamic_preflight', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    clouds = {name: [] for name in topics}

    def on_cloud(raw, name):
        now = time.time()
        try:
            if len(raw) < 12 or raw[:2] not in (b'\x00\x00', b'\x00\x01'):
                return
            sec, nsec = __import__('struct').unpack_from('<iI' if raw[1] == 1 else '>iI', raw, 4)
            if nsec >= 1_000_000_000:
                return
            clouds[name].append((time.monotonic(), now - (sec + nsec / 1e9)))
        except (ValueError, __import__('struct').error):
            return

    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    for name, topic in topics.items():
        node.create_subscription(CustomMsg, topic, lambda msg, n=name: on_cloud(msg, n), qos, raw=True)
    try:
        publishers_before = wait_for_publishers(node, executor, topics)
        # Discovery traffic is not part of the eight-second cloud sample.
        for rows in clouds.values():
            rows.clear()
        publishers_min = dict(publishers_before)
        publishers_max = dict(publishers_before)
        end = time.monotonic() + duration
        next_graph_check = time.monotonic()
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=.05)
            if time.monotonic() >= next_graph_check:
                for name, topic in topics.items():
                    count = node.count_publishers(topic)
                    publishers_min[name] = min(publishers_min[name], count)
                    publishers_max[name] = max(publishers_max[name], count)
                next_graph_check = time.monotonic() + .25
        publishers_after = {name: node.count_publishers(topic) for name, topic in topics.items()}
    finally:
        executor.shutdown(timeout_sec=2)
        node.destroy_node()
        context.shutdown()
    result = {}
    for name, rows in clouds.items():
        gaps = [b[0] - a[0] for a, b in zip(rows, rows[1:])]
        ages = [row[1] for row in rows]
        result[name] = {
            'frames': len(rows),
            'max_gap_s': max(gaps, default=None),
            'max_stamp_age_s': max(ages, default=None),
            'publishers_before': publishers_before[name],
            'publishers_after': publishers_after[name],
            'publishers_min': min(publishers_min[name], publishers_after[name]),
            'publishers_max': max(publishers_max[name], publishers_after[name]),
        }
    return result


def main():
    try:
        started = ensure_services()
        if started:
            print('已启动未运行的服务：' + ', '.join(started), flush=True)

        readiness = request('http://127.0.0.1:8090/api/readiness')
        if readiness.get('ready') is not True:
            raise RuntimeError('8090工作台未就绪：' + json.dumps(readiness, ensure_ascii=False))

        pids = driver_processes()
        if len(pids) != 1:
            raise RuntimeError(f'Livox驱动应只有一个实例，当前PID={pids}；预检不会自动结束驱动')

        guard = request('http://127.0.0.1:8777/state')
        selected = guard.get('selected') or {}
        if not selected.get('3d'):
            raise RuntimeError('请在8090选择货箱三维检测；本测试必须使用该通道')
        topics = {'3d': '/livox/lidar'}
        optional_services = []
        if selected.get('2d'):
            raise RuntimeError('旧二维避障已退役，请先关闭监控并取消二维选择')
        if selected.get('suspended143') or selected.get('suspended110'):
            optional_services.append('suspended-dual-detection.service')
        started += ensure_services(optional_services)
        if optional_services:
            print('已启动网页当前选择所需的检测服务：' + ', '.join(optional_services), flush=True)
        if selected.get('suspended110'):
            topics['suspended110'] = '/livox/lidar_192_168_1_110'
        if selected.get('suspended143'):
            topics['suspended143'] = '/livox/lidar'
        cloud_state = read_clouds(topics)
        issues = []
        for sensor, result in cloud_state.items():
            if (result['publishers_before'] != 1 or result['publishers_after'] != 1 or
                    result.get('publishers_min', 1) != 1 or result.get('publishers_max', 1) != 1):
                issues.append(f'{sensor}话题发布者数量不是1（发现等待后/结束）：'
                              f'{result["publishers_before"]}/{result["publishers_after"]}；'
                              f'采样最少/最多：{result.get("publishers_min", result["publishers_before"])}/'
                              f'{result.get("publishers_max", result["publishers_after"])}')
            if result['frames'] < 5:
                issues.append(f'{sensor}仅收到{result["frames"]}帧/8秒')
            if result['max_gap_s'] is None or result['max_gap_s'] > .8:
                issues.append(f'{sensor}点云间隔异常：{result["max_gap_s"]}秒')
            if result['max_stamp_age_s'] is None or not -0.05 <= result['max_stamp_age_s'] <= .8:
                issues.append(f'{sensor}点云时间戳过期或与主机时钟不一致：{result["max_stamp_age_s"]}秒')

        if (guard.get('manual_hold') or guard.get('test_active') or
                guard.get('test_session_id') or guard.get('soft_stop') is not False or
                guard.get('emergency') is not False):
            issues.append('监控/人工锁定/测试占用/底盘急停状态未清除；预检不会清锁或解除急停')
        if guard.get('armed') and guard.get('state') != 'clear':
            issues.append('8090全局监控已开启但尚未处于正常状态')
        if issues:
            raise RuntimeError('测试未开始：' + '；'.join(issues))

        current_guard = request('http://127.0.0.1:8777/state')
        for name, enabled in selected.items():
            if enabled and not (current_guard.get('sensors') or {}).get(name, {}).get('valid'):
                issues.append(f'网页已选的{name}检测状态无效')
        if issues:
            raise RuntimeError('测试未开始：' + '；'.join(issues))

        print('预检通过：8090网页、货箱三维检测及当前所选点云正常。', flush=True)
        print('网页：http://localhost:8090（VS Code转发8090端口）', flush=True)
    except (OSError, ValueError, TimeoutError, subprocess.SubprocessError, RuntimeError) as exc:
        print('第二箱预检失败：' + str(exc), file=sys.stderr, flush=True)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
