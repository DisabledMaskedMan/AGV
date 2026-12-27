"""Local test ownership and ordered cleanup; no navigation or release commands."""
import fcntl
import json
import math
import os
from pathlib import Path
import time


def reference_point18(point20):
    x, y, yaw = map(float, point20)
    if not all(map(math.isfinite, (x, y, yaw))):
        raise ValueError('点20必须是有限数值，单位为米和弧度')
    return (x + math.cos(yaw), y + math.sin(yaw), yaw)


class SessionStore:
    def __init__(self):
        self.directory = Path(os.environ.get('XDG_STATE_HOME', str(Path.home()/'.local/state'))) / 'second_box_dynamic'
        self.directory.mkdir(parents=True, exist_ok=True, mode=0o700)
        self.path = self.directory / 'session.json'
        self.lock = None

    def acquire(self):
        self.lock = (self.directory / 'test.lock').open('a')
        try:
            fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            self.lock.close()
            raise RuntimeError('已有测试或清理程序运行，拒绝重复启动') from exc

    def read(self):
        if not self.path.exists():
            return None
        return json.loads(self.path.read_text())

    def write(self, record):
        temporary = self.directory / 'session.tmp'
        fd = os.open(temporary, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
        with os.fdopen(fd, 'w') as stream:
            json.dump(record, stream)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, self.path)

    def clear(self):
        self.path.unlink(missing_ok=True)

    def close(self):
        if self.lock:
            self.lock.close()
            self.lock = None


def verify_guard_owner(state, record):
    if state.get('instance_id') != record['guard_instance']:
        raise RuntimeError('全局监控已经重启，拒绝使用旧会话清理')
    if state.get('test_session_id') not in (None, record['session_id']):
        raise RuntimeError('全局监控属于其他任务，拒绝清理')


def finish_failed_guard(guard, record, timeout=5, save_record=None):
    deadline = time.monotonic() + timeout
    last_error = None
    aborted = False
    attempted_finish = None
    while time.monotonic() < deadline:
        state = guard.state()
        verify_guard_owner(state, record)
        if state.get('test_session_id') is None:
            receipt = state.get('cleanup_receipt') or {}
            revision = state.get('lifecycle_revision', state['revision'])
            confirmed = (receipt.get('session_id') == record['session_id'] and
                         receipt.get('revision') == revision)
            if confirmed:
                # The public receipt alone is not proof that this client owns it.
                guard.control('finish_failed_test', token=record['token'],
                              session_id=record['session_id'], instance_id=record['guard_instance'],
                              expected_revision=revision)
            confirmed = confirmed or state['revision'] == record.get('guard_revision')
            confirmed = confirmed or (attempted_finish is not None and
                                      state['revision'] == attempted_finish + 1)
            if state.get('armed') or state.get('test_active') or not confirmed:
                raise RuntimeError('监控状态不属于可清理的本次测试')
            record['guard_revision'] = state['revision']
            if save_record:
                save_record(record)
            return
        values = dict(token=record['token'], session_id=record['session_id'],
                      instance_id=record['guard_instance'],
                      expected_revision=state.get('lifecycle_revision', state['revision']))
        stopped = (state.get('owned') is True and state.get('manual_hold') is False and
                   state.get('soft_stop') is True and state.get('state') in ('stopped', 'manual') and
                   (state.get('last_stop') or {}).get('acknowledged') is True)
        try:
            if not aborted and not stopped:
                guard.control('abort_failed_test', **values)
                aborted = True
                continue
            attempted_finish = state['revision']
            result = guard.control('finish_failed_test', **values)
            if result is None:
                result = guard.state()
            verify_guard_owner(result, record)
            if (result.get('armed') is not False or result.get('test_active') or
                    result.get('soft_stop') is not True or result.get('manual_hold') is not False or
                    result.get('manual_confirmation_required') is not True or
                    result.get('instance_id') != record['guard_instance'] or result.get('test_session_id')):
                raise RuntimeError('失败测试清理回读未确认')
            record['guard_revision'] = result['revision']
            if save_record:
                save_record(record)
            return
        except (ValueError, TimeoutError, OSError) as exc:
            if isinstance(exc, ValueError) and '所有权不匹配' in str(exc):
                raise RuntimeError('失败会话所有权不匹配，恢复记录保留') from exc
            last_error = exc
            time.sleep(.03)
    raise RuntimeError('停车或失败会话结束未确认（会话记录保留）：' + str(last_error))


def end_owned_test(guard, record, store):
    state = guard.state()
    verify_guard_owner(state, record)
    if state.get('test_session_id') != record['session_id']:
        raise RuntimeError('测试结束时会话不匹配')
    # Persist only observed state; the guard retains an authenticated completion receipt.
    record['guard_revision'] = state['revision']
    store.write(record)
    guard.control('end_manual_test', token=record['token'], expected_revision=state['revision'])
    result = guard.state()
    if (result.get('instance_id') != record['guard_instance'] or
            result.get('test_session_id') or result.get('test_active')):
        raise RuntimeError('测试监控结束回读未确认')
    record['guard_revision'] = result['revision']
    store.write(record)


def disable_owned_dynamic(ros, record):
    state = ros.inputs()[1]
    if not state or time.monotonic()-state['received'] > .5:
        raise RuntimeError('动态状态不可用，不能确认清理')
    counts = ros.publisher_counts()
    if counts['loading_context'] > 1:
        raise RuntimeError('存在其他任务发布者，拒绝清理动态范围')
    if state['enabled']:
        ros.set_dynamic(False, expected_session=record['session_id'], expected_version=record['target_version'])
    result = ros.inputs()[1]
    if not result or result['enabled'] or time.monotonic()-result['received'] > .5:
        raise RuntimeError('动态范围关闭回读未确认，恢复记录保留')


def cleanup_saved_test(guard, ros, store, record):
    if ros.publisher_counts()['loading_context'] != 0:
        raise RuntimeError('任务心跳仍有发布者，拒绝清理存活任务')
    verify_guard_owner(guard.state(), record)
    state = ros.inputs()[1]
    if not state or time.monotonic()-state['received'] > .5:
        raise RuntimeError('动态状态不可用，拒绝清理')
    if state['enabled'] and (state['session_id'] != record['session_id'] or
            state['target_version'] != record['target_version']):
        raise RuntimeError('动态范围属于其他任务，拒绝清理')
    finish_failed_guard(guard, record, save_record=store.write)
    if ros.publisher_counts()['loading_context'] != 0:
        raise RuntimeError('清理期间出现新的任务发布者，停止清理')
    disable_owned_dynamic(ros, record)
    store.clear()
