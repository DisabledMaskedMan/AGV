"""路线副作用边界。

执行细节仍通过旧控制器适配，确保在迁移期间路线脱离诊断、自动续跑和
测试替身行为完全保持一致。新业务代码只依赖本模块的边界。
"""

from dataclasses import dataclass
from ..config import TABLE_TIMEOUT


@dataclass
class RouteExecutor:
    websocket: object

    def start(self, route_writes):
        from ..route_control import start_route
        return start_route(self.websocket, route_writes)

    def wait(self, timeout, *, wait_mode="radar", left=False, right=False):
        from ..workflow import wait_for_route_stop
        return wait_for_route_stop(self.websocket, timeout, wait_mode, left, right)

    def execute(self, route_writes, timeout, *, wait_mode="radar", left=False,
                right=False, **context):
        self.start(route_writes)
        return self.wait(timeout, wait_mode=wait_mode, left=left, right=right)

    def resume_after_deviation(self, route_writes, current_pose, timeout=360.0):
        from ..workflow import _build_resume_route_writes
        resumed = _build_resume_route_writes(route_writes, current_pose)
        return self.execute(resumed, timeout)


def execute_route(ws, route_writes, timeout, **kwargs):
    return RouteExecutor(ws).execute(route_writes, timeout, **kwargs)


__all__ = ["RouteExecutor", "execute_route"]


def wait_until_route_idle(ws, timeout=TABLE_TIMEOUT, *, pause_on_emergency=False, _services=None):
    """确认上一条路线已回到空闲状态，再覆盖路线表。"""
    if _services is not None:
        read_table_u8, get_agv_status, wait_for_emergency_release, time, STATUS_INTERVAL = _services
    else:
        from ..transport.table_client import read_table_u8
        from ..transport.status_client import get_agv_status
        from ..table_api import wait_for_emergency_release
        import time
        from ..config import STATUS_INTERVAL
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if pause_on_emergency:
            _, paused_seconds = wait_for_emergency_release(
                ws, status_reader=get_agv_status,
            )
            deadline += paused_seconds
        try:
            if read_table_u8(ws, "211") == 0:
                return
        except Exception as exc:
            print("等待上一条路线结束失败：%s" % exc)
        time.sleep(min(STATUS_INTERVAL, max(0.05, deadline - time.monotonic())))
    raise TimeoutError("等待路线控制器回到空闲状态超时。")
