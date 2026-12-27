"""Local-only ok handshake and isolated bindings for the reused six-box loop.

Importing this module does not load ROS or the legacy entry point. A copied
function namespace supplies explicit handoff/pose hooks without patching any
legacy function, module global, or shared configuration.
"""
import time
from types import FunctionType
from functools import update_wrapper

from .coordinate_sync import now


def bind_six_runner(run, *, wait_ok, read_actual_pose):
    namespace = dict(run.__globals__)
    namespace.update(_wait_camera_ok=wait_ok, _read_actual_pose=read_actual_pose)
    bound = FunctionType(run.__code__, namespace, run.__name__, run.__defaults__, run.__closure__)
    bound.__kwdefaults__ = run.__kwdefaults__
    return update_wrapper(bound, run)


class OkOnlyHandshake:
    def __init__(self, runtime, session, cfg, journal, *, check_pose,
                 timeout_s=210., clock=time.monotonic):
        self.runtime, self.s, self.cfg, self.log = runtime, session, cfg, journal
        self.check_pose, self.timeout_s, self.clock = check_pose, float(timeout_s), clock
        self.active = False

    def receive(self, message, message_info):
        """Accept external pure ok only; JSON never enters legacy queues."""
        text = str(message.data).strip()
        if text.lower() != "ok":
            return
        origin = self.runtime.navigation_status_message_origin(message_info)
        if origin == "local":
            self.runtime.consume_navigation_status_local_echo()
            return
        if not self.active or origin != "external":
            self.log.raw("HANDOFF_IGNORED", dict(origin=origin, active=self.active))
            return
        self.runtime.store_navigation_status_message("ok", verified_external=True)

    def _save(self):
        self.s.save(self.cfg["session"])

    def wait(self, box_index, *, publish=True, log_prefix=None):
        index = int(box_index)
        if (not publish or self.s.stationary or self.s.phase != "WORKING"
                or index != self.s.boxes_completed+1 or not 1 <= index <= 6):
            raise RuntimeError("当前阶段或箱号不允许发布交接ok")
        previous = self.s.handoff
        if ((previous is None and index != 1)
                or previous is not None and (previous["cycle"] != index-1 or previous["state"] != "completed")):
            raise RuntimeError("已有未核对的交接记录，不自动重发ok或重复取放货")
        # Reject stale callbacks already queued in middleware before opening
        # this cycle. Pure ok cannot identify an arbitrarily late prior reply.
        self.active = False
        for _ in range(20):
            self.runtime.spin_once(timeout_sec=0.)
        self.runtime.clear_navigation_status_messages()
        initial = self.check_pose(first=index == 1)
        self.s.handoff = dict(batch_id=self.s.batch_id, local_map=self.s.local_map,
                              mode="ok_only", cycle=index, state="send_intent",
                              initial_pose=initial, started_at=now())
        self._save()  # Persist intent before sending, including the lost-ACK case.
        try:
            self.active = True
            if not self.runtime.publish_navigation_status("ok"):
                raise RuntimeError("无法发布交接ok")
            self.s.handoff.update(state="waiting", published_at=now())
            self._save()
            self.log.say(f"[交接] 第 {index} 箱已发ok，等待同门完成拍照取货并返回。")
            deadline = self.clock()+self.timeout_s
            while self.clock() < deadline:
                raw = self.runtime.pop_navigation_status_message()
                if raw is not None and str(raw).strip().lower() == "ok":
                    self.active = False
                    current = self.check_pose(first=False)
                    self.s.handoff.update(state="completed", replied_at=now(), returned_pose=current)
                    self._save()
                    self.log.record_event("dm3d_handoff_completed", box_index=index, actual=current)
                    self.log.say(f"[交接] 第 {index} 箱收到ok，实时位置已核对，继续装箱。")
                    return None  # No external motion-error compensation payload.
                self.runtime.spin_once(timeout_sec=min(.1, max(0., deadline-self.clock())))
            raise TimeoutError(f"第{index}箱等待同门回复ok超时，未进入装箱")
        except BaseException:
            self.s.handoff.update(state="failed", failed_at=now())
            self._save()
            raise
        finally:
            self.active = False
            self.runtime.clear_navigation_status_messages()
