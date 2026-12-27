"""S->A->S without constructing any map hardware, lifecycle or session."""
import copy
from datetime import datetime
from zoneinfo import ZoneInfo
from pathlib import Path
import uuid
import queue
import threading
from contextlib import contextmanager
import sys
from urllib.parse import urlencode
from .bootstrap import legacy_path
from .config import motion_config
from .mapping import HeadMotionController


@contextmanager
def responsive_threads():
    """Use the same short GIL slice as the stationary capture precheck."""
    previous=sys.getswitchinterval()
    sys.setswitchinterval(min(previous,.0005))
    try:yield
    finally:sys.setswitchinterval(previous)


def run_motion_trip(controller,prepare_startup,confirm,journal):
    _phase(controller,'STARTUP')
    controller.preflight()
    controller._open()
    controller.stop()
    journal.say('[起点扫描] 执行原车厢扫描、货叉检查与方向预对齐。')
    controller.startup=prepare_startup()
    journal.record_event('head_motion_startup',**controller.startup)
    controller.preflight()
    _phase(controller,'ENTERING')
    journal.say('[进入] S→A；速度上限 %.2f m/s。'%controller.side_cfg['speed_m_s'])
    entry=controller.run_segment('mapping_s_to_a',direction=controller.entry)
    _phase(controller,'WAITING_AT_A')
    journal.update(phase='WAITING_AT_A')
    journal.say('[已停车] 到达A点；确认后以相反速度退出。')
    # run_segment has confirmed standstill and closed velocity/radar threads.
    # A cancellation here must never fall through into automatic reversing.
    confirm()
    controller.preflight()
    _phase(controller,'RETURNING_TO_S')
    journal.update(phase='RETURNING_TO_S')
    exit_name = 'mapping_a_to_c' if 'mapping_a_to_c' in controller.segment_names else 'mapping_a_to_s'
    exit_label = 'A→C' if exit_name == 'mapping_a_to_c' else 'A→S'
    journal.say('[退出] %s；不掉头，继续侧墙居中，侧墙不可用时按位姿直走。' % exit_label)
    returned=controller.run_segment(exit_name,direction=-controller.entry)
    _phase(controller,'COMPLETED')
    journal.record_event('head_motion_trip_completed',entry=entry,returned=returned)
    journal.say('[完成] 已到达退出目标并确认停车。')
    return entry,returned


def _phase(controller,phase):
    recorder=getattr(controller,'diagnostics_recorder',None)
    if recorder:
        controller._diagnostic_context.update(phase=phase)
        recorder.put('event',event='phase',phase=phase)
        recorder.check()


class ProtocolRecorder:
    def __init__(self,recorder): self.recorder=recorder
    def raw(self,kind,data): self.recorder.put('protocol',protocol_kind=kind,data=data)


def _wait_for_enter(recorder):
    result=queue.Queue()
    def reader():
        try: result.put((True,input('[A点已停稳] 按回车开始倒车退出；Ctrl+C结束并保持停车。')))
        except BaseException as exc: result.put((False,exc))
    threading.Thread(target=reader,name='head-confirm-input',daemon=True).start()
    while True:
        recorder.check()
        try: ok,value=result.get(timeout=.1)
        except queue.Empty: continue
        if not ok: raise value
        return


def run_motion_test(cfg,args,*,controller_factory=None,startup_prepare=None,confirm=None,
                    capture_factory=None,viewer_start=None,trip_runner=None):
    from .compute import preflight
    preflight(cfg.get('compute_backend','python'))
    legacy_path()
    import websocket
    from DynamicMapping3D.journal import Journal,SocketLog
    from DynamicMapping3D.locking import RunLock,check_legacy_processes
    from .startup import prepare
    settings=motion_config(cfg)
    from .recording import ProcessRunRecorder as RunRecorder
    from .capture import ProcessCaptureService as CaptureService
    from .dashboard_server import ensure_viewer,suspend_observer
    controller=journal=raw=recording=capture=None
    final_status='failed' 
    with responsive_threads(),RunLock(cfg['websocket_url']):
        check_legacy_processes()
        try:
            run_cfg=copy.deepcopy(cfg)
            tag=datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S_')+uuid.uuid4().hex[:8]
            run_cfg['log_dir']=str((Path(cfg['log_dir'])/('motion_test_'+tag)).resolve())
            journal=Journal(run_cfg['log_dir'],verbose=args.verbose)
            journal.update(owner='HeadLidarMotion',phase='PREFLIGHT',stage='motion-test')
            route_label = 'S→A→C' if settings.get('head_route') == 'SASC' else 'S→A→S'
            journal.say('[独立运动测试] 仅%s；默认在A点等待回车。' % route_label)
            journal.say('[日志] '+run_cfg['log_dir'])
            recording=RunRecorder(run_cfg['log_dir'],run_cfg,settings,capacity=cfg['record_queue_size'])
            url=(viewer_start or ensure_viewer)(cfg['log_dir'],cfg['viewer_port'])
            journal.say('[只读实时/回放网页] '+url+'?'+urlencode({'run':Path(run_cfg['log_dir']).name})+'（运动结束后继续运行）')
            recording.check()
            # Release the viewer's read-only scan before the task subscribes.
            # A test-supplied viewer has no real observer.
            if viewer_start is None: suspend_observer(cfg['viewer_port'])
            raw=websocket.create_connection(cfg['websocket_url'],timeout=4)
            ws=SocketLog(raw,ProtocolRecorder(recording))
            controller=(controller_factory or HeadMotionController)(ws,settings,recorder=journal,
                scan_url=cfg['websocket_url'],side_config=cfg['side_wall'],
                entry_direction=cfg['entry_direction'],
                standstill_wait_timeout_s=cfg['standstill_wait_timeout_s'],
                pre_entry_centering_enabled=cfg.get('pre_entry_centering_enabled',True))
            controller.bridge_front_dropout_enabled=cfg.get('bridge_front_dropout_enabled',True)
            controller.diagnostics_recorder=recording
            capture=(capture_factory or CaptureService)(controller,recording)
            capture.start()
            controller.snapshot_reader=capture.read
            def prepare_start():
                recording.check()
                if startup_prepare:
                    result=startup_prepare(run_cfg,settings,align=True)
                else:
                    result=prepare(run_cfg,settings,align=True,health=recording.check)
                recording.put('event',event='startup_result',result=result)
                recording.check()
                return result
            def wait_at_a(): _wait_for_enter(recording)
            (trip_runner or run_motion_trip)(controller,
                prepare_start,
                confirm or wait_at_a,journal)
            recording.check()
            final_status='completed'
            journal.update(phase='COMPLETED',current_issue=None)
            journal.finish('motion_completed')
            return 0
        except BaseException as exc:
            # Stop before potentially slow exception/log serialization.
            if controller is not None:
                controller.stop()
            final_status='cancelled' if isinstance(exc,KeyboardInterrupt) else 'failed'
            if recording: recording.put('event',event='exception',reason=str(exc) or type(exc).__name__)
            if journal:
                journal.record_exception(exc,phase='motion-test')
                journal.update(phase='STOPPED',current_issue=str(exc) or type(exc).__name__)
                journal.finish('cancelled' if isinstance(exc,KeyboardInterrupt) else 'failed')
                journal.say('[停止] '+('收到手动停止请求' if isinstance(exc,KeyboardInterrupt)
                                      else str(exc) or type(exc).__name__))
            return 130 if isinstance(exc,KeyboardInterrupt) else 1
        finally:
            try:
                if controller is not None:
                    try: controller.stop()
                    finally:
                        controller._stop_command_keepalive()
                        try: controller._stop_radar()
                        finally:
                            try: controller._close()
                            finally:
                                close_pose = getattr(controller, 'close_pose_sampling', None)
                                if close_pose: close_pose()
            finally:
                try:
                    if raw is not None: raw.close()
                finally:
                    try:
                        if capture is not None: capture.close()
                    finally:
                        try:
                            if recording is not None:
                                recording.close(final_status)
                                if recording.error: print('[记录失败] '+recording.error,flush=True)
                        finally:
                            if journal is not None: journal.close()
            if recording is not None and recording.error:
                # A final flush failure overrides a previously computed success.
                return 1
