"""Shared synchronous operation runner for the public API and CLI."""
from dataclasses import dataclass
from pathlib import Path

from .config import workflow_config


@dataclass(frozen=True)
class MappingResult:
    batch_id: str
    session_path: str
    config_path: str | None
    global_map: str | None
    local_map: str | None
    phase: str
    operation: str
    initialization_accepted: bool
    feedback: dict | None
    quality_evaluated: bool
    local_map_deleted: bool
    planning_snapshot_path: str | None = None


class MappingOperationError(RuntimeError):
    def __init__(self, stage, session_path, cause):
        self.stage, self.session_path, self.cause = stage, str(session_path), cause
        super().__init__(f'{stage} 失败；session={session_path}：{cause}')


def _result(session, target, config_path, stage):
    meta = session.head_mapping
    is_global = stage in ('restore-global', 'delete-map')
    init = meta.get('global_initialization' if is_global else 'initialization') or {}
    feedback = meta.get('global_initialization_feedback' if is_global else 'initialization_feedback')
    return MappingResult(session.batch_id, str(target.resolve()), config_path,
                         session.global_map, session.local_map, session.phase, stage,
                         init.get('command_accepted') is True, feedback,
                         init.get('quality_evaluated') is True,
                         (meta.get('cleanup') or {}).get('state') == 'completed', meta.get('planning_snapshot_path'))


def run_operation(cfg, stage, *, config_path=None, expected_batch_id=None,
                  switch_after_save=False, confirm=None, on_progress=None,
                  global_localization_confirmed=False, viewer=False, verbose=False,
                  hardware_factory=None):
    from DynamicMapping3D.journal import Journal
    from DynamicMapping3D.locking import RunLock, check_legacy_processes
    from .map_session import Session
    from .hardware import HeadHardware, make_workflow
    from . import compute

    target = Path(cfg['session']).resolve()
    journal = hardware = workflow = None
    token = None
    try:
        if (stage=='create-map' and cfg.get('plan_six') and cfg.get('local_plan_mode')=='saved_map_scan'
                and (cfg.get('route')!='SASC' or not switch_after_save)):
            raise ValueError('saved_map_scan requires integrated SASC and switch_after_save=True')
        wc = workflow_config(cfg)
        if 'expected_global_map_override' in cfg:
            wc['expected_global_map'] = cfg['expected_global_map_override']
        wc['session'] = str(target)
        fresh = stage in ('create-map', 'stationary-test')
        if stage == 'delete-map' and global_localization_confirmed is not True:
            raise ValueError('需要外层确认全局定位正确，不能删除局部地图')
        compute.preflight(cfg['compute_backend'])
        token = compute._selected.set(cfg['compute_backend'])
        with RunLock(wc['websocket_url']):
            check_legacy_processes()
            if fresh and target.exists():
                raise ValueError('session already exists; select a new path for a new mapping trip')
            if not fresh and not target.is_file():
                raise ValueError('missing head-lidar session; create-map first')
            if target.is_file():
                session = Session.load(target)
            else:
                from datetime import datetime
                from zoneinfo import ZoneInfo
                stamp = datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%y%m%d')
                import uuid
                # Integrated batches retain their maps. A six-digit date alone
                # collides on the second truck/trial of the day; do not overwrite it.
                prefix='d'+stamp+('_' if cfg.get('plan_six') else '')
                session = Session(batch_id=prefix+uuid.uuid4().hex)
            if not fresh and session.head_mapping.get('pose_policy') != 'controller_table_0x100_v1':
                raise ValueError('旧会话没有融合位姿阶段标记，仅可查看；请用对应旧版处理旧批次')
            if expected_batch_id is not None and session.batch_id != expected_batch_id:
                raise ValueError('传入批次与session不一致')
            saved_endpoint = (session.head_mapping.get('api_environment') or {}).get('websocket_url')
            if saved_endpoint and saved_endpoint != wc['websocket_url']:
                raise ValueError('控制器地址与本批次记录不一致')
            wc['log_dir'] = str(Path(cfg['log_dir']) / ('mapping_' + session.batch_id))
            experiment = {**cfg, 'log_dir': wc['log_dir']}
            experiment['local_plan_mode'] = cfg.get('local_plan_mode','saved_map_registration')
            try:
                journal = Journal(wc['log_dir'], verbose=verbose)
                if on_progress is not None:
                    update = journal.update
                    def notify(**values):
                        update(**values)
                        on_progress(dict(values, batch_id=session.batch_id, session_path=str(target)))
                    journal.update = notify
                journal.say('[动态建图/头顶雷达] '+stage+'；进车厢方向='+str(cfg['entry_direction']))
                journal.say('[会话] '+str(target))
                journal.say('[日志] '+wc['log_dir'])
                if hardware_factory is None:
                    from .dashboard_server import ensure_viewer_available, suspend_active_viewers
                    if viewer:
                        url = ensure_viewer_available(cfg['log_dir'], cfg['viewer_port'])
                        from urllib.parse import urlparse
                        actual_port = urlparse(url).port
                        if actual_port != cfg['viewer_port']:
                            journal.say('[网页] 端口 %d 已占用，自动改用 %d；请转发新端口。' %
                                        (cfg['viewer_port'], actual_port))
                        journal.say('[只读网页] '+url+'?run=mapping_'+session.batch_id)
                    suspend_active_viewers()
                hardware = (hardware_factory or HeadHardware)(wc, journal, experiment=experiment,
                    stationary=session.stationary or stage == 'stationary-test')
                if fresh and cfg.get('plan_six'):
                    from DynamicMapping3D.session import next_daily_map_name
                    existing = set(hardware.client.get_all_maps()) | set(hardware.client.get_projection_maps())
                    session.batch_id = next_daily_map_name(stamp, existing) + '_' + uuid.uuid4().hex
                workflow = make_workflow(hardware, wc, journal, cfg, session=session, confirm=confirm)
                if fresh and cfg.get('plan_six'):
                    workflow.s.head_mapping['local_plan_mode']=experiment['local_plan_mode']
                if stage == 'delete-map':
                    workflow.cleanup_local_map(global_localization_confirmed=global_localization_confirmed)
                else:
                    workflow.execute(stage)
                    if fresh and cfg.get('plan_six'):
                        workflow.s.head_mapping['local_plan_mode']=experiment['local_plan_mode']
                        if experiment['local_plan_mode']=='saved_map_scan':
                            workflow.s.head_mapping['final_frame_policy']='s_anchor_no_registration_v1'
                            workflow.s.head_mapping['final_frame_required']=False
                    if stage in ('create-map', 'stationary-test'):
                        workflow.s.head_mapping['api_environment'] = dict(websocket_url=wc['websocket_url'],
                                                                         config_path=config_path)
                        workflow.save()
                    if (stage=='create-map' and cfg.get('plan_six')
                            and experiment['local_plan_mode']=='saved_map_registration'):
                        from .saved_frame import resolve_final
                        resolve_final(workflow.s,hardware,target,journal)
                    elif (stage=='create-map' and cfg.get('plan_six')
                            and experiment['local_plan_mode']=='mapping_scan'):
                        from .saved_frame import diagnose_saved_map_registration
                        diagnostic=diagnose_saved_map_registration(workflow.s,hardware,target)
                        journal.record_event('saved_map_registration_diagnostic',**diagnostic)
                        journal.say('[环境配准对照] '+('可用，结果仅作诊断' if diagnostic.get('status')=='available'
                            else '不可用：'+str(diagnostic.get('error'))+'；复扫规划流程继续'))
                    elif (stage=='create-map' and cfg.get('plan_six')
                            and experiment['local_plan_mode']=='saved_map_scan'):
                        journal.say('[坐标关系] 使用本批S点关系，不执行地图配准；局部定位后复扫生成放货点。')
                    if switch_after_save:
                        workflow.execute('switch-map')
                    if (stage=='create-map' and cfg.get('plan_six')
                            and experiment['local_plan_mode']=='saved_map_scan'):
                        from .saved_map_scan import capture_projection,capture_saved_map_scan
                        capture_projection(workflow.s,hardware,target)
                        capture_saved_map_scan(workflow.s,hardware,target,journal)
                    if stage=='create-map' and cfg.get('plan_six'):
                        from FirstAutoTestV8.core.batch_plan import persist_plan
                        persist_plan(workflow.s,target)
                workflow.save()
                journal.say('[地图] 原图='+str(workflow.s.global_map)+'；新图='+str(workflow.s.local_map))
                journal.update(session=str(target), phase=workflow.s.phase, current_issue=None)
                journal.finish('stage_completed')
                journal.say('[完成] '+stage+'；'+workflow.s.phase)
                return _result(workflow.s, target, config_path, stage)
            except BaseException as exc:
                if workflow:
                    try: workflow.failure(exc)
                    except Exception as cleanup_error:
                        if journal: journal.say('[清理异常] '+str(cleanup_error))
                if journal:
                    try:
                        journal.record_exception(exc, phase=stage)
                        journal.finish('failed')
                        journal.say('[失败] '+str(exc))
                    except Exception:
                        pass
                raise
            finally:
                try:
                    if hardware: hardware.close()
                finally:
                    if journal: journal.close()
    except KeyboardInterrupt:
        raise
    except MappingOperationError:
        raise
    except Exception as exc:
        raise MappingOperationError(stage, target, exc) from exc
    finally:
        if token is not None:
            compute._selected.reset(token)
