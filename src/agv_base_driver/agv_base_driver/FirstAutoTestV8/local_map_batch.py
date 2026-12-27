"""SASC -> prepared local six boxes -> original map; never resume a batch automatically."""
import json
import math
from pathlib import Path
import time
from .config import CONFIG, TABLE_TIMEOUT
from .core.batch_plan import load_local_plan
from .core.six_box import six_box_batch_guard
from .core import terminal


def require_feedback(result, expected_map):
    feedback=result.feedback or {}
    if (not result.initialization_accepted or feedback.get('map_name')!=expected_map
            or feedback.get('statuCode') not in (6,'6')
            or feedback.get('stationary_safe') is not True or feedback.get('feedback_stable') is not True):
        raise RuntimeError('map initialization feedback not ready/stable: '+str(expected_map))


def execute_local_six(ws, batch, recorder, *, loading_safety=None):
    from . import main
    from .control import fork_motion
    from DynamicMapping3D.head_lidar.map_session import Session
    session=Session.load(batch.session_path)
    if session.batch_id!=batch.batch_id or session.local_map!=batch.local_map:
        raise ValueError('mapping result and batch session differ')
    plan,context,scan,tasks,goals=load_local_plan(batch.planning_snapshot_path,session)
    status=main.get_agv_status(ws)
    if (status.get('pos',{}).get('mapname')!=context.map_name or status.get('statuCode') not in (6,'6')):
        raise RuntimeError('current local map differs from prepared plan')
    from .core.door_zone import DoorZone
    from .core.loading_safety import LoadingSafetyConfig, LoadingSafetyError

    safety_config = LoadingSafetyConfig.load(CONFIG)
    needs_door = (safety_config.suspended_enabled or safety_config.person_detection_enabled
                  or CONFIG.get('laser_switch_at_dynamic_point2')
                  or CONFIG.get('door_speed', {}).get('enabled'))
    try:
        door_zone = DoorZone.from_scan(scan, safety_config)
    except LoadingSafetyError as exc:
        if needs_door:
            raise
        print(f"[门口] 地图={context.map_name}｜坐标不可用：{exc}", flush=True)
        door_zone = None
    if door_zone is not None:
        source = {"saved_map_scan": "最终局部图复扫", "saved_map_registration": "开局扫描配准到最终局部图",
                  "mapping_scan": "建图中扫描转换到最终局部图"}[plan.get('mode', 'saved_map_registration')]
        geometry = door_zone.describe()
        print(f"[门口] 地图={context.map_name}｜来源={source}｜左角 {terminal.pose_xy(geometry['door_left'])}"
              f"｜右角 {terminal.pose_xy(geometry['door_right'])}", flush=True)
        terminal.detail(f"[门口] 区域四角={geometry['corners']}", flush=True)
        recorder.record_event('loading_safety_door_geometry', phase='scan',
                              map_name=context.map_name, scan_source=source, **geometry)
    if loading_safety is not None:
        options = {'door_zone': door_zone} if safety_config.suspended_enabled else {}
        loading_safety.attach(ws, context.map_name, **options)
    recorder.record_event('local_map_plan',phase='planning',session_path=batch.session_path,plan=plan)
    if session.head_mapping.get('local_plan_mode')=='saved_map_scan':
        print('[局部规划模式] 最终局部地图定位后静止复扫；首箱2→29交接。',flush=True)
        print('[最终局部栅格拟合图] '+str(session.head_mapping.get('saved_map_scan_review_png')),flush=True)
        print('[最终局部整图] '+str(session.head_mapping.get('saved_map_scan_full_png')),flush=True)
        print('[局部左前角] '+str(scan.front_left)+'；首箱29='+str(plan['first_handoff_pose']),flush=True)
        comparison=plan['comparison']
        label=('S点转换' if plan['registration_comparison']['mode']=='s_anchor_transform' else '配准')
        print(('[复扫-'+label+'对照] dx=%.3fm dy=%.3fm yaw=%.3f度（对照不驱动放货点）') %
            (comparison['corner_dx_m'],comparison['corner_dy_m'],
             math.degrees(comparison['carriage_yaw_delta_rad'])),flush=True)
    elif session.head_mapping.get('local_plan_mode')=='saved_map_registration':
        from DynamicMapping3D.head_lidar.saved_frame import require_final
        registered=require_final(session)
        terminal.detail('[最终地图变换] yaw=%.6f度；平移=(%.6f, %.6f)；原全局角点=%s；新局部角点=%s' %
              (math.degrees(registered['yaw_offset_rad']),registered['T_local_global'][0][2],
               registered['T_local_global'][1][2],plan['source']['scan']['front_left'],scan.front_left),flush=True)
        print('[地图PNG] '+str(session.head_mapping.get('final_frame_review_png')),flush=True)
        print('[核对] 本批没有额外前墙/X补偿；请同时查看X、Y和yaw，图像格距不代表实车精度。',flush=True)
    elif session.head_mapping.get('local_plan_mode')=='mapping_scan':
        diagnostic=session.head_mapping.get('registration_diagnostic') or {}
        print('[局部规划模式] 建图坐标系静止复扫；当前环境配准对照='+
              plan.get('registration_comparison',{}).get('mode','unavailable')+
              '（状态='+diagnostic.get('status','unavailable')+'）',flush=True)
        print('[复扫对比图] '+str(session.head_mapping.get('mapping_scan_review_png')),flush=True)
        comparison=plan.get('comparison') or {}
        print('[左前角差值] mapping_scan - saved_map_registration: dx=%.3fm dy=%.3fm 距离=%.3fm yaw=%.3f度' %
            (comparison.get('corner_dx_m',float('nan')),comparison.get('corner_dy_m',float('nan')),
             comparison.get('corner_distance_m',float('nan')),
             math.degrees(comparison.get('carriage_yaw_delta_rad',float('nan')))),flush=True)
        for delta in comparison.get('point20_deltas',[]):
            terminal.detail('[20点差值] 第%d箱 dx=%.3fm dy=%.3fm 距离=%.3fm' %
                (delta['box_index'],delta['dx_m'],delta['dy_m'],delta['distance_m']),flush=True)
        walls=comparison.get('wall_distances_m') or {}
        for index,(mapping_wall,registered_wall) in enumerate(zip(
                walls.get('mapping_scan',[]),walls.get('saved_map_registration',[])),1):
            terminal.detail('[墙距] 第%d箱复扫前/侧=(%.3f, %.3f)m；配准对照=(%.3f, %.3f)m' %
                (index,mapping_wall[0],mapping_wall[1],registered_wall[0],registered_wall[1]),flush=True)
    main._print_scan_result(scan)
    from .core.door_frame_preview import plan_diagnostics
    from .core.carriage_axis import planning_yaw
    source_plan = plan.get('source') or plan.get('registration_source') or {}
    main._print_six_clearances(scan, tasks, diagnostics=plan_diagnostics(plan),
                               planning_config=source_plan.get('planning_config'))
    main._print_placement_points(tasks)
    for task in tasks:
        terminal.detail('LOCAL box %d: 16=%s 17=%s 18=%s 20=%s' %
              (task.box_index,task.point_16,task.point_17,task.point_18,task.point_20),flush=True)
    terminal.detail('LOCAL next-box handoffs:',goals.poses,'; final 57 scan section:',scan.scan_pose,flush=True)
    input('确认局部六箱点位与现场一致、路线无人无障碍，按回车开始搬运；Ctrl+C取消：')
    status=main.get_agv_status(ws)
    if (status.get('pos',{}).get('mapname')!=context.map_name or status.get('statuCode') not in (6,'6')):
        raise RuntimeError('local map/localization changed during route confirmation')
    fork_motion.confirm_parked(ws)
    main.ensure_fork_at_handoff_before_scan(ws)
    fork_motion.confirm_parked(ws)
    if plan.get('mode')=='saved_map_scan':
        recorder.record_event('local_first_handoff_target',phase='six_box',
            target=plan['first_handoff_pose'],map_context=vars(context))
    else:
        c_pose=main.read_car_pose_from_ws(ws,context='局部图C处首箱交接')
        recorder.record_event('local_first_handoff',phase='six_box',pose=c_pose,map_context=vars(context))
    recorder.record_scan(scan.point_20,scan.carriage_length,scan.carriage_width,scan.carriage_angle,scan.scan_pose)
    recorder.start_total()
    # scan_pose is exclusively the final exit section; the executor reads current pose and
    # each subsequent dynamic point 2 from the controller at the time of use.
    return main.run_selected_workflow(ws,list(tasks),0,scan.scan_pose,recorder=recorder,
        carriage_yaw=planning_yaw(scan, source_plan["planning_config"], plan_diagnostics(plan)),
            placement_prepared=True,map_context=context,
        return_goals=goals,confirmation_mode=CONFIG['point_4_confirmation_mode'],
        **({"door_zone": door_zone} if door_zone is not None else {}),
        **({'first_handoff_pose':plan['first_handoff_pose'],'exit_section_yaw':plan['exit_section_yaw']}
           if plan.get('mode')=='saved_map_scan' else {}),
        **({'loading_safety':loading_safety} if loading_safety is not None else {}))


def run_local_batch(websocket_url, recorder, *, mapping_confirm_segments=False):
    from DynamicMapping3D.api import create_local_map, restore_global
    from DynamicMapping3D.head_lidar.config import load
    from DynamicMapping3D.head_lidar.map_session import Session
    from DynamicMapping3D.locking import RunLock
    from . import runtime
    import websocket
    root=Path(__file__).resolve().parent.parent
    config_path=Path(CONFIG['batch_start']['local_mapping_config'])
    if not config_path.is_absolute():config_path=root/config_path
    cfg=load(str(config_path))
    if cfg['websocket_url']!=websocket_url or cfg.get('route','SAS')!='SASC':
        raise ValueError('local batch requires SASC config on the same controller')
    started=time.monotonic();batch=None;ws=None;safety=None
    def progress(event):
        if safety is not None and not safety.closed:safety.idle()
        recorder.record_event('mapping_progress',**event)
    def phase(name,**values):
        recorder.record_event('local_batch_phase',phase=name,**values)
        if batch is not None:
            session=Session.load(batch.session_path)
            integration=session.head_mapping.setdefault('integration',{})
            integration.update(phase=name,**values)
            session.save(batch.session_path)
    with six_box_batch_guard(),RunLock(websocket_url):
        try:
            input('确认原全局图定位、所选模式及建图路线，按回车开始建图及局部六箱作业；Ctrl+C取消：')
            from .control.loading_safety import create as create_loading_safety
            # Reserve only an OFF session before any mapping motion; bind L after localization.
            safety=create_loading_safety(None,CONFIG,'',recorder)
            if safety is not None:safety.idle()
            mapping_start=time.monotonic()
            batch=create_local_map(str(config_path),runs_dir=root/'DynamicMapping3D/runs/integrated',
                                   on_progress=progress,plan_six=True,
                                   local_plan_mode=CONFIG['batch_start'].get('local_plan_mode','saved_map_scan'),
                                   confirm_segments=mapping_confirm_segments)
            phase('local_ready',mapping_elapsed_s=time.monotonic()-mapping_start,session_path=batch.session_path)
            require_feedback(batch,batch.local_map)
            ws=websocket.create_connection(websocket_url,timeout=TABLE_TIMEOUT)
            runtime.websocket_connection=ws
            work_start=time.monotonic()
            result=execute_local_six(ws,batch,recorder,**({'loading_safety':safety} if safety is not None else {}))
            if result is None or len(result)!=6:raise RuntimeError('six boxes not completed; global restore not started')
            if safety is not None and not safety.closed:safety.finish()
            phase('boxes_done',six_box_elapsed_s=time.monotonic()-work_start)
            ws.close();ws=None;runtime.websocket_connection=None
            restore_start=time.monotonic()
            restored=restore_global(batch,on_progress=progress)
            require_feedback(restored,batch.global_map)
            phase('completed',restore_elapsed_s=time.monotonic()-restore_start,
                  total_elapsed_s=time.monotonic()-started,local_map_retained=True)
            return result
        except BaseException as exc:
            if safety is not None and not safety.closed:
                try:safety.abort(exc)
                except Exception as stop_error:recorder.record_event('loading_safety_abort_failed',message=str(stop_error))
            if batch is not None:
                from .core.manual_recovery import ExternalPickupCancelled
                result_phase = 'cancelled' if isinstance(exc, ExternalPickupCancelled) else 'failed'
                try:phase(result_phase,reason=str(exc) or type(exc).__name__,total_elapsed_s=time.monotonic()-started)
                except Exception:pass
            raise
        finally:
            if ws is not None:ws.close()
            runtime.websocket_connection=None
