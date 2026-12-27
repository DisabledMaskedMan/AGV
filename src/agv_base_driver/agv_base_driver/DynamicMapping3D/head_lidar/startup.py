"""Legacy carriage scanning in a separate process; source CONFIG stays untouched."""
import json
import math
from pathlib import Path
import subprocess
import sys
import time
import signal
import uuid
from datetime import datetime
from .bootstrap import ROOT,legacy_path
from .geometry import wrap

def require_alignment_completion(result, run_id=None, *, align=True):
    """Only the code that completed this startup can release map creation."""
    completion = result.get('alignment_completion') if isinstance(result, dict) else None
    if (not isinstance(completion, dict) or completion.get('state') != 'completed'
            or not isinstance(completion.get('run_id'), str) or not completion['run_id']
            or (run_id is not None and completion['run_id'] != run_id)
            or completion.get('alignment_requested') is not bool(align)
            or type(completion.get('rotation_performed')) is not bool):
        raise RuntimeError('未收到本次对正代码的完成标志，禁止开始建图')
    return completion

def scan_result_geometry(result, point20_config, diagnostics=None):
    yaw=float(result.carriage_angle)
    width,length=float(result.carriage_width),float(result.carriage_length)
    if not all(math.isfinite(v) for v in (yaw,width,length)) or min(width,length)<=0:
        raise ValueError('invalid carriage scan result')
    diagnostics=diagnostics or {}
    corner=diagnostics.get('front_left')
    if corner is None:
        # Invert the legacy POINT_20 construction; it is not itself a wall corner.
        longitudinal=float(point20_config['longitudinal_m'])
        lateral=float(point20_config['lateral_m'])
        c,s=math.cos(yaw),math.sin(yaw)
        corner=(result.point_20[0]-longitudinal*c+lateral*s,
                result.point_20[1]-longitudinal*s-lateral*c)
    # Existing front-left convention points toward the entrance; its left normal
    # points across the compartment (the same convention as carriage_geometry).
    center=(float(corner[0])-math.sin(yaw)*width/2,
            float(corner[1])+math.cos(yaw)*width/2)
    entrance=(center[0]+length*math.cos(yaw),center[1]+length*math.sin(yaw))
    return {'centerline':{'x':center[0],'y':center[1],'yaw':yaw,'frame':'map'},
            'front_left':list(corner),'entrance_center':list(entrance),
            'width_m':width,'length_m':length,'left_wall_yaw':yaw}

def worker(request_path, output_path):
    legacy_path()
    import copy
    import websocket
    from FirstAutoTestV8.config import CONFIG
    from FirstAutoTestV8 import main,runtime
    from FirstAutoTestV8.control.rotation import RotationServices,rotate_in_place_to_yaw
    from FirstAutoTestV8.table_api import get_agv_status
    from .status_policy import without_10032
    request=json.loads(Path(request_path).read_text())
    run_id = request.get('startup_run_id')
    if not isinstance(run_id, str) or not run_id:
        raise ValueError('startup request lacks its run id')
    from . import compute
    compute_info=compute.preflight(request.get('compute_backend','python'))
    compute.install_startup(compute_info['backend'])
    runtime.head_scan_backend_installed=compute_info
    # This copy lives only in this subprocess. No production configuration is saved.
    CONFIG['log_dir']=request['log_dir']
    model=copy.deepcopy(CONFIG.get('carriage_model') or {})
    model['diagnostic_plots_dir']=str(Path(request['log_dir'])/'scan_plots')
    CONFIG['carriage_model']=model
    ws=websocket.create_connection(request['websocket_url'],timeout=4)
    original_pose_reader=original_packet_reader=None
    try:
        dynamic=request['mapping_config']
        purpose=request.get('purpose','startup')
        stationary_scan=purpose in ('mapping_scan','saved_map_scan')
        if stationary_scan and request.get('align'):
            raise ValueError('stationary scan must not request alignment')
        if stationary_scan:
            def mapping_status():
                status=get_agv_status(ws)
                if purpose=='saved_map_scan':
                    validate_saved_map_status(status,request['local_map'])
                    return status
                if status.get('statuCode') not in (5,'5'):
                    raise RuntimeError('复扫期间控制器已退出本批建图坐标阶段')
                name=(status.get('pos') or {}).get('mapname')
                if name not in ('',None,'building',request['local_map'],request['global_map']):
                    raise RuntimeError('复扫期间地图身份异常：'+str(name))
                velocity=status.get('agvSpeed') or {}
                if (status.get('movement') not in (0,False,'0')
                        or abs(float(velocity.get('x',999)))>.001
                        or abs(float(velocity.get('t',999)))>.001):
                    raise RuntimeError('建图静止复扫期间检测到车辆移动')
                values=status.get('errorcode',status.get('errcode',[])) or []
                if not isinstance(values,(list,tuple)): values=[values]
                codes={int(v) for v in values if v is not None}
                if codes-{0,60001,10060}:
                    raise RuntimeError('复扫期间控制器安全状态异常：'+str(sorted(codes-{0,60001,10060})))
                return status
            before_scan=mapping_status()
            from .pose_source import read_pose
            pose=read_pose(ws)
            if purpose=='saved_map_scan':
                original_pose_reader=main.read_car_pose_from_ws
                original_packet_reader=main.read_laser_packet_from_ws
                scan_guard_errors=[]
                def checked_pose(connection,*args,**kwargs):
                    if scan_guard_errors:raise RuntimeError('本次复扫已有位姿或状态异常，禁止继续使用') from scan_guard_errors[0]
                    try:
                        mapping_status()
                        current=read_pose(connection)
                        if (math.hypot(current['x']-pose['x'],current['y']-pose['y'])>request.get('position_span_m',.02)
                                or abs(wrap(current['yaw']-pose['yaw']))>math.radians(request.get('yaw_span_deg',.5))):
                            raise RuntimeError('最终局部图复扫采样期间位姿跳变或车辆移动')
                        mapping_status()
                        return current
                    except Exception as exc:
                        scan_guard_errors.append(exc)
                        raise
                def checked_packet(connection,*args,**kwargs):
                    checked_pose(connection)
                    packet=original_packet_reader(connection,*args,**kwargs)
                    checked_pose(connection)
                    return packet
                main.read_car_pose_from_ws=checked_pose
                main.read_laser_packet_from_ws=checked_packet
        else:
            main.ensure_fork_lowered_before_scan(ws)
            before_scan=get_agv_status(ws) if request.get('plan_six') else None
            pose=main.read_car_pose_from_ws(ws,context='头顶雷达实验起点扫描')
        result=main.scan_carriage(ws)
        scan_geometry={key:CONFIG[key] for key in ('angle_start','increment','range_min','range_max')}
        capture_path=(runtime.carriage_model_diagnostics or {}).get('scan_capture_path')
        if not capture_path or not Path(capture_path).is_file():
            raise RuntimeError('必要起点扫描记录未保存，禁止启动运动')
        base=CONFIG.get('point20_base') or {}
        geometry=scan_result_geometry(result,{
            'longitudinal_m':base.get('前后偏移',CONFIG['first_point_delX']),
            'lateral_m':base.get('横向偏移',CONFIG['first_point_delY'])},
            runtime.carriage_model_diagnostics)
        if stationary_scan:
            after_scan=mapping_status()
            if purpose=='mapping_scan' and (before_scan.get('statuCode') not in (5,'5') or after_scan.get('statuCode') not in (5,'5')):
                raise RuntimeError('复扫扫描前后不在建图状态')
        elif request.get('plan_six'):
            after_scan=get_agv_status(ws)
            source_map=(before_scan.get('pos') or {}).get('mapname')
            if (not source_map or source_map != (after_scan.get('pos') or {}).get('mapname')
                    or before_scan.get('statuCode') not in (6,'6') or after_scan.get('statuCode') not in (6,'6')):
                raise RuntimeError('source map changed or was not globally localized during planning scan')
            from FirstAutoTestV8.core.batch_plan import freeze_global
            geometry['planning_snapshot']=freeze_global(result,source_map,CONFIG,
                runtime.carriage_model_diagnostics,str(Path(capture_path).resolve()),scan_run_id=run_id)
        target=main._parallel_mapping_yaw(pose['yaw'],result.carriage_angle)
        rotation_performed = False
        if request['align'] and abs(wrap(target-pose['yaw']))>math.radians(dynamic.get('mapping_pre_align_yaw_tolerance_deg',1)):
            rotate_in_place_to_yaw(ws,target_yaw=math.degrees(target),
                timeout=float(dynamic.get('mapping_pre_align_timeout_s',120)),
                drive_url=main._mapping_drive_url(ws,dynamic,request['websocket_url']),
                _services=RotationServices(get_status=lambda *a,**kw:without_10032(get_agv_status(*a,**kw))))
            rotation_performed = True
        aligned=main.read_car_pose_from_ws(ws,context='头顶雷达实验扫描完成')
        from .pose_source import read_pose
        fused=read_pose(ws)
        geometry.update(compute=compute_info,startup_scan_geometry=scan_geometry,scan_diagnostics=runtime.carriage_model_diagnostics,
                        scan_capture_path=str(Path(capture_path).resolve()),startup_source='legacy_getLaser',
                        startup_roi_config={k:model.get(k,v) for k,v in {'roi_angle_min_deg':-100.,'roi_angle_max_deg':100.,'roi_range_min_m':.5,'roi_range_max_m':10.}.items()},
                        start_pose=aligned,controller_pose=fused,pose_source='controller_table_0x100',entry_direction=request['entry_direction'],
                        target_yaw=target,scan_pose=list(result.scan_pose),
                        aligned=bool(request['align']),
                        alignment_completion=dict(run_id=run_id, state='completed',
                            alignment_requested=bool(request['align']), rotation_performed=rotation_performed,
                            completed_at=datetime.now().astimezone().isoformat()))
        if stationary_scan:
            from dataclasses import asdict
            geometry.update(purpose=purpose,scan_result=asdict(result),
                mapping_frame=dict(global_map=request['global_map'],local_map=request['local_map'],
                    run_id=run_id,pose_epoch=request['pose_epoch'],pose_source='controller_table_0x100',
                    captured_at=datetime.now().astimezone().isoformat()))
        if purpose=='saved_map_scan':
            geometry['local_frame']=geometry.pop('mapping_frame')
            geometry['local_frame'].update(batch_id=request['batch_id'],frame='final_local_map')
            geometry['scan_guard']=dict(before=pose,after=fused,stationary=True)
            validate_saved_map_status(get_agv_status(ws),request['local_map'])
        # The flag is produced only after rotate_in_place_to_yaw returned,
        # including its steering return. The parent also waits for exit code 0.
        output = Path(output_path)
        staged = output.with_name(output.name+'.'+run_id+'.tmp')
        staged.write_text(json.dumps(geometry,ensure_ascii=False,indent=2),encoding='utf-8')
        staged.replace(output)
        print(('[复扫完成] ' if stationary_scan else '[对正代码完成] ')+'本次完成标志：'+run_id, flush=True)
    except BaseException as exc:
        # Preserve the original failed capture as a separate inspectable source.
        captures=sorted((Path(request['log_dir'])/'scan_captures').glob('*.json'))
        failure={'status':'failed','error':str(exc) or type(exc).__name__,
            'startup_source':'legacy_getLaser','scan_capture_path':str(captures[-1].resolve()) if captures else None,
            'startup_scan_geometry':{key:CONFIG[key] for key in ('angle_start','increment','range_min','range_max')},
            'startup_roi_config':{k:model.get(k,v) for k,v in {'roi_angle_min_deg':-100.,'roi_angle_max_deg':100.,'roi_range_min_m':.5,'roi_range_max_m':10.}.items()},
            'scan_diagnostics':runtime.carriage_model_diagnostics}
        Path(output_path).write_text(json.dumps(failure,ensure_ascii=False,default=str),encoding='utf-8')
        raise
    finally:
        runtime.head_scan_backend_installed=None
        if original_pose_reader is not None:main.read_car_pose_from_ws=original_pose_reader
        if original_packet_reader is not None:main.read_laser_packet_from_ws=original_packet_reader
        ws.close()

def prepare(cfg,mapping_config,*,align=True,health=None):
    from . import compute
    compute.preflight(cfg.get('compute_backend','python'))
    directory=Path(cfg['log_dir']);directory.mkdir(parents=True,exist_ok=True)
    request=directory/'startup_request.json';output=directory/'startup.json'
    run_id = uuid.uuid4().hex
    if output.exists(): output.unlink()
    request.write_text(json.dumps({'log_dir':str(directory),'websocket_url':cfg['websocket_url'],
        'compute_backend':cfg.get('compute_backend','python'),'mapping_config':mapping_config,'entry_direction':cfg['entry_direction'],'align':align,
        'startup_run_id':run_id,'plan_six':bool(cfg.get('plan_six'))},ensure_ascii=False))
    process=subprocess.Popen([sys.executable,'-B','-m','DynamicMapping3D.main','--profile','head-lidar',
                    '--startup-worker',str(request),'--output',str(output)],cwd=ROOT)
    try:
        while process.poll() is None:
            if health: health()
            time.sleep(.1)
        if process.returncode: raise subprocess.CalledProcessError(process.returncode,process.args)
        if health: health()
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try: process.wait(timeout=3)
            except subprocess.TimeoutExpired: process.kill();process.wait()
    result = json.loads(output.read_text(encoding='utf-8'))
    require_alignment_completion(result, run_id, align=align)
    return result


def prepare_mapping_scan(cfg,mapping_config,*,global_map,local_map,pose_epoch,health=None):
    """Run the existing fitter in a separate process within the active mapping frame."""
    from . import compute
    compute.preflight(cfg.get('compute_backend','python'))
    base=Path(cfg['log_dir'])/'mapping_scans'
    base.mkdir(parents=True,exist_ok=True)
    run_id=uuid.uuid4().hex
    directory=base/run_id
    directory.mkdir(parents=True,exist_ok=False)
    request=directory/'mapping_scan_request.json';output=directory/'mapping_scan.json'
    request.write_text(json.dumps(dict(log_dir=str(directory),websocket_url=cfg['websocket_url'],
        compute_backend=cfg.get('compute_backend','python'),mapping_config=mapping_config,
        entry_direction=cfg['entry_direction'],align=False,startup_run_id=run_id,
        purpose='mapping_scan',global_map=global_map,local_map=local_map,pose_epoch=pose_epoch),ensure_ascii=False))
    process=subprocess.Popen([sys.executable,'-B','-m','DynamicMapping3D.main','--profile','head-lidar',
        '--startup-worker',str(request),'--output',str(output)],cwd=ROOT)
    try:
        while process.poll() is None:
            if health: health()
            time.sleep(.1)
        if process.returncode: raise subprocess.CalledProcessError(process.returncode,process.args)
        if health: health()
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try: process.wait(timeout=3)
            except subprocess.TimeoutExpired: process.kill();process.wait()
    result=json.loads(output.read_text(encoding='utf-8'))
    if (result.get('purpose')!='mapping_scan' or result.get('mapping_frame',{}).get('local_map')!=local_map
            or result.get('mapping_frame',{}).get('pose_epoch')!=pose_epoch
            or result.get('mapping_frame',{}).get('global_map')!=global_map):
        raise RuntimeError('建图静止复扫输出缺少本批坐标系身份')
    return result


def validate_saved_map_status(status, local_map):
    """Strict final-map stationary predicate; never accepts an old or empty map."""
    if (status.get('statuCode') not in (6,'6') or status.get('inbuildmap')
            or (status.get('pos') or {}).get('mapname')!=local_map):
        raise RuntimeError('最终局部图复扫期间地图或定位状态改变')
    speed=status.get('agvSpeed') or {}
    velocities=[float(speed.get(k,float('nan'))) for k in ('x','t')]
    if status.get('movement') not in (0,False,'0') or any(not math.isfinite(v) or abs(v)>.001 for v in velocities):
        raise RuntimeError('最终局部图复扫期间车辆未停稳')
    for key in ('emgstop','emgStop','issoftpause','isSoftPause','wheellock','wheelLock'):
        if status.get(key):raise RuntimeError('最终局部图复扫期间安全状态异常：'+key)
    codes=status.get('errorcode',status.get('errcode',[])) or []
    if not isinstance(codes,(list,tuple)):codes=[codes]
    errors={int(v) for v in codes if v is not None}-{0,60001,10060}
    if errors:raise RuntimeError('最终局部图复扫期间控制器错误：'+str(sorted(errors)))
    return status


def prepare_saved_map_scan(cfg,mapping_config,*,batch_id,global_map,local_map,pose_epoch,health):
    """Separate final-map capture process; no drive or fork commands."""
    from . import compute
    compute.preflight(cfg.get('compute_backend','python'))
    directory=Path(cfg['session']).resolve().parent/'saved_map_scan'
    directory.mkdir(parents=True,exist_ok=True)
    request=directory/'request.json';output=directory/'scan.json'
    if request.exists() or output.exists():
        raise RuntimeError('本批次已有最终局部图复扫记录，不自动重新扫描')
    run_id=uuid.uuid4().hex
    request.write_text(json.dumps(dict(log_dir=str(directory),websocket_url=cfg['websocket_url'],
        compute_backend=cfg.get('compute_backend','python'),mapping_config=mapping_config,
        entry_direction=cfg['entry_direction'],align=False,startup_run_id=run_id,
        purpose='saved_map_scan',batch_id=batch_id,global_map=global_map,local_map=local_map,
        pose_epoch=pose_epoch,position_span_m=cfg.get('anchor_position_span_m',.02),
        yaw_span_deg=cfg.get('anchor_yaw_span_deg',.5)),ensure_ascii=False),encoding='utf-8')
    health()
    process=subprocess.Popen([sys.executable,'-B','-m','DynamicMapping3D.main','--profile','head-lidar',
        '--startup-worker',str(request),'--output',str(output)],cwd=ROOT)
    try:
        while process.poll() is None:
            health()
            time.sleep(.1)
        if process.returncode:raise subprocess.CalledProcessError(process.returncode,process.args)
        health()
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:process.wait(timeout=3)
            except subprocess.TimeoutExpired:process.kill();process.wait()
    result=json.loads(output.read_text(encoding='utf-8'))
    frame=result.get('local_frame') or {}
    expected=dict(batch_id=batch_id,global_map=global_map,local_map=local_map,pose_epoch=pose_epoch,
                  run_id=run_id,frame='final_local_map',pose_source='controller_table_0x100')
    if result.get('purpose')!='saved_map_scan' or any(frame.get(k)!=v for k,v in expected.items()):
        raise RuntimeError('最终局部图复扫输出的批次、地图或坐标系身份不一致')
    return result
