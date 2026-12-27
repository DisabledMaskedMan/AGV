"""Default observe; real movement requires an explicit control invocation."""
import argparse
import json
from pathlib import Path
import sys
import time
from .bootstrap import legacy_path
from .config import load,workflow_config

def _dump(value):
    print(json.dumps(value,ensure_ascii=False,default=str),flush=True)

def observe(cfg,*,duration=30,record_scans=None):
    import websocket
    from .scans import subscribe,points_from_packet
    from .geometry import WallDetector
    from .control import SideWallControl
    from .predictive_control import PredictiveSideWallControl
    legacy_path()
    from .pose_source import read_pose
    detector=WallDetector(cfg['side_wall'],cfg['compute_backend'])
    predictive=cfg.get('pre_entry_centering_enabled',True)
    control=(PredictiveSideWallControl if predictive else SideWallControl)(cfg['side_wall'],cfg['entry_direction'])
    subscriber=ws=record=None;origin=None;last_id=None
    try:
        if record_scans:
            path=Path(record_scans);path.parent.mkdir(parents=True,exist_ok=True)
            record=path.open('x',encoding='utf-8')
        ws=websocket.create_connection(cfg['websocket_url'],timeout=1)
        subscriber=subscribe(cfg['websocket_url'],cfg['side_wall'])
        end=time.monotonic()+duration
        while time.monotonic()<end:
            try:
                packet=subscriber.read_packet()
                if packet['frame_id']==last_id:
                    time.sleep(.02);continue
                last_id=packet['frame_id']
                pose=dict(read_pose(ws),received_at=time.monotonic(),source='controller_table_0x100')
                if origin is None: origin=pose
                import math
                progress=cfg['entry_direction']*((pose['x']-origin['x'])*math.cos(origin['yaw'])+(pose['y']-origin['y'])*math.sin(origin['yaw']))
                walls=detector.estimate(points_from_packet(packet),frame_id=last_id,timestamp=packet['scan_received_at'])
                now=time.monotonic()
                if record is not None:
                    record.write(json.dumps({'timestamp':packet['scan_received_at'],'now':now,
                        'frame_id':last_id,'packet':packet,'yaw':pose['yaw'],'progress':progress,
                        'controller_pose':pose,'pose_source':'controller_table_0x100','compute':detector.compute_info,
                        'direction':cfg['entry_direction'],'phase':'entry','scan_ok':True},ensure_ascii=False)+'\n')
                    record.flush()
                decision=control.step(walls,now=now,yaw=pose['yaw'],progress=progress,
                                      direction=cfg['entry_direction'],phase='entry',
                                      **({'pose':pose,'laser_offset':packet.get('laser_offset')} if predictive else {}))
                _dump({'mode':'observe','commands_sent':False,'compute':detector.compute_info,'walls':walls.as_dict(),
                       'preview':decision.as_dict(),'freshness_basis':packet['scan_freshness_basis']})
            except (TimeoutError,ValueError) as exc:
                _dump({'mode':'observe','commands_sent':False,'error':str(exc)})
                time.sleep(.05)
    finally:
        if record is not None: record.close()
        if subscriber is not None: subscriber.close()
        if ws is not None: ws.close()
    return 0

def replay(cfg,path):
    from .geometry import WallDetector
    from .control import SideWallControl
    from .predictive_control import PredictiveSideWallControl
    from .scans import points_from_packet
    detector=WallDetector(cfg['side_wall'],cfg['compute_backend']);control=SideWallControl(cfg['side_wall'],cfg['entry_direction'])
    predictive_control=PredictiveSideWallControl(cfg['side_wall'],cfg['entry_direction'])
    with Path(path).open(encoding='utf-8-sig') as handle:
        for index,line in enumerate(handle):
            if not line.strip(): continue
            row=json.loads(line)
            stamp=float(row['timestamp']);now=float(row.get('now',stamp))
            walls=detector.estimate(row['points'] if 'points' in row else points_from_packet(row['packet']),
                                    frame_id=str(row.get('frame_id',index)),timestamp=stamp)
            direction=row.get('direction',cfg['entry_direction'])
            predictive=cfg.get('pre_entry_centering_enabled',True) and row.get('controller_pose',row.get('wheel_pose')) is not None
            chosen=predictive_control if predictive else control
            decision=chosen.step(walls,now=now,yaw=float(row.get('yaw',0)),progress=float(row.get('progress',0)),
                direction=direction,phase=row.get('phase','entry'),scan_ok=row.get('scan_ok',True),fault=row.get('fault',''),
                **({'pose':row.get('controller_pose',row.get('wheel_pose')),'laser_offset':row.get('packet',{}).get('laser_offset')} if predictive else {}))
            _dump({'mode':'replay','commands_sent':False,'compute':detector.compute_info,'walls':walls.as_dict(),'preview':decision.as_dict(),
                   'preview_algorithm':'predictive' if predictive else 'legacy_without_wheel_history_or_disabled'})
    return 0

def _wait_for_global_restore(session_path, batch_id, local_map, global_map):
    print('[恢复确认] 会话：%s\n[恢复确认] 本批次：%s\n[恢复确认] 当前局部图：%s\n[恢复确认] 目标全局图：%s' %
          (Path(session_path).resolve(), batch_id, local_map, global_map), flush=True)
    input('[恢复确认] 请手动将车辆移至车厢外、原全局图覆盖区域，停稳并检查局部定位；按回车切回全局图，Ctrl+C取消：')


def run_mapping(cfg,args,*,hardware_factory=None):
    from DynamicMapping3D.session import WaitingForReturn
    from .service import MappingOperationError,run_operation
    def confirm(label):
        input('[段间确认] '+label+'，回车继续；Ctrl+C停止。')
    try:
        expected_batch_id = None
        if getattr(args, 'confirm_before_global_restore', False) and args.stage == 'restore-global':
            from .map_session import Session
            from .rigid_transform import require_relation
            session_path = Path(cfg['session']).resolve()
            if not session_path.is_file():
                raise ValueError('找不到指定会话，无法确认恢复原全局图')
            session = Session.load(session_path)
            require_relation(session)
            if (session.phase not in ('LOCALIZED', 'AT_LOCAL_S')
                    or (session.head_mapping.get('initialization') or {}).get('command_accepted') is not True
                    or session.head_mapping.get('global_initialization')
                    or not session.local_map or not session.global_map
                    or session.local_map == session.global_map):
                raise ValueError('会话不满足全局恢复条件，请核对本批地图和初始化记录')
            saved_url = (session.head_mapping.get('api_environment') or {}).get('websocket_url')
            if saved_url and saved_url != cfg['websocket_url']:
                raise ValueError('控制器地址与本批次记录不一致')
            expected_batch_id = session.batch_id
            _wait_for_global_restore(session_path, session.batch_id, session.local_map, session.global_map)
        result = run_operation(cfg,args.stage,
            config_path=getattr(args,'config',None),
            expected_batch_id=expected_batch_id,
            switch_after_save=getattr(args,'switch_after_save',False),
            confirm=confirm if getattr(args,'confirm_segments',False) else None,
            global_localization_confirmed=getattr(args,'confirm_global_localization',False),
            viewer=args.stage!='delete-map',verbose=getattr(args,'verbose',False),
            hardware_factory=hardware_factory)
        if getattr(args, 'confirm_before_global_restore', False) and args.stage == 'create-map':
            if (not getattr(args, 'switch_after_save', False) or not result.initialization_accepted
                    or not result.batch_id or not result.local_map or not result.global_map):
                raise ValueError('局部地图初始化尚未受理，不能进入全局恢复确认')
            # run_operation has closed hardware and released its controller lock.
            # The operator may now move manually; restore opens fresh hardware and
            # obtains the actual local pose only after the confirmation.
            _wait_for_global_restore(result.session_path, result.batch_id, result.local_map, result.global_map)
            run_operation(cfg, 'restore-global', config_path=getattr(args,'config',None),
                expected_batch_id=result.batch_id, viewer=True, verbose=getattr(args,'verbose',False),
                hardware_factory=hardware_factory)
        return 0
    except KeyboardInterrupt:
        return 130
    except MappingOperationError as exc:
        print('[失败] '+str(exc),file=sys.stderr,flush=True)
        return 3 if isinstance(exc.cause,WaitingForReturn) else 1

def main(argv=None, *, hardware_factory=None):
    parser=argparse.ArgumentParser(description='DynamicMapping3D头顶雷达建图与六参数双向切图；不自动搬货或删图')
    parser.add_argument('--compute-backend',choices=('python','cpp'),help='geometry implementation; explicit Python rollback')
    parser.add_argument('--config',help='本实验独立JSON配置')
    parser.add_argument('--mode',choices=('observe','control'))
    parser.add_argument('--stage',choices=('motion-test','stationary-test','create-map','switch-map',
                                         'restore-global','delete-map','transform-preview','status'))
    parser.add_argument('--switch-after-save',action='store_true',help='create-map保存后接着切换新图并初始化定位')
    parser.add_argument('--real',action='store_true',help='显式启用实车运动或地图修改阶段')
    parser.add_argument('--replay',help='JSONL离线回放，永不下发速度')
    parser.add_argument('--record-scans',help='观察模式将原始头顶雷达帧保存为JSONL；不覆盖已有文件')
    parser.add_argument('--duration',type=float,default=30,help='观察秒数，默认30')
    parser.add_argument('--session',help='独立会话文件')
    parser.add_argument('--viewer-port',type=int,help='独立只读网页端口，默认8766')
    parser.add_argument('--log-dir',help='独立运行日志目录')
    parser.add_argument('--confirm-segments',action='store_true',help='建图段间确认；motion-test始终在A点确认')
    parser.add_argument('--confirm-before-global-restore',action='store_true',help='恢复全局图前等待人工挪车和回车确认')
    parser.add_argument('--confirm-global-localization',action='store_true',help='人工确认全局定位正确后允许清理本批局部地图')
    parser.add_argument('--verbose',action='store_true')
    parser.add_argument('--startup-worker',help=argparse.SUPPRESS)
    parser.add_argument('--output',help=argparse.SUPPRESS)
    args=parser.parse_args(argv)
    try:
        if args.startup_worker:
            from .startup import worker
            if not args.output: raise ValueError('startup worker requires output')
            worker(args.startup_worker,args.output);return 0
        if argv == []:
            parser.print_help();return 0
        cfg=load(args.config)
        for key in ('mode','session','log_dir'):
            if getattr(args,key): cfg[key]=getattr(args,key)
        if args.switch_after_save and args.stage!='create-map':
            raise ValueError('--switch-after-save is only supported with create-map')
        if args.confirm_global_localization and args.stage!='delete-map':
            raise ValueError('--confirm-global-localization is only supported with delete-map')
        if args.confirm_before_global_restore and not (
                args.stage == 'restore-global' or (args.stage == 'create-map' and args.switch_after_save)):
            raise ValueError('--confirm-before-global-restore requires restore-global or create-map --switch-after-save')
        if args.stage in ('transform-preview','status'):
            if args.replay or args.record_scans:
                raise ValueError('transform-preview only reads the mapping session')
            from .map_session import Session,preview
            session=Session.load(cfg['session'])
            _dump(preview(session) if args.stage=='transform-preview' else
                  dict(batch_id=session.batch_id,phase=session.phase,global_map=session.global_map,
                       local_map=session.local_map,head_mapping=session.head_mapping))
            return 0
        from . import compute
        if args.compute_backend:cfg['compute_backend']=args.compute_backend
        compute.preflight(cfg['compute_backend'])
        compute._selected.set(cfg['compute_backend'])
        if args.viewer_port is not None:
            if not 1<=args.viewer_port<=65535: raise ValueError('invalid viewer port')
            cfg['viewer_port']=args.viewer_port
        if args.record_scans and (args.replay or args.stage):
            raise ValueError('--record-scans is only supported in observation mode')
        if args.replay: return replay(cfg,args.replay)
        if args.stage:
            if cfg['mode']!='control' or not args.real:
                raise ValueError('motion and mapping stages require --mode control --real')
            if args.stage=='motion-test':
                from .motion import run_motion_test
                return run_motion_test(cfg,args)
            return run_mapping(cfg,args,hardware_factory=hardware_factory)
        if cfg['mode']=='control': raise ValueError('select an explicit --stage for control')
        import math
        if not math.isfinite(args.duration) or args.duration<=0: raise ValueError('duration must be positive')
        return observe(cfg,duration=args.duration,record_scans=args.record_scans)
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        print('[未启动/已停止] '+str(exc),file=sys.stderr,flush=True)
        return 1

if __name__=='__main__': raise SystemExit(main())
