"""Explicit independent entry point. No stage/help/status path starts a device."""
import argparse
import json
import sys
from pathlib import Path
from .config import load

STAGES = ("status","stationary-test","create-map","switch-map","run-six",
          "return-start","restore-global","delete-map","full","transform-preview","resolve-frame")
STAGE_LABELS = dict(zip(STAGES,("查看状态","原地测试","运动建图","新图定位","六箱作业",
                               "返回起点","恢复全局图","删除临时图","完整流程","坐标预览","解析最终坐标证据")))
PHASE_LABELS = {
    "NEW":"尚未开始", "GLOBAL_RECORDED":"已记录全局起点", "MAPPING":"正在建图",
    "MAP_SAVED":"地图已保存", "SWITCHING_LOCAL":"正在启动局部定位", "LOCALIZED":"局部定位已确认",
    "WORKING":"六箱作业中", "BOXES_DONE":"六箱已完成", "RETURN_TO_P":"正在返回过渡点P",
    "RETURN_TO_S":"正在返回局部起点S", "AT_LOCAL_S":"已确认回到局部S",
    "RESTORING_GLOBAL":"正在恢复全局定位", "GLOBAL_RESTORED":"全局定位已恢复",
    "COMPLETED":"本批次已结束", "WAITING_RETURN":"等待回位确认", "FAILED":"执行失败，保留现场",
    "WAITING_FRAME":"等待坐标或E连续性核对",
}


def status(cfg):
    """Local files only: do not poll a controller or replay old errors."""
    from .session import Session
    path = Path(cfg["session"])
    latest = Path(cfg["log_dir"])/"latest.json"
    print("[状态文件] "+str(path))
    if path.is_file():
        s = Session.load(path)
        print("[批次] "+s.batch_id+"；"+PHASE_LABELS.get(s.phase,s.phase))
        print("[地图] 原全局："+str(s.global_map)+"；临时局部："+str(s.local_map))
        print("[作业进度] 已完成 %s / 6 箱" % s.boxes_completed)
        if s.handoff:
            labels = {"send_intent":"已登记发送，需现场核对", "waiting":"等待同门回复",
                      "completed":"已收到回复并核对实时位姿", "failed":"交接失败，需现场核对"}
            print("[交接] 第 %s 箱：%s" % (s.handoff["cycle"], labels[s.handoff["state"]]))
        if s.error: print("[待处理] "+s.error)
        if s.coordinate_sync:
            print("[坐标同步] "+str(s.coordinate_sync.get("status"))+"；精度未独立验证")
            if s.coordinate_sync.get("candidate_id"):
                print("[候选ID] "+s.coordinate_sync["candidate_id"])
    else:
        print("[状态] 尚无本模块批次。")
    if latest.is_file():
        last = json.loads(latest.read_text(encoding="utf-8"))
        if last.get("owner") == "DynamicMapping3D" and last.get("session") == str(path):
            result={"running":"运行中","waiting":"等待确认","failed":"失败",
                    "passed":"通过","stage_completed":"阶段完成"}.get(last.get("result"),"未知")
            print("[最近运行] "+result+"；详细日志："+str(last.get("detail_log")))
    return 0


def coordinate_files_stage(stage, session, cfg):
    """Explicit local-only operations; no Journal, Hardware, ROS or socket."""
    from . import coordinate_sync as sync
    from .map_transform import pose2
    from .locking import RunLock
    if session.coordinate_sync is None:
        raise ValueError("本批次没有坐标同步记录")
    if stage == "transform-preview":
        print("[坐标预览] 仅本地文件，未连接车辆；数学残差不代表实际精度。")
        print(json.dumps(sync.observation_summary(session.coordinate_sync),ensure_ascii=False,indent=2))
        return 0
    sync.check_mode(session,cfg)
    if session.phase not in ("MAP_SAVED","WAITING_FRAME"):
        raise ValueError("仅保存后等待坐标阶段允许解析证据，不能改写作业中的变换")
    with RunLock(cfg["websocket_url"]):
        try:
            record = sync.resolve_record(session.coordinate_sync,cfg)
        except (sync.WaitingForFrame,ValueError,KeyError,TypeError) as exc:
            session.phase="WAITING_FRAME";session.error=str(exc);session.save(cfg["session"])
            print("[等待] "+str(exc))
            return 3
        session.coordinate_sync=record
        session.local_s,session.local_e=pose2(record["S_L"]),pose2(record["E_L"])
        session.phase=session.last_good_phase="MAP_SAVED"
        session.error=None
        session.save(cfg["session"])
    print("[坐标] 本批次坐标记录已解析，点位副本已生成；未切图、未初始化。")
    print("[下一步] switch-map仍会实时检查车辆未离开E。精度未独立验证。")
    return 0


def main(argv=None, *, hardware_factory=None):
    if hasattr(sys.stdout,"reconfigure") and not sys.stdout.isatty():
        sys.stdout.reconfigure(encoding="utf-8")
    raw = list(sys.argv[1:] if argv is None else argv)
    selector = argparse.ArgumentParser(add_help=False)
    selector.add_argument('--profile', choices=('legacy', 'head-lidar'), default='legacy')
    selected, remaining = selector.parse_known_args(raw)
    if selected.profile == 'head-lidar':
        from .head_lidar.main import main as head_main
        return head_main(remaining, hardware_factory=hardware_factory)
    parser = argparse.ArgumentParser(description="独立三维建图、六箱作业和回位切图；默认不控制车辆")
    parser.add_argument('--profile', choices=('legacy', 'head-lidar'), default='legacy',
                        help='head-lidar为头顶雷达S→A→S建图及六参数双向切图')
    parser.add_argument("websocket_url",nargs="?")
    parser.add_argument("--stage",choices=STAGES)
    parser.add_argument("--config",help="本模块独立JSON配置")
    parser.add_argument("--session",help="本模块独立session，不能指向旧模式session")
    parser.add_argument("--log-dir",help="本模块独立日志目录")
    parser.add_argument("--confirm-segments",action="store_true",help="建图及返程各段停车后人工回车继续")
    parser.add_argument("--verbose",action="store_true",help="显示详细协议；默认只显示阶段与结果")
    parser.add_argument("--frame-evidence",help="经确认的本批次最终坐标证据JSON；不自动确认SSE归属")
    args = parser.parse_args(argv)
    if not args.stage:
        parser.print_help()
        return 0
    try:
        cfg = load(args.config)
        for key in ("session","log_dir","websocket_url"):
            value = getattr(args,key,None)
            if value: cfg[key] = value
        if args.frame_evidence: cfg["coordinate_sync"]["evidence_file"]=args.frame_evidence
        if args.stage == "status": return status(cfg)
        from .session import Session,WaitingForReturn
        from .journal import Journal
        from .workflow import Workflow
        from .locking import RunLock,check_legacy_processes
        target = Path(cfg["session"])
        session = Session.load(target) if target.is_file() else Session()
        if args.stage in ("transform-preview","resolve-frame"):
            return coordinate_files_stage(args.stage,session,cfg)
        from .coordinate_sync import check_mode
        check_mode(session,cfg)
        if not target.is_file() and args.stage not in ("full","create-map","stationary-test"):
            raise ValueError("找不到本模块session，请先执行create-map或stationary-test")
        fresh = args.stage in ("create-map","stationary-test","full")
        with RunLock(cfg["websocket_url"]):
            check_legacy_processes()
            if fresh and session.phase == "COMPLETED":
                history = target.parent/"history"
                history.mkdir(parents=True,exist_ok=True)
                target.replace(history/(session.batch_id+".json"))
                session = Session()
            if fresh and session.phase != "NEW":
                raise ValueError("现有批次未结束，不能覆盖；请继续该批次或使用新的session路径")
            journal = Journal(cfg["log_dir"],verbose=args.verbose)
            hardware = workflow = None
            try:
                journal.say("[独立模式] 当前阶段："+STAGE_LABELS[args.stage]+"；批次："+session.batch_id[:8])
                journal.say("[日志] "+str(journal.log_dir/(journal.run_id+".jsonl")))
                if hardware_factory is None:
                    from .adapters import Hardware
                    hardware_factory = Hardware
                hardware = hardware_factory(cfg,journal,stationary=args.stage == "stationary-test" or session.stationary)
                def confirm(text):
                    journal.say("[段间确认] "+text+"。按回车继续；Ctrl+C中止。")
                    input()
                workflow = Workflow(hardware,cfg,journal,session=session,
                                    confirm=confirm if args.confirm_segments else None)
                workflow.execute(args.stage)
                workflow.save()
                journal.update(current_issue=None,session=cfg["session"],phase=workflow.s.phase)
                journal.finish("passed" if args.stage in ("full","stationary-test") else "stage_completed")
                journal.say("[通过] "+STAGE_LABELS[args.stage]+"已完成。当前状态："+PHASE_LABELS[workflow.s.phase])
                return 0
            except WaitingForReturn as exc:
                from .coordinate_sync import WaitingForFrame
                if isinstance(exc,WaitingForFrame) and workflow is not None:
                    workflow.s.phase="WAITING_FRAME";workflow.s.error=str(exc);workflow.save()
                journal.update(result="waiting",current_issue=str(exc),session=cfg["session"])
                journal.finish("waiting")
                journal.say("[等待] "+str(exc)+"；进度已保存，未启动后续作业。")
                return 3
            except BaseException as exc:
                journal.record_exception(exc,phase=args.stage)
                if workflow is not None:
                    workflow.failure(exc)
                journal.update(result="failed",current_issue=str(exc),session=cfg["session"])
                journal.finish("failed")
                journal.say("[失败] "+(str(exc) or type(exc).__name__)[:240])
                return 130 if isinstance(exc,KeyboardInterrupt) else 1
            finally:
                if hardware is not None: hardware.close()
                journal.close()
    except (ValueError,RuntimeError,OSError) as exc:
        print("[未启动] "+str(exc))
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
