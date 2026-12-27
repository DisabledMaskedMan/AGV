"""Capture carriage geometry after final-map localization; no vehicle motion."""
import json
from pathlib import Path


def planning_relation(session):
    """New batches use S anchors; retain explicit registered historical batches."""
    from .saved_frame import plan_relation,require_final,digest
    from .rigid_transform import require_relation
    meta=session.head_mapping
    policy=meta.get('final_frame_policy')
    if policy is None:
        final=require_final(session)
        if final is None:
            raise ValueError('缺少已验证的最终地图变换，旧批次不能自动改用S点关系')
        return final
    if (policy!='s_anchor_no_registration_v1' or meta.get('local_plan_mode')!='saved_map_scan'
            or meta.get('final_frame_required') is not False or meta.get('final_frame_relation') is not None):
        raise ValueError('本批次无配准坐标策略与模式或变换记录不一致')
    require_relation(session)
    transform=plan_relation(session)
    projection=meta.get('saved_map_scan_projection') or {}
    if (projection.get('batch_id')!=session.batch_id or projection.get('local_map')!=session.local_map
            or not projection.get('digest')):
        raise ValueError('缺少本批次最终局部栅格快照')
    return dict(transform,coordinate_policy=policy,target_projection_digest=projection['digest'],
                integrity_digest=digest(dict(transform,projection=projection)))


def capture_projection(session,hardware,session_path):
    """Read only the final local raster for review; never register map geometry."""
    from .saved_frame import checked_projection,digest
    from .startup import validate_saved_map_status
    if session.phase!='LOCALIZED':
        raise RuntimeError('局部地图尚未初始化，禁止采集最终栅格')
    before=hardware._pose_guard()
    validate_saved_map_status(hardware._status(),session.local_map)
    if not hardware.stopped():raise RuntimeError('读取最终栅格前车辆未停稳')
    response=hardware.client.get_map_data(session.local_map)
    data,_,_=checked_projection(response,session.local_map)
    hardware._same_pose(before)
    validate_saved_map_status(hardware._status(),session.local_map)
    if not hardware.stopped():raise RuntimeError('读取最终栅格期间车辆未停稳')
    directory=Path(session_path).resolve().parent/'saved_map_scan'
    directory.mkdir(parents=True,exist_ok=True)
    path=directory/'local_projection.json'
    path.write_text(json.dumps(response,ensure_ascii=False),encoding='utf-8')
    session.head_mapping['saved_map_scan_projection']=dict(batch_id=session.batch_id,
        local_map=session.local_map,path=str(path),digest=digest(data))
    session.save(session_path)


def require_ready(session):
    meta=session.head_mapping
    init=meta.get('initialization') or {}
    feedback=meta.get('initialization_feedback') or {}
    returned=meta.get('saved_map_scan_return') or {}
    if (session.phase!='LOCALIZED' or init.get('command_accepted') is not True
            or feedback.get('map_name')!=session.local_map or feedback.get('statuCode') not in (6,'6')
            or feedback.get('stationary_safe') is not True or feedback.get('feedback_stable') is not True):
        raise RuntimeError('最终局部地图初始化或定位稳定窗口尚未通过，禁止复扫')
    if returned.get('saved_s_return',{}).get('accepted') is not True:
        raise RuntimeError('缺少本批次C→S实际停车确认，禁止复扫')
    planning_relation(session)


def validate_snapshot(session,snapshot):
    from FirstAutoTestV8.core.batch_plan import verify
    verify(snapshot)
    frame=snapshot.get('local_frame') or {}
    expected=dict(batch_id=session.batch_id,global_map=session.global_map,local_map=session.local_map,
        frame='final_local_map',pose_epoch=session.head_mapping.get('pose_epoch'),
        pose_source='controller_table_0x100')
    if (type(frame.get('pose_epoch')) is not int or frame['pose_epoch']<0
            or snapshot.get('purpose')!='saved_map_scan' or not frame.get('run_id')
            or any(frame.get(k)!=v for k,v in expected.items())
            or not snapshot.get('scan_capture_path') or not snapshot.get('scan_result')
            or snapshot.get('scan_guard',{}).get('stationary') is not True):
        raise ValueError('最终局部复扫记录与本批次地图、位姿代次或采集来源不一致')
    return snapshot


def capture_saved_map_scan(session,hardware,session_path,journal):
    """One attempt per batch; failure retains intent/capture and cannot fall back."""
    from .startup import prepare_saved_map_scan,validate_saved_map_status
    from FirstAutoTestV8.core.batch_plan import sealed
    require_ready(session)
    meta=session.head_mapping
    if meta.get('saved_map_scan_attempt'):
        raise RuntimeError('本批次已有最终局部图复扫尝试，不自动重试')
    epoch=meta.get('pose_epoch')
    before=hardware._pose_guard()
    def health():
        if meta.get('pose_epoch')!=epoch:
            raise RuntimeError('最终局部图复扫期间位姿代次改变')
        validate_saved_map_status(hardware._status(),session.local_map)
        if not hardware.stopped():raise RuntimeError('最终局部图复扫期间车辆未停稳')
        hardware._same_pose(before)
    health()
    attempt=dict(state='started',batch_id=session.batch_id,pose_epoch=epoch,guard=before)
    meta['saved_map_scan_attempt']=attempt
    session.save(session_path)
    journal.say('[最终局部图复扫] 已在S附近完成切图及稳定检查；静止采集，不执行对正或货叉动作。')
    try:
        result=prepare_saved_map_scan(dict(hardware.experiment,session=str(session_path),
            anchor_position_span_m=hardware.cfg.get('anchor_position_span_m',.02),
            anchor_yaw_span_deg=hardware.cfg.get('anchor_yaw_span_deg',.5)),hardware.mapping_config,
            batch_id=session.batch_id,global_map=session.global_map,local_map=session.local_map,
            pose_epoch=epoch,health=health)
        health()
        snapshot=sealed(result)
        validate_snapshot(session,snapshot)
        meta['saved_map_scan_snapshot']=snapshot
        attempt.update(state='completed',run_id=snapshot['local_frame']['run_id'])
        session.save(session_path)
        journal.record_event('saved_map_scan_completed',local_frame=snapshot['local_frame'],
            scan_pose=snapshot['scan_result']['scan_pose'],capture=snapshot['scan_capture_path'])
        return snapshot
    except BaseException as exc:
        attempt.update(state='failed',error=str(exc) or type(exc).__name__)
        session.save(session_path)
        raise


def render_review(session,plan,session_path):
    """Original final-map raster, thin overlays and separate close-up; no map edits."""
    import math
    import numpy as np
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt
    from .saved_frame import checked_projection,digest
    directory=Path(session_path).resolve().parent
    projection_path=(directory/'saved_map_scan/local_projection.json' if plan.get('schema_version')==4
                     else directory/'map_registration/local_projection.json')
    response=json.loads(projection_path.read_text(encoding='utf-8'))
    data,pixels,_=checked_projection(response,session.local_map)
    expected=plan['transform'].get('target_projection_digest')
    if expected is not None and digest(data)!=expected:
        raise ValueError('复扫对比图的最终局部栅格快照已改变')
    target=directory/'review';target.mkdir(exist_ok=True)
    lo=np.array([data['offx'],data['offy']],float)
    hi=lo+np.array([data['width'],data['height']])*data['resolution']
    selected=plan['scan'];comparison=plan['registration_comparison']['scan']
    def draw(ax,limits):
        ax.imshow(pixels,cmap='gray',vmin=0,vmax=255,origin='upper',
            extent=(lo[0],hi[0],lo[1],hi[1]),interpolation='nearest')
        xmin,xmax,ymin,ymax=limits
        comparison_label=plan['registration_comparison']['mode']+' comparison'
        for scan,color,label in ((comparison,'#d16b12',comparison_label),
                                  (selected,'#168b42','saved-map scan (selected)')):
            for key in ('front','side'):
                a,b,c=scan['wall_reference'][key]
                if abs(b)>abs(a):
                    x=np.array([xmin,xmax]);y=-(a*x+c)/b
                else:
                    y=np.array([ymin,ymax]);x=-(b*y+c)/a
                ax.plot(x,y,color=color,lw=.75)
            ax.plot(*scan['front_left'],marker='+',ms=4,mew=.8,color=color,label=label)
        for tasks,color in ((plan['registration_comparison']['tasks'],'#d16b12'),(plan['tasks'],'#168b42')):
            for task in tasks:
                x,y,_=task['point_20'];ax.plot(x,y,'.',ms=2.5,color=color)
                if color=='#168b42':ax.annotate(str(task['box_index']),(x,y),xytext=(3,3),textcoords='offset points',fontsize=6)
        ax.plot(*plan['first_handoff_pose'][:2],marker='x',color='#3066be',ms=3,mew=.7,label='first handoff 29')
        ax.set(xlim=(xmin,xmax),ylim=(ymin,ymax),xlabel='Final local X (m)',ylabel='Final local Y (m)')
        ax.set_aspect('equal');ax.legend(fontsize=6,loc='best');ax.grid(False)
        ax.ticklabel_format(useOffset=False,style='plain')
    corner=np.asarray(selected['front_left']);yaw=selected['carriage_angle']
    axis=np.array([math.cos(yaw),math.sin(yaw)])
    wall_end=corner+axis*selected['carriage_length']
    points=np.asarray([corner,wall_end,*[t['point_20'][:2] for t in plan['tasks']]])
    mn=points.min(axis=0)-.7;mx=points.max(axis=0)+.7
    fig,axes=plt.subplots(1,2,figsize=(13,6))
    draw(axes[0],(mn[0],mx[0],mn[1],mx[1]))
    draw(axes[1],(corner[0]-.8,corner[0]+.8,corner[1]-.65,corner[1]+.65))
    axes[0].set_title('Carriage walls and six targets');axes[1].set_title('Front-left corner close-up')
    fig.suptitle(f"{session.local_map} | saved_map_scan | local corner ({corner[0]:.4f}, {corner[1]:.4f})")
    fig.text(.01,.01,f"Raster: {data['resolution']:.3f} m/cell. Stable localization does not prove absolute accuracy.",fontsize=8)
    fig.tight_layout(rect=(0,.03,1,.94))
    output=target/(session.local_map+'_saved_map_scan_fit.png');fig.savefig(output,dpi=180);plt.close(fig)
    fig,ax=plt.subplots(figsize=(10,10));draw(ax,(lo[0],hi[0],lo[1],hi[1]))
    ax.set_title(session.local_map+' | final local raster | saved_map_scan')
    full=target/(session.local_map+'_saved_map_scan_full.png');fig.tight_layout();fig.savefig(full,dpi=150);plt.close(fig)
    metrics=dict(map_name=session.local_map,mode=plan['mode'],local_corner=selected['front_left'],
        comparison=plan['comparison'],first_handoff_pose=plan['first_handoff_pose'],
        exit_scan_pose=plan['exit_scan_pose'],exit_section_yaw=plan['exit_section_yaw'])
    (target/'saved_map_scan_metrics.json').write_text(json.dumps(metrics,ensure_ascii=False,indent=2),encoding='utf-8')
    session.head_mapping['saved_map_scan_review_png']=str(output)
    session.head_mapping['saved_map_scan_full_png']=str(full)
    return str(output)
