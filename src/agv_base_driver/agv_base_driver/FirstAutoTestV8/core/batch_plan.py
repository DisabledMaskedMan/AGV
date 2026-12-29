"""Frozen global six-box planning and one-time SE(2) map conversion; no devices."""
import copy
from dataclasses import asdict, replace
import hashlib
import json
import math
from pathlib import Path
import numpy as np
from .models import CarriageScanResult, BoxTask
from .box_geometry import layout_algorithm
from .six_box import SixBoxMapContext, SixBoxReturnGoals


def digest(value):
    return hashlib.sha256(json.dumps(value,sort_keys=True,ensure_ascii=True,allow_nan=False).encode()).hexdigest()


def sealed(value):
    value=json.loads(json.dumps(value,default=lambda x:x.tolist() if hasattr(x,'tolist') else str(x),allow_nan=False))
    value['integrity_digest']=digest(value)
    return value


def verify(value):
    data={k:v for k,v in value.items() if k!='integrity_digest'}
    if value.get('integrity_digest')!=digest(data):raise ValueError('planning snapshot integrity mismatch')
    return value


def freeze_global(scan, map_name, config, diagnostics, capture_path, *, scan_run_id=None):
    from ..workflows.turnaround import prepare_placement_tasks
    from .wall_anchor import point_at_wall_distances
    if not map_name or map_name.startswith('dm3d_'):raise ValueError('planning requires original global map')
    raw=asdict(scan)
    xy=point_at_wall_distances(scan.wall_reference,config['point20_base']['前后偏移'],config['point20_base']['横向偏移'])
    scan=replace(scan,point_20=(*xy,scan.point_20[2]))
    tasks=prepare_placement_tasks(scan,confirmation_mode=config['point_4_confirmation_mode'],wall_anchored=True,
        diagnostics=diagnostics, planning_config=config)
    if layout_algorithm(config)==2:
        scan=replace(scan,point_20=tasks[0].point_20)
    context=SixBoxMapContext(map_name=map_name)
    goals=SixBoxReturnGoals.from_global_config(config,context)
    return sealed(dict(schema_version=1,frame='global_map',map_name=map_name,raw_scan=raw,
        scan=asdict(scan),tasks=[asdict(t) for t in tasks],return_goals=goals.poses,
        diagnostics=copy.deepcopy(diagnostics),scan_capture_path=capture_path,
        scan_run_id=scan_run_id or str(capture_path),
        config_source='FirstAutoTestV8.config.CONFIG',planning_config=copy.deepcopy(config)))


def transform_plan(source, session, *, transform_override=None):
    from DynamicMapping3D.head_lidar.saved_frame import plan_relation
    from DynamicMapping3D.head_lidar.rigid_transform import require_relation
    verify(source);require_relation(session)
    if source.get('schema_version')!=1 or source.get('frame')!='global_map' or source.get('map_name')!=session.global_map:
        raise ValueError('source plan must belong to original global map; no double conversion')
    if not all(source.get(k) for k in ('config_source','planning_config','scan_run_id','scan_capture_path')):
        raise ValueError('source plan lacks configuration or scan provenance')
    scan_run_id=(session.head_mapping.get('alignment_completion') or {}).get('run_id')
    if scan_run_id and source['scan_run_id']!=scan_run_id:
        raise ValueError('source plan belongs to another startup scan')
    transform=transform_override or plan_relation(session)
    matrix=np.asarray(transform['T_local_global'],float);rotation=matrix[:2,:2];translation=matrix[:2,2]
    def point(p):return tuple(map(float,rotation@np.asarray(p,float)+translation))
    def pose(p):
        a=float(p[2])+transform['yaw_offset_rad']
        return (*point(p[:2]),math.atan2(math.sin(a),math.cos(a)))
    scan=copy.deepcopy(source['scan'])
    for k in ('point_20','scan_pose'):scan[k]=pose(scan[k])
    scan['front_left']=point(scan['front_left'])
    a=scan['carriage_angle']+transform['yaw_offset_rad'];scan['carriage_angle']=math.atan2(math.sin(a),math.cos(a))
    ref=scan['wall_reference']
    for k in ('front','side'):
        line=ref[k];normal=rotation@np.asarray(line[:2],float)
        ref[k]=[*map(float,normal),float(line[2]-normal@translation)]
    for k in ('raw_model_corner',):
        if k in ref:ref[k]=point(ref[k])
    if 'side_frame_lines' in ref:
        ref['side_frame_lines']=[[*map(float,rotation@np.asarray(l[:2])),float(l[2]-(rotation@np.asarray(l[:2]))@translation)] for l in ref['side_frame_lines']]
    tasks=copy.deepcopy(source['tasks'])
    if [t['box_index'] for t in tasks]!=list(range(1,7)):raise ValueError('six ordered boxes required')
    for task in tasks:
        for k in ('point_16','point_17','point_18','point_20','point_15'):
            if task.get(k) is not None:task[k]=pose(task[k])
    anchor_id=digest(transform)
    context=SixBoxMapContext('batch_map',session.local_map,session.batch_id,anchor_id)
    goals=SixBoxReturnGoals(context,tuple(pose(p) for p in source['return_goals']))
    return sealed(dict(schema_version=1,source=source,frame='batch_map',context=asdict(context),
        transform=transform,scan=scan,tasks=tasks,return_goals=goals.poses))


def persist_plan(session, session_path):
    source=session.head_mapping.get('global_planning_snapshot')
    if source is None:raise ValueError('batch has no frozen global planning snapshot')
    mode=session.head_mapping.get('local_plan_mode','saved_map_registration')
    if mode=='saved_map_scan':
        plan=build_saved_map_scan_plan(source,session)
    elif mode=='mapping_scan':
        plan=transform_mapping_scan_plan(source,session)
    elif mode=='saved_map_registration':
        plan=transform_plan(source,session)
        plan['mode']=mode
        plan=sealed({k:v for k,v in plan.items() if k!='integrity_digest'})
    else:
        raise ValueError('unknown local plan mode: '+str(mode))
    target=Path(session_path).resolve().parent/'six_box_plan.json'
    temporary=target.with_suffix('.tmp');temporary.write_text(json.dumps(plan,ensure_ascii=False,indent=2),encoding='utf-8');temporary.replace(target)
    session.head_mapping['planning_snapshot_path']=str(target)
    from DynamicMapping3D.head_lidar.saved_frame import render_review
    if mode=='saved_map_scan':
        from DynamicMapping3D.head_lidar.saved_map_scan import render_review as render_saved_scan
        render_saved_scan(session,plan,session_path)
    elif mode=='mapping_scan':
        render_mapping_scan_review(session,plan,session_path)
    else:
        render_review(session,plan,session_path)
    return str(target)


def load_local_plan(path,session):
    plan=verify(json.loads(Path(path).read_text(encoding='utf-8')))
    if plan.get('mode')=='saved_map_scan':
        expected=build_saved_map_scan_plan(plan['source'],session)
    elif plan.get('mode')=='mapping_scan':
        expected=transform_mapping_scan_plan(plan['registration_source'],session)
    else:
        expected=transform_plan(plan['source'],session)
        if plan.get('mode')=='saved_map_registration':
            expected['mode']='saved_map_registration'
            expected=sealed({k:v for k,v in expected.items() if k!='integrity_digest'})
    if plan!=expected:raise ValueError('local plan differs from batch anchors or source')
    context=SixBoxMapContext(**plan['context'])
    scan=CarriageScanResult(**plan['scan'])
    tasks=tuple(BoxTask(**t) for t in plan['tasks'])
    goals=SixBoxReturnGoals(context,tuple(plan['return_goals']))
    return plan,context,scan,tasks,goals


def transform_mapping_scan_plan(registration_source,session):
    """Freeze direct mapping-frame scan geometry in the saved local map frame."""
    from ..workflows.turnaround import prepare_placement_tasks
    from .wall_anchor import point_at_wall_distances
    from .six_box import SixBoxMapContext,SixBoxReturnGoals
    from DynamicMapping3D.head_lidar.map_session import relation
    from DynamicMapping3D.head_lidar.saved_frame import digest as frame_digest
    mapping=session.head_mapping.get('mapping_scan_snapshot')
    if not isinstance(mapping,dict) or mapping.get('purpose')!='mapping_scan':
        raise ValueError('mapping_scan mode requires a successful stationary scan in this batch')
    frame=mapping.get('mapping_frame') or {}
    if (frame.get('global_map')!=session.global_map or frame.get('local_map')!=session.local_map
            or frame.get('pose_epoch')!=session.head_mapping.get('pose_epoch')):
        raise ValueError('mapping scan belongs to another batch or pose epoch')
    verify(registration_source)
    raw=mapping.get('scan_result')
    if not isinstance(raw,dict):raise ValueError('mapping scan lacks fitted carriage geometry')
    scan=CarriageScanResult(**raw)
    config=registration_source['planning_config']
    xy=point_at_wall_distances(scan.wall_reference,config['point20_base']['前后偏移'],config['point20_base']['横向偏移'])
    scan=replace(scan,point_20=(*xy,scan.point_20[2]))
    tasks=prepare_placement_tasks(scan,confirmation_mode=config['point_4_confirmation_mode'],wall_anchored=True,
        diagnostics=mapping.get('scan_diagnostics'), planning_config=config,
        template_tasks=[BoxTask(**t) for t in registration_source['tasks']])
    if layout_algorithm(config)==2:
        scan=replace(scan,point_20=tasks[0].point_20)
    transform=np.eye(3)
    angle=math.atan2(transform[1,0],transform[0,0])
    def point(p):return tuple(map(float,transform[:2,:2]@np.asarray(p,float)+transform[:2,2]))
    def pose(p):
        a=float(p[2])+angle
        return (*point(p[:2]),math.atan2(math.sin(a),math.cos(a)))
    scan_data=asdict(scan)
    for key in ('point_20','scan_pose'):scan_data[key]=pose(scan_data[key])
    scan_data['front_left']=point(scan_data['front_left'])
    scan_data['carriage_angle']=math.atan2(math.sin(scan_data['carriage_angle']+angle),math.cos(scan_data['carriage_angle']+angle))
    ref=scan_data.get('wall_reference') or {}
    for key in ('front','side'):
        line=ref.get(key)
        if line:
            normal=transform[:2,:2]@np.asarray(line[:2],float)
            ref[key]=[*map(float,normal),float(line[2]-normal@transform[:2,2])]
    if ref.get('raw_model_corner') is not None:ref['raw_model_corner']=point(ref['raw_model_corner'])
    task_data=[]
    for task in tasks:
        item=asdict(task)
        for key in ('point_16','point_17','point_18','point_20','point_15'):
            if item.get(key) is not None:item[key]=pose(item[key])
        task_data.append(item)
    global_to_local=np.asarray(relation(session.global_s,session.local_s)['T_local_global'],float)
    def global_pose(p):
        a=float(p[2])+math.atan2(global_to_local[1,0],global_to_local[0,0])
        q=global_to_local[:2,:2]@np.asarray(p[:2],float)+global_to_local[:2,2]
        return (float(q[0]),float(q[1]),math.atan2(math.sin(a),math.cos(a)))
    source_tasks=registration_source.get('tasks') or []
    # Keep the registered plan as a sealed diagnostic comparison only.
    diagnostic=session.head_mapping.get('registration_diagnostic') or {}
    if diagnostic.get('status')=='available':
        registered=transform_plan(registration_source,session,
            transform_override=dict(T_local_global=diagnostic['T_local_global'],
                yaw_offset_rad=diagnostic['yaw_offset_rad']))
        comparison_mode='saved_map_registration'
    else:
        registered=transform_plan(registration_source,session)
        comparison_mode='s_anchor_fallback_diagnostic'
    anchor_id=frame_digest(dict(mapping_run_id=frame.get('run_id'),pose_epoch=frame.get('pose_epoch'),
                                W_to_L=transform.tolist()))
    context=SixBoxMapContext('batch_map',session.local_map,session.batch_id,anchor_id)
    goals=SixBoxReturnGoals(context,tuple(global_pose(p) for p in registration_source['return_goals']))
    delta_angle=math.atan2(math.sin(scan_data['carriage_angle']-registered['scan']['carriage_angle']),
                            math.cos(scan_data['carriage_angle']-registered['scan']['carriage_angle']))
    point20_deltas=[]
    for local_task,registered_task in zip(task_data,registered['tasks']):
        dx=local_task['point_20'][0]-registered_task['point_20'][0]
        dy=local_task['point_20'][1]-registered_task['point_20'][1]
        point20_deltas.append(dict(box_index=local_task['box_index'],dx_m=dx,dy_m=dy,
                                   distance_m=math.hypot(dx,dy)))
    corner_delta=(scan_data['front_left'][0]-registered['scan']['front_left'][0],
                  scan_data['front_left'][1]-registered['scan']['front_left'][1])
    from .wall_anchor import wall_distances
    local_wall_distances=[wall_distances(scan_data.get('wall_reference'),t['point_20']) for t in task_data]
    registered_wall_distances=[wall_distances(registered['scan'].get('wall_reference'),t['point_20'])
                               for t in registered['tasks']]
    return sealed(dict(schema_version=2,mode='mapping_scan',frame='batch_map',context=asdict(context),
        mapping_scan=mapping,registration_source=registration_source,transform_W_to_L=transform.tolist(),
        scan=scan_data,tasks=task_data,return_goals=goals.poses,
        registration_comparison=dict(mode=comparison_mode,scan=registered['scan'],tasks=registered['tasks']),
        comparison=dict(corner_dx_m=corner_delta[0],corner_dy_m=corner_delta[1],
            corner_distance_m=math.hypot(*corner_delta),carriage_yaw_delta_rad=delta_angle,
            point20_deltas=point20_deltas,wall_distances_m=dict(mapping_scan=local_wall_distances,
                saved_map_registration=registered_wall_distances)),
        source_task_count=len(source_tasks)))


def render_mapping_scan_review(session,plan,session_path):
    """Show the selected local scan plan and the saved-map registration result."""
    from PIL import Image,ImageDraw
    from pathlib import Path
    import json
    directory=Path(session_path).resolve().parent/'map_registration'
    projection=directory/'local_projection.json'
    if not projection.is_file():return None
    from DynamicMapping3D.head_lidar.saved_frame import checked_projection
    response=json.loads(projection.read_text(encoding='utf-8'))
    data,pixels,_=checked_projection(response,session.local_map)
    image=Image.fromarray(pixels).convert('RGB');draw=ImageDraw.Draw(image)
    def xy(point):
        return ((float(point[0])-data['offx'])/data['resolution'],
                data['height']-(float(point[1])-data['offy'])/data['resolution'])
    def draw_walls(scan,color):
        xmin=data['offx'];xmax=xmin+data['width']*data['resolution']
        ymin=data['offy'];ymax=ymin+data['height']*data['resolution']
        for key in ('front','side'):
            line=(scan.get('wall_reference') or {}).get(key)
            if not line:continue
            a,b,c=map(float,line)
            if abs(b)>abs(a):world=((xmin,-(a*xmin+c)/b),(xmax,-(a*xmax+c)/b))
            else:world=(-(b*ymin+c)/a,ymin),(-(b*ymax+c)/a,ymax)
            draw.line((*xy(world[0]),*xy(world[1])),fill=color,width=2)
    local=plan['scan'];comparison=plan['registration_comparison']['scan']
    for name,color in (("mapping_scan","lime"),("saved_map_registration","dodgerblue")):
        scan=local if name=='mapping_scan' else comparison
        draw_walls(scan,color)
        px,py=xy(scan['front_left']);draw.line((px-7,py,px+7,py),fill=color,width=3);draw.line((px,py-7,px,py+7),fill=color,width=3)
        task_data=plan['tasks'] if name=='mapping_scan' else plan['registration_comparison']['tasks']
        for index,task in enumerate(task_data):
            qx,qy=xy(task['point_20']);r=3 if index else 5
            draw.ellipse((qx-r,qy-r,qx+r,qy+r),outline=color,width=2)
    canvas=Image.new('RGB',(image.width,max(image.height,100)),'white');canvas.paste(image,(0,100))
    text=ImageDraw.Draw(canvas)
    text.text((8,8),'Green: mapping_scan plan; blue: '+plan['registration_comparison']['mode'],fill='black')
    text.text((8,30),'Local scan corner: %.3f, %.3f'%(local['front_left'][0],local['front_left'][1]),fill='black')
    text.text((8,52),'Registration corner: %.3f, %.3f; grid %.3fm (not physical accuracy)'%
        (comparison['front_left'][0],comparison['front_left'][1],data['resolution']),fill='black')
    path=directory/'mapping_scan_review.png';canvas.save(path)
    session.head_mapping['mapping_scan_review_png']=str(path)
    return str(path)


def build_saved_map_scan_plan(source,session):
    """Scan/tasks already belong to the final local map; only external goals transform."""
    from ..workflows.turnaround import prepare_placement_tasks
    from .configuration import turnaround_pickup_pose, turnaround_return_pose
    from .wall_anchor import point_at_wall_distances,wall_distances
    from DynamicMapping3D.head_lidar.saved_map_scan import validate_snapshot,planning_relation
    final=planning_relation(session)
    registered=transform_plan(source,session,transform_override=final)
    comparison_mode=('s_anchor_transform' if final.get('coordinate_policy')=='s_anchor_no_registration_v1'
                     else 'saved_map_registration')
    if source!=session.head_mapping.get('global_planning_snapshot'):
        raise ValueError('saved-map scan source differs from this batch frozen source')
    snapshot=validate_snapshot(session,session.head_mapping.get('saved_map_scan_snapshot') or {})
    raw=CarriageScanResult(**snapshot['scan_result'])
    config=source['planning_config']
    xy=point_at_wall_distances(raw.wall_reference,config['point20_base']['前后偏移'],config['point20_base']['横向偏移'])
    # Compatibility executor argument scan_pose means exit section, never rescan pose.
    exit_pose=registered['scan']['scan_pose']
    scan=replace(raw,point_20=(*xy,raw.point_20[2]),scan_pose=exit_pose)
    tasks=[asdict(t) for t in prepare_placement_tasks(scan,
        confirmation_mode=config['point_4_confirmation_mode'],wall_anchored=True,
        diagnostics=snapshot.get('scan_diagnostics'),
        planning_config=config,template_tasks=[BoxTask(**t) for t in source['tasks']])]
    if layout_algorithm(config)==2:
        scan=replace(scan,point_20=tasks[0]['point_20'])
    matrix=np.asarray(final['T_local_global'],float)
    configured_first=config.get('first_handoff_point')
    global_29=(tuple(float(v) for v in configured_first)
               if configured_first is not None
               else turnaround_pickup_pose(1,config))
    position=matrix@[*global_29[:2],1.]
    yaw_sum=float(global_29[2])+float(final['yaw_offset_rad'])
    yaw=math.atan2(math.sin(yaw_sum),math.cos(yaw_sum))
    first=(float(position[0]),float(position[1]),yaw)
    anchor=digest(dict(final=final['integrity_digest'],scan=snapshot['integrity_digest']))
    context=SixBoxMapContext('batch_map',session.local_map,session.batch_id,anchor)
    delta=np.asarray(scan.front_left)-registered['scan']['front_left']
    dyaw=scan.carriage_angle-registered['scan']['carriage_angle']
    deltas=[]
    for a,b in zip(tasks,registered['tasks']):
        dx=a['point_20'][0]-b['point_20'][0];dy=a['point_20'][1]-b['point_20'][1]
        deltas.append(dict(box_index=a['box_index'],dx_m=dx,dy_m=dy,distance_m=math.hypot(dx,dy)))
    distances=dict(saved_map_scan=[wall_distances(scan.wall_reference,t['point_20']) for t in tasks],
        **{comparison_mode:[wall_distances(scan.wall_reference,t['point_20']) for t in registered['tasks']]})
    return sealed(dict(schema_version=(4 if comparison_mode=='s_anchor_transform' else 3),mode='saved_map_scan',frame='batch_map',context=asdict(context),
        source=source,saved_map_scan=snapshot,transform=final,scan=asdict(scan),tasks=tasks,
        first_handoff_pose=first,first_handoff_global_pose=global_29,exit_scan_pose=exit_pose,
        exit_section_yaw=registered['scan']['carriage_angle'],
        return_goals=registered['return_goals'],
        registration_comparison=dict(mode=comparison_mode,scan=registered['scan'],tasks=registered['tasks']),
        comparison=dict(corner_dx_m=float(delta[0]),corner_dy_m=float(delta[1]),corner_distance_m=float(np.linalg.norm(delta)),
            carriage_yaw_delta_rad=math.atan2(math.sin(dyaw),math.cos(dyaw)),point20_deltas=deltas,wall_distances_m=distances)))
