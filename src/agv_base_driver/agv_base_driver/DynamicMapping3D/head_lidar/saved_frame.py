"""Per-batch saved-map correspondence; no scans, motion or map modifications.

The immutable S relation maps G to mapping frame W. A registered saved-map
relation maps G to final frame L. These are deliberately separate records.
"""
import base64
import hashlib
import io
import json
import math
from pathlib import Path

import numpy as np


def digest(value):
    return hashlib.sha256(json.dumps(value,sort_keys=True,ensure_ascii=True,allow_nan=False).encode()).hexdigest()


def inverse(value):
    value=np.asarray(value,float)
    result=np.eye(3)
    result[:2,:2]=value[:2,:2].T
    result[:2,2]=-result[:2,:2]@value[:2,2]
    return result


def lift(value):
    value=np.asarray(value,float)
    result=np.eye(4)
    result[:2,:2]=value[:2,:2]
    result[:2,3]=value[:2,2]
    return result


def seal(value):
    return dict(value,integrity_digest=digest(value))


def checked_projection(response,name):
    from PIL import Image
    data=response.get('data') if isinstance(response,dict) else None
    if not isinstance(data,dict) or data.get('mapName')!=name:
        raise ValueError('saved projection map identity mismatch: '+str(name))
    for key in ('offx','offy','resolution'):
        value=data.get(key)
        if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value):
            raise ValueError('invalid projection '+key)
    if not 0<data['resolution']<=.05+1e-9:
        raise ValueError('saved projection resolution exceeds 5cm')
    for key in ('width','height'):
        if type(data.get(key)) is not int or not 1<=data[key]<=10000:
            raise ValueError('invalid projection dimensions')
    if data['width']*data['height']>20000000:
        raise ValueError('saved projection too large')
    raw=base64.b64decode(data['base64'].split(',')[-1],validate=True)
    with Image.open(io.BytesIO(raw)) as image:
        if image.size!=(data['width'],data['height']):
            raise ValueError('projection image dimensions differ')
        pixels=np.asarray(image.convert('L'))
    row,col=np.where(pixels<60)
    xy=np.column_stack((data['offx']+(col+.5)*data['resolution'],
                        data['offy']+(data['height']-row-.5)*data['resolution']))
    return data,pixels,xy


def cargo_bounds(source,matrix=None):
    scan=source['scan'];corner=np.asarray(scan['front_left']);a=scan['carriage_angle']
    axis=np.array([math.cos(a),math.sin(a)])
    across=np.array([-axis[1],axis[0]])
    vertices=np.array([corner,corner+axis*scan['carriage_length'],
                       corner+across*scan['carriage_width'],
                       corner+axis*scan['carriage_length']+across*scan['carriage_width']])
    if matrix is not None:
        vertices=vertices@matrix[:2,:2].T+matrix[:2,2]
    return vertices.min(axis=0)-1.,vertices.max(axis=0)+1.


def outside(points,bounds):
    lo,hi=bounds
    return points[np.any((points<lo)|(points>hi),axis=1)]


def _fit(source,target,angle,translation,resolution):
    from scipy.spatial import cKDTree
    tree=cKDTree(target)
    cloud=target[tree.query(target,k=9)[1]]
    centered=cloud-cloud.mean(axis=1,keepdims=True)
    values,vectors=np.linalg.eigh(np.einsum('nki,nkj->nij',centered,centered))
    normals=vectors[:,:,0]
    linear=values[:,0]/np.maximum(values[:,1],1e-9)<.1
    for iteration in range(60):
        c,s=math.cos(angle),math.sin(angle)
        rotated=source@np.array([[c,s],[-s,c]])
        transformed=rotated+translation
        distance,index=tree.query(transformed)
        keep=(distance<10*resolution)&linear[index]
        if keep.sum()<150:
            raise ValueError('not enough fixed-scene wall correspondences')
        n=normals[index[keep]]
        residual=np.einsum('ij,ij->i',n,transformed[keep]-target[index[keep]])
        weight=np.minimum(1.,1.6*resolution/np.maximum(abs(residual),1e-10))
        derivative=-n[:,0]*rotated[keep,1]+n[:,1]*rotated[keep,0]
        jacobian=np.column_stack((derivative,n))
        if np.linalg.matrix_rank(jacobian*weight[:,None])<3:
            raise ValueError('saved-map registration is underconstrained')
        step=np.linalg.lstsq(jacobian*weight[:,None],-residual*weight,rcond=None)[0]
        angle+=step[0];translation=translation+step[1:]
        if np.linalg.norm(step)<1e-8:
            break
    else:
        raise ValueError('saved-map registration did not converge')
    c,s=math.cos(angle),math.sin(angle)
    matrix=np.array([[c,-s,translation[0]],[s,c,translation[1]],[0.,0.,1.]])
    return matrix


def solve(global_response,local_response,source,initial,global_s):
    """Fit surrounding scene, reserve spatially disjoint source cells for checks."""
    from scipy.spatial import cKDTree
    gdata,_,g=checked_projection(global_response,source['map_name'])
    ldata,_,l=checked_projection(local_response,local_response['data']['mapName'])
    resolution=max(gdata['resolution'],ldata['resolution'])
    initial=np.asarray(initial,float)
    g=outside(g,cargo_bounds(source))
    l=outside(l,cargo_bounds(source,initial))
    if min(len(g),len(l))<400:
        raise ValueError('insufficient surrounding saved-map geometry')
    # Limit CPU and memory deterministically; keep occupied cells, never free rays.
    g=g[np.linspace(0,len(g)-1,min(len(g),12000),dtype=int)]
    l=l[np.linspace(0,len(l)-1,min(len(l),12000),dtype=int)]
    holdout=(np.floor(g[:,0]/2).astype(int)+np.floor(g[:,1]/2).astype(int))%3==0
    if min(holdout.sum(),(~holdout).sum())<150:
        raise ValueError('insufficient disjoint validation geometry')
    yaw=math.atan2(initial[1,0],initial[0,0])
    matrices=[_fit(g[~holdout],l,yaw+math.radians(delta),initial[:2,2].copy(),resolution)
              for delta in (-1.,0.,1.,2.)]
    matrix=matrices[1]
    for candidate in matrices:
        delta=candidate@inverse(matrix)
        if np.linalg.norm(delta[:2,2])>.03 or abs(math.atan2(delta[1,0],delta[0,0]))>math.radians(.15):
            raise ValueError('ambiguous saved-map registration across initial values')
    correction=matrix@inverse(initial)
    angle=math.atan2(correction[1,0],correction[0,0])
    if abs(angle)>math.radians(3):
        raise ValueError('saved-map yaw correction exceeds trial limit 3deg')
    start=np.array([*global_s[:2],1.])
    if np.linalg.norm((matrix@start-initial@start)[:2])>.5:
        raise ValueError('saved-map start correction exceeds trial limit 0.5m')
    validation=g[holdout]@matrix[:2,:2].T+matrix[:2,2]
    tree=cKDTree(l)
    distances,index=tree.query(validation)
    keep=distances<4*resolution
    matched=validation[keep]
    if keep.sum()<150 or keep.mean()<.5 or np.min(np.ptp(matched,axis=0))<5.:
        raise ValueError('validation geometry does not span both map axes')
    # Normals must constrain two directions; long parallel walls alone are insufficient.
    neighbours=l[tree.query(l[index[keep]],k=9)[1]]
    centered=neighbours-neighbours.mean(axis=1,keepdims=True)
    _,vectors=np.linalg.eigh(np.einsum('nki,nkj->nij',centered,centered))
    normals=vectors[:,:,0]
    directional=np.linalg.eigvalsh(normals.T@normals/len(normals))
    if directional[0]<.03:
        raise ValueError('saved-map validation has only one wall direction')
    residual=np.einsum('ij,ij->i',normals,matched-l[index[keep]])
    rms=float(np.sqrt(np.mean(residual**2)))
    p90=float(np.quantile(distances[keep],.9))
    if rms>1.25*resolution or p90>3*resolution:
        raise ValueError('held-out saved-map geometry residual too large')
    metrics=dict(resolution_m=resolution,validation_points=int(keep.sum()),
                 validation_candidates=len(validation),point_line_rms_m=rms,nearest_p90_m=p90,
                 axis_spans_m=np.ptp(matched,axis=0).tolist(),direction_eigenvalues=directional.tolist(),
                 starts=4,geometry_checks_passed=True,physical_accuracy_verified=False)
    return matrix,metrics


def require_final(session):
    meta=session.head_mapping
    record=meta.get('final_frame_relation')
    if record is None:
        if meta.get('final_frame_required'):
            raise ValueError('本批次尚未验证最终地图变换；禁止使用起点变换继续')
        return None
    from .map_session import relation
    if (record.get('schema_version')!=1 or record.get('dimensions')!='x_y_yaw'
            or record.get('integrity_digest')!=digest({k:v for k,v in record.items() if k!='integrity_digest'})
            or record.get('batch_id')!=session.batch_id or record.get('global_map')!=session.global_map
            or record.get('local_map')!=session.local_map
            or record.get('mapping_relation_digest')!=digest(relation(session.global_s,session.local_s))
            or record.get('rigid_relation_digest')!=digest(meta.get('rigid_frame_relation'))
            or record.get('metrics',{}).get('geometry_checks_passed') is not True):
        raise ValueError('最终地图变换记录与批次、地图或锚点不一致')
    matrix=np.asarray(record['T_local_global'],float)
    backwards=np.asarray(record['T_global_local'],float)
    if (matrix.shape!=(3,3) or backwards.shape!=(3,3) or not np.isfinite(matrix).all()
            or not np.isfinite(backwards).all() or not np.allclose(matrix[2],[0,0,1],atol=1e-10)
            or not np.allclose(matrix[:2,:2].T@matrix[:2,:2],np.eye(2),atol=1e-10)
            or not math.isclose(np.linalg.det(matrix[:2,:2]),1.,abs_tol=1e-10)
            or not np.allclose(inverse(matrix),backwards,atol=1e-10)
            or not math.isclose(record['yaw_offset_rad'],math.atan2(matrix[1,0],matrix[0,0]),abs_tol=1e-10)):
        raise ValueError('最终地图变换不是有效刚体关系')
    return record


def plan_relation(session):
    record=require_final(session)
    if record is not None:
        return record
    from .map_session import relation
    result=relation(session.global_s,session.local_s)
    if result!=session.head_mapping.get('frame_relation'):
        raise ValueError('planning anchors mismatch')
    return result


def local_from_mapping(session):
    record=require_final(session)
    if record is None:
        return np.eye(3)
    from .map_session import relation
    initial=relation(session.global_s,session.local_s)
    return np.asarray(record['T_local_global'])@np.asarray(initial['T_global_local'])


def capture_global(hardware, *, required=True):
    """Save the global projection for mandatory registration or diagnostics."""
    s=hardware.s
    if s.head_mapping['global_planning_snapshot'].get('diagnostics',{}).get('mode')!='fixed_model':
        raise ValueError('最终二维地图配准当前仅支持平地fixed_model六箱流程')
    if s.head_mapping.get('final_frame_inputs'):
        raise ValueError('本批次已经记录原全局地图，不重复覆盖')
    if not hardware.stopped():
        raise RuntimeError('采集原全局地图时车辆未停稳')
    response=hardware.client.get_map_data(s.global_map)
    data,_,_=checked_projection(response,s.global_map)
    directory=Path(hardware.cfg['session']).resolve().parent/'map_registration'
    directory.mkdir(parents=True,exist_ok=True)
    path=directory/'global_projection.json'
    path.write_text(json.dumps(response,ensure_ascii=False),encoding='utf-8')
    s.head_mapping['final_frame_inputs']=dict(batch_id=s.batch_id,global_map=s.global_map,
        global_projection_path=str(path),global_projection_digest=digest(data),required=bool(required))
    if required:
        s.head_mapping['final_frame_required']=True
    else:
        s.head_mapping['final_frame_required']=False
    hardware.log.record_event('final_frame_global_projection_captured',map_name=s.global_map,
        sha256=digest(data),required=bool(required))


def resolve_final(session,hardware,session_path,journal):
    """Called after save/projection/stopBuild, BEFORE any local initialization."""
    if not session.head_mapping.get('final_frame_required'):
        return
    if session.head_mapping.get('final_frame_relation'):
        require_final(session)
        return
    if not hardware.stopped():
        raise RuntimeError('最终地图配准前车辆未停稳')
    inputs=session.head_mapping['final_frame_inputs']
    if inputs['batch_id']!=session.batch_id or inputs['global_map']!=session.global_map:
        raise ValueError('原地图快照归属不一致')
    source=json.loads(Path(inputs['global_projection_path']).read_text(encoding='utf-8'))
    if digest(source['data'])!=inputs['global_projection_digest']:
        raise ValueError('原地图快照已改变')
    current_global=hardware.client.get_map_data(session.global_map)
    if digest(current_global.get('data'))!=inputs['global_projection_digest']:
        raise ValueError('建图期间原全局地图改变，禁止沿用原规划')
    target=hardware.client.get_map_data(session.local_map)
    checked_projection(target,session.local_map)
    directory=Path(session_path).resolve().parent/'map_registration'
    (directory/'local_projection.json').write_text(json.dumps(target,ensure_ascii=False),encoding='utf-8')
    from .map_session import relation
    initial=relation(session.global_s,session.local_s)
    matrix,metrics=solve(source,target,session.head_mapping['global_planning_snapshot'],
                         initial['T_local_global'],session.global_s)
    if not hardware.stopped():
        raise RuntimeError('最终地图配准期间车辆移动，未接受转换结果')
    record=seal(dict(schema_version=1,batch_id=session.batch_id,global_map=session.global_map,
        local_map=session.local_map,mapping_relation_digest=digest(initial),
        rigid_relation_digest=digest(session.head_mapping.get('rigid_frame_relation')),
        source_projection_digest=digest(source['data']),target_projection_digest=digest(target['data']),
        T_local_global=matrix.tolist(),T_global_local=inverse(matrix).tolist(),
        yaw_offset_rad=math.atan2(matrix[1,0],matrix[0,0]),dimensions='x_y_yaw',
        basis='registered_saved_projections',metrics=metrics,independently_verified=False))
    session.head_mapping['final_frame_relation']=record
    require_final(session)
    (directory/'final_frame_relation.json').write_text(json.dumps(record,ensure_ascii=False,indent=2),encoding='utf-8')
    session.save(session_path)
    journal.record_event('final_frame_relation_registered',**record)
    journal.say('[最终地图变换] 每批独立配准；yaw=%.6f°；平移=%s；独立区域RMS=%.3fm（不代表实车精度通过）'%
                (math.degrees(record['yaw_offset_rad']),matrix[:2,2].tolist(),metrics['point_line_rms_m']))


def diagnose_saved_map_registration(session,hardware,session_path):
    """Measure the current registration method without making it a run gate."""
    meta=session.head_mapping
    inputs=meta.get('final_frame_inputs') or {}
    directory=Path(session_path).resolve().parent/'map_registration'
    directory.mkdir(parents=True,exist_ok=True)
    try:
        target=hardware.client.get_map_data(session.local_map)
        checked_projection(target,session.local_map)
        (directory/'local_projection.json').write_text(json.dumps(target,ensure_ascii=False),encoding='utf-8')
    except Exception as exc:
        result=dict(status='failed',error='local projection unavailable: '+(str(exc) or type(exc).__name__),
                    basis='diagnostic_only_no_planning_or_initialization_use')
        meta['registration_diagnostic']=result
        session.save(session_path)
        return result
    if not inputs.get('global_projection_path'):
        result=dict(status='unavailable',error='global projection snapshot unavailable')
    else:
        try:
            source=json.loads(Path(inputs['global_projection_path']).read_text(encoding='utf-8'))
            if digest(source['data'])!=inputs.get('global_projection_digest'):
                raise ValueError('global projection snapshot digest mismatch')
            current=hardware.client.get_map_data(session.global_map)
            if digest(current.get('data'))!=inputs.get('global_projection_digest'):
                raise ValueError('global map changed during local mapping')
            from .map_session import relation
            initial=relation(session.global_s,session.local_s)
            matrix,metrics=solve(source,target,meta['global_planning_snapshot'],
                                 initial['T_local_global'],session.global_s)
            result=seal(dict(status='available',batch_id=session.batch_id,global_map=session.global_map,
                local_map=session.local_map,T_local_global=matrix.tolist(),
                yaw_offset_rad=math.atan2(matrix[1,0],matrix[0,0]),metrics=metrics,
                basis='diagnostic_only_no_planning_or_initialization_use'))
        except Exception as exc:
            result=dict(status='failed',error=str(exc) or type(exc).__name__,
                        basis='diagnostic_only_no_planning_or_initialization_use')
    meta['registration_diagnostic']=result
    session.save(session_path)
    return result


def render_review(session,plan,session_path):
    """Small read-only PNG export; no plotting/UI process or ROS subscription."""
    if require_final(session) is None:
        return None
    from PIL import Image,ImageDraw
    from .map_session import relation
    directory=Path(session_path).resolve().parent/'map_registration'
    response=json.loads((directory/'local_projection.json').read_text(encoding='utf-8'))
    data,pixels,_=checked_projection(response,session.local_map)
    image=Image.fromarray(pixels).convert('RGB')
    draw=ImageDraw.Draw(image)
    original=relation(session.global_s,session.local_s)
    global_corner=plan['source']['scan']['front_left']
    old=(np.asarray(original['T_local_global'])@[*global_corner,1])[:2]
    new=plan['scan']['front_left']
    def pixel(point):
        return ((point[0]-data['offx'])/data['resolution']-.5,
                data['height']-.5-(point[1]-data['offy'])/data['resolution'])
    for p,color in ((old,'red'),(new,'lime')):
        x,y=pixel(p)
        draw.line((x-5,y,x+5,y),fill=color,width=2)
        draw.line((x,y-5,x,y+5),fill=color,width=2)
    lo=np.min([old,new],axis=0)-[2.,1.]
    hi=np.max([old,new],axis=0)+[1.,1.]
    x0,y1=pixel(lo);x1,y0=pixel(hi)
    crop=image.crop((max(0,int(x0)),max(0,int(y0)),min(image.width,int(x1)+1),min(image.height,int(y1)+1)))
    crop=crop.resize((crop.width*4,crop.height*4),Image.Resampling.NEAREST)
    canvas=Image.new('RGB',(max(crop.width,700),crop.height+90),'white')
    canvas.paste(crop,(0,90));text=ImageDraw.Draw(canvas)
    text.text((10,8),'Local map '+session.local_map+' | red: original S | green: saved-map registration',fill='black')
    text.text((10,30),'old corner: %.6f, %.6f | new corner: %.6f, %.6f'%(*old,*new),fill='black')
    text.text((10,52),'Review before motion. Pixel resolution %.3fm; no cargo/front-wall offset added.'%data['resolution'],fill='black')
    path=directory/'corner_review.png'
    canvas.save(path)
    Image.fromarray(pixels).save(directory/'local_map.png')
    session.head_mapping['final_frame_review_png']=str(path)
    return str(path)
