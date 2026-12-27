"""Head-profile map handoff metadata and immutable batch anchors."""
from dataclasses import dataclass, field
import math

from .bootstrap import legacy_path
legacy_path()
from DynamicMapping3D.session import Session as BaseSession
from DynamicMapping3D.geometry import pose, planar
from FirstAutoTestV8.core.geometry import normalize_angle


def initialization_pose(session):
    """Keep raw E intact; initialize its height from this batch's local S."""
    if session.local_s is None:
        raise ValueError('缺少本批次局部起始位姿S，无法取得初始化z')
    start = pose(session.local_s, 6)
    end = pose(session.local_e, 6)
    from .saved_frame import local_from_mapping, require_final
    if require_final(session) is None:
        return end[:2] + (start[2],) + end[3:]
    transform=local_from_mapping(session)
    xy=transform@(*end[:2],1.)
    yaw=normalize_angle(end[5]+math.atan2(transform[1,0],transform[0,0]))
    return (float(xy[0]),float(xy[1]),start[2],end[3],end[4],yaw)


def relation(global_s, local_s):
    """SE(2) correspondence at the SAME physical S, never using end pose E."""
    gx, gy, ga = pose(global_s)
    lx, ly, la = planar(local_s)
    angle = normalize_angle(la - ga)
    c, s = math.cos(angle), math.sin(angle)
    tx, ty = lx - c*gx + s*gy, ly - s*gx - c*gy
    return {
        'T_local_global': [[c, -s, tx], [s, c, ty], [0., 0., 1.]],
        'T_global_local': [[c, s, -c*tx-s*ty], [-s, c, s*tx-c*ty], [0., 0., 1.]],
        'yaw_offset_rad': angle,
        'dimensions': 'x_y_yaw',
        'basis': 'same_physical_S_before_motion',
        'saved_frame_assumption': 'saved_map_preserves_mapping_frame',
        'independently_verified': False,
    }


@dataclass
class Session(BaseSession):
    head_mapping: dict = field(default_factory=dict)

    @classmethod
    def load(cls, path):
        result = super().load(path)
        meta = result.head_mapping
        if not isinstance(meta, dict):
            raise ValueError('invalid head mapping metadata')
        if meta:
            if (meta.get('version') not in (1, 2) or meta.get('batch_id') != result.batch_id
                    or meta.get('route') not in ('stationary', 'S_A_S', 'SAS', 'SASC')):
                raise ValueError('head mapping batch or route mismatch')
            if meta.get('rigid_frame_relation') is not None:
                from .rigid_transform import require_relation
                require_relation(result)
            if meta.get('final_frame_relation') is not None:
                from .saved_frame import require_final
                require_final(result)
            saved = meta.get('frame_relation')
            if saved is not None:
                if (not result.global_s or not result.local_s
                        or saved != relation(result.global_s, result.local_s)):
                    raise ValueError('head mapping anchors and transform disagree')
            end=meta.get('saved_end')
            if end is not None:
                if (not isinstance(end,dict) or type(end.get('accepted')) is not bool
                        or end.get('local_map')!=result.local_map):
                    raise ValueError('saved E belongs to a different map or has invalid status')
                measured=pose(end['after_save']['pose6d'],6)
                pose(end.get('pose_guard',end.get('wheel',{}))['pose'])
                if end['accepted'] and result.local_e is not None and measured!=result.local_e:
                    raise ValueError('local E differs from the persisted saved E')
            initial = meta.get('initialization')
            if initial is not None:
                if (not isinstance(initial, dict) or initial.get('map_name') != result.local_map
                        or initial.get('z_source') != 'local_s'
                        or pose(initial['initial_pose6d'], 6) != initialization_pose(result)
                        or pose(initial['raw_end_pose6d'], 6) != result.local_e
                        or initial.get('quality_evaluated') is not False):
                    raise ValueError('初始化六参数与本批次S/E记录不一致')
            restored = meta.get('global_initialization')
            if restored is not None:
                from .rigid_transform import global_initialization
                local, raw, initial = global_initialization(result, restored['local_pose6d'])
                if (restored.get('batch_id') != result.batch_id
                        or restored.get('map_name') != result.global_map
                        or restored.get('local_map') != result.local_map
                        or pose(restored['computed_global_pose6d'], 6) != raw
                        or pose(restored['initial_pose6d'], 6) != initial
                        or restored.get('z_source') != 'global_s_3d'
                        or restored.get('quality_evaluated') is not False):
                    raise ValueError('全局初始化记录与本批次六维变换不一致')
        return result


def preview(session):
    if not session.global_s or not session.local_s:
        raise ValueError('missing global S or local S; E cannot replace S')
    return {
        'batch_id': session.batch_id,
        'phase': session.phase,
        'global_map': session.global_map,
        'local_map': session.local_map,
        'global_S': session.global_s,
        'global_S_6d': session.global_s_3d,
        'local_S_6d': session.local_s,
        'local_E_6d': session.local_e,
        'frame_relation': relation(session.global_s, session.local_s),
        'final_frame_required': session.head_mapping.get('final_frame_required',False),
        'final_frame_relation': session.head_mapping.get('final_frame_relation'),
        'rigid_frame_relation': session.head_mapping.get('rigid_frame_relation'),
        'global_initialization': session.head_mapping.get('global_initialization'),
        'note': 'Paired six-dimensional S anchors define the rigid correspondence. '
                'E initializes the local map only. Global return uses the current local pose '
                'and fixes transmitted z to global S.z. Actual map accuracy is not independently verified.',
    }
