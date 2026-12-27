"""SE(3) map correspondence; same XYZ/Rz(yaw)Ry(pitch)Rx(roll) as carriage_model.

Matrices map vehicle coordinates into a map. This does not register maps or
independently establish SLAM accuracy. All translations are metres, angles radians.
"""
import math
import numpy as np
from DynamicMapping3D.geometry import pose

CONVENTION = 'metres_radians_Rz(yaw)_Ry(pitch)_Rx(roll)'


def pose_matrix(value):
    x, y, z, roll, pitch, yaw = pose(value, 6)
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    result = np.eye(4)
    result[:3, :3] = ((cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr),
                     (sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr),
                     (-sp, cp*sr, cp*cr))
    result[:3, 3] = (x, y, z)
    return result


def rigid_inverse(matrix):
    value = np.asarray(matrix, dtype=float)
    result = np.eye(4)
    result[:3, :3] = value[:3, :3].T
    result[:3, 3] = -result[:3, :3] @ value[:3, 3]
    return result


def matrix_pose(matrix):
    value = np.asarray(matrix, dtype=float)
    r = value[:3, :3]
    horizontal = math.hypot(r[0, 0], r[1, 0])
    pitch = math.atan2(-r[2, 0], horizontal)
    if horizontal > 1e-10:
        roll, yaw = math.atan2(r[2, 1], r[2, 2]), math.atan2(r[1, 0], r[0, 0])
    else:
        # At gimbal lock there are many equivalent roll/yaw pairs.
        roll, yaw = 0., math.atan2(-r[0, 1], r[1, 1])
    return pose((*value[:3, 3], roll, pitch, yaw), 6)


def frame_relation(session):
    if (not session.global_map or not session.local_map or session.global_mode != '3d'
            or session.global_s_3d is None or session.local_s is None):
        raise ValueError('缺少本批次全局/局部六维S锚点，不能建立六维变换')
    global_s, local_s = pose(session.global_s_3d, 6), pose(session.local_s, 6)
    transform = pose_matrix(global_s) @ rigid_inverse(pose_matrix(local_s))
    return dict(schema_version=1, batch_id=session.batch_id,
                global_map=session.global_map, local_map=session.local_map,
                global_S_6d=list(global_s), local_S_6d=list(local_s),
                global_S_received_at=session.timestamps.get('global_s'),
                local_S_received_at=session.timestamps.get('local_s'),
                convention=CONVENTION, T_global_from_local=transform.tolist(),
                T_local_from_global=rigid_inverse(transform).tolist(),
                basis='same_physical_S_before_motion',
                saved_frame_assumption='saved_map_preserves_mapping_frame',
                independently_verified=False)


def require_relation(session):
    saved = session.head_mapping.get('rigid_frame_relation')
    if not saved:
        raise ValueError('本批次没有完整六维变换；旧会话不可按任意当前位置切回全局')
    if saved != frame_relation(session):
        raise ValueError('六维变换与本批次地图或原始S锚点不一致')
    return saved


def global_initialization(session, current_local):
    record = require_relation(session)
    local = pose(current_local, 6)
    from .saved_frame import local_from_mapping, lift
    # Original six-dimensional S relation is G<-W, not G<-final saved L.
    global_from_local = np.asarray(record['T_global_from_local']) @ rigid_inverse(lift(local_from_mapping(session)))
    raw = matrix_pose(global_from_local @ pose_matrix(local))
    initial = raw[:2] + (pose(session.global_s_3d, 6)[2],) + raw[3:]
    return local, raw, initial
