"""Side-guided 2D front-wall fitting, entry prediction and measured endpoints.

No sockets or actuation. All geometry is sensor-origin/body-yaw coordinates.
The pose association uses host receive times, not synchronized sensor clocks.
"""
import math
import numpy as np
from .geometry import line_angle, wrap
from .reference import PoseHistory, WallReference, sensor_position
from .front_diagnostics import WallEstimate, WallDistanceError


FRONT_DEFAULTS = {
    'mode': 'side_guided', 'side_margin_m': .15,
    'angle_tolerance_deg': 10., 'fit_threshold_m': .05,
    'min_points': 10, 'min_coverage_m': .50, 'max_rms_m': .05,
    'ambiguity_distance_m': .15, 'ambiguity_support_ratio': .8,
    'reference_max_age_s': 1., 'reference_max_travel_m': .20,
    'max_points': 1200, 'max_seed_points': 32,
    'nominal_length_m': 4.2, 'length_check_tolerance_m': .50,
    'measured_stop_zone_m': .50,
}


def associated_pose(context, stamp):
    samples = context.get('poses', [])
    if isinstance(samples, np.ndarray):
        # Private IPC columns: x/y/yaw/received_at/path_m/sequence. Preserve
        # the complete selected response instead of rebuilding PoseHistory.
        if (samples.ndim != 2 or samples.shape[1] != 6 or len(samples) == 0
                or not math.isfinite(stamp) or not np.isfinite(samples).all()
                or np.any(np.diff(samples[:, 3]) < 0)):
            return None
        gaps = np.abs(samples[:, 3]-stamp)
        row = samples[int(np.argmin(gaps))]  # First/earlier row wins ties.
        delta = float(row[3])-stamp
        if abs(delta) > min(.1, context.get('feedback_timeout_s', 1.))+1e-9:
            return None
        return dict(x=float(row[0]), y=float(row[1]), yaw=float(row[2]),
                    received_at=float(row[3]), path_m=float(row[4]), sequence=int(row[5]),
                    source=context.get('pose_source', 'injected_pose'),
                    association='receive_time_exact' if abs(delta) <= 1e-9 else 'receive_time_nearest',
                    association_time_delta_s=delta)
    history = PoseHistory()
    for p in samples:
        history.add(p)
    return history.at(stamp, context.get('feedback_timeout_s', 1.))


def _wall_values(wall):
    return {k: getattr(wall, k) for k in ('left_m', 'right_m', 'left_yaw', 'right_yaw')}


def _consistent(a, b, cfg):
    return (max(abs(a[k]-b[k]) for k in ('left_m', 'right_m')) <= cfg['max_wall_jump_m']
            and max(abs(wrap(a[k]-b[k])) for k in ('left_yaw', 'right_yaw'))
            <= math.radians(cfg['max_yaw_jump_deg']))


class FrontFusionFitter:
    """Lives in the fitting process; only confirmed real pairs renew reference."""
    def __init__(self, side_config, config, entry=1, backend=None):
        from . import compute
        self.backend=compute.preflight(compute.resolve(backend))["backend"]
        self.side = side_config
        self.cfg = {**FRONT_DEFAULTS, **config}
        self.entry = entry
        self.window = []
        self.reference = None
        self.reference_stamp = self.reference_path = None
        self.last_pair_id = None

    def _corridor(self, wall, diag, pose, offset):
        cfg = self.side
        if wall.valid:
            current = _wall_values(wall)
            candidate = WallReference.from_observation(wall, pose, offset)
            if self.reference is not None:
                expected = self.reference.project(pose, offset)
                if not _consistent(expected, current, cfg):
                    self.window.clear()
                    raise WallDistanceError('corridor_conflict')
                ready = (wall.timestamp-self.reference_stamp <= self.cfg['reference_max_age_s']
                         and pose['path_m']-self.reference_path <= self.cfg['reference_max_travel_m'])
            else:
                ready = False
            if not ready:
                if self.window:
                    old_wall, old_ref = self.window[-1]
                    if old_wall.frame_id==wall.frame_id:
                        raise WallDistanceError('corridor_confirming')
                    if (not 0 < wall.timestamp-old_wall.timestamp <= cfg['max_scan_age_s']
                            or not _consistent(old_ref.project(pose, offset), current, cfg)):
                        self.window.clear()
                if self.last_pair_id != wall.frame_id:
                    self.window.append((wall, candidate))
                    self.window = self.window[-256:]
                    self.last_pair_id = wall.frame_id
                ready = (len(self.window) >= cfg['stable_frames'] and
                         wall.timestamp-self.window[0][0].timestamp >= cfg['stable_duration_s']-1e-9)
            if not ready:
                raise WallDistanceError('corridor_confirming')
            self.reference = candidate
            self.reference_stamp, self.reference_path = wall.timestamp, pose['path_m']
            self.window.clear()
            return current, 'current_pair'
        self.window.clear()
        if self.reference is None:
            raise WallDistanceError('corridor_unavailable')
        if not 0 <= wall.timestamp-self.reference_stamp <= self.cfg['reference_max_age_s']:
            raise WallDistanceError('corridor_reference_expired')
        if not 0 <= pose['path_m']-self.reference_path <= self.cfg['reference_max_travel_m']+1e-9:
            raise WallDistanceError('corridor_reference_travel_exceeded')
        predicted = self.reference.project(pose, offset)
        found = 0
        for label, sign in (('left', 1), ('right', -1)):
            eligible = [x for x in diag.get('candidates', {}).get(label, []) if x.get('reason') == 'eligible']
            matches = [x for x in eligible
                       if abs(sign*x['offset_m']-predicted[label+'_m']) <= cfg['max_wall_jump_m']
                       and abs(wrap(x['yaw']-predicted[label+'_yaw'])) <= math.radians(cfg['max_yaw_jump_deg'])]
            if eligible and not matches:
                raise WallDistanceError('corridor_conflict')
            found += bool(matches)
        if not found:
            raise WallDistanceError('corridor_both_sides_missing')
        return predicted, 'reference_assisted'

    def estimate(self, points, wall, side_diag, packet, context, diagnostics):
        diagnostics.update(selector='side_guided', measured_valid=False,
                           points=[], inliers=[], excluded_points=[],
                           side_margin_m=self.cfg['side_margin_m'])
        diagnostics['pose_association']=context.get('association_diagnostics',{})
        pose = associated_pose(context, wall.timestamp)
        if pose is None:
            diagnostics['pose_association_reason']='no_matching_pose'
            raise WallDistanceError('front_pose_unavailable')
        if context.get('issued_at', -math.inf) < wall.timestamp-context.get('feedback_timeout_s', 1.):
            diagnostics['pose_association_reason']='context_stale'
            raise WallDistanceError('front_pose_unavailable')
        diagnostics['pose_association_reason']='ok'
        diagnostics['associated_pose']=pose
        offset = packet.get('laser_offset')
        if self.reference is None and context.get('confirmed_wall_reference'):
            stamp=context.get('wall_reference_timestamp')
            saved_pose=associated_pose(context,stamp) if stamp is not None else None
            if saved_pose is not None and 0<=wall.timestamp-stamp<=self.cfg['reference_max_age_s']:
                self.reference=WallReference(**context['confirmed_wall_reference'])
                self.reference_stamp,self.reference_path=stamp,saved_pose['path_m']
        corridor, source = self._corridor(wall, side_diag, pose, offset)
        diagnostics.update(corridor_source=source, associated_pose=pose,
                           corridor=corridor, reference_timestamp=self.reference_stamp)
        result = fit_guided_front(points, corridor, self.cfg, self.entry,
                                  min(packet.get('range_max', 30.), 30.), diagnostics, backend=self.backend)
        diagnostics.update(measured_valid=True, reason='ok')
        return result


def fit_guided_front(points, corridor, cfg, entry, max_range, diag, backend=None):
    """Bounded, vectorized direction-constrained RANSAC followed by free TLS."""
    cfg = {**FRONT_DEFAULTS, **cfg}
    theta = line_angle(corridor['left_yaw']+.5*line_angle(corridor['right_yaw']-corridor['left_yaw']))
    axis = entry*np.array([math.cos(theta), math.sin(theta)])
    lateral = np.array([-math.sin(theta), math.cos(theta)])
    nl = np.array([-math.sin(corridor['left_yaw']), math.cos(corridor['left_yaw'])])
    nr = np.array([-math.sin(corridor['right_yaw']), math.cos(corridor['right_yaw'])])
    margin = cfg['side_margin_m']
    p = np.asarray(points, dtype=float).reshape((-1, 2))
    p = p[np.isfinite(p).all(axis=1)]
    forward = (p@axis > .05) & (np.linalg.norm(p, axis=1) <= max_range)
    left = p@nl <= corridor['left_m']-margin
    right = p@nr >= -corridor['right_m']+margin
    inside = forward & left & right
    excluded = p[forward & ~inside]
    if len(excluded) > cfg['max_points']:
        excluded = excluded[np.linspace(0, len(excluded)-1, cfg['max_points'], dtype=int)]
    diag['excluded_points'] = excluded.tolist()
    p = p[inside]
    if len(p) > cfg['max_points']:
        p = p[np.linspace(0, len(p)-1, cfg['max_points'], dtype=int)]
    diag['points'] = p.tolist()
    diag['corridor_yaw'] = float(math.atan2(axis[1], axis[0]))
    def edge(u, offset, normal):
        v = (offset-u*float(normal@axis))/float(normal@lateral)
        return (u*axis+v*lateral).tolist()
    far = min(max_range, 30.)
    diag['roi_polygon'] = [edge(u, d, n) for u,d,n in
        ((0,corridor['left_m']-margin,nl),(far,corridor['left_m']-margin,nl),
         (far,-corridor['right_m']+margin,nr),(0,-corridor['right_m']+margin,nr))]
    diag['side_strips'] = [
        [edge(u,d,n) for u,d in ((0,d),(far,d),(far,d+sign*margin),(0,d+sign*margin))]
        for d,n,sign in ((corridor['left_m'],nl,-1),(-corridor['right_m'],nr,1))]
    minimum = cfg['min_points']
    if len(p) < minimum:
        raise WallDistanceError('front_too_few_points')
    from . import compute
    if compute.resolve(backend)=="cpp":
        candidates,refined_count=compute.front_candidates(p,cfg,axis,lateral,diag)
        refined=range(refined_count)
    else:
        seeds = p[np.linspace(0,len(p)-1,min(len(p),cfg['max_seed_points']),dtype=int)]
        i,j = np.triu_indices(len(seeds),1)
        delta = seeds[j]-seeds[i]
        length = np.linalg.norm(delta,axis=1)
        keep = length >= .05
        seed_start = seeds[i][keep]
        delta,length = delta[keep],length[keep]
        normals = np.column_stack((-delta[:,1],delta[:,0]))/length[:,None]
        normals *= np.where(normals@axis < 0,-1.,1.)[:,None]
        cosine = math.cos(math.radians(cfg['angle_tolerance_deg']))
        keep = normals@axis >= cosine
        normals = normals[keep]
        seed_start = seed_start[keep]
        distances = np.einsum('ij,ij->i',normals,seed_start)
        keep = distances > 0
        normals,distances = normals[keep],distances[keep]
        diag['hypothesis_count'] = len(distances)
        if not len(distances):
            raise WallDistanceError('front_direction_rejected')
        masks = np.abs(p@normals.T-distances) <= cfg['fit_threshold_m']
        counts = np.sum(masks,axis=0)
        candidates,seen,refined = [],set(),[]
        def tls(work):
            center = work.mean(axis=0)
            _,vectors = np.linalg.eigh((work-center).T@(work-center))
            n = vectors[:,0]
            if n@axis < 0: n = -n
            return n,float(n@center)
        for k in np.argsort(-counts):
            if counts[k] < minimum: break
            key = masks[:,k].tobytes()
            if key in seen: continue
            seen.add(key)
            # Many hypotheses differ by only one noisy point on the same wall.
            # Suppress that family before TLS, rather than refining it hundreds
            # of times. Distinct depths (> .15 m) remain independent candidates.
            if any(abs(float(distances[k])-d)<cfg['fit_threshold_m']*2
                   and float(normals[k]@n)>math.cos(math.radians(5))
                   and np.count_nonzero(masks[:,k]&support)>=.8*counts[k]
                   for n,d,support in refined):
                continue
            if len(refined)>=32:
                raise WallDistanceError('front_complex_scene')
            refined.append((normals[k],float(distances[k]),masks[:,k]))
            work = p[masks[:,k]]
            normal,distance = tls(work)
            work = p[np.abs(p@normal-distance) <= cfg['fit_threshold_m']]
            if len(work) < minimum: continue
            normal,distance = tls(work)
            angle = math.acos(float(np.clip(normal@axis,-1,1)))
            rms = float(np.sqrt(np.mean((work@normal-distance)**2)))
            coverage = float(np.ptp(work@lateral))
            if (normal@axis < cosine or distance <= 0 or rms > cfg['max_rms_m']
                    or coverage < cfg['min_coverage_m']): continue
            if any(abs(distance-c['distance']) < .05 and abs(float(normal@c['normal'])) > math.cos(math.radians(2)) for c in candidates):
                continue
            candidates.append(dict(normal=normal,distance=distance,work=work,
                                   rms=rms,coverage=coverage,angle=angle))
    if not candidates:
        raise WallDistanceError('front_geometry_rejected')
    candidates.sort(key=lambda c:(-len(c['work']),c['rms']))
    best = candidates[0]
    diag['candidates'] = [dict(distance_m=c['distance'],count=len(c['work']),
        rms_m=c['rms'],coverage_m=c['coverage'],angle_error_deg=math.degrees(c['angle'])) for c in candidates]
    if any(abs(c['distance']-best['distance']) > cfg['ambiguity_distance_m']
           and len(c['work']) >= cfg['ambiguity_support_ratio']*len(best['work']) for c in candidates[1:]):
        raise WallDistanceError('front_ambiguous')
    diag['refined_count']=len(refined)
    diag.update(inliers=best['work'].tolist(), coverage_m=best['coverage'],
                perpendicular_error_deg=math.degrees(best['angle']), rms_m=best['rms'])
    normal = best['normal']
    return WallEstimate(distance_m=best['distance'],
        angle_error_rad=math.atan2(normal[1],normal[0]),
        point_count=len(best['work']),rms_error_m=best['rms'],
        normal_x=float(normal[0]),normal_y=float(normal[1]),selector='side_guided',
        inlier_count=len(best['work']),rejected_count=len(p)-len(best['work']),
        depth_span_m=float(np.ptp(best['work']@axis)))


class FrontMeasurementTracker:
    """Track the latest accepted real plane; endpoint sensing stays measured.

    Scan-time association checks innovations. Motion authorization separately
    projects this plane at the current wheel pose, including during dropouts.
    A credible contradiction stays latched until independent real frames recover.
    """
    def __init__(self, stable_samples=3, jump_gate=.30):
        self.stable_samples = stable_samples
        self.jump_gate = jump_gate
        self.anchor = None
        self.last_id = None
        self.pending = []
        self.accepted = None
        self.recovering = True
        self.reason = None
        self.predicted = None
        self.anchor_timestamp = None
        self.last_timestamp = None
        self.candidate = None
        self.conflict = False
        self.conflict_reason = None

    def begin_segment(self):
        self.last_id = None
        self.last_timestamp = None
        self.pending.clear()
        self.accepted = None
        self.recovering = True
        self.candidate = None

    def prediction_at(self, pose, offset=None):
        if self.anchor is None or pose is None:
            return None
        normal, distance = self.anchor
        x,y = sensor_position(pose, offset)
        value = distance-normal[0]*x-normal[1]*y
        return float(value) if math.isfinite(value) else None

    def candidate_at(self, pose, offset=None):
        if self.candidate is None or pose is None:
            return None
        normal, distance = self.candidate
        x,y = sensor_position(pose, offset)
        return float(distance-normal[0]*x-normal[1]*y)

    def update(self, snap, now, max_age):
        self.reason = None
        self.candidate = None
        pose = snap.get('front_pose')
        front = snap.get('front')
        valid = (snap.get('scan_ok') and 0 <= now-snap.get('timestamp',-math.inf) <= max_age
                 and front is not None and pose is not None
                 and snap.get('front_fusion',{}).get('measured_valid',False))
        self.predicted = self.prediction_at(pose, snap.get('laser_offset'))
        stamp=snap.get('timestamp')
        if stamp is not None and 0<=now-stamp<=max_age:
            if self.last_timestamp is not None and stamp<self.last_timestamp:
                self.reason='front_result_out_of_order'
                return None
            self.last_timestamp=stamp
        if not valid:
            self.pending.clear();self.recovering = True
            self.reason = snap.get('front_error') or 'front_unavailable'
            if (snap.get('scan_ok') and stamp is not None and 0<=now-stamp<=max_age
                    and self.reason in ('front_ambiguous', 'corridor_conflict')):
                self.conflict = True
                self.conflict_reason = self.reason
            return None
        value = front.distance_m
        if not math.isfinite(value) or value <= 0:
            self.pending.clear();self.recovering=True;self.reason='front_invalid'
            return None
        theta = pose['yaw']+front.angle_error_rad
        normal = np.array([math.cos(theta),math.sin(theta)])
        x,y = sensor_position(pose,snap.get('laser_offset'))
        offset = value+normal[0]*x+normal[1]*y
        candidate = (normal,offset)
        if (self.anchor_timestamp is not None
                and snap['timestamp'] < self.anchor_timestamp):
            self.reason = 'front_result_out_of_order'
            return None
        self.candidate = candidate
        if self.anchor is not None and (abs(value-self.predicted) > self.jump_gate
                or float(normal@self.anchor[0]) < math.cos(math.radians(10))):
            self.pending.clear();self.recovering=True;self.reason='front_range_discontinuity'
            self.conflict = True;self.conflict_reason = self.reason
            return None
        frame = snap['frame_id']
        if frame == self.last_id:
            return None if self.recovering else self.accepted
        self.last_id = frame
        if self.recovering:
            if self.pending and (abs(value-(self.pending[0][1]-float(self.pending[0][0]@np.array([x,y])))) > self.jump_gate
                    or float(normal@self.pending[0][0]) < math.cos(math.radians(10))):
                self.pending.clear()
            self.pending.append(candidate)
            if len(self.pending) < self.stable_samples:
                self.reason = 'front_confirming'
                return None
            self.pending.clear()
        # Never re-anchor on missing, contradictory, repeated or unconfirmed
        # scans. Continuous real measurements prevent accumulated odom drift.
        self.anchor = candidate
        self.anchor_timestamp = snap['timestamp']
        self.accepted = value
        self.recovering = False
        self.conflict = False;self.conflict_reason = None
        return value
