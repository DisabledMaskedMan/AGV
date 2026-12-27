"""Sensor-origin perpendicular ranges, using existing RANSAC/TLS helpers."""
from dataclasses import asdict, dataclass
import math
import time
from types import SimpleNamespace
import numpy as np
from .bootstrap import legacy_path

def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))

def line_angle(a):
    return (a + math.pi/2) % math.pi - math.pi/2

def side_line_candidates(points,cfg,backend=None):
    """Batch RANSAC votes; refine only distinct candidates with legacy TLS."""
    from . import compute
    if compute.resolve(backend)=="cpp":
        if len(points)<cfg["min_inliers"]: return []
        return compute.side_candidates(points,cfg)
    legacy_path()
    from FirstAutoTestV8.core.carriage_model import _refine_line,_percentile_pair
    if len(points)<cfg['min_inliers']: return []
    rng=np.random.default_rng(0)
    pairs=rng.integers(0,len(points),size=(cfg['iterations'],2))
    delta=points[pairs[:,1]]-points[pairs[:,0]]
    length=np.linalg.norm(delta,axis=1)
    keep=(length>max(.05,2*cfg['fit_threshold_m']))
    delta=delta[keep];pairs=pairs[keep];length=length[keep]
    if not len(length): return []
    directions=delta/length[:,None]
    keep=np.abs(directions[:,0])>=math.cos(math.radians(cfg['axis_tolerance_deg']))
    directions=directions[keep];pairs=pairs[keep]
    normals=np.column_stack((-directions[:,1],directions[:,0]))
    offsets=-np.einsum('ij,ij->i',normals,points[pairs[:,0]])
    residual=np.abs(np.einsum('ij,kj->ik',points,normals)+offsets)
    votes=np.sum(residual<=cfg['fit_threshold_m'],axis=0)
    candidates=[]
    tested_support=set()
    for index in np.argsort(-votes):
        if votes[index]<cfg['min_inliers']: break
        normal=normals[index];offset=offsets[index]
        if normal[1]<0: normal=-normal;offset=-offset
        if any(abs(float(normal@c.normal))>=math.cos(math.radians(2))
               and abs(offset-c.d)<2*cfg['fit_threshold_m'] for c in candidates): continue
        support_mask=residual[:,index]<=cfg['fit_threshold_m']
        support_key=support_mask.tobytes()
        if support_key in tested_support: continue
        tested_support.add(support_key)
        support=points[support_mask]
        normal,offset,direction=_refine_line(support)
        support=points[np.abs(points@normal+offset)<=cfg['fit_threshold_m']]
        if len(support)<cfg['min_inliers']: continue
        normal,offset,direction=_refine_line(support)
        if abs(direction[0])<math.cos(math.radians(cfg['axis_tolerance_deg'])): continue
        along=support@direction
        lo,hi=_percentile_pair(along)
        if hi-lo<cfg['min_coverage_m']: continue
        bins=np.linspace(lo,hi,7)
        if sum(np.any((along>=a)&(along<=b)) for a,b in zip(bins,bins[1:]))<4: continue
        if normal[1]<0: normal=-normal;offset=-offset
        candidates.append(SimpleNamespace(normal=normal,d=offset,direction=direction,
                          support_points=support,inliers=len(support),coverage=hi-lo))
        if len(candidates)>=8: break
    return candidates

@dataclass(frozen=True)
class Walls:
    frame_id: str
    timestamp: float
    valid: bool
    reason: str
    left_m: float = 0.0
    right_m: float = 0.0
    width_m: float = 0.0
    left_yaw: float = 0.0
    right_yaw: float = 0.0
    left_inliers: int = 0
    right_inliers: int = 0
    rms_m: float = 0.0
    beside_sensor: bool = False

    def as_dict(self): return asdict(self)

class WallDetector:
    def __init__(self, config, backend=None):
        from . import compute
        self.compute_info=compute.preflight(compute.resolve(backend))
        self.backend=self.compute_info["backend"]
        self.cfg = config

    def estimate(self, points, *, frame_id, timestamp, diagnostics=None):
        cfg = self.cfg
        from . import compute
        def median_projection(points,normal):
            return float(compute.call("projection_stats",points,normal)[0]) if self.backend=="cpp" else float(np.median(points@normal))
        started=time.perf_counter()
        diag=diagnostics if diagnostics is not None else {}
        diag.update(roi={'side_exclusion_half_width_m':cfg.get('side_exclusion_half_width_m',.15),
                         'max_lateral_distance_m':cfg.get('max_lateral_distance_m',2.2),
                         'longitudinal_clip':None}, candidates={'left':[], 'right':[]},
                    fit_points=[],left_points=[],right_points=[])
        def finish(wall):
            diag.update(reason=wall.reason,fit_ms=1000*(time.perf_counter()-started))
            return wall
        def invalid(reason): return finish(Walls(str(frame_id), timestamp, False, reason))
        a = np.asarray(points, dtype=float)
        if a.ndim != 2 or a.shape[1] != 2: return invalid('invalid_points')
        a = a[np.isfinite(a).all(axis=1)]
        diag['valid_count']=len(a)
        lateral_limit=cfg.get('max_lateral_distance_m',2.2)
        diag['far_background_count']=int(np.count_nonzero(np.abs(a[:,1])>lateral_limit))
        # Filter before sampling and candidate voting. Distant warehouse walls
        # must neither consume the point budget nor crowd out carriage walls.
        a=a[np.abs(a[:,1])<=lateral_limit]
        diag['lateral_roi_count']=len(a)
        diag['left_count_before_sampling']=int(np.count_nonzero(a[:,1]>cfg.get('side_exclusion_half_width_m',.15)))
        diag['right_count_before_sampling']=int(np.count_nonzero(a[:,1]<-cfg.get('side_exclusion_half_width_m',.15)))
        if len(a) < 2*cfg['min_inliers']: return invalid('too_few_points')
        if len(a) > cfg['max_points']:
            a = a[np.linspace(0, len(a)-1, cfg['max_points'], dtype=int)]
        diag['fit_points']=a.tolist()
        diag['sampled_count']=len(a)
        sides = []
        for sign in (1, -1):
            half = a[sign*a[:, 1] > cfg.get('side_exclusion_half_width_m',.15)]
            label='left' if sign==1 else 'right'
            diag[label+'_points']=half.tolist()
            candidates = side_line_candidates(half,cfg,self.backend)
            good = []
            for candidate in candidates:
                yaw = line_angle(math.atan2(candidate.direction[1], candidate.direction[0]))
                candidate_diag={'points':candidate.support_points.tolist(),'yaw':yaw,
                                'inliers':candidate.inliers,'coverage_m':candidate.coverage,
                                'reason':'axis_rejected'}
                diag['candidates'][label].append(candidate_diag)
                if abs(yaw) > math.radians(cfg['axis_tolerance_deg']): continue
                normal = np.array([-math.sin(yaw), math.cos(yaw)])
                support = candidate.support_points
                if self.backend=="cpp":
                    offset,rms=compute.call("projection_stats",support,normal)
                else:
                    offset = float(np.median(support @ normal))
                    rms = float(np.sqrt(np.mean((support @ normal-offset)**2)))
                candidate_diag.update(offset_m=offset,rms_m=rms,reason='offset_or_rms_rejected')
                if sign*offset <= 0 or rms > cfg['max_rms_m']: continue
                candidate_diag['reason']='eligible'
                good.append((yaw, support, rms, candidate.inliers))
            sides.append(good)
        if not all(sides): return invalid('missing_side_wall')
        if self.backend=="cpp":
            rows=compute.call("score_pairs",[x[1] for x in sides[0]],[x[1] for x in sides[1]],
                              [x[0] for x in sides[0]],[x[0] for x in sides[1]],
                              [x[2] for x in sides[0]],[x[2] for x in sides[1]],
                              cfg['nominal_width_m'],cfg['width_tolerance_m'],math.radians(cfg['parallel_tolerance_deg']))
            pairs=[(score,dl,dr,sides[0][int(l)],sides[1][int(r)],width) for score,dl,dr,l,r,width in rows]
        else:
            pairs = []
            for left in sides[0]:
                for right in sides[1]:
                    delta = abs(line_angle(left[0]-right[0]))
                    if delta > math.radians(cfg['parallel_tolerance_deg']): continue
                    theta = line_angle(left[0] + .5*line_angle(right[0]-left[0]))
                    n = np.array([-math.sin(theta), math.cos(theta)])
                    dl, dr = float(np.median(left[1] @ n)), -float(np.median(right[1] @ n))
                    width = dl+dr
                    if min(dl, dr) <= 0 or abs(width-cfg['nominal_width_m']) > cfg['width_tolerance_m'] + 1e-9: continue
                    pairs.append((left[2]+right[2]+.2*delta, dl, dr, left, right, width))
        if not pairs: return invalid('width_or_parallel_mismatch')
        pairs.sort(key=lambda item: item[0])
        best = pairs[0]
        if len(pairs)>1 and pairs[1][0]-best[0] < .005 and max(abs(pairs[1][1]-best[1]), abs(pairs[1][2]-best[2])) > .12:
            return invalid('ambiguous_wall_pair')
        _, dl, dr, left, right, width = best
        # Width uses a common normal; each control distance uses its own wall normal.
        left_n = np.array([-math.sin(left[0]), math.cos(left[0])])
        right_n = np.array([-math.sin(right[0]), math.cos(right[0])])
        diag['centerline']={'yaw':line_angle(left[0]+.5*line_angle(right[0]-left[0])),
                            'offset_m':(dl-dr)/2}
        diag['selected']={'left':line_diagnostic(left[1],left[0]),
                          'right':line_diagnostic(right[1],right[0])}
        # A plausible pair entirely ahead of the sensor is a preview of the
        # carriage, not proof that the sensor has entered between its walls.
        # Use central measured supports, never their infinite extensions.
        spans=[np.percentile(item[1][:,0],[5,95]) for item in (left,right)]
        beside=all(lo<=0<=hi for lo,hi in spans)
        diag['entry_evidence']={'beside_sensor':bool(beside),
            'left_support_x_m':spans[0].tolist(),'right_support_x_m':spans[1].tolist(),
            'reason':'walls_beside_sensor' if beside else 'walls_ahead_or_behind_sensor'}
        return finish(Walls(str(frame_id), timestamp, True, 'ok',
            median_projection(left[1],left_n), -median_projection(right[1],right_n),
            width, left[0], right[0], left[3], right[3], max(left[2],right[2]),bool(beside)))


def line_diagnostic(points,yaw):
    points=np.asarray(points)
    direction=np.array([math.cos(yaw),math.sin(yaw)])
    normal=np.array([-direction[1],direction[0]])
    offset=float(np.median(points@normal))
    along=points@direction
    return {'points':points.tolist(),'yaw':yaw,'offset_m':offset,
            'support':[ (offset*normal+float(x)*direction).tolist() for x in (along.min(),along.max())]}
