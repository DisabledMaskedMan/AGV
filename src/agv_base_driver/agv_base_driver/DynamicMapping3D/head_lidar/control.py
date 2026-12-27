"""Pure per-trip wall reference and signed-speed proportional control."""
from dataclasses import asdict, dataclass
import math
from statistics import median
from .geometry import line_angle, wrap

@dataclass(frozen=True)
class Decision:
    state: str
    speed: float
    steering: float
    reason: str
    target_left_m: float | None
    distance_error_m: float = 0.0
    yaw_error_rad: float = 0.0
    blend: float = 0.0
    heading_correction_rad: float = 0.0
    tracking_source: str | None = None
    reference: dict | None = None
    def as_dict(self): return asdict(self)

class SideWallControl:
    def __init__(self, config, entry_direction=1):
        self.cfg, self.entry = config, entry_direction
        self.state = 'INITIAL_STRAIGHT'
        self.target = self.width = self.acquired_progress = None
        self.hold_yaw = None
        self.last_seen = None
        self.last_observation = None
        self.stable = []
        self.blend_started = None
        self.previous_steering = 0.0
        self.last_now = None
        self.fatal_reason = None

    def begin_segment(self):
        """Discard cross-segment scan continuity while preserving this trip's target."""
        self.last_seen=None
        self.last_observation=None
        self.stable.clear()
        self.last_now=None
        if self.target is not None and self.state != 'OUTSIDE_STRAIGHT':
            self.state='WAIT_WALL'

    def _stable(self, wall, now):
        if wall.frame_id == self.last_seen: return False
        self.last_seen = wall.frame_id
        if self.stable:
            old = self.stable[-1]
            if (wall.timestamp <= old.timestamp or wall.timestamp-old.timestamp > self.cfg['max_scan_age_s']
                    or abs(wall.width_m-old.width_m) > self.cfg['width_tolerance_m']
                    or abs(line_angle(wall.left_yaw-old.left_yaw)) > math.radians(self.cfg['max_yaw_jump_deg'])):
                self.stable.clear()
        self.stable.append(wall)
        # Keep a bounded history covering the stable-duration window.
        if len(self.stable)>256: self.stable=self.stable[-256:]
        return (len(self.stable) >= self.cfg['stable_frames']
                and wall.timestamp-self.stable[0].timestamp >= self.cfg['stable_duration_s']-1e-9)

    def step(self, wall, *, now, yaw, progress, direction, phase, scan_ok=True, fault='',
             bridge_straight=False):
        if phase not in ('entry', 'exit', 'outside') or direction not in (-1,1):
            raise ValueError('invalid phase or direction')
        if not all(math.isfinite(x) for x in (now,yaw,progress)):
            raise ValueError('nonfinite feedback')
        dt = .05 if self.last_now is None else max(0.0,min(.5,now-self.last_now))
        self.last_now = now
        if self.hold_yaw is None: self.hold_yaw = yaw
        if fault:
            self.fatal_reason=fault
        if self.fatal_reason:
            self.state='FAULT'
            return self._stop(self.state, self.fatal_reason)
        if phase == 'outside':
            if self.state != 'OUTSIDE_STRAIGHT': self.hold_yaw=yaw
            self.state = 'OUTSIDE_STRAIGHT'
        fresh = (wall is not None and bool(wall.frame_id) and math.isfinite(wall.timestamp)
                 and 0 <= now-wall.timestamp <= self.cfg['max_scan_age_s'])
        if phase != 'outside' and (not scan_ok or not fresh):
            self.stable.clear()
            if self.target is not None and self.state != 'OUTSIDE_STRAIGHT': self.state='WAIT_WALL'
            return self._stop(self.state, 'scan_unavailable_or_stale')
        if bridge_straight:
            if self.state not in ('BRIDGE_STRAIGHT','OUTSIDE_STRAIGHT') and phase=='exit':
                self.hold_yaw=yaw
            self.state='BRIDGE_STRAIGHT'
            self.stable.clear();self.last_observation=None
            error=wrap(self.hold_yaw-yaw)
            steering=self.cfg['steering_polarity']*direction*self.cfg['heading_kp']*error
            return self._drive(self.state,direction,steering,dt,'bridge_front_unavailable',
                               yaw_error=error,heading_correction=error)
        if self.state=='BRIDGE_STRAIGHT':
            self.state=('OUTSIDE_STRAIGHT' if phase=='exit' else
                        'WAIT_WALL' if self.target is not None else 'INITIAL_STRAIGHT')
            self.stable.clear();self.last_seen=None;self.last_observation=None
        valid = bool(wall and wall.valid)
        if valid and (not all(math.isfinite(x) for x in (wall.left_m, wall.right_m, wall.width_m, wall.left_yaw,wall.right_yaw))
                or min(wall.left_m,wall.right_m)<=0
                or abs(wall.width_m-self.cfg['nominal_width_m'])>self.cfg['width_tolerance_m']+1e-9):
            valid=False
        if valid and self.width is not None and abs(wall.width_m-self.width)>self.cfg['width_tolerance_m']:
            valid=False
        preview_only=valid and self.target is None and not wall.beside_sensor
        if preview_only:
            valid=False
            self.last_observation=None
        previous=self.last_observation
        if valid and previous is not None and previous.frame_id != wall.frame_id:
            elapsed=wall.timestamp-previous.timestamp
            limit=self.cfg['max_wall_jump_m'] + self.cfg['speed_m_s']*min(self.cfg['max_scan_age_s'],max(0,elapsed))
            if (elapsed<=0 or max(abs(wall.left_m-previous.left_m),abs(wall.right_m-previous.right_m))>limit
                    or abs(line_angle(wall.left_yaw-previous.left_yaw))>math.radians(self.cfg['max_yaw_jump_deg'])):
                valid=False
        if valid: self.last_observation=wall
        if self.state != 'OUTSIDE_STRAIGHT':
            if not valid:
                self.stable.clear()
                if self.target is not None:
                    if (phase=='exit' and progress <= self.acquired_progress
                            and wall.reason in ('missing_side_wall','width_or_parallel_mismatch')):
                        self.state='OUTSIDE_STRAIGHT';self.hold_yaw=yaw
                    else:
                        self.state='WAIT_WALL'
                        return self._stop(self.state, wall.reason if not wall.valid else 'wall_discontinuity')
            elif self.state in ('INITIAL_STRAIGHT','WAIT_WALL'):
                if self._stable(wall,now):
                    if self.target is None:
                        self.width=median(w.width_m for w in self.stable)
                        self.target=self.width/2
                        self.acquired_progress=progress
                    self.state='BLENDING';self.blend_started=now
                    self.stable.clear()
                elif self.target is not None:
                    return self._stop('WAIT_WALL','wall_reacquiring')
        base = self.cfg['steering_polarity']*direction*self.cfg['heading_kp']*wrap(self.hold_yaw-yaw)
        weight=0.0;distance_error=0.0;yaw_error=wrap(self.hold_yaw-yaw)
        steering=base
        heading_correction=yaw_error
        if self.state in ('BLENDING','WALL_TRACKING'):
            weight=min(1.0,max(0.0,(now-self.blend_started)/self.cfg['blend_s']))
            if weight>=1: self.state='WALL_TRACKING'
            distance_error=wall.left_m-self.target
            effective=math.copysign(max(0,abs(distance_error)-self.cfg['center_tolerance_m']),distance_error)
            offset=direction*math.atan(self.cfg['distance_kp']*effective)
            bound=math.radians(self.cfg['max_heading_offset_deg'])
            offset=max(-bound,min(bound,offset))
            yaw_error=line_angle(wall.left_yaw)
            heading_correction=(1-weight)*wrap(self.hold_yaw-yaw)+weight*(yaw_error+offset)
            wall_command=self.cfg['steering_polarity']*direction*self.cfg['heading_kp']*(yaw_error+offset)
            steering=(1-weight)*base+weight*wall_command
        reason=('walls_not_beside_sensor' if preview_only else
                wall.reason if not valid and self.target is None and wall is not None else 'ok')
        return self._drive(self.state,direction,steering,dt,reason,distance_error,yaw_error,
                           weight,heading_correction)

    def _drive(self,state,direction,steering,dt,reason,distance_error=0.,yaw_error=0.,
               weight=0.,heading_correction=0.):
        limit=self.cfg['max_steering_rad'];rate=self.cfg['steering_rate_rad_s']*dt
        steering=max(-limit,min(limit,steering))
        steering=max(self.previous_steering-rate,min(self.previous_steering+rate,steering))
        self.previous_steering=steering
        return Decision(state,direction*self.cfg['speed_m_s'],steering,reason,self.target,distance_error,yaw_error,weight,heading_correction)

    def _stop(self,state,reason):
        self.previous_steering=0.0
        return Decision(state,0.0,0.0,reason,self.target)
