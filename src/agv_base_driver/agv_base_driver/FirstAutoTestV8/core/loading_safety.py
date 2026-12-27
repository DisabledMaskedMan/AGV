"""Pure configuration and entry-trigger geometry for optional loading safety."""
from dataclasses import dataclass
import math
from collections.abc import Mapping
from urllib.parse import urlsplit


class LoadingSafetyError(RuntimeError):
    """Fail the current batch; never replay its route or pickup request."""


@dataclass(frozen=True)
class LoadingSafetyConfig:
    suspended_enabled: bool = False
    cargo_enabled: bool = False
    enable_distance_m: float = .30
    switch_timeout_s: float = 1.
    control_url: str = 'ws://127.0.0.1:8090/api/obstacle-control/ws'
    door_inside_m: float = 1.0
    door_outside_m: float = 1.0
    person_detection_enabled: bool = False

    @property
    def channels(self):
        return (('cargo',) if self.cargo_enabled else ()) + (
            ('suspended143','suspended110') if self.suspended_enabled else ())

    @classmethod
    def load(cls, raw):
        value=raw.get('loading_safety', {})
        if not isinstance(value, Mapping): raise ValueError('loading_safety must be an object')
        result=cls(**value)
        if any(type(getattr(result, name)) is not bool for name in
               ('suspended_enabled', 'cargo_enabled', 'person_detection_enabled')):
            raise ValueError('loading_safety switches must be Bool')
        for name in ('enable_distance_m','switch_timeout_s','door_inside_m','door_outside_m'):
            v=getattr(result,name)
            if type(v) not in (int,float) or not math.isfinite(v) or v<=0:
                raise ValueError('loading_safety.'+name+' must be finite and positive')
        if not isinstance(result.control_url,str): raise ValueError('loading_safety.control_url must be a websocket URL')
        parsed=urlsplit(result.control_url)
        if parsed.scheme not in ('ws','wss') or not parsed.hostname:
            raise ValueError('loading_safety.control_url must be a websocket URL')
        return result


class EntryTrigger:
    def __init__(self, start, target, radius):
        self.last=tuple(start[:2]);self.target=tuple(target[:2]);self.radius=radius
        dx,dy=self.target[0]-start[0],self.target[1]-start[1]
        length=math.hypot(dx,dy)
        self.direction=(dx/length,dy/length) if length>1e-9 else (0.,0.)

    def sample(self, pose):
        current=tuple(pose[:2]);tx,ty=self.target
        if math.hypot(current[0]-tx,current[1]-ty)<=self.radius:
            self.last=current
            return True
        dx,dy=current[0]-self.last[0],current[1]-self.last[1]
        length2=dx*dx+dy*dy
        u=max(0.,min(1.,((tx-self.last[0])*dx+(ty-self.last[1])*dy)/length2)) if length2 else 0.
        crossed=math.hypot(self.last[0]+u*dx-tx,self.last[1]+u*dy-ty)<=self.radius
        passed=(current[0]-tx)*self.direction[0]+(current[1]-ty)*self.direction[1]>self.radius
        self.last=current
        if crossed or passed:
            raise LoadingSafetyError('Missed loading detector entry trigger; stop instead of enabling late')
        return False
