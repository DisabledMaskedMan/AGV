from types import SimpleNamespace
import pytest
from DynamicMapping3D.head_lidar.map_handoff import MapHandoff


class Device(MapHandoff):
    def __init__(self, fault=None):
        self.t=0.;self.fault=fault;self.calls=0
        self._handoff_clock=lambda:self.t
        self._handoff_sleep=lambda dt:setattr(self,'t',self.t+dt)
        self.cfg=dict(anchor_position_span_m=.02,anchor_yaw_span_deg=.5)
        self.s=SimpleNamespace(local_map='local')
    def initialization_feedback(self,timeout=None):
        self.calls+=1
        if self.fault=='timeout' and self.t>=2:
            self.t+=timeout;raise TimeoutError('no feedback')
        return dict(available=True,map_name='wrong' if self.fault=='map' else 'local',
            statuCode=6,stationary_safe=self.fault!='moving',pose_probability=.6,
            pose6d=[10 if self.t<1 else (self.t if self.fault=='drift' else 0),0,0,0,0,0])


def test_uses_last_second_after_early_pose_change():
    d=Device();r=d.initialization_feedback_window()
    assert d.t==pytest.approx(3) and r['feedback_stable']
    assert r['pose6d'][0]==0 and r['score_min']==.6 and d.calls>10


@pytest.mark.parametrize('fault',['timeout','map','moving','drift'])
def test_bad_final_second_never_reports_stable(fault):
    r=Device(fault).initialization_feedback_window()
    assert not r['feedback_stable']
