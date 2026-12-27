import threading
import time
from types import SimpleNamespace
import numpy as np
from DynamicMapping3D.head_lidar.capture import _update_pose_context
from DynamicMapping3D.head_lidar.front_fusion import associated_pose


def test_cache_busy_then_matching_sample():
    now=time.monotonic()
    class History:
        calls=0
        def read(self):
            self.calls+=1
            if self.calls<3:return None
            return np.array([[1,2,0,now,0,1]],dtype=float)
    class Service:
        fusion_context={'feedback_timeout_s':1.}
        def update_context(self,x): self.fusion_context=x
    s=Service();h=History()
    _update_pose_context(s,h,{'scan_received_at':now},threading.Event())
    assert h.calls==3 and associated_pose(s.fusion_context,now)['x']==1
    assert s.fusion_context['association_diagnostics']['retry_s']>=.002


def test_delayed_pose_over_budget_is_not_fabricated():
    now=time.monotonic()
    class History:
        def read(self):return np.array([[1,2,0,now-.2,0,1]],dtype=float)
    class Service:
        fusion_context={'feedback_timeout_s':1.}
        def update_context(self,x):self.fusion_context=x
    s=Service()
    _update_pose_context(s,History(),{'scan_received_at':now},threading.Event())
    assert associated_pose(s.fusion_context,now) is None
    assert .09<=s.fusion_context['association_diagnostics']['retry_s']<.3
