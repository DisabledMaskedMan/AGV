import math
import pytest
from DynamicMapping3D.head_lidar.mapping import HeadMappingController

def test_front_wall_missing_does_not_become_a_centerline_measurement():
    obj=object.__new__(HeadMappingController)
    obj.side_cfg={'max_scan_age_s':.5}
    obj._front_recovery=True
    obj._front_candidates=[]
    obj._front_last_id=None
    obj._front_accepted=None
    obj.reference_anchor=None
    assert obj._front_distance({'scan_ok':False},10,traveled_m=0) is None
    assert obj.reference_anchor is None

def test_startup_heading_is_unoriented_parallel_axis():
    from DynamicMapping3D.head_lidar.startup import scan_result_geometry
    from DynamicMapping3D.head_lidar.bootstrap import legacy_path
    legacy_path()
    from FirstAutoTestV8.main import _parallel_mapping_yaw
    assert _parallel_mapping_yaw(-math.pi+.02,math.pi-.03)==pytest.approx(math.pi-.03)

