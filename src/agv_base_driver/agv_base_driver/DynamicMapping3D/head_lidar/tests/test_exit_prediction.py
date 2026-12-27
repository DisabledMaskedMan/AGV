import pytest
from DynamicMapping3D.head_lidar.tests.test_front_continuity import EntryWorld, controller, missing
from DynamicMapping3D.head_lidar.tests.test_front_fusion import lock_tracker, measurement, pose


def test_exit_short_dropout_and_measured_zone():
    c=controller(EntryWorld()); c.front_tracker=lock_tracker()
    snap=measurement(.3); missing(snap,'front_pose_unavailable')
    c.front_tracker.update(snap,.3,1)
    # Wall at x=4.2, target S distance 8.2; moving backwards increases distance.
    allowed,mode,d=c._exit_front_mode(snap,front=None,pose=pose(.3,x=-1),scan_ok=True,target=8.2)
    assert allowed and mode=='odometry_prediction' and d==pytest.approx(5.2)
    allowed,mode,d=c._exit_front_mode(snap,front=None,pose=pose(.4,x=-3.6),scan_ok=True,target=8.2)
    assert not allowed and mode=='front_near_target_wait'
    assert not c._exit_front_mode(snap,front=None,pose=pose(.5,x=-1),scan_ok=True,target=8.2)[0]


def test_exit_conflict_and_stale_scan_stop():
    c=controller(EntryWorld());c.front_tracker=lock_tracker()
    snap=measurement(.3);missing(snap,'front_ambiguous');c.front_tracker.update(snap,.3,1)
    assert not c._exit_front_mode(snap,front=None,pose=pose(.3,x=-1),scan_ok=True,target=8.2)[0]
    c.front_tracker.conflict=False
    assert not c._exit_front_mode(snap,front=None,pose=pose(.3,x=-1),scan_ok=False,target=8.2)[0]


@pytest.mark.parametrize('entry',[1,-1])
def test_trip_exit_dropout_keeps_motion_and_requires_real_s(entry):
    w=EntryWorld(entry);c=controller(w)
    c.run_segment('mapping_s_to_a',direction=entry)
    def dropout(s):
        if .65 < entry*w.x < 1.2:
            return missing(s,'front_pose_unavailable')
        return s
    w.transform=dropout
    result=c.run_segment('mapping_a_to_s',direction=-entry)
    rows=[s for s in c.samples if s['segment_name']=='mapping_a_to_s'
          and .7<entry*s['wheel_pose']['x']<1.15]
    assert rows and all(s['speed_m_s']*entry<0 for s in rows)
    assert all(s['front_wall_m'] is None for s in rows)
    assert result['final_wall_m']==pytest.approx(4.2,abs=.011)
