import math

import pytest

from agv_base_driver.FirstAutoTestV8.diagnostics.native_motion_timing import (
    rigid_point, source_stamp, summarize,
)


def test_full_rotation_on_ramp():
    transform=dict(translation=dict(x=1,y=2,z=3),
        rotation=dict(x=0,y=math.sin(math.pi/4),z=0,w=math.cos(math.pi/4)))
    assert rigid_point(transform,dict(x=1,y=0,z=0)) == pytest.approx([1,2,2])


def test_invalid_clock_rejected():
    with pytest.raises(ValueError):
        source_stamp(dict(stamp=dict(secs=1,nsecs=10**9)))


def test_restamped_transform_and_stale_delivery_are_visible():
    transform=dict(translation=dict(x=1,y=2,z=0),rotation=dict(x=0,y=0,z=0,w=1))
    rows=[]
    for sec in (10,11,12):
        rows.append(dict(received_wall=12.1,message=dict(op='publish',topic='/tf',msg=dict(transforms=[
            dict(header=dict(frame_id='map',seq=0,stamp=dict(secs=sec,nsecs=0)),
                 child_frame_id='odom',transform=transform)]))))
    r=summarize(rows)
    source=r['sources']['/tf:map:odom']
    assert source['content_changes']==0
    assert source['distinct_stamps']==3
    assert source['older_than_half_second']==2
    assert not r['eligible']


def test_future_transform_is_never_used_for_past_odom():
    transform=dict(translation=dict(x=1,y=2,z=0),rotation=dict(x=0,y=0,z=0,w=1))
    rows=[dict(received_wall=10.1,message=dict(op='publish',topic='/odom',msg=dict(
        header=dict(frame_id='odom',stamp=dict(secs=10,nsecs=0),seq=1),child_frame_id='base_link',
        pose=dict(pose=dict(position=dict(x=0,y=0,z=0))))))]
    rows.append(dict(received_wall=10.1,message=dict(op='publish',topic='/tf',msg=dict(transforms=[dict(
        header=dict(frame_id='map',stamp=dict(secs=10,nsecs=10000000)),child_frame_id='odom',transform=transform)]))))
    assert summarize(rows)['composition']['samples']==0
    rows[-1]['message']['msg']['transforms'][0]['header']['stamp']=dict(secs=9,nsecs=990000000)
    result=summarize(rows)
    assert result['composition']['samples']==1
    assert result['composition']['last']['position']==[1,2,0]
    assert not result['eligible']
