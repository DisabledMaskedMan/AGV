import copy
import math
import numpy as np
import pytest
from DynamicMapping3D.head_lidar.config import SIDE_DEFAULTS,load
from DynamicMapping3D.head_lidar.geometry import WallDetector
from DynamicMapping3D.head_lidar.scans import ScanDecoder,points_from_packet
from DynamicMapping3D.head_lidar.startup import scan_result_geometry

def walls_points(width=2.1,theta=0,left=None):
    left=width/2 if left is None else left
    axis=np.array([math.cos(theta),math.sin(theta)])
    normal=np.array([-math.sin(theta),math.cos(theta)])
    along=np.linspace(-1.5,2.5,140)
    return np.concatenate([along[:,None]*axis+left*normal,along[:,None]*axis-(width-left)*normal])

def test_perpendicular_wall_ranges_when_yawed():
    d=WallDetector(copy.deepcopy(SIDE_DEFAULTS))
    w=d.estimate(walls_points(2.16,.12,left=1.18),frame_id='1',timestamp=0)
    assert w.valid
    assert w.left_m==pytest.approx(1.18,abs=.003)
    assert w.right_m==pytest.approx(.98,abs=.003)
    assert w.width_m==pytest.approx(2.16,abs=.003)
    assert w.left_yaw==pytest.approx(.12,abs=.003)

@pytest.mark.parametrize('width,valid',[(2.0,True),(2.2,True),(1.9,False),(2.3,False)])
def test_width_gate(width,valid):
    w=WallDetector(copy.deepcopy(SIDE_DEFAULTS)).estimate(walls_points(width),frame_id='a',timestamp=0)
    assert w.valid is valid

def test_noisy_side_walls_survive_front_wall_and_scattered_clutter():
    rng=np.random.default_rng(23)
    clean=walls_points(2.16,.08,left=1.18)
    noisy=clean+rng.normal(0,.008,clean.shape)
    front=np.column_stack([np.full(100,2.8),np.linspace(-1,1,100)])
    clutter=rng.uniform([-1.5,-1.8],[3,1.8],(100,2))
    w=WallDetector(copy.deepcopy(SIDE_DEFAULTS)).estimate(
        np.concatenate([noisy,front,clutter]),frame_id='clutter',timestamp=0)
    assert w.valid
    assert w.left_m==pytest.approx(1.18,abs=.02)
    assert w.width_m==pytest.approx(2.16,abs=.02)
    assert w.left_yaw==pytest.approx(.08,abs=.02)

def test_separate_corner_clusters_cannot_masquerade_as_continuous_walls():
    x=np.concatenate([np.linspace(-2,-1.9,40),np.linspace(1.9,2,40)])
    points=np.concatenate([np.column_stack([x,np.full_like(x,1.05)]),
                           np.column_stack([x,np.full_like(x,-1.05)])])
    w=WallDetector(copy.deepcopy(SIDE_DEFAULTS)).estimate(points,frame_id='corners',timestamp=0)
    assert not w.valid


@pytest.mark.parametrize('entry',[1,-1])
def test_visible_carriage_ahead_does_not_prove_sensor_is_inside(entry):
    points=walls_points(width=2.16,left=.74)
    points[:,0]=entry*(points[:,0]+4.)
    detector=WallDetector(copy.deepcopy(SIDE_DEFAULTS));diag={}
    w=detector.estimate(points,frame_id='ahead',timestamp=0,diagnostics=diag)
    assert w.valid and not w.beside_sensor
    assert not diag['entry_evidence']['beside_sensor']
    points[:,0]-=entry*4.
    w=detector.estimate(points,frame_id='beside',timestamp=1)
    assert w.valid and w.beside_sensor


def test_dense_distant_background_cannot_crowd_out_near_carriage():
    near=walls_points(width=2.16,left=.78)
    x=np.linspace(-10,18,3000)
    background=np.vstack([np.column_stack([x,np.full_like(x,y)])
                          for y in (8.,8.5,-4.,-4.2)])
    diag={}
    w=WallDetector(copy.deepcopy(SIDE_DEFAULTS)).estimate(
        np.vstack([background,near]),frame_id='background',timestamp=0,diagnostics=diag)
    assert w.valid and w.beside_sensor
    assert w.left_m==pytest.approx(.78,abs=.003)
    assert w.right_m==pytest.approx(1.38,abs=.003)
    assert diag['far_background_count']==len(background)
    assert len(diag['fit_points'])==len(near)
    assert all(abs(y)<=2.2 for x,y in diag['fit_points'])
    assert all(abs(c['offset_m'])<2.2 for items in diag['candidates'].values() for c in items)

def response(stamp=None,offset=None,frame='scan_link',values=None):
    item={'name':'scan','rame_id':frame,'scan':values or [1000,1100],
          'angle_start':0,'increment':.1,'range_min':.05,'range_max':30}
    if stamp is not None: item['header']={'stamp':{'sec':stamp,'nanosec':0}}
    if offset is not None: item['laserOffset']=offset
    return {'op':'publish','topic':'/scan','msg':[item]}

def test_upstream_yaw_applied_once_no_translation_in_sensor_ranges():
    decoder=ScanDecoder(SIDE_DEFAULTS,clock=lambda:1)
    packet=decoder.decode(response(1,[.94,.2,math.pi/2]))
    points=points_from_packet(packet)
    assert points[0]==pytest.approx([0,1])
    assert packet['laser_offset']=={'x':.94,'y':.2,'yaw':math.pi/2}

def test_no_new_extrinsics_when_absent_upstream():
    packet=ScanDecoder(SIDE_DEFAULTS,clock=lambda:1).decode(response(1))
    assert 'laser_offset' not in packet

def test_content_repeats_do_not_renew_freshness():
    now=[1.]
    decoder=ScanDecoder(SIDE_DEFAULTS,clock=lambda:now[0])
    first=decoder.decode(response())
    now[0]=2
    repeated=decoder.decode(response())
    assert repeated['scan_received_at']==first['scan_received_at']==1
    assert repeated['message_received_at']==2
    assert repeated['scan_freshness_basis']=='content_change'

def test_duplicate_bridge_publications_skip_reprojection_but_preserve_raw_header(monkeypatch):
    import DynamicMapping3D.head_lidar.scans as scans
    now=[1.]
    decoder=ScanDecoder(SIDE_DEFAULTS,clock=lambda:now[0])
    first=decoder.decode(response(offset=[.925,0,-.0175]))
    def unexpected_projection(packet):pytest.fail('duplicate scan was converted again')
    monkeypatch.setattr(scans,'points_from_packet',unexpected_projection)
    now[0]=1.2
    repeated=decoder.decode(response(offset=[.925,0,-.0175]))
    assert repeated['frame_id']==first['frame_id']
    assert repeated['scan_received_at']==1 and repeated['message_received_at']==1.2
    assert repeated['source_raw']['laserOffset']==[.925,0,-.0175]


def test_cached_duplicate_cannot_bypass_geometry_or_timeout_validation():
    decoder=ScanDecoder(SIDE_DEFAULTS)
    data=response();decoder.decode(data)
    data['msg'][0]['increment']=0
    with pytest.raises(ValueError,match='geometry'):decoder.decode(data)
    data=response();decoder.decode(data)
    data['msg'][0]['timeoutSec']=1
    with pytest.raises(ValueError,match='timeout'):decoder.decode(data)

def test_fresh_source_stamp_allows_identical_ranges():
    now=[1.]
    decoder=ScanDecoder(SIDE_DEFAULTS,clock=lambda:now[0])
    first=decoder.decode(response(10))
    now[0]=1.1
    second=decoder.decode(response(11))
    assert second['frame_id']!=first['frame_id']
    assert second['scan_received_at']==1.1
    with pytest.raises(ValueError,match='backwards'): decoder.decode(response(9))

def test_identical_stamp_with_changed_sequence_does_not_create_a_new_frame():
    now=[1.]
    decoder=ScanDecoder(SIDE_DEFAULTS,clock=lambda:now[0])
    data=response(10);data['msg'][0]['header']['seq']=1
    first=decoder.decode(data)
    now[0]=2;data['msg'][0]['header']['seq']=2
    assert decoder.decode(data)['scan_received_at']==first['scan_received_at']

def test_regressing_sequence_without_stamp_is_rejected():
    decoder=ScanDecoder(SIDE_DEFAULTS)
    data=response();data['msg'][0]['seq']=10;decoder.decode(data)
    data['msg'][0]['seq']=9
    with pytest.raises(ValueError,match='sequence moved backwards'): decoder.decode(data)

def test_wrong_sensor_cannot_be_selected():
    with pytest.raises(ValueError,match='frame mismatch'):
        ScanDecoder(SIDE_DEFAULTS).decode(response(1,frame='scan4_link'))

def test_standard_ros_meters_and_missing_frame_rejected():
    decoder=ScanDecoder(SIDE_DEFAULTS,clock=lambda:1)
    data={'op':'publish','topic':'/scan','msg':{'header':{'frame_id':'scan_link'},
          'ranges':[1,2],'angle_min':0,'angle_increment':.1,'range_min':.05,'range_max':30}}
    assert decoder.decode(data)['scan']==[1000,2000]
    data['msg']['header']={}
    with pytest.raises(ValueError): decoder.decode(data)

def test_start_scan_centerline_recovers_raw_corner_without_pickup_offset():
    from types import SimpleNamespace
    result=SimpleNamespace(carriage_angle=math.pi,carriage_width=2.1,carriage_length=4.2,
                           point_20=(2.7,.8,math.pi))
    geometry=scan_result_geometry(result,{'longitudinal_m':.3,'lateral_m':.25})
    assert geometry['front_left']==pytest.approx([3,1.05])
    assert geometry['centerline']['x']==pytest.approx(3)
    assert geometry['centerline']['y']==pytest.approx(0)
    assert geometry['entrance_center']==pytest.approx([-1.2,0])

def test_default_mode_and_external_calibration_contract(tmp_path):
    assert load()['mode']=='observe'
    p=tmp_path/'bad.json';p.write_text('{"side_wall":{"laser_offset":[0,0,0]}}')
    with pytest.raises(ValueError,match='extrinsics'): load(p)
