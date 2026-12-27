"""Geometry and existing-fit data plumbing only; no hardware or ROS."""
import math
from copy import deepcopy
import numpy as np
import pytest
from agv_base_driver.FirstAutoTestV8 import main
from agv_base_driver.FirstAutoTestV8.config import CONFIG
from agv_base_driver.FirstAutoTestV8.core.models import CarriageScanResult
from agv_base_driver.FirstAutoTestV8.core.carriage_model import CarriageModelEstimate, LeftWallEstimate
from agv_base_driver.FirstAutoTestV8.core.wall_anchor import point_at_wall_distances, wall_distances
from agv_base_driver.FirstAutoTestV8.workflows.turnaround import prepare_placement_tasks


def reference(yaw, skew=0., origin=(10., 1.)):
    f=np.array((math.cos(yaw),math.sin(yaw)))
    side=np.array((-math.sin(yaw+skew),math.cos(yaw+skew)))
    return dict(front=[*f,-float(f@origin)], side=[*side,-float(side@origin)],
                orthogonal_tolerance_deg=8.)


@pytest.mark.parametrize('yaw', [0., math.pi/6, math.pi/2, -3.1365610124646373])
@pytest.mark.parametrize('skew', [0., math.radians(2.), -math.radians(2.)])
def test_first_distances_and_rigid_layout(yaw,skew,monkeypatch):
    ref=reference(yaw,skew)
    anchor=np.array(point_at_wall_distances(ref,.8,.55))
    assert wall_distances(ref,anchor)==pytest.approx((.8,.55),abs=1e-10)
    monkeypatch.setitem(CONFIG,'point20_base',dict(CONFIG['point20_base'],**{'前后偏移':.8,'横向偏移':.55}))
    scan=CarriageScanResult((0,0,yaw),4.2,2.1,yaw,(0,0,0),front_left=(10.,1.),wall_reference=ref)
    before=deepcopy(CONFIG)
    tasks=prepare_placement_tasks(scan,wall_anchored=True)
    assert CONFIG==before
    offsets=CONFIG['box_layouts'][CONFIG['active_box_layout']]['箱位中心偏移']
    u=np.array((math.cos(yaw),math.sin(yaw))); v=np.array((-u[1],u[0]))
    for i,t in enumerate(tasks,1):
        delta=np.array(t.point_20[:2])-anchor
        assert (float(delta@u),float(delta@v))==pytest.approx((offsets[i]['前后'],offsets[i]['横向']),abs=1e-10)
    distance=np.linalg.norm(np.array(tasks[1].point_20[:2])-tasks[0].point_20[:2])
    assert distance==pytest.approx(offsets[2]['横向'])


@pytest.mark.parametrize('sign',[1.,-1.])
def test_reuses_existing_line_and_corrects_mixed_corner(monkeypatch,sign):
    calls=[]
    # Model side is y=1.00, already-fitted actual side is y=1.03.
    estimate=CarriageModelEstimate((10.,1.),0.,.001,100,2.,4.,4.,100)
    wall=LeftWallEstimate(0.,.001,100,4.,(0.,sign),-1.03*sign)
    def existing(*args,**kwargs):
        calls.append(1); return wall
    monkeypatch.setattr(main,'fit_left_wall_yaw',existing)
    monkeypatch.setitem(CONFIG,'carriage_yaw_source','left_wall')
    yaw,diag=main._select_carriage_yaw([(None,estimate)]*3,estimate,CONFIG['carriage_model'])
    assert len(calls)==3  # exactly the pre-existing once-per-frame calls
    ref=diag['wall_reference']
    point=point_at_wall_distances(ref,.8,.55)
    assert point==pytest.approx((10.8,1.58))
    assert wall_distances(ref,point)==pytest.approx((.8,.55))
    assert len(ref['side_frame_lines'])==3


@pytest.mark.parametrize('bad',[None,{}, {'front':[1,0,0],'side':[1,0,0]},
    {'front':[1,0,0],'side':[0,2,0]}, {'front':[1,0,0],'side':[0,1,float('nan')]},
    {'front':[1,0,0],'side':[.5,math.sqrt(.75),0]}])
def test_invalid_reference_rejected(bad):
    with pytest.raises(ValueError): point_at_wall_distances(bad,.8,.55)


def test_missing_reference_blocks_global_but_preserves_legacy():
    scan=CarriageScanResult((0,0,0),4.2,2.1,0,(0,0,0),front_left=(10,1))
    with pytest.raises(ValueError): prepare_placement_tasks(scan,wall_anchored=True)
    assert len(prepare_placement_tasks(scan))==6


@pytest.mark.parametrize('backend',['python','cpp'])
def test_existing_tls_coefficients_reach_anchor_on_both_backends(monkeypatch,backend):
    from agv_base_driver.FirstAutoTestV8.core import carriage_model as cm
    if backend == 'cpp':
        from DynamicMapping3D.head_lidar import compute
        compute.preflight('cpp')
        def tls(points):
            line=compute.call('tls',np.asarray(points,dtype=float))
            return np.asarray(line['normal']),line['d'],np.asarray(line['direction'])
        monkeypatch.setattr(cm,'_refine_line',tls)
    # Existing fitter runs once per frame. Actual side is 3 cm from model side.
    side=np.column_stack((np.linspace(.1,4.1,160),np.full(160,.03)))
    front=np.column_stack((np.zeros(80),np.linspace(.1,2.,80)))
    right=np.column_stack((np.linspace(.1,4.1,160),np.full(160,2.1)))
    cloud=np.vstack((side,front,right))
    estimate=cm.CarriageModelEstimate((0.,0.),0.,.001,400,2.,4.,4.,400)
    monkeypatch.setitem(CONFIG,'carriage_yaw_source','left_wall')
    _,diag=main._select_carriage_yaw([(cloud,estimate)],estimate,CONFIG['carriage_model'])
    anchor=point_at_wall_distances(diag['wall_reference'],.8,.55)
    assert anchor==pytest.approx((.8,.58),abs=1e-8)
