"""Native parity and failure semantics; no vehicle connection."""
import copy
import math
import numpy as np
import pytest
from DynamicMapping3D.head_lidar import compute
from DynamicMapping3D.head_lidar.config import load, motion_config, workflow_config, SIDE_DEFAULTS
from DynamicMapping3D.head_lidar.geometry import WallDetector
from DynamicMapping3D.head_lidar.front_fusion import fit_guided_front, FRONT_DEFAULTS
from DynamicMapping3D.head_lidar.front_diagnostics import WallDistanceError
from DynamicMapping3D.head_lidar.tests.test_front_fusion import scene, corridor


@pytest.mark.parametrize('yaw', [0, -5, 5, -10, 10, -15, 15, -20, 20])
@pytest.mark.parametrize('length', [2.5, 4.2, 7.])
def test_geometry_parity(yaw, length):
    yaw=math.radians(yaw)
    points = scene(length, yaw, .15, 1)
    results = []
    for backend in ('python', 'cpp'):
        diag = {}
        w = WallDetector(copy.deepcopy(SIDE_DEFAULTS), backend).estimate(points, frame_id='a', timestamp=1, diagnostics=diag)
        fd = {}
        f = fit_guided_front(points, corridor(yaw, .15), FRONT_DEFAULTS, 1, 30, fd, backend=backend)
        results.append((w, diag, f, fd))
    a, b = results
    assert a[0].valid == b[0].valid and a[0].reason == b[0].reason
    for key in ('left_m','right_m','width_m','left_yaw','right_yaw','rms_m'):
        assert abs(getattr(a[0], key)-getattr(b[0], key)) <= 1e-5
    assert abs(a[2].distance_m-b[2].distance_m) <= 1e-5
    assert abs(a[2].angle_error_rad-b[2].angle_error_rad) <= 1e-5
    assert np.array_equal(a[3]['inliers'], b[3]['inliers'])


@pytest.mark.parametrize('kind', ['side', 'few', 'ambiguous'])
def test_rejection_parity(kind):
    if kind == 'side':
        points = np.column_stack((np.linspace(0, 8, 500), np.ones(500)))
    elif kind == 'few':
        points = np.array([[4., 0.], [4., .1]])
    else:
        points = np.vstack([np.column_stack((np.full(100, d), np.linspace(-.8,.8,100))) for d in (3., 4.)])
    reasons = []
    for backend in ('python','cpp'):
        with pytest.raises(WallDistanceError) as caught:
            fit_guided_front(points, corridor(), FRONT_DEFAULTS, 1, 30, {}, backend=backend)
        reasons.append(str(caught.value))
    assert reasons[0] == reasons[1]


def test_startup_voxel_and_residual_parity():
    from DynamicMapping3D.head_lidar.bootstrap import legacy_path
    legacy_path()
    from FirstAutoTestV8.core import carriage_model as core
    points = np.random.default_rng(27).normal(size=(1200,2))
    original = core._evaluate(points, np.array([4.,1.]), .17, 4.2, 2.1, .05)
    expected = core.voxel_downsample(points,.025)
    restore = compute.install_startup('cpp')
    try:
        actual = core._evaluate(points, np.array([4.,1.]), .17, 4.2, 2.1, .05)
        assert np.allclose(expected,core.voxel_downsample(points,.025),rtol=0,atol=1e-14)
        assert original['supports']==actual['supports']
        assert np.array_equal(original['inliers'],actual['inliers'])
        assert np.allclose(original['residual'],actual['residual'],rtol=0,atol=1e-14)
        assert np.allclose(original['coverages'],actual['coverages'],rtol=0,atol=1e-14)
    finally:
        restore()


def test_backend_configuration_and_preflight():
    cfg=load();cfg['compute_backend']='cpp'
    assert motion_config(cfg)['head_compute_backend']=='cpp'
    assert workflow_config(cfg)['mapping']['head_compute_backend']=='cpp'
    assert compute.preflight('cpp')['build_version']
    with pytest.raises(ValueError):compute.preflight('unknown')


def test_cli_python_rollback_does_not_require_extension(monkeypatch,tmp_path):
    from DynamicMapping3D.head_lidar.main import main
    empty=tmp_path/'empty.jsonl';empty.write_text('')
    def missing():raise compute.ComputeError('test extension unavailable')
    monkeypatch.setattr(compute,'native',missing)
    assert main(['--compute-backend','cpp','--replay',str(empty)])==1
    assert main(['--compute-backend','python','--replay',str(empty)])==0


def test_computation_error_cannot_be_a_missing_front(monkeypatch):
    from types import SimpleNamespace
    from DynamicMapping3D.head_lidar.capture import CaptureService
    from DynamicMapping3D.head_lidar.tests.test_recording_dashboard import packet
    c=SimpleNamespace(side_cfg=copy.deepcopy(SIDE_DEFAULTS),clock=lambda:1.,
                      detector=WallDetector(copy.deepcopy(SIDE_DEFAULTS),'python'),front_guided=True)
    def broken(*args):raise compute.ComputeError('simulated native failure')
    c.front_fitter=SimpleNamespace(estimate=broken)
    cap=CaptureService(c,SimpleNamespace(put=lambda *a,**kw:None))
    with pytest.raises(compute.ComputeError,match='simulated native failure'):cap.consume(packet())
    # Test the low-level wrapper as well as CaptureService's explicit rethrow.
    monkeypatch.setattr(compute,'native',lambda: object())
    with pytest.raises(compute.ComputeError):compute.call('scan',None)


def test_native_startup_roi_and_transforms():
    from DynamicMapping3D.head_lidar.bootstrap import legacy_path
    legacy_path()
    from FirstAutoTestV8.core import carriage_model as core
    points=np.random.default_rng(5).normal(size=(700,2))
    extrinsic=dict(x=.7,y=-.2,yaw=.1);pose=dict(x=10.,y=-3.,yaw=-.3)
    kwargs=dict(pose=pose,extrinsic=extrinsic,roll=.03,pitch=-.1)
    a=core.scan_points_to_map(points,**kwargs)
    slope=dict(kwargs,reference_roll=.01,reference_pitch=.02,laser_height_m=1.66)
    b=core.scan_points_to_map_slope(points,**slope)
    restore=compute.install_startup('cpp')
    try:
        assert np.allclose(a,core.scan_points_to_map(points,**kwargs),rtol=0,atol=1e-12)
        assert np.allclose(b,core.scan_points_to_map_slope(points,**slope),rtol=0,atol=1e-12)
        rows=np.array([[1.,math.radians(-30),.5,1.,2.],[2.,math.radians(30),15.,3.,4.],
                       [3.,math.radians(31),3.,5.,6.]])
        out=compute.call('roi_records',rows,-30.,30.,.5,15.)
        assert np.array_equal(out,rows[:2])
    finally:restore()


@pytest.mark.parametrize('length',[2.8,4.2,6.])
@pytest.mark.parametrize('yaw_deg',[-20.,0.,20.])
def test_startup_model_parity(length,yaw_deg):
    from DynamicMapping3D.head_lidar.bootstrap import legacy_path
    legacy_path()
    from FirstAutoTestV8.core import carriage_model as core
    yaw=math.radians(yaw_deg)
    x=np.linspace(1.,1.+length,180)
    points=np.vstack([np.column_stack((x,np.full(len(x),y))) for y in (-1.05,1.05)]+
                     [np.column_stack((np.full(180,1.+length),np.linspace(-1.05,1.05,180)))])
    points+=np.random.default_rng(7).normal(0,.002,size=points.shape)
    points=points@np.array([[math.cos(yaw),math.sin(yaw)],[-math.sin(yaw),math.cos(yaw)]])
    kwargs=dict(length_m=length,width_m=2.1,require_both_sides=True,expected_yaw=math.pi+yaw,
                dimension_tolerance_m=.1)
    expected=core.fit_carriage_model(points,**kwargs)
    restore=compute.install_startup('cpp')
    try:actual=core.fit_carriage_model(points,**kwargs)
    finally:restore()
    assert np.allclose(expected.front_left,actual.front_left,rtol=0,atol=.001)
    assert abs(math.atan2(math.sin(expected.yaw-actual.yaw),math.cos(expected.yaw-actual.yaw)))<=math.radians(.02)
    assert abs(expected.observed_length_m-actual.observed_length_m)<=.001
    assert abs(expected.observed_side_distance_m-actual.observed_side_distance_m)<=.001
