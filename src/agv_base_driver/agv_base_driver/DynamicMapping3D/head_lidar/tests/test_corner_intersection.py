import math
import numpy as np
import pytest
from FirstAutoTestV8.core.carriage_model import CarriageModelEstimate, CarriageModelError
from FirstAutoTestV8.core.corner_intersection import fit_front_left_intersection


def fixture_cloud(skew=.8, right_shift=0):
    rng = np.random.default_rng(14)
    corner = np.array([8., 1.])
    yaw = -3.10
    axis = np.array([math.cos(yaw), math.sin(yaw)])
    side = np.array([-axis[1], axis[0]])
    front_axis = side*math.cos(math.radians(skew))+axis*math.sin(math.radians(skew))
    front = corner+np.linspace(.01, 2.09, 230)[:, None]*front_axis+rng.normal(0,.001,(230,1))*axis
    left = corner+np.linspace(.01, 4.19, 250)[:, None]*axis+rng.normal(0,.001,(250,1))*side
    right = corner+(2.1+right_shift)*side+np.linspace(.01,4.19,700)[:,None]*axis
    seed = CarriageModelEstimate(tuple(corner+.01), yaw, .01, 500, 1.8, 3.5, 3.5, 1180, 2.1, 4.2)
    model = dict(length_m=4.2,width_m=2.1,ransac_threshold_m=.025,min_line_inliers=20,
                 min_front_coverage_m=1.6,min_side_coverage_m=2.5,max_rms_error_m=.05,
                 orthogonal_tolerance_deg=8.,parallel_tolerance_deg=12.)
    return np.vstack([front,left,right]), seed, model, corner, yaw


def test_independent_intersection_respects_nonrectangular_corner_and_right_wall():
    cloud, seed, model, truth, yaw = fixture_cloud()
    result, selected, reference, detail = fit_front_left_intersection(cloud, seed, model)
    assert np.linalg.norm(np.array(result)-truth)<.002
    assert abs(math.atan2(math.sin(selected-yaw),math.cos(selected-yaw)))<.001
    assert detail['wall_angle_deg'] == pytest.approx(89.2,abs=.1)
    for name in ('front','side'):
        line=reference[name]
        assert np.dot(line[:2],result)+line[2] == pytest.approx(0,abs=1e-10)
    altered,_,_,_,_=fixture_cloud(right_shift=.15)
    assert fit_front_left_intersection(altered,seed,model)[0] == pytest.approx(result,abs=1e-12)


def test_missing_wall_rejects_without_fallback():
    cloud,seed,model,_,_=fixture_cloud()
    with pytest.raises(CarriageModelError):fit_front_left_intersection(cloud[:230],seed,model)
    cloud[0,0]=np.nan
    with pytest.raises(CarriageModelError):fit_front_left_intersection(cloud,seed,model)


def test_angle_gate_rejects():
    cloud,seed,model,_,_=fixture_cloud(skew=2.)
    model['orthogonal_tolerance_deg']=.5
    with pytest.raises(CarriageModelError):fit_front_left_intersection(cloud,seed,model)


def test_native_tls_agrees_and_default_selection_is_unchanged(monkeypatch):
    from FirstAutoTestV8 import main
    from DynamicMapping3D.head_lidar import compute
    cloud,seed,model,_,_=fixture_cloud()
    py=fit_front_left_intersection(cloud,seed,model)
    restore=compute.install_startup('cpp')
    try:
        native=fit_front_left_intersection(cloud,seed,model)
        assert native[0] == pytest.approx(py[0],abs=1e-9)
        assert native[1] == pytest.approx(py[1],abs=1e-9)
        diagnostics={'source':'left_wall'}
        monkeypatch.setitem(main.CONFIG,'carriage_corner_source','three_wall')
        assert main._select_carriage_corner(cloud,seed,model,.1,diagnostics)==(seed,.1,diagnostics)
        monkeypatch.setitem(main.CONFIG,'carriage_corner_source','two_wall')
        monkeypatch.setitem(main.CONFIG,'carriage_yaw_source','left_wall')
        estimate,yaw,diag=main._select_carriage_corner(cloud,seed,model,.1,diagnostics)
        assert estimate.front_left==pytest.approx(native[0])
        assert yaw==pytest.approx(native[1])
        assert diag['wall_reference']==native[2]
        assert diag['corner_fit']['source']=='two_wall'
    finally:
        restore()


def test_preflight_rejects_unsupported_combination():
    from FirstAutoTestV8.scan_backend import preflight
    with pytest.raises(ValueError):
        preflight(dict(carriage_corner_source='two_wall',carriage_detection_mode='fixed_model',carriage_yaw_source='model'))


def test_native_error_propagates_and_capture_records_source(monkeypatch):
    from FirstAutoTestV8.core import carriage_model
    from FirstAutoTestV8.persistence.scan_capture import ScanCapture
    from DynamicMapping3D.head_lidar.compute import ComputeError
    cloud,seed,model,_,_=fixture_cloud()
    def failed(_):raise ComputeError('native failure')
    monkeypatch.setattr(carriage_model,'_refine_line',failed)
    with pytest.raises(ComputeError):fit_front_left_intersection(cloud,seed,model)
    assert ScanCapture({'carriage_corner_source':'two_wall'}).settings['carriage_corner_source']=='two_wall'


@pytest.mark.parametrize('error', [CarriageModelError('bad coverage'), np.linalg.LinAlgError('singular'), RuntimeError('native failure')])
def test_selection_falls_back_with_original_pose_and_walls(monkeypatch, error):
    from FirstAutoTestV8 import main
    cloud,seed,model,_,_=fixture_cloud()
    original_walls={'front':[1.,0.,-8.], 'side':[0.,1.,-1.]}
    diagnostics={'source':'left_wall','wall_reference':original_walls}
    monkeypatch.setitem(main.CONFIG,'carriage_corner_source','two_wall')
    monkeypatch.setitem(main.CONFIG,'carriage_yaw_source','left_wall')
    def failed(*args):raise error
    monkeypatch.setattr(main,'fit_front_left_intersection',failed)
    result,yaw,info=main._select_carriage_corner(cloud,seed,model,.123,diagnostics)
    assert result is seed and yaw == .123 and info['wall_reference'] is original_walls
    assert info['corner_fit']['source'] == 'three_wall'
    assert info['corner_fit']['requested_source'] == 'two_wall'
    assert info['corner_fit']['fallback'] is True
    assert info['corner_fit']['fallback_reason_type'] == type(error).__name__


def test_fallback_requires_original_walls_and_does_not_swallow_interrupt(monkeypatch):
    from FirstAutoTestV8 import main
    cloud,seed,model,_,_=fixture_cloud()
    monkeypatch.setitem(main.CONFIG,'carriage_corner_source','two_wall')
    monkeypatch.setitem(main.CONFIG,'carriage_yaw_source','left_wall')
    def failed(*args):raise CarriageModelError('missing wall')
    monkeypatch.setattr(main,'fit_front_left_intersection',failed)
    with pytest.raises(CarriageModelError):main._select_carriage_corner(cloud,seed,model,.1,{})
    def interrupt(*args):raise KeyboardInterrupt()
    monkeypatch.setattr(main,'fit_front_left_intersection',interrupt)
    with pytest.raises(KeyboardInterrupt):main._select_carriage_corner(cloud,seed,model,.1,{'wall_reference':{'front':[1], 'side':[1]}})
