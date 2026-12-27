"""Offline regression tests for the opt-in six-box layout."""
import copy
import json
import math

import pytest

from FirstAutoTestV8 import main
from FirstAutoTestV8.core import terminal
from FirstAutoTestV8.core.batch_plan import freeze_global, verify
from FirstAutoTestV8.core.box_geometry import local_xy, per_box_gaps, rear_reference
from FirstAutoTestV8.core.carriage_axis import axis_frame, selected
from FirstAutoTestV8.tests.test_box_layout_preview import fake_scan


def case():
    scan = fake_scan(3.2, -7., math.pi-.001, 2.12)
    dimensions = dict(width_m=scan.carriage_width, length_m=scan.carriage_length)
    diag = dict(joint_axis=dict(dimensions, slope=.005, offset_m=-.007, valid=4, frames=5),
                door_frame_preview=dict(dimensions, left_m=.09, right_m=.03),
                front_rib_reference=dict(dimensions, ok=True, delta_x_m=.018))
    cfg = copy.deepcopy(main.CONFIG)
    cfg['六箱定位算法'] = 2
    cfg['point20_base_algorithm2'].update(逐箱中线定位生效=True, 第三排门框定位生效=True,
        中线计算方式=2, 前壁加强筋基准生效=True, 笼车地脚外宽=.98, 前后偏移=.87,
        各箱地脚距中线间隙_cm={n: 3. for n in range(1, 7)})
    return scan, cfg, diag


@pytest.mark.parametrize("mode", [1, 2])
def test_axes_gaps_and_independence(mode):
    scan, cfg, diag = case()
    opts = cfg['point20_base_algorithm2']
    opts['中线计算方式'] = mode
    ref = rear_reference(scan, opts, diag['door_frame_preview'])
    assert ref.measured and not ref.use_door
    frame = axis_frame(scan, selected(scan, opts, diag))
    def plan():
        return main.prepare_placement_tasks(scan, wall_anchored=True, planning_config=cfg, diagnostics=diag)
    before = plan()
    for i, task in enumerate(before):
        x, y = local_xy(frame, task.point_20)
        assert y - scan.carriage_width/2 == pytest.approx(.52 if i%2 else -.52)
        if i < 2:
            assert x == pytest.approx(.888)
    for index in range(1, 7):
        opts['各箱地脚距中线间隙_cm'][index] = 4.
        for a, b in zip(before, plan()):
            if a.box_index != index:
                assert a == b
            else:
                for n in (16, 17, 18, 20):
                    p, q = [getattr(t, f"point_{n}") for t in (a,b)]
                    u, v = local_xy(frame,p), local_xy(frame,q)
                    assert p[2] == q[2] and v[0] == pytest.approx(u[0])
                    assert v[1]-u[1] == pytest.approx(.01 if index%2 == 0 else -.01)
        opts['各箱地脚距中线间隙_cm'][index] = 3.


def test_legacy_and_json_snapshots():
    scan, cfg, diag = case()
    opts = cfg['point20_base_algorithm2']
    def freeze():
        return verify(json.loads(json.dumps(freeze_global(scan,'example',cfg,diag,'offline'))))
    new = freeze()
    opts['逐箱中线定位生效'] = False
    old = freeze()
    del opts['逐箱中线定位生效'], opts['各箱地脚距中线间隙_cm']
    legacy = freeze()
    assert old['tasks'] == legacy['tasks'] != new['tasks']
    for frozen in (legacy, new):
        tasks = main.prepare_placement_tasks(scan, wall_anchored=True,
            planning_config=frozen['planning_config'], diagnostics=diag)
        assert [list(t.point_20) for t in tasks] == [t['point_20'] for t in frozen['tasks']]
        verify(frozen)


@pytest.mark.parametrize("value", [True, None, -1., float("nan"), float("inf"), "3"])
def test_invalid_values_fail_only_when_enabled(value):
    _, cfg, _ = case()
    opts = cfg['point20_base_algorithm2']
    opts['各箱地脚距中线间隙_cm'][6] = value
    with pytest.raises(ValueError):
        per_box_gaps(opts)
    opts['逐箱中线定位生效'] = False
    assert per_box_gaps(opts) is None


def test_invalid_flag_missing_or_duplicate_keys():
    _, cfg, _ = case()
    opts = cfg['point20_base_algorithm2']
    gaps = opts['各箱地脚距中线间隙_cm']
    del gaps[1]
    with pytest.raises(ValueError):
        per_box_gaps(opts)
    gaps["2"] = 3.
    with pytest.raises(ValueError):
        per_box_gaps(opts)
    opts['逐箱中线定位生效'] = "False"
    with pytest.raises(ValueError):
        per_box_gaps(opts)


def test_core_console_and_plot(capsys):
    from FirstAutoTestV8.diagnostics.rib_preview_plot import _planned_centres_mm
    scan, cfg, diag = case()
    opts = cfg['point20_base_algorithm2']
    for active in (True, False):
        opts['逐箱中线定位生效'] = active
        tasks = main.prepare_placement_tasks(scan, wall_anchored=True, planning_config=cfg, diagnostics=diag)
        frame = axis_frame(scan, selected(scan, opts, diag))
        for t, pos in zip(tasks, _planned_centres_mm(scan,cfg,opts,diag)):
            x,y = local_xy(frame,t.point_20)
            assert pos == pytest.approx((x*1000,(y-scan.carriage_width/2)*1000))
        with terminal.six_box_console(True, 'core'):
            main._print_six_clearances(scan, tasks, planning_config=cfg, diagnostics=diag)
        out = capsys.readouterr().out
        assert out.count('[六箱定位]') == 1 and '车厢中线对比' not in out
        assert '车厢中线方式' in out and '门框内沿投影' in out
        assert ('六箱各 3 cm' in out) == active
        assert ('逐箱中线' in out) == active
        assert ('第三排定位：门框中线' in out) != active

