"""Receive-time association, early control, delayed scans and exit boundaries."""
from dataclasses import replace
import copy
import json
import math
import pytest
from DynamicMapping3D.head_lidar.config import SIDE_DEFAULTS, load
from DynamicMapping3D.head_lidar.geometry import Walls, wrap
from DynamicMapping3D.head_lidar.predictive_control import PredictiveSideWallControl
from DynamicMapping3D.head_lidar.reference import PoseHistory, WallReference, sensor_position


def pose(t, x=0., y=0., yaw=0.):
    return dict(x=x, y=y, yaw=yaw, received_at=t)


def wall(t, *, left=1.05, width=2.1, yaw=0., beside=False, valid=True, reason=None, frame=None):
    return Walls(str(t) if frame is None else frame, t, valid,
                 reason or ('ok' if valid else 'missing_side_wall'),
                 left, width-left, width, yaw, yaw, 50, 50, .001, beside)


def controller(entry=1):
    return PredictiveSideWallControl(copy.deepcopy(SIDE_DEFAULTS), entry)


def step(c, t, w=None, *, p=None, progress=None, direction=None, phase='entry', **kw):
    p = p or pose(t)
    return c.step(w or wall(t), now=t, yaw=p['yaw'], pose=p,
                  progress=c.entry*p['x'] if progress is None else progress,
                  direction=c.entry if direction is None else direction, phase=phase, **kw)


def acquire(c, **kw):
    for t in (0., .25, .5):
        result = step(c, t, wall(t, **kw))
    return result


def test_sasc_pose_centerline_uses_current_fused_pose_without_history_prediction():
    c = controller(1)
    acquire(c)
    history_count = len(c.history.samples)
    c.begin_segment()
    decision = c.pose_centerline_step(pose=pose(1.0, x=.2, y=.1, yaw=.04),
                                      now=1.0, direction=-1)
    assert decision.speed == pytest.approx(-SIDE_DEFAULTS['speed_m_s'])
    assert decision.tracking_source == 'fused_pose_centerline'
    assert decision.reference['prediction']['left_m'] == pytest.approx(.95)
    assert decision.steering != 0
    assert len(c.history.samples) == history_count


def test_pose_history_selects_real_samples_and_preserves_receive_time():
    h = PoseHistory()
    h.add(pose(0., 0., 1., math.radians(179)))
    h.add(pose(.125, 2., 3., math.radians(-179)))
    nearest = h.at(.0625, 1.)
    assert nearest['x'] == 0. and nearest['y'] == 1.
    assert nearest['yaw'] == math.radians(179)  # Tie chooses the earlier real sample.
    assert nearest['received_at'] == 0.
    assert nearest['association'] == 'receive_time_nearest'
    assert h.at(-.101, 1.) is None and h.at(.226, 1.) is None
    assert h.at(.0625, .01) is None
    with pytest.raises(ValueError):
        h.add(pose(.01))


@pytest.mark.parametrize('origin', [0., 10000., -10000.])
def test_reference_projection_and_smoothing_are_independent_of_odom_origin(origin):
    p = pose(0., origin, origin, .4)
    upstream = {'x': .94, 'y': .2, 'yaw': .3}
    ref = WallReference.from_observation(wall(0., left=.9, yaw=-.1), p, upstream)
    projected = ref.project(p, upstream)
    assert projected['left_m'] == pytest.approx(.9)
    assert projected['right_m'] == pytest.approx(1.2)
    assert projected['left_yaw'] == pytest.approx(-.1)
    # Upstream yaw has already been applied to scan XY; do not apply it again.
    assert ref.left_yaw == pytest.approx(.3)
    other = WallReference.from_observation(wall(0., left=1., yaw=-.05), p, upstream)
    mid = ref.blend(other, .5, sensor_position(p, upstream)).project(p, upstream)
    assert mid['left_m'] == pytest.approx(.95)
    assert mid['left_yaw'] == pytest.approx(-.075)


@pytest.mark.parametrize('entry', [1, -1])
@pytest.mark.parametrize('left,sign', [(1.25, 1), (.85, -1)])
def test_ahead_walls_lock_target_and_correct_before_actual_entry(entry, left, sign):
    c = controller(entry)
    d = acquire(c, left=left, width=2.16)
    assert c.target == pytest.approx(1.08) and d.state == 'BLENDING'
    assert c.acquired_progress is None and c.preview_acquired_progress == 0.
    for i in range(1, 11):
        t = .5+i*.1
        d = step(c, t, wall(t, left=left, width=2.16))
    assert d.state == 'PREVIEW_TRACKING' and d.speed == entry*.2
    assert d.steering*sign > 0
    assert d.reference['stage'] == 'before_entry'


def test_duplicate_frames_do_not_lock_or_recover_reference():
    c = controller()
    for t in (0., .25, .5):
        step(c, t, wall(0., frame='same'))
    assert c.target is None
    c = controller()
    acquire(c)
    step(c, .6, wall(.6, valid=False))
    accepted = c.last_valid_frame
    for t in (.7, .8, .9):
        d = step(c, t, wall(.7, left=1.1, frame='recovery'))
    assert c.last_valid_frame == accepted and d.speed == .2
    assert d.tracking_source == 'odometry_prediction'


def test_repeated_scan_is_projected_using_current_translation_and_yaw():
    c = controller()
    acquire(c)
    d = step(c, .8, wall(.5), p=pose(.8, .04, .08, .06))
    assert d.reference['prediction']['left_m'] == pytest.approx(.97)
    assert d.reference['prediction']['left_yaw'] == pytest.approx(-.06)
    assert d.distance_error_m == pytest.approx(-.08)
    assert d.tracking_source == 'odometry_prediction' and d.steering < 0
    assert c.last_valid_timestamp == .5


@pytest.mark.parametrize('entry', [1, -1])
@pytest.mark.parametrize('stage', ['preview', 'inside', 'reverse'])
@pytest.mark.parametrize('source', ['radar_update', 'odometry_prediction'])
@pytest.mark.parametrize('error', [-.02, -.011, -.01, -.009, .009, .01, .011, .02])
def test_one_centimeter_deadband_uses_current_pose_in_all_tracking_stages(entry, stage, source, error):
    c = controller(entry)
    beside = stage != 'preview'
    acquire(c, beside=beside)
    # Move the vehicle relative to a fixed world reference. A new radar frame
    # confirms that motion; a repeated frame must use the new wheel pose alone.
    w = (wall(1.5, left=1.05+error, beside=beside)
         if source == 'radar_update' else wall(.5, beside=beside))
    direction = -entry if stage == 'reverse' else entry
    d = step(c, 1.5, w, p=pose(1.5, y=-error), direction=direction,
             phase='exit' if stage == 'reverse' else 'entry')
    assert d.tracking_source == source
    assert d.state == ('PREVIEW_TRACKING' if stage == 'preview' else 'WALL_TRACKING')
    assert d.speed == direction*.2 and d.distance_error_m == pytest.approx(error)
    expected = direction*math.atan(.5*max(0., abs(error)-.01))*math.copysign(1, error)
    assert d.heading_correction_rad == pytest.approx(expected, abs=1e-12)
    assert d.steering == pytest.approx(direction*.8*expected, abs=1e-12)


@pytest.mark.parametrize('direction', [1, -1])
@pytest.mark.parametrize('yaw', [-.03, .03])
def test_prediction_keeps_heading_correction_inside_one_centimeter(direction, yaw):
    c = controller(direction)
    acquire(c)
    d = step(c, 1.5, wall(.5), p=pose(1.5, y=-.009, yaw=yaw))
    assert d.distance_error_m == pytest.approx(.009)
    assert d.heading_correction_rad == pytest.approx(-yaw)
    assert d.steering == pytest.approx(-direction*.8*yaw)


@pytest.mark.parametrize('direction', [1, -1])
def test_prediction_steering_is_continuous_across_one_centimeter(direction):
    c = controller(direction)
    acquire(c)
    before = step(c, 1.5, wall(.5), p=pose(1.5, y=-.009999))
    after = step(c, 1.51, wall(1.51, valid=False), p=pose(1.51, y=-.010001))
    assert before.steering == pytest.approx(0., abs=1e-12)
    assert 0 < after.steering-before.steering < 1e-6
    assert after.tracking_source == 'odometry_prediction'


def test_delayed_scan_is_associated_with_past_pose_before_jump_gate():
    c = controller()
    acquire(c)
    c.history.add(pose(.68, .036, .18, .18))
    # The existing .68 sample is closest to the delayed .7 scan. No synthetic
    # position is generated between it and the current .8 sample.
    d = step(c, .8, wall(.7, left=.87, yaw=-.18), p=pose(.8, .04, .3, .3))
    assert d.tracking_source == 'radar_update'
    assert d.reference['pose_association'] == 'receive_time_nearest'
    assert d.reference['prediction']['left_m'] == pytest.approx(.75)
    assert d.reference['prediction']['left_yaw'] == pytest.approx(-.3)
    assert d.reference['observation_wheel_pose']['y'] == pytest.approx(.18)
    assert d.reference['observation_wheel_pose']['received_at'] == .68
    assert d.reference['time_basis'] == 'host_receive_time_not_sensor_synchronized'


def test_scan_newer_than_pose_uses_available_sample_without_waiting():
    c = controller()
    c.history.add(pose(0.))
    d = c.step(wall(.04), now=.04, yaw=0., progress=0., direction=1,
               phase='entry', pose=pose(0.))
    assert len(c.stable) == 1
    assert d.reference['observation_reason'] == 'wall_reacquiring'
    assert c.history.at(.04, 1.)['received_at'] == 0.


def test_scan_without_a_real_pose_within_100ms_is_unavailable():
    c = controller()
    d = c.step(wall(.101), now=.101, yaw=0., progress=0., direction=1,
               phase='entry', pose=pose(0.))
    assert not c.stable
    assert d.reference['observation_reason'] == 'wall_pose_unavailable'


@pytest.mark.parametrize('reason', ['missing_side_wall', 'width_or_parallel_mismatch', 'ambiguous_wall_pair'])
def test_pre_entry_fit_failure_predicts_without_relabelling_raw_wall(reason):
    c = controller()
    acquire(c)
    bad = wall(.7, valid=False, reason=reason)
    d = step(c, .7, bad)
    assert d.speed == .2 and d.reason == 'preview_odometry_prediction'
    assert d.tracking_source == 'odometry_prediction'
    assert not bad.valid and bad.reason == reason
    assert d.reference['observation_reason'] == reason
    assert c.acquired_progress is None


def test_recovery_requires_new_stable_frames_and_smooths_without_changing_target():
    c = controller()
    acquire(c, width=2.16)
    step(c, .6, wall(.6, valid=False))
    for t in (.7, .95):
        d = step(c, t, wall(t, left=1.15, width=2.1))
        assert d.tracking_source == 'odometry_prediction'
    before = c.reference.left_offset
    d = step(c, 1.2, wall(1.2, left=1.15, width=2.1))
    assert d.tracking_source == 'radar_update'
    assert before < c.reference.left_offset < 1.15
    assert c.width == pytest.approx(2.16) and c.target == pytest.approx(1.08)


@pytest.mark.parametrize('failure', ['jump', 'yaw_jump', 'invalid_width', 'nonfinite'])
def test_inconsistent_new_wall_cannot_move_confirmed_reference(failure):
    c = controller()
    acquire(c)
    w = {'jump': wall(.7, left=1.6), 'yaw_jump': wall(.7, yaw=.25),
         'invalid_width': wall(.7, width=2.4), 'nonfinite': wall(.7, left=math.nan)}[failure]
    d = step(c, .7, w)
    assert d.speed == .2 and d.tracking_source == 'odometry_prediction'
    assert c.reference.left_offset == pytest.approx(1.05)
    assert c.last_valid_timestamp == .5


@pytest.mark.parametrize('failure', ['scan_stale', 'scan_disconnected', 'wheel_stale', 'fault'])
def test_prediction_does_not_bypass_transport_wheel_or_manual_stop(failure):
    c = controller()
    acquire(c)
    if failure == 'scan_stale':
        d = step(c, 1.6, wall(.5))
    elif failure == 'scan_disconnected':
        d = step(c, .7, scan_ok=False)
    elif failure == 'wheel_stale':
        d = step(c, 1.6, p=pose(.5))
    else:
        d = step(c, .7, fault='manual_stop')
        assert step(c, .8).speed == 0
    assert d.speed == 0 and not d.reference['active']


@pytest.mark.parametrize('entry', [1, -1])
def test_early_reference_is_not_used_as_exit_boundary(entry):
    c = controller(entry)
    acquire(c)
    assert c.preview_acquired_progress == 0. and c.acquired_progress is None
    step(c, .6, wall(.6, beside=True), progress=3.)
    assert c.acquired_progress == 3.
    deep = step(c, .7, wall(.7, valid=False), progress=4., direction=-entry, phase='exit')
    assert deep.speed == 0 and deep.state == 'WAIT_WALL'
    outside = step(c, .8, wall(.8, valid=False), progress=2.9, direction=-entry, phase='exit')
    assert outside.state == 'OUTSIDE_STRAIGHT' and outside.speed == -entry*.2


def test_inside_loss_stops_and_stable_recovery_preserves_reference():
    c = controller()
    acquire(c, beside=True)
    stopped = step(c, .6, wall(.6, valid=False), progress=4.)
    assert stopped.state == 'WAIT_WALL' and stopped.speed == 0
    for t in (.7, .95):
        assert step(c, t, wall(t, beside=True), progress=4.).speed == 0
    resumed = step(c, 1.2, wall(1.2, beside=True), progress=4.)
    assert resumed.speed == .2 and resumed.state == 'BLENDING'
    assert c.target == 1.05


@pytest.mark.parametrize('direction', [1, -1])
@pytest.mark.parametrize('initial_y', [-.2, .2])
@pytest.mark.parametrize('initial_yaw', [-.05, .05])
def test_low_rate_delayed_radar_closed_loop_converges(direction, initial_y, initial_yaw):
    c = controller(direction)
    x, y, yaw = 0., initial_y, initial_yaw
    truth = []
    previous = 0.
    # 20 Hz wheel/control, 2 Hz fitted walls, 150ms processing delay. The
    # controller must use wheel motion between frames rather than old errors.
    for i in range(1600):
        t = i*.05
        truth.append((x, y, yaw))
        scan_index = max(0, ((i-3)//10)*10)
        _, scan_y, scan_yaw = truth[scan_index]
        w = wall(scan_index*.05, left=1.05-scan_y, yaw=-scan_yaw)
        d = step(c, t, w, p=pose(t, x, y, yaw))
        assert d.speed == direction*.2
        assert abs(d.steering-previous) <= c.cfg['steering_rate_rad_s']*.05+1e-8
        previous = d.steering
        x += d.speed*math.cos(yaw)*.05
        y += d.speed*math.sin(yaw)*.05
        yaw = wrap(yaw+d.speed*math.tan(d.steering)/1.2*.05)
        assert abs(y) < .35
    assert abs(y) < .026 and abs(yaw) < math.radians(2)
    assert c.acquired_progress is None and c.state == 'PREVIEW_TRACKING'


def test_config_defaults_and_legacy_switch(tmp_path):
    assert load()['pre_entry_centering_enabled'] is True
    assert load()['side_wall']['center_tolerance_m'] == .01
    p = tmp_path/'config.json'
    p.write_text(json.dumps({'pre_entry_centering_enabled': False}))
    assert load(p)['pre_entry_centering_enabled'] is False
    p.write_text(json.dumps({'pre_entry_centering_enabled': 1}))
    with pytest.raises(ValueError, match='boolean'):
        load(p)


@pytest.mark.parametrize('entry', [1, -1])
def test_real_motion_loop_centers_before_entry_predicts_then_preserves_inside_wait(entry):
    from types import SimpleNamespace
    from DynamicMapping3D.head_lidar.tests.test_mapping_integration import FakeWorld, SimController
    world = FakeWorld(entry)
    c = SimController(world)
    loss_at = [None]
    def snapshot():
        p = entry*world.x
        reason = None
        if not c.completed_legs:
            if .24 < p < .34:
                reason = 'width_or_parallel_mismatch'
            if p > .58:
                if loss_at[0] is None:
                    loss_at[0] = world.now
                if world.now-loss_at[0] < .7:
                    reason = 'missing_side_wall'
        elif p < .38:
            reason = 'missing_side_wall'
        w = wall(world.now, beside=p >= .4, valid=reason is None, reason=reason)
        return {'scan_ok': True, 'timestamp': world.now, 'frame_id': w.frame_id,
                'walls': w, 'front': SimpleNamespace(distance_m=1.2-p)}
    c.snapshot_reader = snapshot
    c.run_segment('mapping_s_to_a', direction=entry)
    entry_samples = list(c.samples)
    assert c.side.preview_acquired_progress < .24
    assert c.side.acquired_progress >= .4
    preview = [s for s in entry_samples if (s.get('side') or {}).get('state') == 'PREVIEW_TRACKING']
    assert preview and all(s['speed_m_s'] == entry*.2 for s in preview)
    predictions = [s for s in preview if not s['walls']['valid']]
    assert predictions and all(s['side']['tracking_source'] == 'odometry_prediction' for s in predictions)
    waiting = [s for s in entry_samples if s.get('wait_reason') == 'missing_side_wall']
    assert waiting and all(s['speed_m_s'] == 0 for s in waiting)
    c.run_segment('mapping_a_to_s', direction=-entry)
    assert world.speed == 0 and abs(world.x) <= .011
    assert c.side.state == 'OUTSIDE_STRAIGHT'
    assert c.command_ws is None and c._command_thread is None


def test_disabled_controller_retains_ahead_preview_without_early_target():
    from DynamicMapping3D.head_lidar.mapping import HeadMotionController
    from DynamicMapping3D.head_lidar.control import SideWallControl
    c = HeadMotionController(None, {}, side_config=copy.deepcopy(SIDE_DEFAULTS),
                             pre_entry_centering_enabled=False)
    assert type(c.side) is SideWallControl
    for t in (0., .25, .5, .75, 1.):
        d = c.side.step(wall(t, left=.8), now=t, yaw=0., progress=0., direction=1, phase='entry')
    assert c.side.target is None and d.steering == 0 and d.speed == .2


def test_endpoint_override_records_paused_reference_without_changing_proposed_decision():
    from DynamicMapping3D.head_lidar.mapping import HeadMotionController
    c = HeadMotionController(None, {}, side_config=copy.deepcopy(SIDE_DEFAULTS))
    d = acquire(c.side)
    class Recorder:
        def __init__(self):
            self.rows = []
        def put(self, kind, **payload):
            self.rows.append(payload)
    rec = Recorder()
    c.diagnostics_recorder = rec
    c._terminal.emit = lambda text: None
    c._sample(.5, False, side=d.as_dict(), speed_m_s=0., wait_reason='endpoint_confirmation')
    assert rec.rows[-1]['side']['reference']['active'] is False
    assert d.reference['active'] is True


def test_fresh_scans_with_pre_entry_fit_failure_have_no_extra_prediction_cap():
    c = controller()
    acquire(c)
    for i in range(1, 121):
        t = .5+i*.5
        d = step(c, t, wall(t, valid=False))
        assert d.speed == .2 and d.tracking_source == 'odometry_prediction'
    assert d.reference['last_valid_age_s'] == 60.


def test_observation_recompute_replay_uses_saved_wheel_history_without_network(tmp_path, monkeypatch, capsys):
    from DynamicMapping3D.head_lidar.main import replay
    from DynamicMapping3D.head_lidar.tests.test_geometry_scans import walls_points
    monkeypatch.setattr('socket.socket.connect', lambda *a, **kw: pytest.fail('live connection'))
    rows = [{'timestamp': t, 'now': t, 'points': walls_points().tolist(),
             'wheel_pose': pose(t), 'yaw': 0., 'progress': 0.} for t in (0., .25, .5)]
    p = tmp_path/'observe.jsonl'
    p.write_text(''.join(json.dumps(r)+'\n' for r in rows))
    assert replay(load(), p) == 0
    data = [json.loads(s) for s in capsys.readouterr().out.splitlines()]
    assert data[-1]['preview_algorithm'] == 'predictive'
    assert data[-1]['preview']['target_left_m'] == pytest.approx(1.05)
    assert all(not d['commands_sent'] for d in data)
