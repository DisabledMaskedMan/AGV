"""Rolling-anchor replay and qualification without ROS or vehicle writes."""
import copy
import hashlib
import json
import math
from pathlib import Path

import pytest
from agv_base_driver.FirstAutoTestV8.second_box_motion import Estimator, analyze, qualification, ALGORITHM
from agv_base_driver.FirstAutoTestV8.second_box_test import test_motion_profile as motion_profile


def evidence():
    return dict(schema=2, algorithm=ALGORITHM, source='wheel', scale=1., eligible=True,
                map_delay_s=0.,wheel_delay_s=0.,map_time_error_s=.001,wheel_time_error_s=.001,
                clock_error_s=.001,map_error_m=.002,wheel_error_m=.002,window_error_m=.01,
                validated_window_s=1.3,window_count=100,reference_sha256='independent',
                timing_evidence_id='timing',max_speed_m_s=.5,max_acceleration_m_s2=1.,
                qualification_id='calibrated')


def sample(t, progress=0., raw_progress=None, *, yaw=math.pi, moving=True, speed=.1):
    if raw_progress is None: raw_progress=progress
    u=(-math.cos(yaw),-math.sin(yaw))
    return dict(map_id='6:map',stamp=1000+t,monotonic=t,
        wheel_stamp=1000+t,feedback_stamp=1000+t,status_stamp=1000+t,
        table={'100':[raw_progress*u[0],raw_progress*u[1],yaw],
               '60':[-progress,0.,0.], '20':[-speed if moving else 0.], '40':[-speed,0.,0.,0.]},
        status=dict(movement=int(moving),agvSpeed=dict(x=-speed if moving else 0.,t=0.),
                    pos=dict(x=raw_progress*u[0],y=raw_progress*u[1],theta=yaw)),
        table_timing=dict(start=t-.001,end=t+.001,wall_start=1000+t-.001,wall_end=1000+t+.001))


def tracking(yaw=math.pi, ev=None):
    target=(2.,0.,yaw) if yaw==math.pi else (0.,2.,yaw)
    e=Estimator(target,'6:map',evidence=ev)
    for i in range(3): v=e.update(sample(i*.05,i*.005,yaw=yaw))
    assert v['stage']=='tracking'
    return e


def test_waits_through_earlier_turn_then_three_genuine_maps():
    e=Estimator((2.,0.,math.pi),'6:map')
    for i in range(10):
        s=sample(i*.05,i*.01,yaw=2.)
        assert e.update(s)['stage']=='waiting'
    for i in range(10,13):
        v=e.update(sample(i*.05,i*.01))
    assert v['stage']=='tracking'
    e=Estimator((2.,0.,math.pi),'6:map')
    for i in range(20): v=e.update(sample(i*.05,0.,raw_progress=0.))
    assert v['stage']=='waiting' and v['entry_samples']==1


@pytest.mark.parametrize('field,value',[('x',-1.),('y',.051),('yaw',math.pi+.06)])
def test_entry_conditions_reset_consecutive_counter(field,value):
    e=Estimator((2.,0.,math.pi),'6:map')
    e.update(sample(0.,0.)); e.update(sample(.05,.005))
    s=sample(.1,.01);s['table']['100'][{'x':0,'y':1,'yaw':2}[field]]=value
    assert e.update(s)['entry_samples']==0
    for i in range(3,6): v=e.update(sample(i*.05,i*.005))
    assert v['stage']=='tracking'


def test_repeated_map_does_not_reanchor_and_aligned_update_does_not_double_count():
    ev=evidence();ev['map_delay_s']=.1
    e=Estimator((2.,0.,math.pi),'6:map',evidence=ev)
    for i in range(5): e.update(sample(i*.05,i*.005,raw_progress=max(0.,(i-2)*.005)))
    a=e.update(sample(.25,.025,raw_progress=.01))
    assert a['estimated_remaining']==pytest.approx(1.975)
    # New map at t=.3 describes wheel at .2, so no displacement is counted twice.
    v=e.update(sample(.3,.03,raw_progress=.02))
    assert v['estimated_remaining']==pytest.approx(1.97)
    assert v['anchor_age_s']==pytest.approx(.1)
    assert v['map_time_basis']=='verified_delay'


def test_wheel_alignment_can_query_older_times_after_a_newer_status():
    from collections import deque
    e=Estimator((2.,0.,math.pi),'6:map')
    # Accelerating motion makes a wrong interpolation bracket observable.
    e.history=deque((1000+i*.05,[.5*(i*.05)**2,0.,0.]) for i in range(8))
    e.wheel_at(1000.30)
    exact,error=e.wheel_at(1000.05)
    assert exact[0]==pytest.approx(.00125) and error==0.
    middle,error=e.wheel_at(1000.075)
    assert middle[0]==pytest.approx((.00125+.005)/2)
    assert error==pytest.approx(.05**2/8)


def test_wheel_alignment_handles_pruning_and_future_queries():
    from collections import deque
    e=Estimator((2.,0.,math.pi),'6:map')
    e.history=deque((1000+i*.05,[.5*(i*.05)**2,0.,0.]) for i in range(8))
    e.wheel_at(1000.30)
    e.history.popleft()
    e.history.append((1000.40,[.08,0.,0.]))
    value,error=e.wheel_at(1000.125)
    assert value[0]==pytest.approx((.005+.01125)/2)
    assert error==pytest.approx(.05**2/8)
    with pytest.raises(ValueError,match='尚未有对应轮式输入'):
        e.wheel_at(1001.)


def test_wheel_alignment_never_extrapolates_across_history_gap():
    from collections import deque
    e=Estimator((2.,0.,math.pi),'6:map')
    e.history=deque([(1000.,[0.,0.,0.]),(1000.05,[.001,0.,0.]),
                     (1000.3,[.03,0.,0.]),(1000.35,[.04,0.,0.])])
    e.wheel_at(1000.35)
    with pytest.raises(ValueError,match='历史间隔超过0.15秒'):
        e.wheel_at(1000.2)



def test_correctly_timed_one_hz_map_and_fast_wheel_stay_continuous():
    e=tracking(ev=evidence())
    for i in range(3,415):
        progress=i*.005
        raw_progress=(i//20)*.1 if i>=20 else .01
        v=e.update(sample(i*.05,progress,raw_progress))
        assert v['estimated_remaining']==pytest.approx(2.-progress)
        assert v['predicted_max_x']==pytest.approx(min(2.205,3.52-progress))
    assert v['predicted_max_x']<1.52
    assert len(e.history)<=62


@pytest.mark.parametrize('yaw',[math.pi,-math.pi/2])
def test_rotation_reverse_and_overshoot(yaw):
    e=tracking(yaw,ev=evidence())
    a=e.update(sample(.15,.015,raw_progress=.01,yaw=yaw))
    e.update(sample(.25,.015,raw_progress=.01,yaw=yaw,speed=0.))
    b=e.update(sample(.35,.01,raw_progress=.01,yaw=yaw,speed=-.1))
    assert b['estimated_remaining']-a['estimated_remaining']==pytest.approx(.005)


def test_stopped_boundary_freezes_but_drift_is_not_erased():
    e=tracking(ev=evidence())
    a=e.update(sample(.2,.015,moving=False))
    b=e.update(sample(.25,.017,raw_progress=.015,moving=False))
    assert b['estimated_remaining']==a['estimated_remaining'] and b['feedback_speed']==0
    with pytest.raises(ValueError,match='停稳与轮式位移矛盾'):
        e.update(sample(.3,.021,raw_progress=.015,moving=False))
    with pytest.raises(ValueError,match='矛盾'): e.update(sample(.3,.021,moving=False))


def test_control_output_does_not_create_motion():
    e=tracking(ev=evidence())
    for i in range(4,40):
        s=sample(i*.05,.01,moving=False)
        s['table']['40'][0]=-.2
        v=e.update(s)
        assert v['estimated_remaining']==pytest.approx(1.99)


def test_both_feedback_sources_required_for_standstill():
    e=tracking()
    s=sample(.15,.02,moving=False);s['status']['agvSpeed']['x']=-.1
    e.update(s)
    assert not e.stopped


@pytest.mark.parametrize('change,reason',[
    (lambda s:s.update(map_id='6:other'),'地图'),
    (lambda s:s['table']['60'].__setitem__(0,3.),'跳变'),
    (lambda s:s['table']['60'].__setitem__(2,.08),'转向'),
    (lambda s:s.update(stamp=1002.,wheel_stamp=1002.,feedback_stamp=1002.,status_stamp=1002.),'时钟'),
    (lambda s:s['table']['100'].__setitem__(0,-1.),'不一致'),
])
def test_active_faults_latch(change,reason):
    e=tracking(ev=evidence());s=sample(.15,.015,raw_progress=.01);change(s)
    with pytest.raises(ValueError,match=reason):e.update(s)
    assert e.stage=='fault'
    with pytest.raises(ValueError,match=reason):e.update(sample(.2,.02))


def test_stale_anchor_and_frozen_wheel_are_faults():
    e=tracking()
    with pytest.raises(ValueError,match='1.3秒'):
        for i in range(3,35):e.update(sample(i*.05,i*.005,raw_progress=.01))
    e=tracking(ev=evidence())
    with pytest.raises(ValueError,match='停止更新'):
        for i in range(3,9):e.update(sample(i*.05,.01,raw_progress=.01))


def test_separate_wheel_delay_waits_for_matching_history():
    ev=evidence();ev['wheel_delay_s']=.05
    e=Estimator((2.,0.,math.pi),'6:map',evidence=ev)
    def delayed(t, progress):
        s=sample(t,progress);s.pop('wheel_stamp')
        s['feedback_stamp']=s['status_stamp']=1000+t-.05
        return s
    for i in range(3): v=e.update(delayed(i*.05,i*.005))
    assert v['stage']=='waiting'
    # Last map isn't applied until the next wheel measurement covers its time.
    assert e.anchor is None
    v=e.update(delayed(.15,.015))
    assert e.anchor['stamp']==pytest.approx(1000.1)
    assert v['source_age_s']==pytest.approx(.05)


def test_source_timestamps_take_precedence_and_must_not_go_back():
    e=tracking(ev=evidence());s=sample(.15,.015)
    s.update(map_stamp=1000.15,wheel_stamp=1000.15)
    assert e.update(s)['source_timestamp_known']
    s=sample(.2,.02);s['wheel_stamp']=1000.1
    with pytest.raises(ValueError,match='倒退'):e.update(s)


def test_uncertainty_checks_and_actual_speed_point_one_not_a_stop_rule():
    e=tracking(ev=evidence());v=e.update(sample(.15,.02,raw_progress=.02,speed=.15))
    assert v['valid']
    ev=evidence();ev['map_time_error_s']=.2
    with pytest.raises(ValueError,match='误差预算'):tracking(ev=ev)
    e=tracking();v=e.update(sample(.15,.015))
    assert v['valid'] and not v['qualified'] and v['uncertainty_m']>.02


def test_profile_copy_retains_ten_metre_deceleration():
    from agv_base_driver.FirstAutoTestV8.config import CONFIG
    before=copy.deepcopy(CONFIG['fixed_route_parameters']['loading_route2'])
    assert motion_profile()=={'220':.1,'224':.1,'600':1.,'604':.8,'608':.6,'60C':10.,
                             '610':1.5,'614':.1,'618':.5,'61C':.05}
    assert CONFIG['fixed_route_parameters']['loading_route2']==before


def dataset(tmp_path):
    rows=[];ref=[];target=[2.,0.,math.pi]
    def position(t):
        if t<=.5:return 0.
        if t<.6:return .5*(t-.5)**2
        if t<=7.5:return .005+.1*(t-.6)
        if t<7.6:return .695+.1*(t-7.5)-.5*(t-7.5)**2
        return .7
    for i in range(160):
        t=i*.05
        progress=position(t)
        raw_progress=position(math.floor(t))
        # First three genuine maps at .5, 1., 2. then tracking at 2sec.
        if t<.5: raw_progress=0.
        s=sample(t,progress,raw_progress,moving=.5<t<7.6,
                 speed=min(.1,max(0.,t-.5),max(0.,7.6-t)))
        s['map_stamp']=1000+math.floor(t)
        # True source timestamp of a repeated pose remains unchanged.
        rows.append(dict(sample=s,target=target,estimate=dict(valid=True),
                         observations=dict(clouds={'143':dict(stamp=1000+t-.1,
                             timebase=round((1000+t-.1)*1e9), max_offset_ns=98000000,
                             span_s=.098, header_timebase_agree=True)})))
        ref.append(dict(stamp=1000+t,x=progress,y=0.))
    p=tmp_path/'trace.jsonl';p.write_text(''.join(json.dumps(r)+'\n' for r in rows))
    r=tmp_path/'reference.json';r.write_text(json.dumps(dict(schema=1,source='independent_measurement',
        measurement_id='laser-ruler',map_id='6:map',target=target,error_m=.0001,time_error_s=.0001,samples=ref)))
    return p,r


def certified(tmp_path):
    p,r=dataset(tmp_path)
    return analyze(p,reference=r,map_delay=0.,wheel_delay=0.,map_time_error=.001,
                   wheel_time_error=.001,clock_error=.001,timing_evidence_id='measured-separately')


def test_endpoint_and_old_shared_latency_cannot_qualify(tmp_path):
    p,_=dataset(tmp_path)
    r=analyze(p,measured_travel=.7,source_latency=.01,clock_error=.001)
    assert not r['eligible'] and any('独立实测轨迹' in x for x in r['reasons'])
    assert any('各自' in x for x in r['reasons'])


def test_independent_windows_qualify_and_exact_report_is_bound(tmp_path):
    r=certified(tmp_path)
    assert r['eligible'],r['reasons']
    assert r['window_count']>100 and r['validated_window_s']==1.3
    p=tmp_path/'certificate.json';p.write_text(json.dumps(r))
    assert qualification(p,'6:map',[2.,0.,math.pi])['schema']==2
    with pytest.raises(ValueError,match='地图或目标'):qualification(p,'6:other',[2.,0.,math.pi])
    r['map_delay_s']=.02;p.write_text(json.dumps(r))
    with pytest.raises(ValueError,match='校验证据'):qualification(p,'6:map',[2.,0.,math.pi])


@pytest.mark.parametrize('change,reason',[
    (lambda c:c.update(span_s=.15,max_offset_ns=150000000),'误差预算'),
    (lambda c:c.pop('timebase'),'点云缺少有效'),
    (lambda c:c.update(header_timebase_agree=False),'点云缺少有效'),
])
def test_cloud_span_and_timebase_are_required_for_qualification(tmp_path,change,reason):
    p,r=dataset(tmp_path)
    rows=[json.loads(x) for x in p.read_text().splitlines()]
    for row in rows:change(row['observations']['clouds']['143'])
    p.write_text(''.join(json.dumps(row)+'\n' for row in rows))
    report=analyze(p,reference=r,map_delay=0.,wheel_delay=0.,map_time_error=.001,
                   wheel_time_error=.001,clock_error=.001,timing_evidence_id='timing')
    assert not report['eligible'] and any(reason in x for x in report['reasons'])


def test_separate_feedback_delay_evidence_is_used_without_source_stamps(tmp_path):
    p,r=dataset(tmp_path)
    rows=[json.loads(x) for x in p.read_text().splitlines()]
    for row in rows:
        s=row['sample']
        s['status_timing']=dict(s['table_timing'])
        for k in ('feedback_stamp','status_stamp'):s.pop(k)
    p.write_text(''.join(json.dumps(row)+'\n' for row in rows))
    args=dict(reference=r,map_delay=0.,wheel_delay=0.,map_time_error=.001,
              wheel_time_error=.001,clock_error=.001,timing_evidence_id='timing')
    assert not analyze(p,**args)['eligible']
    report=analyze(p,**args,feedback_delay=0.,status_delay=0.,feedback_time_error=.001,
                   status_time_error=.001,feedback_timing_evidence_id='separate-feedback-measurements')
    assert report['eligible'],report['reasons']
    assert report['feedback_time_evidence']=='verified_delay'


def test_matching_endpoints_do_not_hide_bad_short_windows(tmp_path):
    p,r=dataset(tmp_path)
    rows=[json.loads(x) for x in p.read_text().splitlines()]
    for row in rows:
        t=row['sample']['monotonic']
        if 3.<t<5.:row['sample']['table']['60'][0]-=.04*math.sin((t-3)*math.pi/2)
    p.write_text(''.join(json.dumps(row)+'\n' for row in rows))
    report=analyze(p,reference=r,map_delay=0.,wheel_delay=0.,map_time_error=.001,
                   wheel_time_error=.001,clock_error=.001,timing_evidence_id='timing')
    assert not report['eligible'] and report['wheel_error_m']>.03


def test_previous_algorithm_report_is_rejected(tmp_path):
    r=evidence();r.update(schema=1,algorithm='startup_anchor_v1',map_id='6:map',target=[2.,0.,math.pi])
    r.pop('qualification_id');r['qualification_id']=hashlib.sha256(json.dumps(r,sort_keys=True).encode()).hexdigest()
    p=tmp_path/'old.json';p.write_text(json.dumps(r))
    with pytest.raises(ValueError,match='旧报告'):qualification(p,'6:map',[2.,0.,math.pi])


def test_late_bad_map_cannot_hide_turn_by_rotating_anchor():
    e=tracking(ev=evidence())
    s=sample(.15,.015,raw_progress=.015);s['table']['60'][2]=.08
    with pytest.raises(ValueError,match='转向'):e.update(s)


def test_missing_feedback_and_timing_gaps_are_explicit_faults():
    e=tracking();s=sample(.15,.015);s['status']['agvSpeed']={}
    with pytest.raises(ValueError,match='反馈速度'):e.update(s)
    e=tracking()
    with pytest.raises(ValueError,match='时间不连续'):e.update(sample(.7,.07))


def test_bad_feedback_direction_cannot_qualify(tmp_path):
    p,r=dataset(tmp_path)
    rows=[json.loads(x) for x in p.read_text().splitlines()]
    for row in rows:row['sample']['table']['20'][0]*=-1
    p.write_text(''.join(json.dumps(row)+'\n' for row in rows))
    report=analyze(p,reference=r,map_delay=0.,wheel_delay=0.,map_time_error=.001,
                   wheel_time_error=.001,clock_error=.001,timing_evidence_id='timing')
    assert not report['eligible'] and any('方向' in x for x in report['reasons'])


def test_raw_stop_drift_audited_even_after_an_earlier_latched_fault(tmp_path):
    p,_=dataset(tmp_path)
    rows=[json.loads(x) for x in p.read_text().splitlines()]
    # Earlier fault: do not suppress independent audit of the later physical stop.
    rows[1]['sample']['map_id']='6:changed'
    for i,row in enumerate(rows):
        if i>=76:row['sample']['table']['60'][0]-=(i-76)*.004
    p.write_text(''.join(json.dumps(row)+'\n' for row in rows))
    report=analyze(p)
    assert not report['eligible']
    assert report['max_stopped_displacement_m']>.005 and report['standstill_violations']
    assert any('停稳与轮式位移矛盾' in x for x in report['reasons'])


def test_shadow_stopped_drift_warns_and_can_enter_later_straight():
    e=Estimator((2.,0.,math.pi),'6:map',diagnostic_only=True)
    e.update(sample(0.,0.,moving=False))
    v=e.update(sample(.05,.01,raw_progress=0.,moving=False))
    assert v['valid'] and v['stage']=='waiting' and not v['qualified']
    assert '停稳与轮式位移矛盾' in v['diagnostic_warning']
    assert e.error is None
    # Feedback catches up; there is no permanent failure latch in shadow.
    for i in range(2,5):v=e.update(sample(i*.05,i*.005))
    assert v['stage']=='tracking' and v['valid']
    assert v['diagnostic_warnings_seen'] and not v['qualified']


def test_shadow_freezes_stop_boundary_and_retains_warning_history():
    e=Estimator((2.,0.,math.pi),'6:map',diagnostic_only=True)
    for i in range(3):e.update(sample(i*.05,i*.005))
    a=e.update(sample(.2,.015,moving=False))
    b=e.update(sample(.25,.03,raw_progress=.015,moving=False))
    assert b['estimated_remaining']==a['estimated_remaining']
    assert b['diagnostic_warning'] and b['stage']=='tracking' and b['valid']
    assert b['stopped_displacement_m']==pytest.approx(.015)
    for i in range(6,14):v=e.update(sample(i*.05,.03,raw_progress=.015,moving=False))
    assert not v['diagnostic_warning'] and v['diagnostic_warnings_seen']
    assert v['estimated_remaining']==a['estimated_remaining']


def test_shadow_feedback_mismatch_warns_but_invalid_timing_still_faults():
    e=Estimator((2.,0.,math.pi),'6:map',diagnostic_only=True)
    for i in range(3):e.update(sample(i*.05,i*.005))
    for i in range(3,10):v=e.update(sample(i*.05,i*.005,speed=-.1))
    assert '反馈速度方向' in v['diagnostic_warning']
    assert v['valid'] and not v['qualified'] and e.error is None
    with pytest.raises(ValueError,match='时间不连续'):e.update(sample(1.,.1))


def test_shadow_warning_cannot_grant_active_qualification_even_with_evidence():
    e=Estimator((2.,0.,math.pi),'6:map',evidence=evidence(),diagnostic_only=True)
    e.update(sample(0.,0.,moving=False))
    v=e.update(sample(.05,.01,raw_progress=0.,moving=False))
    assert not v['qualified'] and v['diagnostic_warning']
    strict=Estimator((2.,0.,math.pi),'6:map',evidence=evidence())
    strict.update(sample(0.,0.,moving=False))
    with pytest.raises(ValueError,match='停稳与轮式位移矛盾'):
        strict.update(sample(.05,.01,raw_progress=0.,moving=False))


def test_analyzer_keeps_warning_when_same_sample_also_has_a_hard_fault(tmp_path):
    p,_=dataset(tmp_path)
    rows=[json.loads(x) for x in p.read_text().splitlines()]
    s=rows[1]['sample']
    s['table']['60'][0]-=.01
    s['table']['100'][0]+=.001
    # The stopped-wheel warning is followed by a new-map timestamp fault.
    p.write_text(''.join(json.dumps(row)+'\n' for row in rows))
    report=analyze(p)
    assert not report['eligible']
    assert report['shadow_stage_transitions'][-1]['stage']=='fault'
    assert any('地图测量' in item['reason'] for item in report['shadow_stage_transitions'])
    warning='停稳与轮式位移矛盾：0.3秒窗口位移超过5毫米'
    assert report['shadow_warning_counts'][warning]['samples']==1


@pytest.mark.parametrize('mode',['shadow','on'])
def test_monitor_routes_only_shadow_to_diagnostic_estimator(monkeypatch,mode):
    from agv_base_driver.FirstAutoTestV8.second_box_motion import MotionMonitor
    monkeypatch.setattr('threading.Thread.start',lambda _:None)
    m=MotionMonitor('unused',(2.,0.,math.pi),'6:map',mode=mode,
                    evidence=evidence() if mode=='on' else None)
    assert m.estimator.diagnostic_only==(mode=='shadow')
