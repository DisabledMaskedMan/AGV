from DynamicMapping3D.head_lidar.terminal_output import TerminalReporter, status_line


def sample(*,waiting=None):
    return {'segment_name':'mapping_s_to_a',
            'side':{'state':'WAIT_WALL' if waiting else 'WALL_TRACKING',
                    'reason':'ok','target_left_m':1.08,'distance_error_m':-.39},
            'walls':{'valid':not waiting,'left_m':.69,'left_yaw':.0061},
            'front_wall_m':7.06,'remaining_m':4.96,
            'speed_m_s':0 if waiting else .2,'steering_rad':0,
            'wait_reason':waiting}


def test_driving_and_stopped_output_is_short_and_explains_reason():
    line=status_line(sample())
    assert '进库 | 沿墙居中' in line
    assert '左墙偏近 0.39 米' in line and '距终点 4.96 米' in line
    assert 'mapping_s_to_a' not in line and 'WALL_TRACKING' not in line
    stopped=status_line(sample(waiting='width_or_parallel_mismatch'))
    assert '已下发停车指令' in stopped and '两侧墙间距或方向不匹配' in stopped
    assert '偏差 0.00' not in stopped


def test_wait_messages_are_throttled_but_critical_changes_are_immediate():
    output=[];reporter=TerminalReporter(output.append)
    reporter.event(0,'head_mapping_segment_started',{'segment_name':'mapping_s_to_a'})
    reporter.event(0,'head_mapping_wait',{'reason':'width_or_parallel_mismatch'})
    reporter.event(1,'head_mapping_wait',{'reason':'missing_side_wall'})
    assert len(output)==1
    reporter.event(1.5,'head_mapping_wait',{'reason':'scan_unavailable_or_stale'})
    assert len(output)==2 and '雷达数据未更新' in output[-1]
    reporter.event(10,'head_mapping_wait',{'reason':'width_or_parallel_mismatch'})
    assert len(output)==3


def test_periodic_status_and_state_change():
    output=[];reporter=TerminalReporter(output.append)
    reporter.sample(0,sample(waiting='width_or_parallel_mismatch'))
    reporter.sample(1,sample(waiting='missing_side_wall'))
    reporter.sample(7.9,sample(waiting='missing_side_wall'))
    assert len(output)==1
    reporter.sample(8,sample(waiting='missing_side_wall'))
    reporter.sample(8.1,sample())
    assert len(output)==3 and '沿墙居中' in output[-1]


def test_transition_event_uses_current_segment_and_rounded_values():
    output=[];reporter=TerminalReporter(output.append)
    reporter.event(0,'head_mapping_segment_started',{'segment_name':'mapping_s_to_a'})
    reporter.event(1,'head_mapping_state',{'state':'BLENDING','target_left_m':1.0761685,'width_m':2.152337})
    assert output==['[进库 | 状态变化] 开始居中；左墙目标 1.08 米，墙间距 2.15 米']


def test_front_prediction_is_clear_and_never_printed_as_real_measurement():
    payload=sample()
    payload.update(front_wall_m=None,front_prediction_m=3.4,front_mode='odometry_prediction')
    line=status_line(payload)
    assert '前墙预测 3.40 米' in line and '等待' not in line
    output=[];reporter=TerminalReporter(output.append)
    reporter.event(0,'head_front_mode',{'front_mode':'odometry_prediction'})
    reporter.event(1,'head_front_mode',{'front_mode':'odometry_prediction'})
    assert len(output)==1 and '继续沿侧墙居中' in output[0]
