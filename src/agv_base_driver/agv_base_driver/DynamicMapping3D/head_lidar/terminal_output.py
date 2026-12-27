"""Readable console summaries; structured run records are written elsewhere."""
import math


SEGMENTS={
    'mapping_s_to_a':'进库', 'mapping_a_to_s':'退出',
    'mapping_s_to_c':'外移', 'mapping_c_to_s':'返回',
}
STATES={
    'INITIAL_STRAIGHT':'起步直行', 'BLENDING':'开始居中',
    'WALL_TRACKING':'沿墙居中', 'WAIT_WALL':'等待墙线',
    'PREVIEW_TRACKING':'进厢前居中',
    'OUTSIDE_STRAIGHT':'出厢直行', 'BRIDGE_STRAIGHT':'过桥直行', 'FAULT':'故障停车',
}
REASONS={
    'corridor_confirming':'正在确认双墙方向，等待可靠前墙',
    'corridor_unavailable':'缺少可靠双墙参考',
    'corridor_conflict':'当前墙线与已确认参考矛盾',
    'corridor_reference_expired':'双墙参考超过有效时间',
    'corridor_reference_travel_exceeded':'双墙参考超过允许移动距离',
    'corridor_both_sides_missing':'左右侧墙都不可用',
    'front_pose_unavailable':'等待扫描时刻对应的控制器融合位姿',
    'front_too_few_points':'前墙候选点不足',
    'front_direction_rejected':'候选墙方向不符合前墙',
    'front_geometry_rejected':'前墙覆盖或拟合质量不合格',
    'front_ambiguous':'存在多面可信前墙，停车等待',
    'front_complex_scene':'前墙候选过多，停车等待',
    'front_confirming':'正在确认真实前墙测量',
    'odometry_prediction':'微调中，距离预测',
    'front_near_target_wait':'接近终点，等待前墙',
    'front_endpoint_confirming':'接近终点，确认真实前墙',
    'front_prediction_unavailable':'前墙预测不可用',
    'front_result_out_of_order':'忽略延迟返回的旧前墙结果',
    'width_or_parallel_mismatch':'两侧墙间距或方向不匹配',
    'missing_side_wall':'未识别到完整的两侧墙',
    'ambiguous_wall_pair':'墙线有多个候选，无法确定',
    'wall_discontinuity':'墙线位置或方向变化过大',
    'wall_reacquiring':'正在重新确认墙线',
    'scan_unavailable_or_stale':'雷达数据未更新或不可用',
    'invalid_points':'雷达点云格式不正确',
    'too_few_points':'雷达有效点不足',
    'front_unavailable':'没有可靠的前墙距离',
    'front_invalid':'前墙距离无效',
    'front_range_discontinuity':'前墙距离变化异常',
    'front_reacquiring':'正在重新确认前墙距离',
    'front_reacquiring_endpoint':'接近终点，正在确认前墙距离',
    'endpoint_confirmation':'正在确认到点',
    'bridge_front_unavailable':'过桥时前墙暂时不可见',
    'preview_odometry_prediction':'墙线暂不可用，按融合位姿保持已确认中心线',
    'wall_pose_unavailable':'等待扫描时刻对应的控制器融合位姿',
    'wheel_pose_unavailable':'控制器融合位姿不可用或过期',
    'invalid_wall_geometry':'墙线几何未通过检查',
    'predicted_outside_corridor':'预测位置已越过侧墙参考',
}
WALL_WAITS={'width_or_parallel_mismatch','missing_side_wall','wall_reacquiring'}


def number(value, digits=2):
    try:
        x=float(value)
        return f'{x:.{digits}f}' if math.isfinite(x) else '--'
    except (TypeError,ValueError):
        return '--'


def reason_text(reason):
    return REASONS.get(reason,str(reason or '等待数据'))


def degrees(value):
    try: return number(math.degrees(float(value)),1)
    except (TypeError,ValueError): return '--'


def segment_name(segment):
    return SEGMENTS.get(segment,segment or '运动')


def status_line(payload):
    side=payload.get('side') or {}; walls=payload.get('walls') or {}
    state=STATES.get(side.get('state'),side.get('state') or '运行中')
    segment=segment_name(payload.get('segment_name'))
    reason=payload.get('wait_reason')
    if reason:
        return f'[{segment} | 等待] {reason_text(reason)}；已下发停车指令，前墙 {number(payload.get("front_wall_m"))} 米'
    parts=[f'[{segment} | {state}]']
    motion=[]
    if side.get('tracking_source')=='odometry_prediction':
        parts.append('融合位姿预测中心线；最近有效墙线距今 '+number((side.get('reference') or {}).get('last_valid_age_s'))+' 秒')
    elif side.get('tracking_source')=='radar_update':
        parts.append('雷达更新中心线，已补偿轮式运动')
    elif side.get('reason')=='walls_not_beside_sensor':
        parts.append('车厢侧墙尚未到达雷达两侧，保持航向直行')
    elif side.get('reason')=='bridge_front_unavailable':
        parts.append('前墙暂不可见，保持航向直行')
    elif side.get('reason') not in (None,'ok') and not walls.get('valid'):
        parts.append(f'{reason_text(side["reason"])}，保持航向直行')
    if walls.get('valid'):
        parts.append(f'左墙 {number(walls.get("left_m"))} 米')
        if side.get('target_left_m') is not None:
            parts.append(f'目标 {number(side.get("target_left_m"))} 米')
            error=side.get('distance_error_m')
            if isinstance(error,(int,float)) and math.isfinite(error):
                parts.append(f'左墙偏{"远" if error>0 else "近" if error<0 else "差"} {number(abs(error))} 米')
        if walls.get('left_yaw') is not None:
            parts.append(f'墙线角度 {degrees(walls["left_yaw"])}°')
    predicted=(side.get('reference') or {}).get('prediction') or {}
    if predicted and (side.get('reference') or {}).get('active'):
        parts.append(f'预测左距 {number(predicted.get("left_m"))} 米 / yaw {degrees(predicted.get("left_yaw"))}°')
    if payload.get('front_wall_m') is not None:
        motion.append(f'前墙 {number(payload.get("front_wall_m"))} 米')
    elif payload.get('front_mode')=='odometry_prediction':
        motion.append(f'微调中，前墙预测 {number(payload.get("front_prediction_m"))} 米')
    if payload.get('remaining_m') is not None:
        motion.append(f'距终点 {number(payload.get("remaining_m"))} 米')
    motion.append(f'速度 {number(payload.get("speed_m_s"))} 米/秒')
    if payload.get('steering_rad') is not None:
        motion.append(f'舵角 {degrees(payload["steering_rad"])}°')
    return ' | '.join(parts)+'\n  '+' | '.join(motion)


class TerminalReporter:
    def __init__(self, emit=None):
        self.emit=emit or (lambda text: print(text,flush=True))
        self.last_sample=-math.inf
        self.last_sample_state=None
        self.last_wait_group=None
        self.last_wait_at=-math.inf
        self.last_front_at={}
        self.current_segment=None

    def sample(self,now,payload):
        waiting=bool(payload.get('wait_reason'))
        state=(payload.get('segment_name'),(payload.get('side') or {}).get('state'),waiting)
        interval=8.0 if waiting else 2.0
        if state!=self.last_sample_state or now-self.last_sample>=interval:
            self.last_sample=now;self.last_sample_state=state
            self.emit(status_line(payload))

    def event(self,now,event,payload):
        if event=='head_mapping_segment_started':
            self.current_segment=payload.get('segment_name')
            return
        segment=segment_name(payload.get('segment_name') or self.current_segment)
        if event=='head_mapping_wait':
            reason=payload.get('reason');group='wall' if reason in WALL_WAITS else reason
            if group==self.last_wait_group and now-self.last_wait_at<8.0:return
            self.last_wait_group=group;self.last_wait_at=now
            self.emit(f'[{segment} | 等待] {reason_text(reason)}；已下发停车指令')
        elif event=='head_mapping_state':
            state=payload.get('state');label=STATES.get(state,state or '运行中')
            text=f'[{segment} | 状态变化] {label}'
            if state in ('BLENDING','WALL_TRACKING','PREVIEW_TRACKING'):
                text+=f'；左墙目标 {number(payload.get("target_left_m"))} 米，墙间距 {number(payload.get("width_m"))} 米'
            self.emit(text)
        elif event=='head_motion_start_reference':
            self.emit(f'[进库 | 起点确认] 前墙 {number(payload.get("front_wall_m"))} 米，终点目标 {number(payload.get("target_wall_m"))} 米')
        elif event=='head_reference_acquired':
            self.emit(f'[进库 | 提前锁定中心线] 左墙目标 {number(payload.get("target_left_m"))} 米，开始平滑居中')
        elif event=='head_entrance_confirmed':
            self.emit(f'[进库 | 实际进厢] 双墙实测点已到雷达两侧；入口参考 {number(payload.get("progress_m"))} 米')
        elif event=='head_front_mode':
            mode=payload.get('front_mode')
            if now-self.last_front_at.get(mode,-math.inf)<5.0:return
            self.last_front_at[mode]=now
            if mode=='bridge_front_unavailable':self.emit(f'[{segment} | 过桥] 前墙暂不可见，保持航向直行')
            elif mode=='odometry_prediction':self.emit(f'[{segment} | 前墙] 微调中，距离预测；继续沿侧墙居中')
            elif mode=='front_near_target_wait':self.emit(f'[{segment} | 前墙] 接近终点，等待前墙')
            elif mode=='measured':self.emit(f'[{segment} | 前墙] 测距正常：{number(payload.get("front_wall_m"))} 米')
            elif mode:self.emit(f'[{segment} | 前墙] {reason_text(mode)}')
        elif event=='mapping_segment_completed':
            if payload.get('final_wall_m') is None:
                self.emit(f'[{segment} | 到点停稳] 已到达目标位置')
            else:
                self.emit(f'[{segment} | 到点停稳] 前墙 {number(payload.get("final_wall_m"))} 米，目标 {number(payload.get("target_wall_m"))} 米')
        elif event=='mapping_segment_failed':
            self.emit(f'[{segment} | 运行中断] {payload.get("error") or "收到中断"}')
