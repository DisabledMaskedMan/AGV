"""Offline timing diagnostics. Internal agreement is never qualification."""
from datetime import datetime, timezone, timedelta
import hashlib
import json
import math
from pathlib import Path
import statistics

from .second_box_motion import ALGORITHM, Estimator


def summary(values):
    values = sorted(v for v in values if isinstance(v, (int,float)) and math.isfinite(v))
    if not values:
        return dict(count=0, median=None, p95=None, maximum=None)
    return dict(count=len(values), median=statistics.median(values),
                p95=values[math.ceil(.95*len(values))-1], maximum=values[-1])


def timing_report(path):
    contents=Path(path).read_bytes()
    rows=[json.loads(line) for line in contents.splitlines()]
    samples=[r['sample'] for r in rows if r.get('sample')]
    if len(samples)<2:
        raise ValueError('时序报告至少需要两个有效样本')
    issues=[]
    def issue(text):
        if text not in issues:issues.append(text)
    if any(s.get('schema')!=2 for s in samples):
        issue('旧日志缺少分路序号、原始时间字段及缓存观察区间；不能补造')
    gaps=[b['monotonic']-a['monotonic'] for a,b in zip(samples,samples[1:])]
    channels={}
    for source,key in (('motion','table_timing'),('status','status_timing')):
        observed=[];seen=set()
        for s in samples:
            t=s.get(key)
            if t and t['start'] not in seen:
                observed.append(t);seen.add(t['start'])
        channels[source]=dict(request_duration_s=summary([t['end']-t['start'] for t in observed]),
            request_interval_s=summary([b['start']-a['start'] for a,b in zip(observed,observed[1:])]))
    params=[];seen=set()
    for s in samples:
        t=(s.get('parameter_sample') or {}).get('timing')
        if t is None and '220' in s['table']:t=s.get('table_timing')
        if t and t['start'] not in seen:params.append(t);seen.add(t['start'])
    channels['parameters']=dict(request_duration_s=summary([t['end']-t['start'] for t in params]),
        request_interval_s=summary([b['start']-a['start'] for a,b in zip(params,params[1:])]))
    changes={}
    for source,address in (('map','100'),('wheel','60')):
        values=[];last=None;moving_intervals=[];previous=None;moving=True
        for s in samples:
            moving = moving and abs(s['table']['20'][0])>.02
            if s['table'][address]!=last:
                if previous is not None and moving:
                    moving_intervals.append(s['monotonic']-previous)
                values.append(s);last=s['table'][address]
                previous=s['monotonic'];moving=abs(s['table']['20'][0])>.02
        changes[source]=dict(count=len(values),moving_change_interval_s=summary(moving_intervals),
            interval_rule='整个观察区间TABLE20均超过0.02m/s；跨停车区间剔除，仍不代表采样时刻已验证')
    bases={}
    for source in ('map','wheel','feedback','status'):
        known=sum(s.get(source+'_stamp') is not None or
                  s.get('sources',{}).get(source,{}).get('source_stamp') is not None for s in samples)
        bases[source]=dict(source_timestamp_samples=known,unknown_samples=len(samples)-known)
        if known<len(samples):issue(source+'缺少可信采样时刻，接收时间不能证明内部延迟')
    target=next((r.get('target') for r in rows if r.get('target')),None)
    transitions=[];corrections=[];stage=None
    if target:
        e=Estimator(target,samples[0]['map_id'],diagnostic_only=True)
        anchor=None
        for s in samples:
            try:
                v=e.update(s)
                if v['anchor_stamp']!=anchor:
                    if anchor is not None:corrections.append(v['map_match_residual_m'])
                    anchor=v['anchor_stamp']
            except ValueError as exc:
                v=dict(stage='fault',reason=str(exc))
            if v['stage']!=stage:
                transitions.append(dict(stamp=s['stamp'],stage=v['stage'],reason=v.get('reason','')))
                stage=v['stage']
    clouds={}
    for r in rows:
        for name,c in (r.get('observations') or {}).get('clouds',{}).items():
            if c.get('stamp') is not None:clouds[(name,c['stamp'])]=c
    primary=[v for (name,_),v in clouds.items() if name=='143']
    spans=[v['span_s'] for v in primary if v.get('span_s') is not None]
    if len(spans)!=len(primary) or not primary:
        issue('主雷达旧记录缺少帧内点时间偏移，无法回补整帧运动误差')
    issue('雷达时间数值接近主机不等于测量时钟已验证')
    log_summaries=[r for r in rows if r.get('kind')=='log_summary']
    complete=bool(log_summaries) and all(r.get('logging_complete') is True for r in log_summaries)
    if not complete:issue('日志没有新版完整结束摘要或已明确丢记录')
    fmt=lambda t:datetime.fromtimestamp(t,timezone(timedelta(hours=8))).isoformat(timespec='milliseconds')
    return dict(schema=1,algorithm=ALGORITHM,kind='timing_diagnostic',eligible=False,
        input_file=str(Path(path).resolve()),dataset_sha256=hashlib.sha256(contents).hexdigest(),
        samples=len(samples),start_beijing=fmt(samples[0]['stamp']),end_beijing=fmt(samples[-1]['stamp']),
        motion_read_interval_s=summary(gaps),channels=channels,cache_changes=changes,
        source_time_evidence=bases,anchor_correction_residual_m=summary(corrections),
        shadow_stage_transitions=transitions,cloud_span_s=summary(spans),
        cloud_observation_delay_s=summary([v['received']-v['stamp'] for v in primary if 'received' in v]),
        nominal_after_last_point_s=summary([v['received']-v['stamp']-v['span_s']
            for v in primary if 'received' in v and v.get('span_s') is not None]),
        cloud_delay_note='header到观察包含整帧跨度；扣除跨度仍含驱动/传输/回调等待，采集时间未经验证时不作为延迟上界',
        logging_complete=complete,dropped_records=sum(r.get('dropped_records',0) for r in log_summaries),
        unresolved=issues,
        note='内部残差及缓存变化间隔仅用于诊断，不是独立位置精度或采样延迟证明')
