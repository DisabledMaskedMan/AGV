"""Stable saved E and motion guards for known-pose initialization only."""
import math
import time
from datetime import datetime
from pathlib import Path
from contextlib import contextmanager

from .bootstrap import legacy_path
legacy_path()
from DynamicMapping3D.geometry import pose, residual, planar
from FirstAutoTestV8.core.geometry import normalize_angle
from .map_session import initialization_pose


def _boot_id():
    path=Path('/proc/sys/kernel/random/boot_id')
    return path.read_text().strip() if path.is_file() else None


class MapHandoff:
    """Mixin: reuse original save/projection/stop/init protocol without copying it."""

    def _pose_frame_identity(self, status):
        code=status.get('statuCode')
        name=(status.get('pos') or {}).get('mapname')
        local=getattr(self.s,'local_map',None)
        if code in (5,'5') and local and name in ('','building',local,self.s.global_map):
            # These are controller labels for one accepted buildMap3d epoch,
            # not distinct maps. Never normalize a named old/global map.
            return 5,'mapping:'+local
        return (int(code) if code in (5,'5',6,'6') else code),name

    @contextmanager
    def _transition_monitor(self):
        factory=getattr(self,'_new_transition_monitor',None)
        # Fake hardware supplies no network monitor. Real HeadHardware always does.
        if factory is None:
            yield lambda:None
        else:
            with factory() as monitor:
                yield monitor.check

    def check_cleanup_target(self):
        from DynamicMapping3D.session import matches_local_map
        if (not self.s.local_map or not matches_local_map(self.s.local_map, self.s.batch_id)
                or not self.s.global_map or self.s.local_map == self.s.global_map):
            raise RuntimeError('本批次地图归属不匹配，禁止清理')
        if not self.stopped():
            raise RuntimeError('清理地图前车辆未停稳')
        current = self.current()
        if current.get('name') != self.s.global_map or current.get('localization_dimension') != '3d':
            raise RuntimeError('当前未在本批次原全局三维地图，禁止清理')
        if not self.stopped():
            raise RuntimeError('清理地图前车辆未停稳')

    def remaining_local_maps(self):
        return {'3d': self.s.local_map in self.client.get_all_maps(),
                'projection': self.s.local_map in self.client.get_projection_maps()}

    def delete_batch_map(self):
        self.check_cleanup_target()
        return self.client.delete_map(self.s.local_map)

    def _wait_local_ready(self):
        """Wait only before initialization, for the requested map/localizer."""
        return self._wait_target_ready(self.s.local_map)

    def _wait_target_ready(self, target_map):
        clock = getattr(self, '_handoff_clock', time.monotonic)
        sleep = getattr(self, '_handoff_sleep', time.sleep)
        deadline = clock() + float(self.mapping_config.get('map_switch_timeout_s', 30))
        last = None
        while clock() < deadline:
            if not self.stopped():
                raise RuntimeError('等待目标地图定位启动时车辆未停稳')
            try:
                last = self.current()
                if (last.get('name') == target_map
                        and last.get('localization_dimension') == '3d'):
                    return last
            except Exception as exc:
                last = str(exc)
            sleep(self.cfg['sample_interval_s'])
        raise TimeoutError('初始化发送前目标地图三维定位未就绪：%s；%r' % (target_map, last))

    def capture_global_return(self):
        from .rigid_transform import require_relation
        require_relation(self.s)
        if not self.stopped():
            raise RuntimeError('切回全局前车辆未停稳')
        guard = self._pose_guard()
        current = self.current()
        if (current.get('name') != self.s.local_map
                or current.get('localization_dimension') != '3d'):
            raise RuntimeError('当前未在本批次局部三维地图定位，禁止使用旧位姿切图')
        value = pose(current['pose6d'], 6)
        if not self.stopped():
            raise RuntimeError('采集切图位姿期间车辆移动')
        self._same_pose(guard)
        return dict(map_name=self.s.local_map, pose6d=list(value), pose_guard=guard,
                    received_at=datetime.now().astimezone().isoformat(), source='current_map_3d_sse')

    def restore_global_at_current(self, record):
        from .rigid_transform import global_initialization
        sample = record['sample']
        local, raw, initial = global_initialization(self.s, sample['pose6d'])
        if (record is not self.s.head_mapping.get('global_initialization')
                or record.get('map_name') != self.s.global_map
                or sample.get('map_name') != self.s.local_map
                or pose(record['initial_pose6d'], 6) != initial
                or pose(record['local_pose6d'], 6) != local
                or pose(record['computed_global_pose6d'], 6) != raw
                or record.get('command_accepted') is not False):
            raise ValueError('全局初始化参数或批次记录不一致')
        if not self.stopped():
            raise RuntimeError('切回全局前车辆未停稳')
        self._same_pose(sample['pose_guard'])
        current = self.current()
        if (current.get('name') != self.s.local_map
                or current.get('localization_dimension') != '3d'):
            raise RuntimeError('切图前局部地图身份已改变，不重复下发初始化')
        if self.s.global_map not in self.client.get_all_maps():
            raise RuntimeError('本批次原全局三维地图不存在')
        self._same_pose(sample['pose_guard'])
        if not self.stopped():
            raise RuntimeError('切回全局前车辆未停稳')
        with self.log.capture(), self._transition_monitor() as check:
            self.client.switch_map_fast(self.s.global_map, initial)
            check()
            self._wait_target_ready(self.s.global_map)
            check()
            if not self.stopped():
                raise RuntimeError('发送全局初始化前车辆未停稳')
            response = self.client.init_position(self.s.global_map, initial)
            check()
            self._advance_pose_frame('global_localization_initialized')
        # ACK only: do not call the legacy wait_map/confirm_global error gates.
        self.life.context.current_map_name = self.s.global_map
        return response

    def initialization_feedback(self, timeout=None):
        """One read for the operator, never a localization acceptance test."""
        if timeout is None:
            status = self._status()
        else:
            from FirstAutoTestV8.table_api import get_agv_status
            status = get_agv_status(self.ws, timeout=timeout)
        position = status.get('pos') or {}
        posture = status.get('posture') or {}
        result = dict(available=True, map_name=position.get('mapname'),
            statuCode=status.get('statuCode'), pose_probability=status.get('pose_probability'))
        speed=status.get('agvSpeed') or {}
        try:
            self._safe(status)
            result['stationary_safe']=(status.get('movement') in (0,False,'0') and
                abs(float(speed.get('x',999)))<=.001 and abs(float(speed.get('t',999)))<=.001)
        except (RuntimeError,TypeError,ValueError):
            result['stationary_safe']=False
        try:
            result['pose6d'] = list(pose((position['x'], position['y'], posture['z'],
                posture['roll'], posture['pitch'], posture['yaw']), 6))
        except (KeyError, TypeError, ValueError) as exc:
            result.update(pose6d=None, pose_read_error=str(exc))
        return result

    def initialization_feedback_window(self, target_map=None):
        """Observe for three seconds; stability describes feedback, not accuracy."""
        clock=getattr(self,'_handoff_clock',time.monotonic)
        sleep=getattr(self,'_handoff_sleep',time.sleep)
        target_map = self.s.local_map if target_map is None else target_map
        start=clock();deadline=start+3.;samples=[]
        while clock()<deadline:
            try:
                row=self.initialization_feedback(timeout=min(.3,deadline-clock()))
            except Exception as exc:
                row=dict(available=False,error=str(exc),pose6d=None,pose_probability=None)
            samples.append(dict(row,elapsed_s=clock()-start))
            sleep(min(.1,max(0,deadline-clock())))
        tail=[r for r in samples if 2.<=r['elapsed_s']<=3.]
        valid=[r for r in tail if r.get('available') and r.get('pose6d') is not None
               and r.get('map_name')==target_map and r.get('statuCode') in (6,'6')
               and r.get('stationary_safe') is True]
        stable=(len(valid)==len(tail) and len(valid)>=3 and
                valid[-1]['elapsed_s']-valid[0]['elapsed_s']>=.6 and valid[-1]['elapsed_s']>=2.7)
        span=None
        if valid:
            first=valid[0]['pose6d']
            span=[max(r['pose6d'][i] for r in valid)-min(r['pose6d'][i] for r in valid) for i in range(3)]
            stable=stable and all(self._pose_close(r['pose6d'],first,
                self.cfg['anchor_position_span_m'],self.cfg['anchor_yaw_span_deg']) for r in valid)
        scores=[r.get('pose_probability') for r in valid
                if isinstance(r.get('pose_probability'),(int,float)) and not isinstance(r.get('pose_probability'),bool)
                and math.isfinite(r['pose_probability'])]
        final=dict(samples[-1]) if samples else dict(available=False)
        final.update(observation_duration_s=clock()-start,window_s=1.,window_samples=len(tail),
                     valid_window_samples=len(valid),feedback_stable=bool(stable),
                     position_span_m=span,score_min=min(scores) if scores else None,
                     score_max=max(scores) if scores else None,samples=samples)
        return final

    def _pose_guard(self):
        from .pose_source import read_pose
        before=self._status()
        self._safe(before)
        value=read_pose(self.ws)
        after=self._status()
        self._safe(after)
        identity=self._pose_frame_identity
        if identity(before)!=identity(after):
            raise RuntimeError('读取融合位姿期间地图或定位阶段变化')
        code,name=identity(after)
        if code not in (5,'5',6,'6') or (code in (6,'6') and not name):
            raise RuntimeError('读取融合位姿时没有有效的建图或定位坐标阶段')
        return dict(pose=list(pose((value['x'],value['y'],value['yaw']))),
                    source='controller_table_0x100',
                    frame=dict(epoch=self.s.head_mapping.get('pose_epoch',0),mode=code,map_name=name),
                    reported_map_name=(after.get('pos') or {}).get('mapname'),
                    received_at=datetime.now().astimezone().isoformat(),boot_id=_boot_id())

    def _require_pose_guard(self, recorded):
        if (not isinstance(recorded,dict) or recorded.get('source')!='controller_table_0x100'
                or not isinstance(recorded.get('frame'),dict)):
            raise RuntimeError('旧会话停位记录不是0x100融合位姿，请用对应旧版处理旧批次')
        if recorded.get('boot_id')!=_boot_id():
            raise RuntimeError('板卡已重启，不能沿用旧位置初始化')
        pose(recorded['pose'])

    def _same_pose(self, recorded):
        self._require_pose_guard(recorded)
        current=self._pose_guard()
        if current['frame']!=recorded['frame']:
            raise RuntimeError('融合位姿坐标阶段已改变，禁止跨坐标系比较或沿用旧位置')
        distance,angle=residual(current['pose'],recorded['pose'])
        if (distance>self.cfg['anchor_position_span_m']
                or angle>math.radians(self.cfg['anchor_yaw_span_deg'])):
            raise RuntimeError('车辆已离开记录位置或融合坐标变化，不能沿用旧位置初始化')
        return current

    def _advance_pose_frame(self, label):
        meta=self.s.head_mapping
        meta['pose_epoch']=meta.get('pose_epoch',0)+1
        meta['pose_phase']=label
        meta['transition_guard']=dict(source='controller_status_and_speed',
            independently_verified=False,
            note='No cross-frame position comparison; external displacement is not independently verified.')
        self.s.save(self.cfg['session'])

    def start_mapping(self, *, stationary=False):
        self._same_pose(self.s.head_mapping.get('start_motion_guard'))
        with self._transition_monitor() as check:
            super().start_mapping(stationary=stationary)
            check()
            ready = self._wait_mapping_ready(check)
        if not self.stopped():
            raise RuntimeError('启动建图期间车辆未停稳')
        self._advance_pose_frame('mapping')
        ready['frame']['epoch']=self.s.head_mapping['pose_epoch']
        self.s.head_mapping['start_motion_guard']=ready
        self.s.save(self.cfg['session'])

    def _wait_mapping_ready(self, check):
        """Wait for the actual controller mapping frame, without old-frame subtraction."""
        clock=getattr(self,'_handoff_clock',time.monotonic)
        sleep=getattr(self,'_handoff_sleep',time.sleep)
        deadline=clock()+self.cfg['anchor_timeout_s']
        first=None; since=None; count=0; seen_build_flag=False; next_report=clock(); last=None
        self.log.say('[等待建图坐标] 控制器正在切换坐标系，稳定后再记录局部S。')
        while clock()<deadline:
            check()
            status=self._status();self._safe(status)
            if not self.stopped():
                raise RuntimeError('等待建图坐标期间车辆未停稳')
            name=(status.get('pos') or {}).get('mapname')
            valid_stage=(status.get('statuCode') in (5,'5') and
                         name in ('','building',self.s.local_map,self.s.global_map))
            if not valid_stage:
                seen_build_flag=False
            elif status.get('inbuildmap') is True:
                seen_build_flag=True
            # Firmware can deassert inbuildmap while statuCode remains 5 and
            # both pose streams remain in the mapping frame. Observe the flag
            # once per uninterrupted valid mapping stage; do not require a
            # pulse to last for three slow SSE reads.
            ready=valid_stage and seen_build_flag
            last=dict(mode=status.get('statuCode'),map_name=name,inbuildmap=status.get('inbuildmap'),
                      build_flag_seen=seen_build_flag,reason='awaiting_mapping_stage_or_build_flag')
            if ready:
                guard=self._pose_guard()
                actual=self.client.snapshot()
                value=pose(actual['pose6d'],6)
                d,a=residual(guard['pose'],(value[0],value[1],value[5]))
                expected_code,expected_name=self._pose_frame_identity(status)
                ready=(guard['frame']['map_name']==expected_name and guard['frame']['mode']==expected_code
                       and d<=self.cfg['anchor_position_span_m']
                       and a<=math.radians(self.cfg['anchor_yaw_span_deg']))
                last.update(reason='collecting_stable_poses' if ready else 'pose_stream_mismatch',
                            position_difference_m=d,yaw_difference_rad=a)
                if ready:
                    same=first is not None and first['frame']==guard['frame']
                    d,a=residual(guard['pose'],first['pose']) if same else (math.inf,math.inf)
                    if not same or d>self.cfg['anchor_position_span_m'] or a>math.radians(self.cfg['anchor_yaw_span_deg']):
                        first=guard;since=clock();count=0
                    count+=1
                    if count>=self.cfg['stable_samples'] and clock()-since>=1.:
                        check()
                        self.log.record_event('head_mapping_frame_ready',pose_guard=guard,stable_s=clock()-since)
                        self.log.say('[建图坐标就绪] 已确认建图状态及融合位姿，继续记录局部S。')
                        return guard
            if not ready:first=None;since=None;count=0
            if clock()>=next_report:
                self.log.record_event('head_mapping_frame_wait',**last,stable_samples=count)
                self.log.say('[建图坐标反馈] 状态=%s，名称=%r，inbuildmap=%s，已观察建图标志=%s，稳定采样=%d；%s'%
                    (last['mode'],last['map_name'],last['inbuildmap'],seen_build_flag,count,last['reason']))
                next_report=clock()+2.
            sleep(self.cfg['sample_interval_s'])
        raise TimeoutError('等待真实建图坐标系稳定超时，禁止记录局部S或启动车辆；最后反馈='+str(last))

    def prepare_mapping(self):
        super().prepare_mapping()
        self.s.head_mapping['start_motion_guard']=self._pose_guard()
        self.s.save(self.cfg['session'])

    def check_start_anchor(self):
        self._same_pose(self.s.head_mapping.get('start_motion_guard'))

    def _stable_mapping_snapshot(self, reader):
        clock=getattr(self,'_handoff_clock',time.monotonic)
        sleep=getattr(self,'_handoff_sleep',time.sleep)
        deadline=clock()+self.cfg['anchor_timeout_s']
        samples=[]
        while clock()<deadline:
            if not self.stopped() or self._status().get('statuCode') not in (5,'5'):
                raise RuntimeError('采集结束位姿E时车辆未停稳或已退出建图')
            raw=reader()
            value=pose(raw['pose6d'],6)
            samples.append(dict(name=raw['name'],pose6d=value,
                received_at=datetime.now().astimezone().isoformat()))
            samples=samples[-self.cfg['stable_samples']:]
            if len(samples)>=self.cfg['stable_samples']:
                first=samples[0]
                if all(sample['name']==first['name'] and self._pose_close(
                        sample['pose6d'],first['pose6d'],
                        self.cfg['anchor_position_span_m'],self.cfg['anchor_yaw_span_deg'])
                        for sample in samples):
                    return dict(samples[-1],samples=samples)
            sleep(self.cfg['sample_interval_s'])
        raise TimeoutError('未取得稳定结束位姿E；不初始化新地图')

    @staticmethod
    def _pose_close(actual,target,distance,yaw_deg):
        return all(abs(a-b)<=distance if i<3 else abs(normalize_angle(a-b))<=
            (math.radians(yaw_deg) if i==5 else .05)
            for i,(a,b) in enumerate(zip(pose(actual,6),pose(target,6))))

    def finish_mapping(self):
        # The original lifecycle calls snapshot AFTER confirming the saved map
        # and projection, immediately BEFORE stopBuild. Make that read stable
        # and durable without changing the shared library or command order.
        before=self._stable_mapping_snapshot(self.client.snapshot)
        before_guard=self._pose_guard()
        reader=self.client.snapshot

        def saved_end():
            after=self._stable_mapping_snapshot(reader)
            guard=self._same_pose(before_guard)
            accepted=self._pose_close(after['pose6d'],before['pose6d'],
                self.cfg['position_tolerance_m'],self.cfg['yaw_tolerance_deg'])
            record=dict(before_save=before,after_save=after,pose_guard=guard,
                local_map=self.s.local_map,accepted=accepted,
                frame_continuity_independently_verified=False)
            self.s.head_mapping['saved_end']=record
            self.s.save(self.cfg['session'])
            self.log.record_event('head_map_saved_end',**record)
            if not accepted:
                raise RuntimeError('保存前后E坐标变化超出范围；保留地图，等待核对坐标关系')
            return after

        self.client.snapshot=saved_end
        try:
            with self._transition_monitor() as check:
                result=super().finish_mapping()
                check()
            if not self.s.head_mapping.get('saved_end',{}).get('accepted'):
                raise RuntimeError('地图保存流程没有记录可信E，禁止切图初始化')
            if not self.stopped():
                raise RuntimeError('结束建图期间车辆未停稳')
            self._advance_pose_frame('mapping_stopped')
            return result
        finally:
            self.client.snapshot=reader

    def switch_local(self,end_pose):
        saved=self.s.head_mapping.get('saved_end')
        if (not saved or not saved.get('accepted') or saved.get('local_map')!=self.s.local_map
                or pose(saved['after_save']['pose6d'],6)!=pose(end_pose,6)):
            raise RuntimeError('缺少本批次保存时的可信E及停位记录，不能切图初始化')
        if not self.stopped():
            raise RuntimeError('切图前车辆未停稳')
        self._require_pose_guard(saved['pose_guard'])
        initial = initialization_pose(self.s)
        self.attach(self.s)
        self.life.context.temp_localization_pose_3d = initial
        from FirstAutoTestV8.workflows.dynamic_single_box import DynamicSingleBoxState
        with self.log.capture(), self._transition_monitor() as check:
            self.client.switch_map_fast(self.s.local_map, initial)
            check()
            self.life.context.current_map_name = self.s.local_map
            self._wait_local_ready()
            check()
            self.life._transition(DynamicSingleBoxState.MAP_SWITCHED)
            if not self.stopped():
                raise RuntimeError('发送局部初始化前车辆未停稳')
            response = self.client.init_position(self.s.local_map, initial)
            check()
            self._advance_pose_frame('local_localization_initialized')
            # LOCALIZED is retained only for session/lifecycle compatibility.
            # No feedback, residual or matching threshold is consulted here.
            self.life._transition(DynamicSingleBoxState.LOCALIZED)
        return response
