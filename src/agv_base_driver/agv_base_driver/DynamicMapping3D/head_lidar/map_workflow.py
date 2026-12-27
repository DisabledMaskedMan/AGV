"""S->A->S mapping, then explicit 3D localization; no changes to motion math."""
from datetime import datetime

from .bootstrap import legacy_path
legacy_path()
from DynamicMapping3D.workflow import Workflow as BaseWorkflow
from .map_session import Session, relation, initialization_pose
from .rigid_transform import frame_relation, require_relation, global_initialization


class Workflow(BaseWorkflow):
    legs = BaseWorkflow.legs[:2]

    def _require_pose_policy(self):
        if self.s.head_mapping.get('pose_policy') != 'controller_table_0x100_v1':
            raise ValueError('旧会话仅可查看，请用对应旧版处理旧批次')

    def __init__(self, hardware, config, journal, **kwargs):
        supplied = kwargs.get('session')
        if supplied is None:
            kwargs['session'] = Session()
        elif not isinstance(supplied, Session):
            # Keep dependency-injected old callers compatible, without modifying
            # the shared Session class or its on-disk format.
            from dataclasses import asdict
            kwargs['session'] = Session(**asdict(supplied))
        super().__init__(hardware, config, journal, **kwargs)
        if config['mapping'].get('head_route') == 'SASC':
            self.legs = (("mapping_s_to_a", 1, "S→A"), ("mapping_a_to_c", -1, "A→C"))

    def save(self):
        if self.s.global_s is not None and self.s.local_s is not None and self.s.head_mapping:
            computed = relation(self.s.global_s, self.s.local_s)
            saved = self.s.head_mapping.setdefault('frame_relation', computed)
            if saved != computed:
                raise RuntimeError('S anchors changed after recording the map relationship')
            if self.s.head_mapping.get('version') == 2:
                computed_3d = frame_relation(self.s)
                saved_3d = self.s.head_mapping.setdefault('rigid_frame_relation', computed_3d)
                if saved_3d != computed_3d:
                    raise RuntimeError('本批次六维S锚点已改变，禁止改写坐标关系')
        super().save()

    def _anchor(self):
        result=super()._anchor()
        if self.s.local_s is None and hasattr(self.hw,'check_start_anchor'):
            self.hw.check_start_anchor()
        return result

    def create_map(self, *, stationary=False):
        if self.s.phase == 'NEW':
            initial = self.hw.current()
            if initial.get('localization_dimension') != '3d':
                raise RuntimeError('头顶雷达六维切图要求先完成原全局地图三维定位')
            from DynamicMapping3D.geometry import pose
            pose(initial['pose6d'], 6)
            self.s.head_mapping = dict(version=2, batch_id=self.s.batch_id,
                route='stationary' if stationary else self.cfg['mapping'].get('head_route', 'SAS'),
                created_at=datetime.now().astimezone().isoformat(),
                localization='known_pose_initPos3d', keep_new_map=True,
                pose_policy='controller_table_0x100_v1', pose_epoch=0)
        super().create_map(stationary=stationary)
        self.log.record_event('head_map_anchors', global_s=self.s.global_s,
            local_s=self.s.local_s, local_e=self.s.local_e,
            frame_relation=self.s.head_mapping.get('frame_relation'))

    def _show_initialization_feedback(self, key='initialization_feedback'):
        try:
            if key=='initialization_feedback' and hasattr(self.hw,'initialization_feedback_window'):
                self.log.say('[定位反馈] 持续读取3秒，检查最后1秒的反馈稳定性。')
                feedback = self.hw.initialization_feedback_window()
            elif key=='global_initialization_feedback' and hasattr(self.hw,'initialization_feedback_window'):
                feedback = self.hw.initialization_feedback_window(target_map=self.s.global_map)
            else:
                feedback = self.hw.initialization_feedback()
        except Exception as exc:
            feedback = dict(available=False, error=str(exc))
        self.s.head_mapping[key] = feedback
        self.save()
        self.log.record_event('head_initialization_feedback', **feedback)
        self.log.say('[定位效果] 未自动验收；接口受理不代表定位精度已通过。')
        score = feedback.get('pose_probability')
        self.log.say('[匹配度] ' + ('暂无反馈' if score is None else str(score)))
        actual = feedback.get('pose6d')
        self.log.say('[当前位姿] ' + ('暂无反馈' if actual is None else str(actual)))
        if 'feedback_stable' in feedback:
            self.log.say('[最后1秒] '+('反馈稳定' if feedback['feedback_stable'] else '未确认稳定')+
                '；有效采样 '+str(feedback['valid_window_samples'])+'/'+str(feedback['window_samples'])+
                '；匹配度范围 '+str(feedback['score_min'])+'～'+str(feedback['score_max']))

    def switch_map(self):
        self._require_pose_policy()
        retry = self.s.phase == 'FAILED' and self.s.last_good_phase in ('MAP_SAVED', 'SWITCHING_LOCAL')
        if (not self.s.local_e or self.s.phase not in ('MAP_SAVED', 'SWITCHING_LOCAL') and not retry):
            raise ValueError('需要本批次已保存的地图及结束位姿E')
        initial = initialization_pose(self.s)
        if not self.hw.stopped():
            raise RuntimeError('切图前车辆未停稳')
        record = dict(map_name=self.s.local_map, initial_pose6d=list(initial),
            raw_end_pose6d=list(self.s.local_e), z_source='local_s',
            command_accepted=False, quality_evaluated=False)
        self.s.head_mapping['initialization'] = record
        self.transition('SWITCHING_LOCAL', '[定位] 启动新图三维定位；z沿用局部起始S，其余五项使用结束E。')
        self.log.say('[初始化六参数] ' + str(list(initial)))
        response = self.hw.switch_local(self.s.local_e)
        record.update(command_accepted=True, response=response,
            accepted_at=datetime.now().astimezone().isoformat())
        self.log.record_event('head_initialization_accepted', **record)
        self.transition('LOCALIZED', '[初始化] 初始化指令已受理，匹配度请人工查看。')
        self._show_initialization_feedback()

    def restore_global(self):
        self._require_pose_policy()
        # The stage explicitly means "already outside and stopped". No route,
        # S proximity check, old-S seed, automatic retry, or map deletion here.
        require_relation(self.s)
        if self.s.phase not in ('LOCALIZED', 'AT_LOCAL_S'):
            raise ValueError('需要本批次局部初始化已受理；失败的切图不自动重发')
        accepted = self.s.head_mapping.get('initialization', {})
        if accepted.get('command_accepted') is not True:
            raise ValueError('本批次局部初始化尚未受理')
        if self.s.head_mapping.get('global_initialization'):
            raise ValueError('本批次已有全局切图发送记录，不自动重复初始化')
        sample = self.hw.capture_global_return()
        local, raw, initial = global_initialization(self.s, sample['pose6d'])
        record = dict(batch_id=self.s.batch_id, map_name=self.s.global_map,
            local_map=self.s.local_map, local_pose6d=list(local),
            computed_global_pose6d=list(raw), initial_pose6d=list(initial),
            z_source='global_s_3d', sample=sample, command_accepted=False,
            quality_evaluated=False, send_intent_at=datetime.now().astimezone().isoformat())
        self.s.head_mapping['global_initialization'] = record
        self.transition('RESTORING_GLOBAL', '[恢复] 按当前局部位姿转换六参数，切回本批次原全局图。')
        self.log.say('[全局初始化六参数] ' + str(list(initial)))
        response = self.hw.restore_global_at_current(record)
        record.update(command_accepted=True, response=response,
                      accepted_at=datetime.now().astimezone().isoformat())
        self.log.record_event('head_global_initialization_accepted', **record)
        self.transition('GLOBAL_RESTORED', '[初始化] 初始化指令已受理，匹配度请人工查看。')
        self._show_initialization_feedback('global_initialization_feedback')

    def cleanup_local_map(self, *, global_localization_confirmed=False):
        self._require_pose_policy()
        if global_localization_confirmed is not True:
            raise ValueError('需要外层确认全局定位正确，不能删除局部地图')
        init = self.s.head_mapping.get('global_initialization') or {}
        if (init.get('command_accepted') is not True or init.get('map_name') != self.s.global_map
                or init.get('batch_id') != self.s.batch_id or init.get('local_map') != self.s.local_map):
            raise ValueError('本批次没有已受理的全局初始化记录')
        retry = self.s.phase == 'FAILED' and self.s.last_good_phase in ('GLOBAL_RESTORED', 'COMPLETED')
        if self.s.phase not in ('GLOBAL_RESTORED', 'COMPLETED') and not retry:
            raise ValueError('当前阶段不能清理本批次地图')
        self.hw.check_cleanup_target()
        record = self.s.head_mapping.get('cleanup')
        if record is not None and (record.get('batch_id') != self.s.batch_id
                                   or record.get('local_map') != self.s.local_map):
            raise ValueError('清理记录不属于本批次')
        if record is None:
            record = dict(batch_id=self.s.batch_id, local_map=self.s.local_map,
                          global_map=self.s.global_map, global_localization_confirmed=True,
                          confirmed_at=datetime.now().astimezone().isoformat(), state='requested')
            self.s.head_mapping['cleanup'] = record
            self.save()
        remaining = self.hw.remaining_local_maps()
        if any(remaining.values()):
            record.update(state='delete_intent', remaining_before=remaining,
                          intent_at=datetime.now().astimezone().isoformat())
            self.save()
            try:
                record['response'] = self.hw.delete_batch_map()
            except Exception as exc:
                record.update(state='failed', error=str(exc))
                self.save()
                # An ACK may have been lost. Verify once, never resend here.
                try:
                    remaining = self.hw.remaining_local_maps()
                except Exception:
                    raise exc
                if any(remaining.values()):
                    raise
            else:
                remaining = self.hw.remaining_local_maps()
                if any(remaining.values()):
                    record.update(state='failed', remaining_after=remaining)
                    self.save()
                    raise RuntimeError('局部地图或二维投影仍存在，请稍后单独重试清理')
        record.update(state='completed', remaining_after=remaining,
                      completed_at=datetime.now().astimezone().isoformat())
        record.pop('error', None)
        self.transition('COMPLETED', '[清理] 本批次局部三维地图和二维投影已删除。')

    def execute(self, stage):
        if stage == 'stationary-test':
            self.create_map(stationary=True)
            self.switch_map()
        elif stage in ('create-map', 'switch-map', 'restore-global'):
            super().execute(stage)
        else:
            raise ValueError('本轮头顶雷达流程不执行自动搬货、返程或删除地图：' + stage)
