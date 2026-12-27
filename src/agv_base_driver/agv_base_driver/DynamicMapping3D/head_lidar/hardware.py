"""Head-only orchestration over the original map lifecycle and motion loop."""
import time

from .bootstrap import legacy_path
legacy_path()
from DynamicMapping3D.adapters import Hardware
from .map_workflow import Workflow
from .map_handoff import MapHandoff

class HeadHardware(MapHandoff,Hardware):
    expected_mapping_legs=2

    def _new_transition_monitor(self):
        from .transition_guard import StandstillMonitor
        return StandstillMonitor(self.cfg['websocket_url'],self._safe)
    def __init__(self,cfg,journal,*,experiment,stationary=False):
        from .compute import preflight
        preflight(experiment.get('compute_backend','python'))
        self.experiment=experiment
        self.startup=None
        self.alignment_completion=None
        self.front_capture=self.front_recorder=None
        self._global_anchor_pose = None
        try:
            super().__init__(cfg,journal,stationary=stationary)
        except BaseException:
            # The base constructor can fail after opening its websocket, before
            # the runner has received an object it could close.
            raw = getattr(self, '_raw', None)
            if raw is not None:
                try: raw.close()
                except Exception: pass
            raise

    def current(self):
        # Bracket the actual global-S read, not the scan or rotation origin.
        recording = self.s is not None and self.s.phase == 'NEW'
        guard = self._pose_guard() if recording else None
        result = super().current()
        if recording:
            self._same_pose(guard)
            self._global_anchor_pose = guard
        return result

    def preflight(self, *, stationary=False):
        if self.startup is None:
            return super().preflight(stationary=stationary)
        self._require_alignment_completion()
        # Pre-alignment has returned, but steering return/coasting can still be
        # reported as movement. Keep the original stopped()/fault predicates;
        # wait before recording global S or issuing buildMap3d.
        clock = getattr(self, '_standstill_clock', time.monotonic)
        sleep = getattr(self, '_standstill_sleep', time.sleep)
        started = clock()
        timeout = float(self.experiment['standstill_wait_timeout_s'])
        deadline = started + timeout
        stable_since, stable_samples, next_report = None, 0, started
        while True:
            status = self._status()
            self._safe(status)
            if status.get('inbuildmap') or status.get('statuCode') in (5, '5'):
                raise RuntimeError('已有建图进行中，禁止启动新的运动或地图任务')
            stopped = self.stopped()
            now = clock()
            if stopped:
                if stable_since is None:
                    stable_since = now
                stable_samples += 1
            else:
                stable_since, stable_samples = None, 0
            stable_s = 0.0 if stable_since is None else now - stable_since
            payload = dict(elapsed_s=now-started, timeout_s=timeout,
                stable_s=stable_s, stable_samples=stable_samples,
                movement=status.get('movement'), speed=status.get('agvSpeed'))
            if now >= deadline:
                self.log.record_event('head_alignment_standstill_timeout', **payload)
                raise TimeoutError(f'对正后等待停稳超时（{timeout:g}秒），未启动建图')
            if stable_samples >= self.cfg['stable_samples'] and stable_s >= 1.0-1e-9:
                self.log.record_event('head_alignment_standstill_confirmed', **payload)
                self.log.say(f'[停稳确认] 对正后已连续停稳 {stable_s:.1f} 秒，继续记录起点并建图。')
                return
            if now >= next_report:
                self.log.record_event('head_alignment_standstill_wait', **payload)
                self.log.say(f'[等待停稳] 对正已完成，等待停车和控制器空闲；'
                    f'{now-started:.0f}/{timeout:g} 秒，连续停稳 {stable_s:.1f}/1.0 秒。')
                next_report = now + 5.0
            sleep(min(self.cfg['sample_interval_s'], deadline-now))

    def pre_align(self):
        if self.stationary: raise RuntimeError('stationary run cannot align')
        from .startup import prepare, require_alignment_completion
        self.startup = self.alignment_completion = None
        startup=prepare(self.experiment,self.mapping_config,align=self.cfg['pre_align'])
        completion=require_alignment_completion(startup, align=True)
        self.startup=startup
        self.alignment_completion=dict(completion)
        self.log.record_event('head_alignment_code_completed', **completion)
        self.log.say('[对正完成] 已收到本次对正代码完成标志，接着确认停稳后开始建图。')
        self.log.record_event('head_lidar_startup',**self.startup)

    def _require_alignment_completion(self):
        from .startup import require_alignment_completion
        completion=getattr(self, 'alignment_completion', None)
        if (not completion or not self.startup
                or self.startup.get('alignment_completion') != completion):
            raise RuntimeError('未收到本次对正代码的完成标志，禁止开始建图')
        require_alignment_completion(self.startup, completion['run_id'], align=True)

    def prepare_mapping(self):
        if not self.stationary and self.startup is None:
            raise RuntimeError('缺少本次起点扫描；请保留workflow_config中的pre_align=true')
        if not self.stationary:
            self._require_alignment_completion()
            self.s.head_mapping['alignment_completion']=dict(self.alignment_completion)
        if self.s.global_mode != '3d' or self.s.global_s_3d is None:
            raise RuntimeError('缺少原全局六维S，禁止开始本批次建图')
        self._same_pose(self._global_anchor_pose)
        self.s.head_mapping['global_anchor_pose'] = self._global_anchor_pose
        if self.experiment.get('plan_six'):
            from FirstAutoTestV8.core.batch_plan import verify
            snapshot=verify(self.startup['planning_snapshot'])
            if snapshot['map_name'] != self.s.global_map:
                raise RuntimeError('planning scan and global S belong to different maps')
            if snapshot.get('scan_run_id') != self.alignment_completion['run_id']:
                raise RuntimeError('planning snapshot belongs to another startup scan')
            self.s.head_mapping['global_planning_snapshot']=snapshot
            if self.experiment.get('local_plan_mode','saved_map_registration') == 'saved_map_registration':
                from .saved_frame import capture_global
                capture_global(self)
                self._same_pose(self._global_anchor_pose)
            elif self.experiment.get('local_plan_mode') == 'mapping_scan':
                try:
                    from .saved_frame import capture_global
                    capture_global(self,required=False)
                except Exception as exc:
                    self.s.head_mapping['registration_diagnostic'] = dict(status='unavailable',error=str(exc))
                    self.log.record_event('saved_map_registration_diagnostic_unavailable',error=str(exc))
        self.s.head_mapping['local_plan_mode'] = self.experiment.get('local_plan_mode','saved_map_registration')
        if self.experiment.get('plan_six') and self.experiment.get('local_plan_mode')=='saved_map_scan':
            self.s.head_mapping['final_frame_policy']='s_anchor_no_registration_v1'
            self.s.head_mapping['final_frame_required']=False
        super().prepare_mapping()

    def after_local_anchor(self):
        if self.stationary or self.experiment.get('local_plan_mode') != 'mapping_scan':
            return
        if not self.experiment.get('plan_six'):
            return
        if not self.stopped():
            raise RuntimeError('建图静止复扫前车辆未停稳')
        from .startup import prepare_mapping_scan
        expected_epoch = self.s.head_mapping.get('pose_epoch')
        before = self._pose_guard()
        self.s.head_mapping['mapping_scan_anchor_guard'] = before
        self.s.save(self.cfg['session'])
        result = prepare_mapping_scan(self.experiment, self.mapping_config,
            global_map=self.s.global_map, local_map=self.s.local_map,
            pose_epoch=expected_epoch, health=self._same_pose_guarded_scan)
        after = self._pose_guard()
        if after.get('frame') != before.get('frame') or self.s.head_mapping.get('pose_epoch') != expected_epoch:
            raise RuntimeError('复扫期间建图位姿代次或坐标系发生变化')
        self._same_pose(before)
        self.s.head_mapping['mapping_scan_snapshot'] = result
        self.s.save(self.cfg['session'])

    def _same_pose_guarded_scan(self):
        self._same_pose(self.s.head_mapping.get('mapping_scan_anchor_guard'))
        if not self.stopped():
            raise RuntimeError('建图静止复扫期间车辆未停稳')

    def mapping_leg(self,name,direction):
        if self.stationary: raise RuntimeError('stationary run cannot move')
        from .mapping import HeadMappingController
        if self.wheel is None:
            self.wheel=HeadMappingController(self.ws,self.mapping_config,recorder=self.log,
                scan_url=self.cfg['websocket_url'],side_config=self.experiment['side_wall'],
                entry_direction=self.experiment['entry_direction'],startup=self.startup,
                pre_entry_centering_enabled=self.experiment.get('pre_entry_centering_enabled',True))
            if self.experiment.get('plan_six') and self.experiment.get('local_plan_mode')=='saved_map_scan':
                self.wheel.configure_saved_map_return(self.s.local_s,
                    position_tolerance_m=self.cfg['position_tolerance_m'],
                    yaw_tolerance_deg=self.cfg['yaw_tolerance_deg'])
            self.wheel.bridge_front_dropout_enabled=self.experiment.get('bridge_front_dropout_enabled',True)
            if self.wheel.front_guided:
                from pathlib import Path
                from .capture import ProcessCaptureService
                from .recording import ProcessRunRecorder
                directory=Path(self.experiment['log_dir'])
                cfg={**self.experiment,'log_dir':str(directory)}
                self.front_recorder=ProcessRunRecorder(directory,cfg,self.mapping_config)
                self.wheel.diagnostics_recorder=self.front_recorder
                self.front_capture=ProcessCaptureService(self.wheel,self.front_recorder)
                self.front_capture.start()
                self.wheel.snapshot_reader=self.front_capture.read
        with self.log.capture():
            result=self.wheel.run_segment(name,direction=direction)
        if name=='mapping_c_to_s' and self.experiment.get('local_plan_mode')=='saved_map_scan':
            self.s.head_mapping['saved_map_scan_return']=result
            self.s.save(self.cfg['session'])
        return result

    def finish_mapping(self):
        # No motion follows in this map frame. Stop its continuous readers before
        # stopBuild/init can reset TABLE 0x100; retain the recorder until close().
        if self.wheel:
            self.wheel.close_pose_sampling()
        if self.front_capture:
            self.front_capture.close()
            self.front_capture=None
        return super().finish_mapping()

    def close(self):
        try:
            try:
                if self.wheel:
                    close_pose = getattr(self.wheel, 'close_pose_sampling', None)
                    if close_pose: close_pose()
            finally:
                if self.front_capture: self.front_capture.close()
        finally:
            try:
                if self.front_recorder:
                    finished=(self.wheel and len(self.wheel.completed_legs)==self.expected_mapping_legs
                              and self.s.phase in ('MAP_SAVED','LOCALIZED','AT_LOCAL_S','GLOBAL_RESTORED','COMPLETED'))
                    status='completed' if finished else 'interrupted'
                    self.front_recorder.put('event',event='map_stage',phase=self.s.phase,
                        local_map=self.s.local_map,global_map=self.s.global_map)
                    self.front_recorder.close(status)
            finally: super().close()

def make_workflow(hardware,cfg,journal,experiment,**kwargs):
    workflow=Workflow(hardware,cfg,journal,**kwargs)
    entry=experiment['entry_direction']
    route=experiment.get('route','SAS')
    base_legs = (('mapping_s_to_a',1,'S→A'), ('mapping_a_to_c',-1,'A→C')) if route == 'SASC' else Workflow.legs
    if route=='SASC' and experiment.get('plan_six') and experiment.get('local_plan_mode')=='saved_map_scan':
        base_legs=(*base_legs,('mapping_c_to_s',1,'C→S'))
    workflow.legs=tuple((name,sign*entry,label) for name,sign,label in base_legs)
    hardware.expected_mapping_legs=len(workflow.legs)
    return workflow
