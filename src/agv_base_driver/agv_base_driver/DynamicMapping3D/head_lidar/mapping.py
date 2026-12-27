"""Shared motion loop with separate normal-operation and mapping guards."""
import math
import threading
from collections import deque
import numpy as np
from .bootstrap import legacy_path
from .control import SideWallControl
from .predictive_control import PredictiveSideWallControl
from .geometry import WallDetector,wrap
from .scans import ScanDecoder,points_from_packet,subscribe
from .terminal_output import TerminalReporter

legacy_path()
from FirstAutoTestV8.workflows.mapping_wheel import WheelMappingController
from .front_diagnostics import estimate_front_wall
from .front_fusion import FrontFusionFitter,FrontMeasurementTracker

class HeadMotionController(WheelMappingController):
    segment_names=('mapping_s_to_a','mapping_a_to_s')

    def _status(self):
        from FirstAutoTestV8.workflows import mapping_wall as legacy
        from .status_policy import without_10032
        original=legacy.get_agv_status(self.status_ws)
        status=without_10032(original)
        errors=legacy._error_codes(status)-{60001}
        if errors=={10060} and self._stale_timeout_allowed is not False:
            if self._stale_timeout_allowed is None:
                try:
                    state=legacy.get_control_state(self.status_ws)
                    self._stale_timeout_allowed=legacy.control_state_is_idle(state)
                    if self._stale_timeout_allowed:
                        self._record('mapping_stale_route_timeout_allowed',control_state=state,
                                     reason='controlState无活动路线')
                except Exception:
                    self._stale_timeout_allowed=False
            if self._stale_timeout_allowed: errors=set()
        if errors:
            raise legacy.WallDistanceError(f'建图速度控制收到错误码: {sorted(errors)}')
        for keys,message in ((('emgstop','emgStop'),'急停'),
                             (('issoftpause','isSoftPause'),'软急停'),
                             (('wheellock','wheelLock'),'轮锁')):
            if any(status.get(key) for key in keys):
                raise legacy.WallDistanceError('建图速度控制检测到'+message)
        return original

    def __init__(self,status_ws,config,*,side_config,entry_direction=1,startup=None,
                 snapshot_reader=None,pre_entry_centering_enabled=True,
                 standstill_wait_timeout_s=180.0,**kwargs):
        if (isinstance(standstill_wait_timeout_s,bool) or
                not math.isfinite(standstill_wait_timeout_s) or standstill_wait_timeout_s<=0):
            raise ValueError('invalid standstill_wait_timeout_s')
        self.standstill_wait_timeout_s=float(standstill_wait_timeout_s)
        from . import compute
        self.compute_info=compute.preflight(config.get("head_compute_backend",compute.resolve()))
        self.compute_backend=self.compute_info["backend"]
        self._use_pose_source = status_ws is not None and kwargs.get('pose_reader') is None
        self._pose_source = None
        from .pose_source import read_controller_pose, PoseContinuity
        kwargs.setdefault('pose_reader',read_controller_pose)
        super().__init__(status_ws,config,**kwargs)
        self.guard=PoseContinuity(self.wheel)
        self.side_cfg,self.entry=side_config,entry_direction
        self.pre_entry_centering_enabled=pre_entry_centering_enabled
        self.side=(PredictiveSideWallControl(side_config,entry_direction,
                   feedback_timeout_s=self.wheel['feedback_timeout_s'])
                   if pre_entry_centering_enabled else SideWallControl(side_config,entry_direction))
        self.detector=WallDetector(side_config,self.compute_backend)
        self.decoder=ScanDecoder(side_config,clock=self.clock)
        self.startup=startup
        self.snapshot_reader=snapshot_reader
        self._snapshot=None
        self._scan_health_at=None
        self._allow_scan_loss=False
        if config.get('head_route') == 'SASC':
            self.segment_names=('mapping_s_to_a','mapping_a_to_c')
        self._front_last_id=self._front_accepted=None
        self._front_accepted_travel=None
        self._front_reject_reason=None
        self._front_candidates=[]
        self._front_recovery=True
        self._last_state=None
        self.diagnostics_recorder=None
        self._diagnostic_context={}
        self._terminal=TerminalReporter()
        self.bridge_front_dropout_enabled=True
        self._bridge_active=False
        self._last_preview_reference=None
        self._last_entrance_reference=None
        self.front_cfg=config.get('head_front_fusion',{'mode':'legacy'})
        self._front_requires_measurement=False
        self.front_guided=self.front_cfg.get('mode')=='side_guided'
        self.front_fitter=FrontFusionFitter(side_config,self.front_cfg,entry_direction,self.compute_backend) if self.front_guided else None
        self.front_tracker=FrontMeasurementTracker(self.wheel['radar_stable_samples'],self.wheel['radar_jump_gate_m'])
        self._front_poses=deque(maxlen=256)
        self._front_path_m=0.
        self.fusion_context_writer=None

    def configure_saved_map_return(self, local_s, *, position_tolerance_m, yaw_tolerance_deg):
        """Only integrated saved_map_scan appends C->the recorded mapping S."""
        from FirstAutoTestV8.core.wheel_mapping import MappingLine
        if self.config.get('head_route')!='SASC' or self.completed_legs:
            raise ValueError('saved-map return must be configured before SASC movement')
        if len(local_s)!=6 or not all(math.isfinite(float(v)) for v in local_s):
            raise ValueError('return requires the recorded six-dimensional local S')
        self.saved_return_line=MappingLine(float(local_s[0]),float(local_s[1]),float(local_s[5]))
        self.saved_return_tolerance=float(position_tolerance_m)
        self.saved_return_yaw_tolerance=float(yaw_tolerance_deg)
        if (not all(math.isfinite(v) for v in (self.saved_return_tolerance,self.saved_return_yaw_tolerance))
                or min(self.saved_return_tolerance,self.saved_return_yaw_tolerance)<=0):
            raise ValueError('return tolerances must be positive')
        self.segment_names=('mapping_s_to_a','mapping_a_to_c','mapping_c_to_s')

    def _pose(self):
        if self._use_pose_source:
            if self._pose_source is None:
                raise RuntimeError('TABLE 0x100 acquisition has not started')
            pose, samples = self._pose_source.snapshot()
            previous = self.guard.previous
            # A cached sample may legitimately be read more than once. The
            # producer checks every new response; repeats are not new feedback.
            if previous is None or pose['sequence'] != previous.get('sequence'):
                self.guard.accept(pose)
            self._last_feedback_received = pose['received_at']
            if isinstance(self.side, PredictiveSideWallControl):
                history = self.side.history
                for sample in samples:
                    if not history.samples or sample['received_at'] > history.samples[-1]['received_at']:
                        history.add(sample)
            return pose
        pose=super()._pose()
        if isinstance(getattr(self,'side',None),PredictiveSideWallControl):
            self.side.history.add(pose)
        if self.front_guided:
            if self._front_poses and pose['received_at']>self._front_poses[-1]['received_at']:
                previous=self._front_poses[-1]
                self._front_path_m+=math.hypot(pose['x']-previous['x'],pose['y']-previous['y'])
            if not self._front_poses or pose['received_at']>self._front_poses[-1]['received_at']:
                self._front_poses.append(dict(pose,path_m=self._front_path_m))
            while len(self._front_poses)>2 and pose['received_at']-self._front_poses[1]['received_at']>5.:
                self._front_poses.popleft()
            self._publish_pose_context(tuple(self._front_poses))
        return pose

    def _publish_pose_context(self, samples):
        if not self.front_guided or self.fusion_context_writer is None or not samples:
            return
        # Transfer only the radar's usable time window, not a growing history.
        # The sampler still retains at most 256 real responses in memory.
        cutoff = samples[-1]['received_at']-self.side_cfg['max_scan_age_s']-.1
        recent = [p for p in samples if p['received_at'] >= cutoff]
        # Private IPC format: six numeric columns avoid repeatedly pickling
        # dozens of dictionaries/strings at the acquisition rate. All rows
        # still correspond to real responses; no downsampling/interpolation.
        packed = np.array([[p['x'], p['y'], p['yaw'], p['received_at'],
                            p.get('path_m', 0.), p.get('sequence', 0)] for p in recent], dtype='<f8')
        context = {'poses': packed, 'pose_source': samples[-1].get('source', 'injected_pose'),
                   'issued_at': self.clock(), 'feedback_timeout_s': self.wheel['feedback_timeout_s']}
        if isinstance(self.side, PredictiveSideWallControl):
            from dataclasses import asdict
            reference = self.side.reference_goal
            if reference is not None:
                context['confirmed_wall_reference'] = asdict(reference)
                context['wall_reference_timestamp'] = self.side.last_valid_timestamp
        self.fusion_context_writer(context)

    def _open(self):
        super()._open()
        if self._use_pose_source and self._pose_source is None:
            from .pose_source import PoseSource
            from .pose_source import PoseContinuity
            url = self.scan_url or self.config.get('ros_scan_websocket_url') or getattr(self.status_ws, 'url', None)
            if not url:
                raise RuntimeError('missing TABLE 0x100 acquisition URL')
            self._pose_source = PoseSource(url, validate=PoseContinuity(self.wheel).accept,
                max_age=self.wheel['feedback_timeout_s'], on_samples=self._publish_pose_context,
                clock=self.clock)
            self._pose_source.start()
            # Only initial preparation waits, before starting the segment loop
            # or sending movement. Every subsequent _pose() is cache-only.
            self._pose_source.wait_ready()

    def close_pose_sampling(self):
        # Keep acquiring across A-point waits, so coordinate jumps cannot be
        # hidden by restarting the producer between the two movement legs.
        if self._pose_source is not None:
            self._pose_source.close()

    def _send(self,speed,steering):
        from FirstAutoTestV8.route_control import remoteControl
        with self._command_lock:
            if speed:
                try:
                    if self.diagnostics_recorder: self.diagnostics_recorder.check()
                except BaseException:
                    self._desired_command=(0.0,0.0)
                    remoteControl(self.command_ws,0.0,0.0,0.0)
                    raise
                if self._command_error is not None: raise RuntimeError('速度保持线程异常') from self._command_error
                if self._pose_source is not None:
                    try:
                        self._pose_source.latest()
                    except Exception:
                        self._desired_command=(0.0,0.0)
                        remoteControl(self.command_ws,0.0,0.0,0.0)
                        raise
            self._desired_command=(float(speed),float(steering))
            remoteControl(self.command_ws,float(speed),float(steering),0.0)
            self._record_command(speed,steering,'control')

    def _record_command(self,speed,steering,source,reason=None):
        if self.diagnostics_recorder:
            context=dict(self._diagnostic_context)
            if context.get('scan_received_at') is not None:
                context['scan_age_s']=self.clock()-context['scan_received_at']
            self.diagnostics_recorder.put('command',speed_m_s=float(speed),steering_rad=float(steering),
                sent_at=self.clock(),feedback_received_at=self._last_feedback_received,
                source=source,stop_reason=reason or context.get('command_stop_reason'),**context)
            if speed and self.diagnostics_recorder.error:
                from FirstAutoTestV8.route_control import remoteControl
                self._desired_command=(0.0,0.0)
                remoteControl(self.command_ws,0.0,0.0,0.0)
                self._command_error=RuntimeError(self.diagnostics_recorder.error)
                self.diagnostics_recorder.check()

    def _sample(self,now,summary,**payload):
        payload['decision_at']=now
        payload['stop_confirmation_s']=self._diagnostic_context.get('stop_confirmation_s')
        side=payload.get('side')
        if side and side.get('reference') and not payload.get('speed_m_s'):
            # Endpoint/front waits override the side controller's proposed
            # velocity. Replay must mark that reference as paused as well.
            payload['side']={**side,'reference':{**side['reference'],'active':False}}
        if self.diagnostics_recorder is None: return super()._sample(now,summary,**payload)
        stable=self.side.stable
        payload.update(frame_id=self._diagnostic_context.get('frame_id'),
            target_wall_m=self._diagnostic_context.get('target_wall_m'),scan_age_s=self._diagnostic_context.get('scan_age_s'),
            feedback_received_at=self._last_feedback_received,
            stable_frames=len(stable),stable_duration_s=stable[-1].timestamp-stable[0].timestamp if stable else 0,
            fit_ms=self._diagnostic_context.get('fit_ms'),
            stable_confirmed=self.side.state in ('BLENDING','WALL_TRACKING','PREVIEW_TRACKING'),
            stable_required_frames=self.side_cfg['stable_frames'],stable_required_duration_s=self.side_cfg['stable_duration_s'])
        payload.update(front_mode=self._diagnostic_context.get('front_mode'),
                       bridge_heading_only=self._diagnostic_context.get('bridge_heading_only',False))
        if self.front_guided:
            payload.update(front_prediction_m=self.front_tracker.predicted,
                           front_reject_reason=self.front_tracker.reason,
                           front_measured_valid=payload.get('front_wall_m') is not None,
                           front_source=self._diagnostic_context.get('front_source'),
                           front_requires_measurement=self._front_requires_measurement,
                           front_estimated_length_m=self._diagnostic_context.get('front_estimated_length_m'),
                           front_length_check=self._diagnostic_context.get('front_length_check'))
        self.diagnostics_recorder.put('control',**payload)
        try:
            self._terminal.sample(now,payload)
        except Exception:
            # Console formatting must not change motion or the recorded data.
            pass

    def _mapping_status(self):
        """Legacy origin/stop helpers also call this hook: no map task here."""
        from FirstAutoTestV8.table_api import get_control_state,control_state_is_idle
        status=self._status()
        if status.get('inbuildmap') or status.get('statuCode') in (5,'5'):
            raise RuntimeError('独立运动测试禁止在建图状态运行')
        state=get_control_state(self.status_ws,timeout=self.wheel['odom_read_timeout_s'])
        if not control_state_is_idle(state):
            raise RuntimeError('存在活动路线，禁止独立运动测试')
        return status

    def preflight(self):
        """Wait for continuous standstill; faults still fail immediately.

        Read-only until confirmed: no drive socket, scan/alignment or velocity
        command is started by this wait. Recheck after alignment and at A.
        """
        started=self.clock();deadline=started+self.standstill_wait_timeout_s
        stable_since=None;stable_samples=0;next_report=started
        while True:
            if self.diagnostics_recorder: self.diagnostics_recorder.check()
            status=self._mapping_status()
            velocity=status.get('agvSpeed') or {}
            try:
                vx=float(velocity.get('x',math.nan));omega=float(velocity.get('t',math.nan))
            except (TypeError,ValueError):
                vx=omega=math.nan
            now=self.clock()
            stopped=(status.get('movement') in (0,False,'0') and
                     all(math.isfinite(v) and abs(v)<=.001 for v in (vx,omega)))
            if stopped:
                if stable_since is None: stable_since=now
                stable_samples+=1
            else:
                stable_since=None;stable_samples=0
            stable_s=0.0 if stable_since is None else now-stable_since
            payload=dict(elapsed_s=now-started,timeout_s=self.standstill_wait_timeout_s,
                         movement=status.get('movement'),
                         speed_m_s=vx if math.isfinite(vx) else None,
                         yaw_rate_rad_s=omega if math.isfinite(omega) else None,
                         stable_s=stable_s,stable_samples=stable_samples)
            if now>=deadline:
                self._record('head_standstill_timeout',**payload)
                raise RuntimeError(f'等待停稳超时（{self.standstill_wait_timeout_s:g}秒），禁止开始运动测试')
            if stable_samples>=3 and stable_s>=1.0-1e-9:
                self._record('head_standstill_confirmed',**payload)
                self._terminal.emit(f'[停稳确认] 已连续停稳 {stable_s:.1f} 秒，继续下一步。')
                return
            if now>=next_report:
                self._record('head_standstill_wait',**payload)
                self._terminal.emit(f'[等待停稳] {now-started:.0f}/{self.standstill_wait_timeout_s:g} 秒；'
                                    f'movement={status.get("movement")}，速度={vx:+.4f} m/s，'
                                    f'角速度={omega:+.4f} rad/s；连续停稳 {stable_s:.1f}/1.0 秒。')
                next_report=now+5.0
            self.sleep(min(.2,deadline-now))

    def _record(self,event,**payload):
        if self.diagnostics_recorder:
            self.diagnostics_recorder.put('event',event=event,phase='head_lidar_motion',**payload)
            try:
                self._terminal.event(self.clock(),event,payload)
            except Exception:
                # Keep the original event in the run log even if the terminal fails.
                pass
        elif self.recorder is not None:
            self.recorder.record_event(event,phase='head_lidar_motion',**payload)

    def _front_estimate(self,packet,diagnostics=None):
        diag=diagnostics if diagnostics is not None else {}
        diag.update(selector=self.control.get("front_wall_selector","sector_line"),
                    entry_direction=self.entry,half_angle_deg=float(self.control.get("sector_half_angle_deg",5)),
                    range_min_m=packet["range_min"],range_max_m=min(packet["range_max"],float(self.control.get("max_range_m",30))))
        if self.control.get('front_wall_selector')=='patch_plane':
            # The legacy patch fitter tests unwrapped angles around zero. A
            # rear-facing patch straddles a full scan's +/-pi seam; collect
            # both halves in entry-forward axes, applying upstream yaw once.
            offset=packet.get('laser_offset') or (0,0,0)
            yaw=float(offset.get('yaw',0)) if isinstance(offset,dict) else float(offset[2])
            half=math.radians(float(self.control.get('sector_half_angle_deg',5)))
            indices=np.arange(len(packet['scan']))
            angles=packet['angle_start']+indices*packet['increment']+yaw+(math.pi if self.entry<0 else 0)
            angles=np.arctan2(np.sin(angles),np.cos(angles))
            selected=np.flatnonzero(np.abs(angles)<=half+1e-9)
            selected=selected[np.argsort(angles[selected])]
            rays=[(float(angles[i]),packet['scan'][i]) for i in selected]
            increment=abs(packet['increment'])
            if any(abs(b[0]-a[0]-increment)>max(1e-8,increment*.01) for a,b in zip(rays,rays[1:])):
                raise ValueError('front patch has a gap or irregular angular spacing')
            patch=dict(packet,scan=[v for _,v in rays],angle_start=rays[0][0] if rays else 0,
                       increment=increment,laser_offset=(0,0,0))
            try:
                return estimate_front_wall(patch,direction=1,config=self.control,diagnostics=diag)
            finally:
                if self.entry<0:
                    for key in ('points','inliers','candidate_inliers'):
                        if key in diag: diag[key]=[[-x,-y] for x,y in diag[key]]
        if self.entry==1:
            return self.tracker.estimate(packet,speed_m_s=0.0,timestamp=self.clock()) if self.tracker else estimate_front_wall(packet,direction=1,config=self.control,diagnostics=diag)
        # The legacy center-ray selector always looks at 0 degrees. Rotate the
        # packet into entry-forward axes for a negative entry velocity.
        rear=dict(packet,angle_start=packet['angle_start']+math.pi)
        offset=packet.get('laser_offset')
        if isinstance(offset,dict):
            rear['laser_offset']={**offset,'x':-offset['x'],'y':-offset['y']}
        elif offset is not None:
            rear['laser_offset']=(-offset[0],-offset[1],offset[2])
        return self.tracker.estimate(rear,speed_m_s=0.0,timestamp=self.clock()) if self.tracker else estimate_front_wall(rear,direction=1,config=self.control,diagnostics=diag)

    def _start_radar(self):
        self._radar_active=True
        if self.snapshot_reader is not None: return
        if self.front_guided:
            raise RuntimeError('前墙融合必须使用独立采集/拟合进程，禁止回退旧测距')
        self._radar_stop=threading.Event()
        self._radar_thread=threading.Thread(target=self._radar_loop,name='head-mapping-observer',daemon=True)
        self._radar_thread.start()

    def _radar_loop(self):
        subscriber=None;last_id=None
        try:
            while not self._radar_stop.is_set():
                try:
                    if subscriber is None:
                        subscriber=subscribe(self.scan_url or self.config['ros_scan_websocket_url'],self.side_cfg,decoder=self.decoder)
                        self.scan_subscriber=subscriber
                    packet=subscriber.read_packet()
                    if packet['frame_id']==last_id:
                        self._radar_stop.wait(.01);continue
                    last_id=packet['frame_id']
                    points=points_from_packet(packet)
                    wall=self.detector.estimate(points,frame_id=last_id,timestamp=packet['scan_received_at'])
                    try:
                        front=self._front_estimate(packet);front_error=None
                    except Exception as exc:
                        front=None;front_error=str(exc)
                    snap={'walls':wall,'front':front,'front_error':front_error,
                          'timestamp':packet['scan_received_at'],'frame_id':last_id,
                          'laser_offset':packet.get('laser_offset'),
                          'scan_ok':True,'freshness_basis':packet['scan_freshness_basis']}
                    with self._observation_lock:
                        self._snapshot=snap
                except Exception as exc:
                    with self._observation_lock:
                        self._snapshot={'scan_ok':False,'error':str(exc)}
                    if subscriber is not None:
                        try: subscriber.close()
                        except Exception: pass
                    subscriber=None;last_id=None
                    self._radar_stop.wait(.05)
        finally:
            if subscriber is not None:
                try: subscriber.close()
                except Exception: pass

    def _get_snapshot(self):
        if self.snapshot_reader is not None: return self.snapshot_reader()
        with self._observation_lock: return dict(self._snapshot) if self._snapshot else {}

    def _front_distance(self,snap,now,*,traveled_m):
        if getattr(self,'front_guided',False):
            result=self.front_tracker.update(snap,now,self.side_cfg['max_scan_age_s'])
            self._front_reject_reason=self.front_tracker.reason
            if result is not None and self.reference_anchor is None:
                self.reference_anchor=(0.,result)
            return result
        self._front_reject_reason=None
        if (not snap.get('scan_ok') or not 0<=now-snap.get('timestamp',-math.inf)<=self.side_cfg['max_scan_age_s']
                or snap.get('front') is None):
            self._front_recovery=True;self._front_candidates.clear()
            return None
        frame=snap['frame_id'];value=snap['front'].distance_m
        if not math.isfinite(value) or value<=0: return None
        # A persistent new plane does not prove that the vehicle moved to it.
        # Compare with actual wheel travel since the last accepted reference;
        # while stopped the jump allowance must not grow with elapsed time.
        if self._front_accepted is not None:
            travel=0.0 if self._front_accepted_travel is None else max(0.0,traveled_m-self._front_accepted_travel)
            if abs(value-self._front_accepted)>self.wheel['radar_jump_gate_m']+travel:
                self._front_recovery=True;self._front_candidates.clear()
                self._front_reject_reason='front_range_discontinuity'
                return None
        if frame==self._front_last_id:
            return None if self._front_recovery else self._front_accepted
        self._front_last_id=frame
        if self._front_recovery or self._front_accepted is None or abs(value-self._front_accepted)>self.wheel['radar_jump_gate_m']:
            if self._front_candidates and abs(value-self._front_candidates[0])>self.wheel['radar_jump_gate_m']:
                self._front_candidates.clear()
            self._front_recovery=True
            self._front_candidates.append(value)
            if len(self._front_candidates)<self.wheel['radar_stable_samples']: return None
        self._front_recovery=False;self._front_candidates.clear();self._front_accepted=value
        self._front_accepted_travel=traveled_m
        if self.reference_anchor is None: self.reference_anchor=(0.0,value)
        return value

    def _command_keepalive_loop(self,stop_event):
        from FirstAutoTestV8.route_control import remoteControl
        period=max(.03,float(self.control.get('command_period_s',.05)))
        while not stop_event.wait(period):
            with self._command_lock:
                speed,steering=self._desired_command
                now=self.clock()
                reason=self.diagnostics_recorder.error if self.diagnostics_recorder else None
                if reason is None and speed and self._pose_source is not None:
                    try:
                        self._pose_source.latest()
                    except Exception as exc:
                        reason='位姿采集失效: '+str(exc)
                if speed and (self._last_feedback_received is None or now-self._last_feedback_received>self.wheel['feedback_timeout_s']):
                    reason='底盘反馈超时'
                if reason is None and speed and self._radar_active and not self._allow_scan_loss and (self._scan_health_at is None or now-self._scan_health_at>self.side_cfg['max_scan_age_s']):
                    reason='头顶雷达反馈超时'
                if reason:
                    self._desired_command=(0.0,0.0);speed=steering=0.0
                try:
                    remoteControl(self.command_ws,speed,steering,0.0)
                    self._record_command(speed,steering,'keepalive',reason)
                except BaseException as exc:
                    self._command_error=exc;return
                # A scan gap is recoverable through the main stopped-wait loop;
                # stale chassis feedback retains the original fatal behavior.
                if (reason=='底盘反馈超时' or (reason and reason.startswith('位姿采集失效:'))
                        or (self.diagnostics_recorder and self.diagnostics_recorder.error)):
                    self._command_error=RuntimeError(reason);return

    def _entry_front_mode(self,snap,*,front,pose,scan_ok,entry_ready,target):
        """Front-only entry authorization; side control remains independent.

        Returns (allowed, display mode, distance for speed control). The latter
        may be predicted, but only the separate real measurement reaches A.
        """
        tracker=self.front_tracker
        offset=snap.get('laser_offset')
        predicted=tracker.prediction_at(pose,offset)
        tracker.predicted=predicted
        candidate=tracker.candidate_at(pose,offset)
        # A rejected contradictory close plane stops via the conflict latch,
        # but cannot permanently relabel a genuinely distant vehicle as near A.
        trusted_candidate=candidate if not tracker.conflict else None
        distances=[v for v in (front,predicted,trusted_candidate)
                   if v is not None and math.isfinite(v)]
        if distances and min(distances)-target<=self.front_cfg.get('measured_stop_zone_m',.50):
            self._front_requires_measurement=True
        self._diagnostic_context.update(front_prediction_m=predicted,
            front_requires_measurement=self._front_requires_measurement,
            front_candidate_m=candidate,front_source='waiting')
        if not scan_ok:
            return False,'front_unavailable',None
        if tracker.conflict:
            return False,tracker.conflict_reason,None
        # Stop as soon as a geometrically credible recovering scan is at A.
        # Its confirmation frames can decide arrival only after real acceptance.
        tolerance=float(self.control.get('distance_tolerance_m',.05))
        if (candidate is not None and candidate-target<=tolerance
                and (front is None or front-target>tolerance)):
            return False,'front_endpoint_confirming',None
        if front is not None:
            self._diagnostic_context['front_source']='measured'
            usable=[v for v in (front,predicted) if v is not None and math.isfinite(v)]
            return True,'measured',min(usable)
        if not entry_ready:
            return False,tracker.reason or 'front_confirming',None
        if self._front_requires_measurement:
            return False,'front_near_target_wait',None
        if predicted is None or not math.isfinite(predicted) or predicted<=0:
            return False,'front_prediction_unavailable',None
        self._diagnostic_context['front_source']='odometry_prediction'
        return True,'odometry_prediction',predicted

    def _exit_front_mode(self,snap,*,front,pose,scan_ok,target):
        tracker=self.front_tracker
        predicted=tracker.prediction_at(pose,snap.get('laser_offset'))
        tracker.predicted=predicted
        candidate=tracker.candidate_at(pose,snap.get('laser_offset'))
        trusted=candidate if not tracker.conflict else None
        distances=[v for v in (front,predicted,trusted) if v is not None and math.isfinite(v)]
        if distances and target-max(distances)<=self.front_cfg.get('measured_stop_zone_m',.50):
            self._front_requires_measurement=True
        self._diagnostic_context.update(front_prediction_m=predicted,front_candidate_m=candidate,
            front_requires_measurement=self._front_requires_measurement,front_source='waiting')
        if not scan_ok: return False,'front_unavailable',None
        if tracker.conflict: return False,tracker.conflict_reason,None
        tolerance=float(self.control.get('distance_tolerance_m',.05))
        if candidate is not None and target-candidate<=tolerance and (front is None or target-front>tolerance):
            return False,'front_endpoint_confirming',None
        if front is not None:
            self._diagnostic_context['front_source']='measured'
            return True,'measured',max(v for v in (front,predicted) if v is not None and math.isfinite(v))
        if self._front_requires_measurement: return False,'front_near_target_wait',None
        if predicted is None or not math.isfinite(predicted) or predicted<=0:
            return False,tracker.reason or 'front_prediction_unavailable',None
        self._diagnostic_context['front_source']='odometry_prediction'
        return True,'odometry_prediction',predicted

    def _bridge_front_mode(self,snap,*,front,scan_ok,phase,progress,entry_ready,target):
        """Allow heading-only travel on the bridge, with no dropout time/distance cap.

        This is a phase gate, not a pitch measurement. Never substitutes a
        predicted range for endpoint sensing or accepts a rejected range jump.
        """
        if self.front_guided:
            return False,'measured' if front is not None else self.front_tracker.reason or 'front_unavailable'
        if front is not None:
            self._bridge_active=False
            return False,'measured'
        eligible=(self.bridge_front_dropout_enabled and self.reference_anchor is not None
                  and ((phase=='entry' and entry_ready and
                        (self.side.acquired_progress is None if self.pre_entry_centering_enabled else self.side.target is None))
                       or (phase=='exit' and self.side.acquired_progress is not None
                           and progress<=self.side.acquired_progress)))
        if not scan_ok or not eligible or self._front_reject_reason:
            return False,self._front_reject_reason or 'front_unavailable'
        candidate=snap.get('front')
        if candidate is None:
            self._bridge_active=True
        elif not self._bridge_active:
            return False,'front_reacquiring'
        else:
            value=candidate.distance_m
            if not math.isfinite(value) or value<=0:
                return False,'front_invalid'
            remaining=value-target if phase=='entry' else target-value
            if remaining<=float(self.control.get('distance_tolerance_m',.05)):
                # A newly visible near-endpoint plane stops motion immediately;
                # normal independent-frame confirmation still decides arrival.
                return False,'front_reacquiring_endpoint'
        return True,'bridge_front_unavailable'

    def run_segment(self,name,target_distance_m=None,*,direction):
        if name == 'mapping_s_to_a':
            from FirstAutoTestV8.control.entry_voice import entry_warning
            with entry_warning(self.status_ws):
                return self._run_segment_with_warning(name,target_distance_m,direction=direction)
        return self._run_segment_with_warning(name,target_distance_m,direction=direction)

    def _run_segment_with_warning(self,name,target_distance_m=None,*,direction):
        names=self.segment_names
        if len(self.completed_legs)>=len(names) or name!=names[len(self.completed_legs)]:
            raise ValueError('invalid segment order: '+' -> '.join(names))
        expected=self.entry if name in ('mapping_s_to_a','mapping_c_to_s') else -self.entry
        if direction!=expected: raise ValueError('segment direction does not match entry_direction')
        sasc_exit=name=='mapping_a_to_c'
        saved_return=name=='mapping_c_to_s' and hasattr(self,'saved_return_line')
        phase='entry' if name==names[0] else 'exit' if name==names[1] else 'outside'
        uses_radar=phase!='outside' and not sasc_exit
        if phase=='exit' and not sasc_exit and self.reference_anchor is None: raise RuntimeError('missing initial front reference')
        if not uses_radar and not sasc_exit and self.outside_start_s is None: raise RuntimeError('missing returned S reference')
        status=self._mapping_status()
        if status.get('movement') not in (0,False,'0'): raise RuntimeError('vehicle must be stopped')
        if self.line is not None:
            previous=self.guard.previous
            from .pose_source import PoseContinuity
            self.guard=PoseContinuity(self.wheel)
            pose=self._pose()
            if (math.hypot(pose['x']-previous['x'],pose['y']-previous['y'])>self.wheel['origin_position_span_m']
                    or abs(wrap(pose['yaw']-previous['yaw']))>math.radians(self.wheel['origin_yaw_span_deg'])):
                raise RuntimeError('vehicle moved or fused controller pose changed between segments')
        target=float(self.config.get('wall_distance_targets_m',{}).get('A',2.1)) if phase=='entry' else self.reference_anchor[1] if phase=='exit' and not sasc_exit else None
        if target is not None and (not math.isfinite(target) or target<=0): raise ValueError('invalid front endpoint')
        target_s=None if uses_radar or sasc_exit else -self.entry*self.wheel['exit_past_start_m'] if name=='mapping_s_to_c' else 0.0
        return_steering=None
        if saved_return:
            from FirstAutoTestV8.core.wheel_mapping import LineSteering
            return_steering=LineSteering(self.wheel,self.control)
        target_x=float(self.config['head_c_map_x_m']) if sasc_exit else None
        x_sign=None
        started=self.clock();previous_time=started;progress_time=started
        target_ids=set();path_m=0.0;last_pose=None;progress_s=None;wait_reason=None
        entry_reference_checked=False
        self._front_requires_measurement=False
        self._bridge_active=False;last_front_mode=None
        try:
            self._diagnostic_context={'segment_name':name,'phase':phase,'frame_id':None,'target_wall_m':target}
            self._open();self._last_feedback_received=self.clock()
            self._allow_scan_loss=sasc_exit
            self._record('head_mapping_segment_started',segment_name=name,direction=direction,startup=self.startup,
                         speed_cap_m_s=self.side_cfg['speed_m_s'])
            self._start_command_keepalive()
            if self.line is None: self._origin()
            if self.side.hold_yaw is None: self.side.hold_yaw=self.line.yaw
            if uses_radar or sasc_exit:
                if self.front_guided: self.front_tracker.begin_segment()
                self.side.begin_segment()
                self._snapshot=None
                self._scan_health_at=None
                self._front_recovery=True;self._front_candidates.clear();self._front_last_id=None
                self._front_accepted_travel=None
                self._start_radar()
            else:
                self.side.state='OUTSIDE_STRAIGHT'
            while self.clock()-started<float(self.control.get('segment_timeout_s',180)):
                if self.diagnostics_recorder: self.diagnostics_recorder.check()
                if self._command_error is not None: raise RuntimeError('velocity keepalive failed') from self._command_error
                self._mapping_status();pose=self._pose();now=self.clock()
                self._diagnostic_context['stop_confirmation_s']=None
                active_line=self.saved_return_line if saved_return else self.line
                longitudinal,lateral=active_line.project(pose)
                if saved_return:
                    if abs(lateral)>self.side_cfg['max_wall_jump_m']:
                        raise RuntimeError('C→S横向偏差超过现有墙距跳变限值')
                    if abs(wrap(active_line.yaw-pose['yaw']))>math.radians(self.side_cfg['max_heading_offset_deg']):
                        raise RuntimeError('C→S航向偏差超过现有航向约束')
                    if direction*(target_s-longitudinal)<-self.saved_return_tolerance:
                        raise RuntimeError('C→S越过记录的S停车容差')
                if last_pose is not None: path_m+=math.hypot(pose['x']-last_pose['x'],pose['y']-last_pose['y'])
                last_pose=pose
                if progress_s is None: progress_s=longitudinal
                snap=self._get_snapshot() if uses_radar or sasc_exit else {}
                scan_ok=(snap.get('scan_ok',False) and 0<=now-snap.get('timestamp',-math.inf)<=self.side_cfg['max_scan_age_s'])
                if uses_radar or sasc_exit: self._scan_health_at=snap.get('timestamp') if scan_ok else None
                front=self._front_distance(snap,now,traveled_m=path_m) if uses_radar else None
                if sasc_exit and x_sign is None:
                    dx=target_x-pose['x']
                    x_velocity=direction*math.cos(pose['yaw'])
                    if abs(dx)<=float(self.control.get('distance_tolerance_m',.05)) or abs(x_velocity)<0.1 or dx*x_velocity<=0:
                        raise RuntimeError('C点X不在出库方向或无法可靠判断出库方向')
                    x_sign=1 if dx>0 else -1
                    self.side.hold_yaw=pose['yaw']
                if phase=='entry' and front is not None and not entry_reference_checked:
                    initial=self.reference_anchor[1]
                    if initial<=target+float(self.control.get('distance_tolerance_m',.05)):
                        raise RuntimeError('起点前墙距离不足：必须大于A点目标及停车容差')
                    self._record('head_motion_start_reference',wheel_origin={
                        'x':self.line.x,'y':self.line.y,'yaw':self.line.yaw},
                        front_wall_m=initial,target_wall_m=target,entry_direction=self.entry)
                    entry_reference_checked=True
                self._diagnostic_context.update(frame_id=snap.get('frame_id'),scan_received_at=snap.get('timestamp'),scan_age_s=now-snap['timestamp'] if 'timestamp' in snap else None,
                    fit_ms=snap.get('fit_ms'))
                if self.front_guided:
                    entrance=self.side.acquired_progress
                    length=(front+self.entry*longitudinal-entrance
                            if front is not None and entrance is not None and phase=='entry' else None)
                    self._diagnostic_context.update(front_estimated_length_m=length,
                        front_length_check=('consistent' if abs(length-self.front_cfg.get('nominal_length_m',4.2))<=self.front_cfg.get('length_check_tolerance_m',.5)
                                            else 'unusual') if length is not None else 'unknown')
                wall=snap.get('walls')
                if sasc_exit:
                    # Keep the entry reference frozen and use the current
                    # fused TABLE 0x100 pose directly. No PoseHistory
                    # extrapolation is used for the SASC exit leg.
                    if hasattr(self.side, 'pose_centerline_step'):
                        decision=self.side.pose_centerline_step(
                            pose=pose, now=now, direction=direction)
                        steering=decision.steering
                        waiting=decision.speed == 0
                        reason=decision.reason if waiting else None
                    else:
                        dt=max(0,min(.5,now-previous_time)); limit=self.side_cfg['max_steering_rad']
                        _, lateral=self.line.project(pose)
                        yaw_error=wrap(self.line.yaw-pose['yaw'])
                        offset=direction*math.atan(self.side_cfg['distance_kp']*(-lateral))
                        desired=self.side_cfg['steering_polarity']*direction*self.side_cfg['heading_kp']*(yaw_error+offset)
                        desired=max(-limit,min(limit,desired));delta=self.side_cfg['steering_rate_rad']*dt
                        steering=max(self.side.previous_steering-delta,min(self.side.previous_steering+delta,desired))
                        self.side.previous_steering=steering
                        decision=None;waiting=False;reason=None
                elif saved_return:
                    dt=max(0,min(.5,now-previous_time))
                    steering,_,_=return_steering.command(active_line,pose,lateral,direction,dt)
                    self.side.previous_steering=steering
                    decision=None;waiting=False;reason=None
                elif uses_radar:
                    if self.front_guided and phase=='entry':
                        bridge=False
                        front_allowed,front_mode,control_front=self._entry_front_mode(snap,
                            front=front,pose=pose,scan_ok=scan_ok,
                            entry_ready=entry_reference_checked,target=target)
                    elif self.front_guided and phase=='exit':
                        bridge=False
                        front_allowed,front_mode,control_front=self._exit_front_mode(snap,
                            front=front,pose=pose,scan_ok=scan_ok,target=target)
                    else:
                        bridge,front_mode=self._bridge_front_mode(snap,front=front,scan_ok=scan_ok,
                            phase=phase,progress=self.entry*longitudinal,
                            entry_ready=entry_reference_checked,target=target)
                        front_allowed=front is not None or bridge
                        control_front=front
                        if self.front_guided:
                            self._diagnostic_context.update(front_source='measured' if front is not None else 'waiting',
                                front_prediction_m=self.front_tracker.predicted,
                                front_requires_measurement=False)
                    self._diagnostic_context.update(front_mode=front_mode,bridge_heading_only=bridge)
                    if front_mode!=last_front_mode:
                        self._record('head_front_mode',segment_name=name,front_mode=front_mode,
                            bridge_heading_only=bridge,front_wall_m=front,
                            front_prediction_m=self._diagnostic_context.get('front_prediction_m'),
                            front_source=self._diagnostic_context.get('front_source'),
                            progress_m=self.entry*longitudinal,front_error=snap.get('front_error'))
                        last_front_mode=front_mode
                    prediction_args=({'pose':pose,'laser_offset':snap.get('laser_offset')}
                                     if self.pre_entry_centering_enabled else {})
                    decision=self.side.step(wall,now=now,yaw=pose['yaw'],progress=self.entry*longitudinal,
                                            direction=direction,phase=phase,scan_ok=scan_ok,
                                            bridge_straight=bridge,**prediction_args)
                    steering=decision.steering
                    self._diagnostic_context.update(tracking_source=decision.tracking_source,
                        reference_frame_id=(decision.reference or {}).get('last_valid_frame_id'))
                    if decision.reference:
                        preview=decision.reference.get('preview_acquired_progress_m')
                        entrance=decision.reference.get('entrance_progress_m')
                        if preview is not None and self._last_preview_reference is None:
                            self._record('head_reference_acquired',progress_m=preview,
                                target_left_m=self.side.target,width_m=self.side.width)
                        if entrance is not None and self._last_entrance_reference is None:
                            self._record('head_entrance_confirmed',progress_m=entrance)
                        self._last_preview_reference,self._last_entrance_reference=preview,entrance
                    waiting=not front_allowed or decision.speed==0 or not scan_ok
                    reason=front_mode if not front_allowed else decision.reason if waiting else None
                else:
                    decision=None;waiting=False;reason=None
                    dt=max(0,min(.5,now-previous_time));limit=self.side_cfg['max_steering_rad']
                    desired=self.side_cfg['steering_polarity']*direction*self.side_cfg['heading_kp']*wrap(self.side.hold_yaw-pose['yaw'])
                    desired=max(-limit,min(limit,desired));delta=self.side_cfg['steering_rate_rad_s']*dt
                    steering=max(self.side.previous_steering-delta,min(self.side.previous_steering+delta,desired))
                    self.side.previous_steering=steering
                previous_time=now
                remaining=(x_sign*(target_x-pose['x']) if sasc_exit else
                           (control_front-target if phase=='entry' else target-control_front) if uses_radar and control_front is not None else direction*(target_s-longitudinal) if not uses_radar else None)
                if phase=='entry' and self.wheel['entry_distance_limits_enabled'] and path_m>=self.wheel['entry_max_distance_m'] and (remaining is None or remaining>self.control.get('distance_tolerance_m',.05)):
                    raise RuntimeError('entry distance limit reached without front endpoint')
                if waiting:
                    self._diagnostic_context['command_stop_reason']=reason
                    self._send(0,0);target_ids.clear();progress_s,progress_time=longitudinal,now
                    if wait_reason!=reason:
                        if self.front_guided and front is None:
                            stop_started=self.clock()
                            stopped=self._confirm_stop()
                            self._diagnostic_context['stop_confirmation_s']=self.clock()-stop_started
                            self._record('head_front_stop_confirmed',reason=reason,controller_pose=stopped,pose_source='controller_table_0x100',wheel_pose=stopped)
                        self._record('head_mapping_wait',segment_name=name,reason=reason,side_state=self.side.state)
                    wait_reason=reason
                    self._sample(now,False,segment_name=name,controller_pose=pose,pose_source='controller_table_0x100',wheel_pose=pose,remaining_m=remaining,
                                 front_wall_m=front,side=decision.as_dict(),
                                 walls=wall.as_dict() if wall else None,speed_m_s=0.0,steering_rad=0.0,
                                 wait_reason=reason,freshness_basis=snap.get('freshness_basis'))
                    self.sleep(float(self.control.get('control_period_s',.1)));continue
                tolerance=float(self.control.get('distance_tolerance_m',.05)) if uses_radar else 0.0
                # Predicted distances influence entry speed and the strict zone,
                # never endpoint confirmation or its independent frame count.
                endpoint_remaining=(front-target if phase=='entry' else target-front) if front is not None else remaining if not uses_radar else None
                reached=endpoint_remaining is not None and endpoint_remaining<=tolerance
                if reached:
                    self._diagnostic_context['command_stop_reason']='endpoint_confirmation'
                    self._send(0,0)
                    if sasc_exit and endpoint_remaining < -float(self.control.get('distance_tolerance_m',.05)):
                        raise RuntimeError('C点X越过停车容差')
                    if uses_radar and endpoint_remaining < -tolerance:
                        raise RuntimeError('前墙测距越过终点容差，禁止作为正常到点：'
                                           f'实测{front:.3f}m，目标{target:.3f}m')
                    self._sample(now,False,segment_name=name,controller_pose=pose,pose_source='controller_table_0x100',wheel_pose=pose,remaining_m=remaining,front_wall_m=front,
                        side=decision.as_dict() if decision else None,walls=wall.as_dict() if wall else None,
                        speed_m_s=0.0,steering_rad=0.0,wait_reason='endpoint_confirmation',freshness_basis=snap.get('freshness_basis'))
                    if uses_radar:
                        target_ids.add(snap['frame_id'])
                        if len(target_ids)<int(self.wheel['radar_stable_samples']):
                            progress_s,progress_time=longitudinal,now
                            self.sleep(float(self.control.get('control_period_s',.1)));continue
                    final=self._confirm_stop();final_s,final_y=active_line.project(final)
                    return_residual=None
                    if saved_return:
                        distance=math.hypot(final['x']-active_line.x,final['y']-active_line.y)
                        yaw_error=abs(wrap(final['yaw']-active_line.yaw))
                        return_residual=dict(position_m=distance,yaw_rad=yaw_error,
                            target_pose=[active_line.x,active_line.y,active_line.yaw],accepted=True)
                        if distance>self.saved_return_tolerance or yaw_error>math.radians(self.saved_return_yaw_tolerance):
                            raise RuntimeError('C→S实际停车位置或航向未达到记录的S容差')
                    if phase=='exit':
                        self.outside_start_s=final_s;self.side.hold_yaw=final['yaw']
                    result={'segment_name':name,'controller_pose':final,'pose_source':'controller_table_0x100','wheel_pose':final,'longitudinal_m':final_s,
                            'lateral_error_m':final_y,'heading_error_rad':wrap(active_line.yaw-final['yaw']),
                            'final_wall_m':front,'target_wall_m':target,'target_longitudinal_m':target_s,'target_map_x_m':target_x,
                            'duration_s':self.clock()-started,'entry_path_m':path_m,
                            'side_target_left_m':self.side.target,'side_width_m':self.side.width,
                            'side_state':self.side.state,'stop_reason':'live_radar_target' if uses_radar else 'wheel_target'}
                    if return_residual is not None: result['saved_s_return']=return_residual
                    self.completed_legs.append(name);self._record('mapping_segment_completed',**result)
                    return result
                target_ids.clear()
                if direction*(longitudinal-progress_s)>=self.wheel['no_progress_distance_m']:
                    progress_s,progress_time=longitudinal,now
                elif now-progress_time>self.wheel['no_progress_timeout_s']:
                    raise RuntimeError('mapping has no motion progress')
                speed=(self.side_cfg['speed_m_s'] if remaining is None else
                       min(self.side_cfg['speed_m_s'],max(float(self.control.get('min_speed_m_s',.03)),
                           float(self.control.get('distance_kp',.8))*max(0,remaining))))
                self._diagnostic_context['command_stop_reason']=None
                self._send(direction*max(0,speed),steering)
                state=decision.state if decision else 'OUTSIDE_STRAIGHT'
                if state!=self._last_state:
                    self._record('head_mapping_state',state=state,target_left_m=self.side.target,
                                 width_m=self.side.width,acquired_progress_m=self.side.acquired_progress,
                                 preview_acquired_progress_m=getattr(self.side,'preview_acquired_progress',None))
                    self._last_state=state
                self._sample(now,False,segment_name=name,controller_pose=pose,pose_source='controller_table_0x100',wheel_pose=pose,remaining_m=remaining,
                             front_wall_m=front,side=decision.as_dict() if decision else None,
                             walls=wall.as_dict() if wall else None,speed_m_s=direction*speed,
                             steering_rad=steering,freshness_basis=snap.get('freshness_basis'))
                wait_reason=None
                self.sleep(float(self.control.get('control_period_s',.1)))
            raise TimeoutError('mapping segment timed out: '+name)
        except BaseException as exc:
            self._diagnostic_context['command_stop_reason']=str(exc) or type(exc).__name__
            try: self.stop()
            finally: self._record('mapping_segment_failed',segment_name=name,error=str(exc))
            raise
        finally:
            self._allow_scan_loss=False
            try: self.stop()
            finally:
                self._stop_command_keepalive()
                try: self._stop_radar()
                finally:
                    self._close()
                    if self._trace is not None: self._trace.close();self._trace=None


class HeadMappingController(HeadMotionController):
    """Same motion implementation; mapping still requires real map status."""
    segment_names=('mapping_s_to_a','mapping_a_to_s','mapping_s_to_c','mapping_c_to_s')

    def _mapping_status(self):
        return WheelMappingController._mapping_status(self)
