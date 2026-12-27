"""Loading-only safety session. One SDK worker; controller reads remain serial."""
from concurrent.futures import ThreadPoolExecutor
import importlib
import math
import time
from ..core.loading_safety import LoadingSafetyConfig, LoadingSafetyError, EntryTrigger
from . import fork_motion
from ..core import terminal
from ..core.route_fault_recovery import (
    ChassisRoutePause, credit_route_pause, observe_route_status, pause_for_external_guard_event,
    watching_route_faults, wait_for_owned_obstacle_release,
)


def peer(name):
    prefix=__package__.split('.FirstAutoTestV8')[0]+'.' if '.FirstAutoTestV8' in __package__ else ''
    return importlib.import_module(prefix+name)


def create(ws, raw, map_name, recorder=None, *, door_zone=None):
    cfg=LoadingSafetyConfig.load(raw)
    if not cfg.channels:
        return None  # No SDK import, socket, ROS resource or detector dependency.
    client=peer('obstacle_control').ObstacleClient(cfg.control_url,
        timeout=max(20.,cfg.switch_timeout_s+5.),mode='six_box_loading')
    if cfg.suspended_enabled:
        # Local mapping reserves an idle session before its final pose frame exists.
        if ws is not None and door_zone is None:
            raise LoadingSafetyError('门口悬空检测缺少当前地图的门口坐标')
        from .door_loading import DoorLoadingSafety
        return DoorLoadingSafety(ws, cfg, map_name, client, recorder, door_zone=door_zone)
    return LoadingSafety(ws,cfg,map_name,client,recorder)


class LoadingSafety:
    def __init__(self, ws, cfg, map_name, client, recorder=None, *, clock=time.monotonic,
                 sleep=time.sleep, status_reader=None, pose_reader=None, parked=None, require_channel_gate=False, batch_suspended=False):
        from ..table_api import get_agv_status
        self.ws,self.cfg,self.map_name,self.recorder=ws,cfg,map_name,recorder
        self.clock,self.sleep=clock,sleep
        self.status_reader=status_reader or (lambda ws:get_agv_status(ws,timeout=.5))
        self.pose_reader=pose_reader or fork_motion.read_pose
        self.parked=parked or fork_motion.confirm_parked
        if parked is None and batch_suspended:
            self.parked = lambda ws: fork_motion.confirm_parked(ws, obstacle_wait=wait_for_owned_obstacle_release)
        self.failed=False;self.closed=False;self.task=None;self.generation=0;self.phase='off'
        self.future=None;self.started=None;self.pool=None;self.pause_credit=0.
        self.trigger_pose=None
        self.batch_suspended = batch_suspended
        self.batch_cargo = batch_suspended and "cargo" in cfg.channels
        options = {'require_channel_gate': True} if require_channel_gate else {}
        if batch_suspended:
            options['batch_suspended'] = True
        if self.batch_cargo:
            options['batch_cargo'] = True
        if terminal.active():
            options['require_external_pickup'] = True
        self.session=client.open(channels=list(cfg.channels),monitor=True,start_enabled=False, **options)
        try:
            state=self.session.status()
            self.instance=state.get('guard_instance')
            self.external_pause_seq=state.get('external_pause_seq')
            if not self.instance: raise LoadingSafetyError('Safety coordinator identity unavailable')
            self._status()
            self.pool=ThreadPoolExecutor(max_workers=1,thread_name_prefix='loading-detector-switch')
            self._emit('session_open',channels=cfg.channels,map_name=map_name,
                       control_session_id=state.get('session_id'),guard_instance=self.instance)
        except BaseException:
            self.session.close()
            raise

    def _emit(self,event,**data):
        if terminal.active() and self.task is not None:
            box = self.task.box_index
            if event in ('enable_intent', 'enabled', 'disable_intent', 'disabled',
                         'switch_intent', 'switch_confirmed'):
                channels = data.get('channels', self.cfg.channels)
                enabled = data.get('enabled', event in ('enable_intent', 'enabled'))
                terminal.log_switch(box, channels, enabled,
                                    confirmed=event in ('enabled', 'disabled', 'switch_confirmed'),
                                    pose=data.get('pose'), elapsed=data.get('elapsed_s'),
                                    trigger_node=data.get('trigger_node'), direction=data.get('direction'))
            elif event == 'obstacle_paused':
                print(f"[第{box}箱][避障] 协调器已接管停车，等待障碍清除"
                      f"｜状态：{data.get('guard_state', '未知')}", flush=True)
            elif event == 'obstacle_resumed':
                print(f"[第{box}箱][避障] 停车已解除，恢复原路线"
                      f"｜等待 {data['elapsed_s']:.2f} 秒", flush=True)
        if self.recorder:
            self.recorder.record_event('loading_safety_'+event,phase='loading_safety',
                box_index=self.task.box_index if self.task else None,generation=self.generation,**data)

    def _fail(self,message):
        self.failed=True
        self._emit('fault',message=str(message))
        raise LoadingSafetyError(str(message))

    def _status(self):
        s=self.session.status()
        if (s.get('connected') is not True or s.get('age_s') is None or s['age_s']>1 or
                s.get('sample_age_s') is None or s['sample_age_s']+s['age_s']>1 or s.get('error') or
                not s.get('active') or s.get('paused') or s.get('aborted') or
                s.get('guard_instance')!=self.instance or s.get('manual_hold') or s.get('manual_confirmation_required')):
            self._fail('Loading safety connection, coordinator or ownership is invalid: '+str(s))
        if s.get('guard_state') in ('fault','manual') and not (s.get('guard_owned') is True and s.get('status_retrying') is True):
            self._fail('Safety coordinator is not healthy: '+str(s.get('guard_reason')))
        if self.task:
            task=s.get('task') or {}
            if task.get('generation')!=self.generation or task.get('box_index')!=self.task.box_index or task.get('map_id')!=self.map_id:
                self._fail('Loading safety task/map identity changed')
            pending = getattr(self, 'pending', None)
            restoring_fixed_roi = pending is not None and pending[:2] == (('cargo',), False)
            batch_roi_active = getattr(self, 'roi_active', False) and not restoring_fixed_roi
            if ('cargo' in getattr(self, 'task_channels', self.cfg.channels)
                    and (batch_roi_active if self.batch_cargo else
                         (not getattr(self, 'roi_deferred', False)
                          or 'cargo' in getattr(self, 'active_channels', ())))):
                d=s.get('dynamic') or {}
                if (d.get('session_id')!=str(s.get('session_id'))+':'+str(self.generation) or
                        d.get('map_id')!=self.map_id or d.get('box_index')!=self.task.box_index or
                        d.get('enabled') is not True or d.get('age_s') is None or
                        d['age_s']+s['age_s']>1 or d.get('fault') or d.get('error') or
                        s.get('sources',{}).get('dynamic')!='program'):
                    self._fail('Dynamic loading geometry lost its task/map binding or fresh input')
        return s

    def _controller(self, *, paused=False):
        s=self.status_reader(self.ws)
        if not paused and self.phase == 'off' and self.batch_suspended:
            s, _ = wait_for_owned_obstacle_release(self.ws, s, status_reader=self.status_reader)
        fork_motion.localization_dimension(s)
        if (s.get('pos') or {}).get('mapname')!=self.map_name:
            self._fail('Controller map differs from loading plan')
        code=s.get('statuCode')
        if self.task and f'{code}:{self.map_name}'!=self.map_id:
            self._fail('Controller localization frame changed')
        if paused:
            if not peer('global_obstacle_guard').Controller.fault_free(s,allow_soft=True) or any(
                    fork_motion._flag(s.get(k)) for k in ('wheellock','wheelLock')):
                self._fail('External emergency or chassis fault during obstacle pause')
        else:
            if self.phase in ('enabling','active') and fork_motion._flag(s.get('issoftpause')):
                # Controller feedback can precede the gateway's next 5 Hz snapshot.
                # Keep the already-held stop while waiting for its acknowledgement.
                started=self.clock()
                while self._status().get('guard_owned') is not True:
                    if self.clock()-started>=1.:
                        current = self.status_reader(self.ws)
                        if current.get('issoftpause') is False:
                            break
                        observe_route_status(current)
                        self._fail('Soft stop ownership was not confirmed')
                    self.sleep(.02)
                confirmed=self.clock()
                elapsed=self.wait_if_paused(self.ws)
                self.pause_credit=elapsed+confirmed-started
                s=self.status_reader(self.ws)
                if (s.get('pos') or {}).get('mapname')!=self.map_name:
                    self._fail('Map changed while obstacle stop was held')
            fork_motion.check_status(s)
        return s

    def idle(self):
        """Keep the deferred session exclusive and off across mapping and handoffs."""
        s=self._status()
        if self.task or self.phase!='off':self._fail('Loading safety is not idle')
        for name in self.cfg.channels:
            c=s.get('channels',{}).get(name,{})
            if c.get('enabled') is not False or c.get('monitored') is not False:
                self._fail('An idle loading channel was enabled externally: '+name)

    def attach(self, ws, map_name):
        self.idle()
        self.ws,self.map_name=ws,map_name
        self._emit('map_attached',map_name=map_name)

    def _prepare_task(self, task, *, channels=None, defer_dynamic=False):
        if self.task or self.phase!='off': self._fail('Previous loading task is not closed')
        self._status();status=self._controller();self.parked(self.ws)
        self.map_id=f"{status['statuCode']}:{self.map_name}"
        options = {} if channels is None else {'channels': channels}
        if defer_dynamic:
            options['defer_dynamic'] = True
        obstacle_pause = getattr(peer('obstacle_control'), 'PreparationObstaclePause', ())
        while True:
            try:
                reply=self.session.prepare_task(task.box_index,task.point_18,task.point_20,self.map_id, **options)
                break
            except obstacle_pause:
                status, _ = wait_for_owned_obstacle_release(self.ws, status_reader=self.status_reader,
                                                            check_guard=True)
                fork_motion.check_status(status)
                self.parked(self.ws)
        if defer_dynamic and reply.get('roi_warm_state') != 'idle':
            self._fail('工作台未确认本箱动态 ROI 延后准备')
        self.task=task;self.generation=reply['task_generation'];self.phase='prepared'
        self.trigger_node=16 if task.box_index<=4 else 17
        self._status()
        self._emit('prepared',map_id=self.map_id,point18=task.point_18,point20=task.point_20,trigger_node=self.trigger_node)

    def prepare(self, task, start):
        self._prepare_task(task)
        self.trigger=EntryTrigger(start,getattr(task,'point_'+str(self.trigger_node)),self.cfg.enable_distance_m)
        if self.trigger.sample(start): self._enable(start)

    def _enable(self, pose):
        self.phase='enabling';self.started=self.clock()
        self.trigger_pose=pose
        self._emit('enable_intent',pose=pose,trigger_node=self.trigger_node)
        def switch():
            reply=self.session.switch_loading(True,self.generation,timeout_s=self.cfg.switch_timeout_s)
            return reply,self.clock()
        self.future=self.pool.submit(switch)

    def _enabled(self):
        if self.phase!='enabling': return
        if self.future.done():
            try: reply,completed=self.future.result()
            except Exception as exc: self._fail('Loading detector activation failed: '+str(exc))
            if completed-self.started>self.cfg.switch_timeout_s:
                self._fail('Loading detector activation deadline exceeded')
            if reply.get('task_generation')!=self.generation or reply.get('gate_enabled') is not True:
                self._fail('Stale loading detector activation reply')
            self.phase='active'
            self._emit('enabled',elapsed_s=completed-self.started,state=reply,
                       pose=self.trigger_pose,trigger_node=self.trigger_node)
        elif self.clock()-self.started>self.cfg.switch_timeout_s:
            self._fail('Loading detector activation deadline exceeded')

    def wait_if_paused(self, ws):
        credit=self.pause_credit;self.pause_credit=0.
        if self.phase not in ('enabling','active') and not self.batch_suspended: return credit
        started=self.clock();logged=False
        while True:
            self._enabled()
            s=self._status()
            new_pause = s.get('external_pause_seq')
            if (watching_route_faults() and type(new_pause) is int and new_pause != self.external_pause_seq
                    and s.get('guard_owned') is not True):
                self.external_pause_seq = new_pause
                if logged:
                    credit_route_pause(self.clock() - started + credit)
                pause_for_external_guard_event(ws, s.get('external_pause_reason'))
            if s.get('soft_stop') is True and s.get('guard_owned') is not True:
                if watching_route_faults():
                    status = self.status_reader(ws)
                    observe_route_status(status)
                    if status.get('issoftpause') is False:
                        return credit  # The gateway has not yet published the release.
                self._fail('Soft stop is not owned by the obstacle coordinator')
            if s.get('guard_owned') is not True:
                if logged:self._emit('obstacle_resumed',elapsed_s=self.clock()-started,reason=s.get('guard_reason'))
                return credit+(self.clock()-started if logged else 0.)
            if s.get('guard_state') not in ('stopping','stopped','releasing','clear') and not s.get('status_retrying'):
                self._fail('Obstacle stop cannot be safely resumed')
            if not s.get('status_retrying'):self._controller(paused=True)
            if not logged:
                self._emit('obstacle_paused',guard_state=s.get('guard_state'),reason=s.get('guard_reason'));logged=True
            self.sleep(.05)

    def __call__(self, ws):
        try:
            self._enabled()
            paused=self.wait_if_paused(ws)
            self.pause_credit=paused
            self._controller()
            s=self._status()
            if self.phase=='prepared':
                pose=self.pose_reader(ws)
                if self.trigger.sample(pose):self._enable(pose)
            elif self.phase=='active':
                for name in self.cfg.channels:
                    channel=s.get('channels',{}).get(name,{})
                    if channel.get('enabled') is not True or channel.get('monitored') is not True or s.get('armed') is not True:
                        self._fail('Loading detector/monitor was disabled: '+name)
                    key='3d' if name=='cargo' else name
                    sensor=s.get('sensors',{}).get(key,{})
                    if sensor.get('fresh') is not True or sensor.get('valid') is not True:
                        self._fail('Loading detector input lost: '+name)
        except ChassisRoutePause:
            raise
        except LoadingSafetyError:
            self.failed=True;raise
        except Exception as exc:
            self._fail(exc)

    def arrive(self):
        if self.phase=='prepared':self._fail('Reached POINT_20 without enabling detectors')
        while self.phase=='enabling':
            self._enabled()
            if self.phase=='enabling':self.sleep(.01)
        self.wait_if_paused(self.ws);self._controller();self.parked(self.ws)
        pose=self.pose_reader(self.ws)
        if not terminal.active() and math.dist(pose[:2],self.task.point_20[:2])>.10:
            self._fail('POINT_20 arrival is outside 0.10m tolerance')
        started=self.clock()
        self._emit('disable_intent',pose=pose)
        reply=self.session.switch_loading(False,self.generation,timeout_s=self.cfg.switch_timeout_s)
        elapsed=self.clock()-started
        if reply.get('task_generation')!=self.generation or reply.get('gate_enabled') is not False:
            self._fail('Loading detector shutdown not confirmed')
        self.session.end_task()
        self._emit('disabled',pose=pose,state=reply,elapsed_s=elapsed)
        self.task=None;self.phase='off';self.future=None

    def external_pickup(self, active):
        if self.task is not None or self.phase != 'off':
            self._fail('外部取货期间检测必须空闲')
        if active:
            self.idle()
        self.session.external_pickup(active)

    def cancel_external_pickup(self):
        if self.closed:
            return
        try:
            self.session.release_external_pickup()
        finally:
            self.session.close()
            self.closed = True
            if self.pool:
                self.pool.shutdown(wait=False, cancel_futures=True)

    def finish(self):
        if self.task or self.phase!='off':self._fail('Loading safety session still has a task')
        self.session.finish();self.closed=True
        self.pool.shutdown(wait=True)

    def abort(self, reason):
        self.failed=True
        if self.closed:return
        try:
            if self.future is None or self.future.done():
                self.session.abort(str(reason)[:500] or 'Loading safety failed')
        finally:
            self.session.close();self.closed=True
            if self.pool:self.pool.shutdown(wait=False,cancel_futures=True)
