"""Independent, dependency-injected workflow. No hardware is imported here."""
import math
import time
from datetime import datetime
from .geometry import convert_via, inside, planar, pose, residual
from .session import Session, WaitingForReturn
from . import coordinate_sync as sync
from .map_transform import FramedData, pose2


class Workflow:
    legs = (("mapping_s_to_a",1,"S→A"),("mapping_a_to_s",-1,"A→S"),
            ("mapping_s_to_c",-1,"S→C"),("mapping_c_to_s",1,"C→S"))

    def __init__(self, hardware, config, journal, *, session=None, confirm=None,
                 clock=time.monotonic, sleep=time.sleep):
        self.hw,self.cfg,self.log = hardware,config,journal
        self.s = session or Session()
        self.confirm = confirm
        self.clock,self.sleep = clock,sleep
        sync.check_mode(self.s,self.cfg)
        self.hw.attach(self.s)

    @staticmethod
    def _plane(value):
        return pose2(value) if len(value) == 3 else planar(value)

    def _wait_frame(self, exc):
        self.s.phase = "WAITING_FRAME"
        self.s.error = str(exc)
        self.save()
        raise sync.WaitingForFrame(str(exc))

    def resolve_frame(self):
        try:
            record = sync.resolve_record(self.s.coordinate_sync,self.cfg)
        except (sync.WaitingForFrame,ValueError,KeyError,TypeError) as exc:
            self._wait_frame(exc)
        self.s.coordinate_sync = record
        self.s.local_s,self.s.local_e = pose2(record["S_L"]),pose2(record["E_L"])
        basis = "S原点保持约定" if sync.frame_policy(record) == "start_origin" else "显式证据"
        self.transition("MAP_SAVED","[坐标] 已按"+basis+"生成局部点位；S用于变换，E用于初始化。")

    def save(self):
        self.s.save(self.cfg["session"])
        self.log.update(batch_id=self.s.batch_id,phase=self.s.phase,session=self.cfg["session"],
                        current_issue=self.s.error)

    def transition(self, phase, message):
        self.s.phase = self.s.last_good_phase = phase
        self.s.error = None
        self.save()
        self.log.record_event("dm3d_"+phase.lower())
        self.log.say(message)

    def checkpoint(self, label):
        if self.confirm:
            self.confirm(label)

    def waiting(self, message):
        self.s.phase = "WAITING_RETURN"
        self.s.error = message
        self.save()
        raise WaitingForReturn(message)

    def _local_pose(self):
        current = self.hw.current()
        if current.get("name") != self.s.local_map or current.get("localization_dimension") != "3d":
            raise RuntimeError("当前未在本批次局部三维地图定位，禁止返程或切图")
        return pose2(current["pose2d"]) if sync.enabled(self.cfg) else pose(current["pose6d"],6)

    def _confirm(self, target):
        deadline = self.clock()+float(self.cfg["confirmation_timeout_s"])
        stable,last = 0,None
        while self.clock() < deadline:
            last = self._local_pose()
            stopped = self.hw.stopped()
            stable = stable+1 if stopped and inside(self._plane(last),target,self.cfg) else 0
            if stable >= int(self.cfg["stable_samples"]):
                return True,last
            self.sleep(self.cfg["sample_interval_s"])
        return False,last

    def _anchor(self):
        samples = []
        deadline = self.clock()+self.cfg["anchor_timeout_s"]
        while self.clock() < deadline:
            if not self.hw.stopped():
                raise RuntimeError("记录局部起点前检测到车辆移动")
            value = self.hw.mapping_pose()
            sample = pose2(value) if sync.enabled(self.cfg) else pose(value,6)
            samples.append(sample)
            samples = samples[-int(self.cfg["stable_samples"]):]
            if len(samples) >= int(self.cfg["stable_samples"]):
                origin = self._plane(samples[0])
                if all(residual(self._plane(p),origin)[0] <= self.cfg["anchor_position_span_m"]
                       and residual(self._plane(p),origin)[1] <= math.radians(self.cfg["anchor_yaw_span_deg"])
                       for p in samples):
                    return samples[-1]
            self.sleep(self.cfg["sample_interval_s"])
        raise TimeoutError("未取得稳定的局部起点；未启动建图运动")

    def _via_input(self):
        p = self.cfg["via_global_pose"]
        if p is None or not self.cfg["via_global_map"]:
            raise ValueError("请先配置P的全局地图名和x/y/yaw；未启动完整作业")
        return pose(p)

    def bind_via(self):
        p = self._via_input()
        if self.cfg["via_global_map"] != self.s.global_map:
            raise ValueError("P所属全局地图与本批次原地图不一致")
        if self.s.local_s is None or self.s.global_s is None:
            raise ValueError("缺少局部S或全局S，不能以E代替起点进行换算")
        local = convert_via(self.s.global_s,self.s.local_s,p,self.cfg)
        if sync.enabled(self.cfg):
            transform = sync.get_transform(self.s)
            framed = transform.apply(FramedData("via/P",transform.source,"pose",p))
            local = pose2(framed.value)
            self.s.coordinate_sync["navigation_via"] = framed.to_dict()
        self.s.via_global,self.s.via_local,self.s.via_map = p,local,self.s.global_map
        self.save()
        self.log.record_event("dm3d_via_bound",global_pose=p,local_pose=local,map_name=self.s.global_map)

    def create_map(self, *, stationary=False):
        if self.s.phase != "NEW":
            raise ValueError("session已有批次，不能覆盖；新批次请指定新的session路径")
        self.s.stationary = stationary
        self.hw.preflight(stationary=stationary)
        initial = self.hw.current()
        if initial.get("localization_dimension") not in ("2d","3d") or not initial.get("name"):
            raise RuntimeError("请先在原全局地图完成有效定位，未进行预对齐或建图")
        from DynamicMapping3D.session import is_local_map_name
        if is_local_map_name(initial["name"]):
            raise RuntimeError("当前是独立模块临时地图，不能把它当作新批次全局地图")
        if self.cfg["expected_global_map"] and initial["name"] != self.cfg["expected_global_map"]:
            raise RuntimeError("当前全局地图与配置不一致，未进行预对齐")
        if sync.enabled(self.cfg): sync.validate_bindings(initial["name"],self.cfg)
        if self.cfg["pre_align"] and not stationary:
            self.hw.pre_align()
        self.hw.preflight(stationary=stationary)
        current = self.hw.current()
        if current.get("localization_dimension") not in ("2d","3d") or not current.get("name"):
            raise RuntimeError("请先在原全局地图完成有效定位；不使用旧缓存位姿")
        if self.cfg["expected_global_map"] and current["name"] != self.cfg["expected_global_map"]:
            raise RuntimeError("当前全局地图与配置不一致")
        self.s.global_map = current["name"]
        self.s.global_mode = current["localization_dimension"]
        if self.s.global_mode == "3d":
            if sync.enabled(self.cfg):
                self.s.global_s = pose2(current["pose2d"])
            else:
                self.s.global_s_3d = pose(current["pose6d"],6)
                self.s.global_s = planar(self.s.global_s_3d)
        else:
            p = current["pose"]
            self.s.global_s = pose((p["x"],p["y"],p["t"]))
        self.s.timestamps["global_s"] = datetime.now().astimezone().isoformat()
        self.transition("GLOBAL_RECORDED","[记录] 已保存原全局地图、定位模式和起点S。")
        scan = self.hw.capture_global_scan() if sync.enabled(self.cfg) and not stationary else None
        self.hw.prepare_mapping()
        # Save ownership before sending buildMap3d; a lost ACK must not lose the batch.
        self.s.local_map = self.hw.reserve_map()
        if sync.enabled(self.cfg):
            self.s.coordinate_sync = sync.start_record(self.s,self.cfg,scan)
            self.s.coordinate_sync["observations"]["S_G"] = dict(pose=self.s.global_s,received_at=sync.now(),source="current_map")
        self.save()
        self.hw.start_mapping(stationary=stationary)
        self.transition("MAPPING","[建图] 三维建图已启动，正在记录移动前的局部S。")
        anchor = self._anchor()
        if sync.enabled(self.cfg):
            self.s.coordinate_sync["S_W"] = anchor
            self.s.coordinate_sync["observations"]["S_W"] = dict(pose=anchor,received_at=sync.now(),source="mapping_sse",frame="W")
        else:
            self.s.local_s = anchor
        self.s.timestamps["local_s"] = datetime.now().astimezone().isoformat()
        self.save()
        self.log.say("[记录] 局部S已保存，和全局S、结束位姿E分别保管。")
        if hasattr(self.hw, "after_local_anchor"):
            self.hw.after_local_anchor()
        if stationary:
            end = self.clock()+self.cfg["stationary_hold_s"]
            while self.clock() < end:
                if not self.hw.stopped():
                    self.s.position_uncertain = True
                    self.save()
                    raise RuntimeError("原地测试期间车辆移动，不允许回写起点")
                self.sleep(min(self.cfg["sample_interval_s"],max(0,end-self.clock())))
        else:
            for name,direction,label in self.legs:
                self.s.position_uncertain = True
                self.save()
                self.log.say("[建图运动] "+label)
                self.hw.mapping_leg(name,direction)
                self.checkpoint(label+"已停车")
        self.log.say("[保存] 正在保存三维地图和二维投影，并记录结束位姿E。")
        if sync.enabled(self.cfg):
            record = self.s.coordinate_sync
            record["E_W"] = self._anchor()
            record["observations"]["E_W"] = dict(pose=record["E_W"],received_at=sync.now(),source="mapping_sse",frame="W")
            record["save_started_at"] = sync.now()
            self.save()  # E_W is durable BEFORE saveMap3d is sent.
            observation,unchanged = self.hw.finish_mapping_synced()
            sync.capture_candidate(record,record["E_W"],observation,motion_unchanged=unchanged)
        else:
            self.s.local_e = pose(self.hw.finish_mapping(),6)
        self.s.timestamps["local_e"] = datetime.now().astimezone().isoformat()
        self.transition("MAP_SAVED","[保存] 已确认保存完成并结束建图。")
        if sync.enabled(self.cfg): self.resolve_frame()

    def switch_map(self):
        if sync.enabled(self.cfg):
            retry=(self.s.phase=="FAILED" and self.s.last_good_phase in ("MAP_SAVED","SWITCHING_LOCAL"))
            if self.s.phase not in ("MAP_SAVED","WAITING_FRAME","SWITCHING_LOCAL") and not retry:
                raise ValueError("当前阶段不能切换到新图")
            if self.s.coordinate_sync.get("status") != "ready": self.resolve_frame()
            sync.get_transform(self.s)
            if self.s.phase not in ("MAP_SAVED", "SWITCHING_LOCAL"):
                self.transition("MAP_SAVED", "[定位] 坐标记录检查通过，准备重新检查E并重试新图定位。")
        if not self.s.local_e or self.s.phase not in ("MAP_SAVED","SWITCHING_LOCAL"):
            raise ValueError("需要本批次已保存的地图及结束位姿E")
        self.transition("SWITCHING_LOCAL","[定位] 用结束位姿E启动新地图三维定位。")
        self.hw.switch_local(self.s.local_e)
        self._local_pose()
        self.transition("LOCALIZED","[定位] 新地图定位已确认。")

    def run_six(self):
        if self.s.stationary:
            raise ValueError("原地测试批次不能执行六箱或货叉动作")
        if self.s.phase != "LOCALIZED" or self.s.boxes_completed:
            raise ValueError("六箱作业仅能从本批次LOCALIZED状态开始，不能重复执行")
        self._local_pose()
        if sync.enabled(self.cfg): sync.get_transform(self.s)
        self.hw.preflight(stationary=False)
        self.bind_via()
        self.s.position_uncertain = True
        self.transition("WORKING","[作业] 开始非定点六箱流程，末箱仍退回动态2。")
        self.log.on_box_finished = self._box_finished
        try:
            result = self.hw.run_six()
        finally:
            self.log.on_box_finished = None
        if not isinstance(result,(list,tuple)) or len(result) != 6:
            raise RuntimeError("六箱执行结果不完整，不能标记作业完成")
        self.s.boxes_completed = 6
        self.s.return_progress = "at_dynamic2"
        self.transition("BOXES_DONE","[作业] 六箱已结束，车辆停在本箱动态2。")

    def _box_finished(self, index):
        if not 1 <= index <= 6 or index != self.s.boxes_completed+1:
            raise RuntimeError("六箱完成记录顺序异常，停止后核对现场进度")
        self.s.boxes_completed = index
        self.s.return_progress = "at_dynamic2"
        self.save()

    def return_start(self):
        if not self.s.local_s:
            raise ValueError("session缺少局部S，不能使用E或扫描点代替")
        if self.s.phase in ("GLOBAL_RESTORED","COMPLETED","NEW","WORKING"):
            raise ValueError("当前阶段不允许执行自动返程")
        self.hw.preflight(stationary=self.s.stationary)
        if sync.enabled(self.cfg): sync.get_transform(self.s)
        ok,_ = self._confirm(self._plane(self.s.local_s))
        if ok:
            return self._mark_returned()
        if self.s.stationary:
            self.waiting("原地测试当前未在局部S，保持局部地图等待确认")
        if self.s.boxes_completed != 6:
            self.waiting("未完成六箱且不在S，保留局部地图；请现场处理，不自动新增返程")
        try: self.bind_via()
        except ValueError as exc: self.waiting(str(exc))
        current = self._plane(self._local_pose())
        ok,_ = self._confirm(self.s.via_local)
        if not ok:
            self.s.position_uncertain = True
            self.transition("RETURN_TO_P","[回位] 从实际位置按直线圆弧驶向P。")
            self.hw.route(current,self.s.via_local,curve=True)
            ok,last = self._confirm(self.s.via_local)
            if not ok:
                self.log.record_event("dm3d_p_residual",actual=last,target=self.s.via_local)
                self.waiting("P点位置或航向尚未满足直线回S条件；保持局部地图等待")
        self.s.return_progress = "at_p"
        self.save()
        self.checkpoint("P点已停车并确认")
        self.transition("RETURN_TO_S","[回位] 从P前进直线返回最初记录的局部S。")
        self.hw.route(self._plane(self._local_pose()),self._plane(self.s.local_s),curve=False)
        ok,last = self._confirm(self._plane(self.s.local_s))
        self.log.record_event("dm3d_s_residual",actual=last,target=self.s.local_s)
        if not ok:
            self.waiting("S点位置或航向超出确认范围；不切图，等待处理后继续")
        self._mark_returned()

    def _mark_returned(self):
        self.s.position_uncertain = False
        self.s.return_progress = "at_s"
        self.transition("AT_LOCAL_S","[回位] 已连续确认回到局部S并停车。")

    def restore_global(self):
        if not self.s.local_s or not self.s.global_s or not self.s.global_map:
            raise ValueError("缺少本批次三份位姿记录，不能切回全局地图")
        current = self.hw.current()
        if (self.s.return_progress == "at_s" and current.get("name") == self.s.global_map
                and current.get("localization_dimension") == self.s.global_mode):
            self.hw.confirm_global()
            self.transition("GLOBAL_RESTORED","[恢复] 已在原全局地图，实时复核通过。")
            return
        if sync.enabled(self.cfg): sync.get_transform(self.s)
        ok,last = self._confirm(self._plane(self.s.local_s))
        self.log.record_event("dm3d_handoff_check",actual=last,target=self.s.local_s,accepted=ok)
        if not ok:
            self.waiting("切图前实时复核未回到S；保留局部地图，不写回全局位姿")
        self._mark_returned()
        if sync.enabled(self.cfg):
            target = sync.get_transform(self.s).inverse().transform_pose(self._plane(last))
            self.s.coordinate_sync["restore_target"] = target
            self.s.coordinate_sync["restore_sample"] = dict(local_pose=last,global_pose=target,received_at=sync.now())
            self.save()
        self.transition("RESTORING_GLOBAL","[恢复] 切回原全局地图，按记录的S初始化原定位模式。")
        self.hw.restore_global()
        self.transition("GLOBAL_RESTORED","[恢复] 原全局地图、定位模式和位姿已核对。")

    def delete_map(self):
        if self.s.phase != "GLOBAL_RESTORED":
            raise ValueError("全局定位确认恢复后才能删除临时地图")
        self.hw.confirm_global()
        from DynamicMapping3D.session import matches_local_map
        if not self.s.local_map or not matches_local_map(self.s.local_map, self.s.batch_id) or self.s.local_map == self.s.global_map:
            raise ValueError("地图归属检查失败，不允许删除")
        self.hw.delete_map()
        self.transition("COMPLETED","[完成] 本批次临时三维地图及二维投影已删除。")

    def execute(self, stage):
        if stage == "full":
            self._via_input()  # No pre-alignment, mapping or box motion without P.
            if self.hw.current().get("name") != self.cfg["via_global_map"]:
                raise ValueError("P的全局地图不匹配，未进行建图或运动")
            self.create_map()
            self.switch_map()
            self.run_six()
            self.return_start()
            self.checkpoint("已回到S，下一步切回全局地图")
            self.restore_global()
            self.delete_map()
        elif stage == "stationary-test":
            self.create_map(stationary=True)
            self.switch_map()
            self.return_start()
            self.restore_global()
            if self.cfg["delete_after_stationary"]: self.delete_map()
        else:
            methods = {"create-map":self.create_map,"switch-map":self.switch_map,
                       "run-six":self.run_six,"return-start":self.return_start,
                       "restore-global":self.restore_global,"delete-map":self.delete_map}
            methods[stage]()

    def failure(self, exc):
        """Stop owned activity. Never infer an unknown vehicle position from old S."""
        self.s.error = str(exc) or type(exc).__name__
        self.s.phase = "FAILED" if self.s.last_good_phase != "NEW" else "NEW"
        self.save()
        try: self.hw.stop_owned_activity(stationary=self.s.stationary)
        except Exception as cleanup:
            self.log.record_event("dm3d_stop_failed",message=str(cleanup))
        self.log.say("[保留] session和地图保留；不会在未知位置回写旧全局位姿。")
