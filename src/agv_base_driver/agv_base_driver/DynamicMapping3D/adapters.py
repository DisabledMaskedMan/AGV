"""Read-only reuse of legacy libraries; this file owns all new device orchestration."""
import copy
import math
import time
from .geometry import inside, planar, pose
from .journal import SocketLog
from . import coordinate_sync as sync
from .map_transform import pose2


class Hardware:
    def __init__(self, cfg, journal, *, stationary=False):
        import websocket
        from FirstAutoTestV8.config import CONFIG
        from FirstAutoTestV8.core.configuration import validate_config
        from FirstAutoTestV8.transport.map3d_client import make_map_client
        from FirstAutoTestV8.workflows.dynamic_single_box import DynamicMapBatchWorkflow

        class GuardedLifecycle(DynamicMapBatchWorkflow):
            restore_allowed = False
            reserved_name = None
            def _new_temp_name(self):
                if not self.reserved_name: raise RuntimeError("尚未预留本批次地图")
                return self.reserved_name
            def switch_to_global(self, *, recorder=None):
                if not self.restore_allowed:
                    raise RuntimeError("独立模块尚未实时确认回到局部S，禁止调用旧位姿恢复")
                try: return super().switch_to_global(recorder=recorder)
                finally: self.restore_allowed = False
            def recover(self, *, recorder=None):
                raise RuntimeError("独立模块禁止旧工作流自动恢复；必须经过本模块回位检查")
            def _wait_map(inner, map_name, *, timeout=None, expected_pose=None):
                # Local override only: correctly wrap yaw even for the original
                # 2D mode, and tolerate transient reads while a localizer starts.
                deadline=time.monotonic()+float(timeout or inner.config.get("localization_timeout_s",30))
                stable=0;last=None
                while time.monotonic()<deadline:
                    try:
                        data=inner.map_client.get_current_map()
                        matches=(data.get("name")==map_name and data.get("localization_dimension")
                                 ==inner.map_client.expected_localization_dimension)
                        if matches and expected_pose is not None:
                            if len(expected_pose)==6:
                                actual=pose(data["pose6d"],6)
                                matches=all(abs(a-b)<=.05 if i<3 else
                                            abs((a-b+math.pi)%(2*math.pi)-math.pi)<=(math.radians(cfg["yaw_tolerance_deg"]) if i==5 else .05)
                                            for i,(a,b) in enumerate(zip(actual,expected_pose)))
                            else:
                                p=data["pose"]
                                matches=inside((p["x"],p["y"],p["t"]),expected_pose,cfg)
                        stable=stable+1 if matches else 0
                        last=data
                        if stable>=int(cfg["stable_samples"]):
                            inner.context.current_map_name=map_name
                            return data
                    except Exception as exc:
                        stable=0;last=str(exc)
                    inner._sleep(cfg["sample_interval_s"])
                raise TimeoutError("地图定位确认超时：%s；最后状态=%r" % (map_name,last))

        validate_config(copy.deepcopy(CONFIG))
        if sync.enabled(cfg) and CONFIG.get("carriage_detection_mode") != "fixed_model":
            raise ValueError("坐标同步首轮仅复用fixed_model扫描")
        if sync.enabled(cfg) and CONFIG.get("turnaround_use_yaw_correction") is not True:
            raise ValueError("坐标同步要求沿车厢yaw生成路线，不能使用地图轴直加分支")
        self.cfg,self.log,self.stationary = cfg,journal,stationary
        self._raw = websocket.create_connection(cfg["websocket_url"],timeout=4)
        self.ws = SocketLog(self._raw,journal,stationary=stationary)
        self.mapping_config = copy.deepcopy(CONFIG["dynamic_single_box"])
        for key,value in cfg["mapping"].items():
            if isinstance(value,dict): self.mapping_config.setdefault(key,{}).update(copy.deepcopy(value))
            else: self.mapping_config[key] = value
        self.mapping_config.update(map_dimension="3d",temp_map_prefix="dm3d",global_map_name=None,
                                   mapping_confirm_segments=False)
        from FirstAutoTestV8.main import _mapping_drive_url
        self.mapping_config["drive_url"] = _mapping_drive_url(self.ws,{},cfg["websocket_url"])
        self.mapping_config["ros_scan_websocket_url"] = cfg["websocket_url"]
        self.client = make_map_client(self.ws,self.mapping_config,websocket_url=cfg["websocket_url"],timeout=4)
        self.life = GuardedLifecycle(self.ws,map_client=self.client,config={"dynamic_single_box":self.mapping_config})
        self.s = None
        self.wheel = None
        self._mapping_intended = self._route_owned = False
        self._ros = None

    def attach(self, session):
        self.s = session
        c = self.life.context
        c.global_map_name,c.global_localization_dimension = session.global_map,session.global_mode
        c.global_start_pose,c.global_start_pose_3d = session.global_s,session.global_s_3d
        c.temp_map_name,c.temp_localization_pose_3d = session.local_map,session.local_e
        self.life.reserved_name = session.local_map

    def _status(self):
        from FirstAutoTestV8.table_api import get_agv_status
        return get_agv_status(self.ws)

    def _safe(self, status):
        if any(status.get(k) for k in ("emgstop","emgStop","issoftpause","isSoftPause","wheellock","wheelLock")):
            raise RuntimeError("当前急停、软暂停或轮锁未解除")
        values = status.get("errorcode",status.get("errcode",[])) or []
        if not isinstance(values,(list,tuple)): values = [values]
        codes = {int(v) for v in values if v is not None}
        allowed = {0,60001,10060}
        if self.stationary: allowed.add(10032)  # Same exemption as the existing stationary diagnostic only.
        if codes-allowed:
            raise RuntimeError("控制器当前仍有运动检查未允许的错误码：%s" % sorted(codes-allowed))

    def stopped(self):
        from FirstAutoTestV8.table_api import get_control_state,control_state_is_idle
        status = self._status()
        self._safe(status)
        velocity = status.get("agvSpeed") or {}
        return (status.get("movement") in (0,False,"0")
                and abs(float(velocity.get("x",999))) <= .001
                and abs(float(velocity.get("t",999))) <= .001
                and control_state_is_idle(get_control_state(self.ws)))

    def preflight(self, *, stationary=False):
        for _ in range(3):
            if not self.stopped(): raise RuntimeError("车辆未停稳或控制器仍有活动任务")
            time.sleep(.1)
        status = self._status()
        if status.get("inbuildmap") or status.get("statuCode") in (5,"5"):
            raise RuntimeError("已有建图进行中，禁止启动新的运动或地图任务")

    def current(self):
        if not sync.enabled(self.cfg): return self.client.get_current_map()
        code = int(self._status().get("statuCode",-1))
        if code in (5,6):
            data = self._planar_snapshot()
            if int(self._status().get("statuCode",-1)) != code:
                raise RuntimeError("读取位姿时控制器模式发生变化")
            data.update(localization_dimension="3d" if code == 6 else "building3d",statuCode=code)
            return data
        if code == 2:
            data = self.client.get_current_map()
            p = data["pose"]
            data["pose2d"] = pose2((p["x"],p["y"],p["t"]))
            self._sample_no=getattr(self,"_sample_no",0)+1
            data.update(received_at=sync.now(),sample_seq=self._sample_no)
            return data
        return dict(name=None,localization_dimension="transition",statuCode=code)

    def pre_align(self):
        if self.stationary: raise RuntimeError("原地测试不能预对齐或移动货叉")
        from FirstAutoTestV8.config import CONFIG
        from FirstAutoTestV8.scan_backend import preflight as scan_backend_preflight
        scan_backend_preflight(CONFIG)
        from FirstAutoTestV8.main import _pre_align_dynamic_mapping_start
        with self.log.capture():
            _pre_align_dynamic_mapping_start(self.ws,self.mapping_config,self.log,websocket_url=self.cfg["websocket_url"])

    def prepare_mapping(self):
        from FirstAutoTestV8.workflows.dynamic_single_box import DynamicSingleBoxState
        self.attach(self.s)
        self.life._transition(DynamicSingleBoxState.GLOBAL_READY)
        self.life._allow_stale_route_timeout = True  # preflight already confirmed idle control state.

    def reserve_map(self):
        from DynamicMapping3D.session import local_map_name
        name = local_map_name(self.s.batch_id)
        if name in self.client.get_all_maps() or name in self.client.get_projection_maps():
            raise RuntimeError("本批次地图名称已存在，禁止覆盖")
        self.life.reserved_name = name
        return name

    def start_mapping(self, *, stationary=False):
        self._mapping_intended = True
        with self.log.capture():
            self.life.start_mapping(recorder=self.log,stationary_test=stationary)
        time.sleep(float(self.mapping_config.get("mapping_start_settle_s",1)))

    def mapping_pose(self):
        if self._status().get("statuCode") not in (5,"5"):
            raise RuntimeError("读取局部S时未确认三维建图模式")
        return self._planar_snapshot()["pose2d"] if sync.enabled(self.cfg) else self.client.snapshot()["pose6d"]

    def mapping_leg(self, name, direction):
        if self.stationary: raise RuntimeError("原地测试禁止运动")
        from FirstAutoTestV8.workflows.mapping_wheel import WheelMappingController
        if self.wheel is None:
            self.wheel = WheelMappingController(self.ws,self.mapping_config,recorder=self.log,
                                                scan_url=self.cfg["websocket_url"])
        with self.log.capture(): self.wheel.run_segment(name,direction=direction)

    def finish_mapping(self):
        with self.log.capture(): self.life.finish_mapping(recorder=self.log)
        self._mapping_intended = False
        return self.life.context.temp_localization_pose_3d

    def switch_local(self, end_pose):
        if sync.enabled(self.cfg):
            sync.get_transform(self.s)
            self._assert_same_e()
            self._switch_planar(self.s.local_map,"3d",end_pose)
            return
        self.attach(self.s)
        self.life.context.temp_localization_pose_3d = end_pose
        with self.log.capture(): self.life.switch_to_local(recorder=self.log)

    def _camera(self):
        mode = self.cfg["pickup_mode"]
        if mode not in ("camera", "ok_only"): return
        if self.stationary: raise RuntimeError("原地测试不初始化交接ROS")
        if getattr(self,"_ros",None) is not None: return
        if mode == "ok_only": self._handoff_pose(first=True)
        import rclpy
        from std_msgs.msg import String
        from FirstAutoTestV8 import runtime
        from FirstAutoTestV8.config import CONFIG
        rclpy.init()
        self._ros = rclpy
        runtime.ros_node = rclpy.create_node("dynamic_mapping_3d_handshake")
        runtime.laser_publisher = runtime.ros_node.create_publisher(String,CONFIG["navigation_status_topic"],10)
        if mode == "ok_only":
            from .handoff import OkOnlyHandshake
            self._handoff = OkOnlyHandshake(runtime,self.s,self.cfg,self.log,check_pose=self._handoff_pose,
                                            timeout_s=CONFIG.get("turnaround_confirmation_timeout",210.))
            callback = self._handoff.receive
            runtime.camera_subscription = None
        else:
            from FirstAutoTestV8.main import handle_camera_pose_message,handle_navigation_status_message
            runtime.camera_subscription = runtime.ros_node.create_subscription(
                String,CONFIG["camera_pose_topic"],handle_camera_pose_message,10)
            callback = handle_navigation_status_message
        runtime.navigation_status_subscription = runtime.ros_node.create_subscription(
            String,CONFIG["navigation_status_topic"],callback,10)

    def _handoff_pose(self, *, first=False):
        if self.s.stationary or self.s.phase != "WORKING" or not self.stopped():
            raise RuntimeError("交接前后必须停稳且处于本批次六箱作业阶段")
        if sync.enabled(self.cfg):
            sync.get_transform(self.s)
            if first: self._wait_planar(self.s.local_map,"3d",self.s.local_e)
        current = self.current()
        if current.get("name") != self.s.local_map or current.get("localization_dimension") != "3d":
            raise RuntimeError("交接时未确认本批次局部地图定位")
        value = pose2(current["pose2d"]) if sync.enabled(self.cfg) else planar(current["pose6d"])
        if first and not inside(value,pose2(self.s.local_e) if sync.enabled(self.cfg) else planar(self.s.local_e),self.cfg):
            raise RuntimeError("首箱交接前已离开初始化E位置")
        self._verify_route_pose(dict(pose2d=value))
        return value

    def _strict_six_pose(self, workflow, ws, context, fallback=None):
        # The legacy loop accepts a fallback. This independent mode requires a
        # fresh actual read after every handoff, never the historical E/start.
        actual = pose2(workflow._pose_tuple(workflow._read_pose_with_context(ws,context)))
        current = self.current()
        if current.get("name") != self.s.local_map or current.get("localization_dimension") != "3d":
            raise RuntimeError("六箱实时位姿不属于本批次局部地图")
        local = pose2(current["pose2d"]) if sync.enabled(self.cfg) else planar(current["pose6d"])
        if not inside(actual,local,self.cfg) or not self.stopped():
            raise RuntimeError("六箱实时0x100与局部位姿不一致或车辆未停稳")
        return actual

    def run_six(self):
        if self.stationary: raise RuntimeError("原地测试禁止货叉和六箱动作")
        from FirstAutoTestV8.config import CONFIG
        from FirstAutoTestV8.scan_backend import preflight as scan_backend_preflight
        scan_backend_preflight(CONFIG)
        from FirstAutoTestV8.main import ensure_fork_lowered_before_scan,scan_carriage
        from FirstAutoTestV8.workflows.turnaround import run, prepare_placement_tasks
        if self.cfg["pickup_mode"] == "ok_only":
            from .handoff import bind_six_runner
            self._camera()
            run = bind_six_runner(run,wait_ok=self._handoff.wait,read_actual_pose=self._strict_six_pose)
        else:
            self._camera()
        with self.log.capture():
            if sync.enabled(self.cfg):
                from FirstAutoTestV8.core.models import CarriageScanResult
                sync.get_transform(self.s)
                items = self.s.coordinate_sync["local_items"]
                dims = items["scan/dimensions"]["value"]
                actual = self.current()
                if actual.get("name") != self.s.local_map or actual.get("localization_dimension") != "3d":
                    raise RuntimeError("六箱启动前地图身份不匹配")
                self._verify_route_pose(actual)
                scan = CarriageScanResult(point_20=items["scan/base20"]["value"],
                         carriage_length=dims["length"],carriage_width=dims["width"],
                         carriage_angle=items["scan/carriage_yaw"]["value"],scan_pose=actual["pose2d"],
                         front_left=items["scan/corner/front_left"]["value"])
            else:
                ensure_fork_lowered_before_scan(self.ws)
                scan = scan_carriage(self.ws)
            from FirstAutoTestV8 import runtime
            diagnostics = (self.s.coordinate_sync["scan_global"].get("diagnostics")
                           if sync.enabled(self.cfg) else runtime.carriage_model_diagnostics)
            from FirstAutoTestV8.config import CONFIG
            from FirstAutoTestV8.core.carriage_axis import planning_yaw
            tasks = prepare_placement_tasks(scan, diagnostics=diagnostics)
            if sync.enabled(self.cfg):
                from FirstAutoTestV8.config import CONFIG
                signature=self.s.coordinate_sync["scan_global"].get("geometry_signature")
                if signature != sync.geometry_signature(CONFIG):
                    raise RuntimeError("建图后箱位布局或路线几何配置已改变，禁止混用旧扫描快照")
                for task in tasks:
                    expected = pose2(items["scan/box20/"+str(task.box_index)]["value"])
                    actual = pose2(task.point_20)
                    if math.dist(expected[:2], actual[:2]) > 1e-5 or abs((expected[2]-actual[2]+math.pi)%(2*math.pi)-math.pi) > 1e-5:
                        raise RuntimeError('局部车厢点位与全局扫描转换不一致，禁止执行')
            self._route_owned = True
            result = run(self.ws,tasks,start_pose=scan.scan_pose,timeout=self.cfg["route_timeout_s"],
                         recorder=self.log,carriage_yaw=planning_yaw(scan, CONFIG, diagnostics),dynamic_batch=True,placement_prepared=True,
                         confirmation_mode=("camera_turnaround" if self.cfg["pickup_mode"] == "ok_only"
                                            else self.cfg["pickup_mode"]+"_turnaround"))
        self._route_owned = False
        return result

    def route(self, start, target, *, curve):
        if self.stationary: raise RuntimeError("原地测试禁止路线运动")
        from FirstAutoTestV8.config import FORK_DOWN_HEIGHT
        from FirstAutoTestV8.control.route_builder import build_route,add_node_speed
        from FirstAutoTestV8.route_control import set_dynamic_mapping_parameters,start_route
        from FirstAutoTestV8.table_api import read_float_from_table
        from FirstAutoTestV8.workflow import wait_for_route_stop
        self.preflight()
        current = self.current()
        if current.get("name") != self.s.local_map or current.get("localization_dimension") != "3d":
            raise RuntimeError("返程路线必须在本批局部三维地图运行")
        if sync.enabled(self.cfg): self._verify_route_pose(current)
        # route_type is attached to its START node, not its destination.
        route = build_route([(2,pose(start),2 if curve else 0),(58 if curve else 59,pose(target),0)],
                            fork_height=FORK_DOWN_HEIGHT,verbose=False)
        speed = float(self.cfg["return_speed_m_s"])
        route = add_node_speed(route,speed)
        with self.log.capture():
            profile = set_dynamic_mapping_parameters(self.ws,speed=speed)
            expected = profile.as_table_values()
            actual = {address:read_float_from_table(self.ws,address) for address in expected}
            if any(not math.isfinite(actual[a]) or abs(actual[a]-v)>1e-4 for a,v in expected.items()):
                raise RuntimeError("返程运动参数回读不一致，未启动路线")
            self.log.record_event("dm3d_return_parameters",requested=expected,readback=actual,node_speed=speed)
            self._route_owned = True
            token = self.log.start_route(None,"dm3d_return","动态2→P" if curve else "P→局部S",route_writes=route)
            try:
                start_route(self.ws,route)
                wait_for_route_stop(self.ws,self.cfg["route_timeout_s"],"no_radar",False,False)
            except BaseException:
                self.log.finish_route(token,status="failed")
                raise
            self.log.finish_route(token)
        self._route_owned = False

    def restore_global(self):
        if sync.enabled(self.cfg):
            transform = sync.get_transform(self.s)
            current = self.current()
            if (current.get("name") != self.s.local_map or current.get("localization_dimension") != "3d"
                    or not self.stopped() or not inside(current["pose2d"],self.s.local_s,self.cfg)):
                raise RuntimeError("设备层未确认最终S_L，禁止写回全局位置")
            target = transform.inverse().transform_pose(current["pose2d"])
            self.s.coordinate_sync["restore_target"] = target
            self.s.save(self.cfg["session"])
            self._switch_planar(self.s.global_map,self.s.global_mode,target)
            self.confirm_global()
            return
        current = self.current()
        if (current.get("name") != self.s.local_map or current.get("localization_dimension") != "3d"
                or not self.s.local_s or not self.stopped()
                or not inside(planar(current["pose6d"]),planar(self.s.local_s),self.cfg)):
            raise RuntimeError("设备层复核未回到局部S，禁止全局初始化")
        self.attach(self.s)
        self.life.restore_allowed = True
        with self.log.capture(): self.life.switch_to_global(recorder=self.log)
        self.confirm_global()

    def confirm_global(self):
        current = self.current()
        if current.get("name") != self.s.global_map or current.get("localization_dimension") != self.s.global_mode:
            raise RuntimeError("原全局地图或定位模式未确认恢复")
        if sync.enabled(self.cfg):
            sync.get_transform(self.s)
            target = self.s.coordinate_sync.get("restore_target")
            if target is None: raise RuntimeError("缺少本批次实时反算的全局初值")
            self._wait_planar(self.s.global_map,self.s.global_mode,target)
            return
        if self.s.global_mode == "3d":
            actual = pose(current["pose6d"],6)
            if any(abs(a-b)>.05 if i<3 else abs((a-b+math.pi)%(2*math.pi)-math.pi)>(math.radians(self.cfg["yaw_tolerance_deg"]) if i==5 else .05)
                   for i,(a,b) in enumerate(zip(actual,self.s.global_s_3d))):
                raise RuntimeError("原全局六维位姿未确认恢复")
        else:
            p = current["pose"]
            if not inside((p["x"],p["y"],p["t"]),self.s.global_s,self.cfg):
                raise RuntimeError("原全局平面位姿未确认恢复")
        if not self.stopped(): raise RuntimeError("删除地图前车辆未确认停车")

    def delete_map(self):
        self.confirm_global()
        from DynamicMapping3D.session import matches_local_map
        if not matches_local_map(self.s.local_map, self.s.batch_id):
            raise RuntimeError("地图名称与本批次不匹配")
        self.client.delete_map(self.s.local_map)

    def stop_owned_activity(self, *, stationary=False):
        if self.wheel is not None:
            self.wheel.stop()  # Does not create a connection if the library already closed it.
        if self._route_owned and not stationary:
            self.client._request({"cmd":"clearTask"},"clearTask")
            self._route_owned = False
        if self._mapping_intended and self._status().get("statuCode") in (5,"5"):
            self.client.end_mapping()
            self.life._mapping_active = False
            self._mapping_intended = False

    def close(self):
        if self._ros is not None:
            from FirstAutoTestV8 import runtime
            if runtime.ros_node is not None: runtime.ros_node.destroy_node()
            runtime.ros_node = runtime.laser_publisher = None
            runtime.camera_subscription = runtime.navigation_status_subscription = None
            if self._ros.ok(): self._ros.shutdown()
        self._raw.close()

    def _planar_snapshot(self):
        """Read x/y/yaw without manufacturing the other three pose components.

        Receipt time/sequence do NOT prove upstream freshness or final frame.
        """
        import json
        import urllib.request
        reader = getattr(self.client,"snapshot_reader",None)
        if reader is not None:
            raw = reader()
        else:
            raw = None
            with urllib.request.urlopen(self.client.sse_url,timeout=3) as stream:
                deadline = time.monotonic()+4
                while time.monotonic() < deadline:
                    line = stream.readline(4*1024*1024)
                    if not line: raise ConnectionError("三维状态流已关闭")
                    if not line.startswith(b"data:"): continue
                    try: item = json.loads(line[5:])
                    except ValueError: continue
                    if isinstance(item,dict) and isinstance(item.get("location3d"),dict):
                        raw=item
                        break
        if not isinstance(raw,dict) or not isinstance(raw.get("mapName"),str) or not raw["mapName"].strip():
            raise RuntimeError("状态流缺少地图身份")
        p = raw.get("location3d")
        if not isinstance(p,dict): raise RuntimeError("状态流缺少位姿")
        value = pose2((p.get("x"),p.get("y"),p.get("yaw")))
        self._sample_no = getattr(self,"_sample_no",0)+1
        data = dict(name=raw["mapName"],pose2d=value,received_at=sync.now(),sample_seq=self._sample_no,
                    source="sse/location3d",source_time=raw.get("timestamp"),final_frame_verified=False)
        self.log.raw("PLANAR_OBSERVATION",data)
        return data

    def capture_global_scan(self):
        from FirstAutoTestV8.config import CONFIG
        from FirstAutoTestV8 import runtime
        from FirstAutoTestV8.main import ensure_fork_lowered_before_scan,scan_carriage
        from FirstAutoTestV8.workflows.turnaround import prepare_placement_tasks
        if self.stationary: raise RuntimeError("原地测试不扫描或降叉")
        if CONFIG.get("carriage_detection_mode") != "fixed_model":
            raise ValueError("同步扫描需要fixed_model")
        from FirstAutoTestV8.scan_backend import preflight as scan_backend_preflight
        scan_backend_preflight(CONFIG)
        self.preflight()
        before = self.current()
        with self.log.capture():
            ensure_fork_lowered_before_scan(self.ws)
            scan = scan_carriage(self.ws)
            result = sync.scan_snapshot(scan,runtime.carriage_model_diagnostics)
            tasks = prepare_placement_tasks(scan, diagnostics=runtime.carriage_model_diagnostics)
        after = self.current()
        if (after.get("name") != self.s.global_map or before.get("name") != self.s.global_map
                or after.get("localization_dimension") != self.s.global_mode or not self.stopped()):
            raise RuntimeError("全局扫描期间地图或停车状态变化")
        def xy(data):
            p=data.get("pose")
            return pose2(data["pose2d"]) if "pose2d" in data else pose2((p["x"],p["y"],p["t"]))
        for sample in (xy(before),xy(after),pose2(scan.scan_pose)):
            distance,angle=sync.residual(sample,self.s.global_s)
            if distance>self.cfg["anchor_position_span_m"] or angle>math.radians(self.cfg["anchor_yaw_span_deg"]):
                raise RuntimeError("全局扫描期间离开S，未开始建图")
        for task in tasks:
            result["items"]["scan/box20/"+str(task.box_index)]=dict(kind="pose",value=task.point_20)
        result["map_id"]=self.s.global_map
        result["geometry_signature"]=sync.geometry_signature(CONFIG)
        result["received_at"]=sync.now()
        return result

    def _wheel_sample(self):
        from FirstAutoTestV8.table_api import read_wheel_pose_from_ws
        return read_wheel_pose_from_ws(self.ws)

    def _verify_route_pose(self,current):
        from FirstAutoTestV8.table_api import read_car_pose_from_ws
        value=read_car_pose_from_ws(self.ws,context="独立同步：路线位姿来源核对")
        actual=pose2((value["x"],value["y"],value["yaw"]))
        if not inside(actual,current["pose2d"],self.cfg):
            raise RuntimeError("路线0x100与局部定位状态流不一致，禁止下发路线")
        self.log.record_event("dm3d_route_pose_sources_checked",table_pose=actual,sse_pose=current["pose2d"],
                              meaning="当前位置一致性检查，不证明整个地图精度")

    def _same_wheel(self, before, after):
        a=pose2((before["x"],before["y"],before["yaw"]))
        b=pose2((after["x"],after["y"],after["yaw"]))
        distance,angle=sync.residual(a,b)
        return (after["received_at"]>=before["received_at"]
                and distance<=self.cfg["anchor_position_span_m"]
                and angle<=math.radians(self.cfg["anchor_yaw_span_deg"]))

    def _command(self,payload):
        response=self.client._request(payload,payload["cmd"])
        if response.get("data") is False: raise RuntimeError("控制器未接受命令："+payload["cmd"])
        return response

    def finish_mapping_synced(self):
        """Owned save sequence. Never calls old E collection or initialization."""
        record=self.s.coordinate_sync
        before=self._wheel_sample()
        record["e_motion_guard"]=before
        self.s.save(self.cfg["session"])
        if not self.stopped(): raise RuntimeError("保存E前车辆未停车")
        name=self.s.local_map
        if name in self.client.get_all_maps() or name in self.client.get_projection_maps():
            raise RuntimeError("本批次地图已存在，禁止覆盖")
        self._command(dict(cmd="saveMap3d",mapName=name))
        self._save_wait(lambda:name in self.client.get_all_maps(),"三维地图列表")
        self._command(dict(cmd="save2dProjection",data=dict(mapName=name)))
        def projection():
            if name not in self.client.get_projection_maps(): return False
            data=self.client.get_map_data(name).get("data")
            return isinstance(data,dict) and self.life._map_name(data)==name
        self._save_wait(projection,"最终二维投影")
        if sync.frame_policy(record) == "start_origin":
            try:
                observation=self._saved_e_observation()
            except (TimeoutError,RuntimeError,ValueError,ConnectionError,OSError) as exc:
                # A saved map must be left intact and mapping stopped even if
                # its final E cannot be sampled. Resolve then returns wait/3.
                observation=dict(phase="post_save_before_stop",source="sse/location3d",
                                 received_at=sync.now(),error=str(exc),stable_samples=[])
        else:
            observation=self._planar_snapshot()
            observation=dict(observation,pose=observation["pose2d"],phase="post_save_before_stop",
                             meaning="候选观测，W/L归属尚未确认")
        # Persist the candidate even if stopBuild subsequently fails.
        sync.capture_candidate(record,record["E_W"],observation,
                               motion_unchanged=self.stopped() and self._same_wheel(before,self._wheel_sample()))
        self.s.save(self.cfg["session"])
        self.client.end_mapping()
        self.life._mapping_active=False
        self._mapping_intended=False
        unchanged=self.stopped() and self._same_wheel(before,self._wheel_sample())
        return observation,unchanged

    def _saved_e_observation(self):
        samples=[]
        deadline=time.monotonic()+self.cfg["anchor_timeout_s"]
        while time.monotonic()<deadline:
            if not self.stopped() or int(self._status().get("statuCode",-1)) != 5:
                raise RuntimeError("保存后采集E时车辆未停稳或已离开建图模式")
            sample=self._planar_snapshot()
            if samples and (sample["name"] != samples[-1]["name"]
                            or sample["sample_seq"] <= samples[-1]["sample_seq"]):
                samples=[]
            samples.append(sample)
            samples=samples[-self.cfg["stable_samples"]:]
            if len(samples)>=self.cfg["stable_samples"]:
                last=samples[-1]
                if all(sync.residual(s["pose2d"],last["pose2d"])[0]<=self.cfg["anchor_position_span_m"]
                       and sync.residual(s["pose2d"],last["pose2d"])[1]<=math.radians(self.cfg["anchor_yaw_span_deg"])
                       for s in samples):
                    return dict(last,pose=last["pose2d"],phase="post_save_before_stop",
                                stable_samples=copy.deepcopy(samples),
                                meaning="按S原点保持约定采用，控制器最终坐标语义未独立验证")
            time.sleep(self.cfg["sample_interval_s"])
        raise TimeoutError("保存完成后E读数未稳定")

    def _save_wait(self,check,label):
        from FirstAutoTestV8.transport.map_client import MapResponseError
        deadline=time.monotonic()+float(self.mapping_config.get("map_save_timeout_s",60))
        while time.monotonic()<deadline:
            try:
                if check(): return
            except MapResponseError as exc:
                if exc.response.get("code") not in (-1,"-1") or not any(t in str(exc.response.get("data","")).lower() for t in ("找不到地图","not found")):
                    raise
            time.sleep(float(self.mapping_config.get("map_save_poll_s",.5)))
        raise TimeoutError("地图保存确认超时："+label)

    def _assert_same_e(self):
        record=self.s.coordinate_sync
        if record.get("e_motion_guard") is None or not self.stopped():
            raise sync.WaitingForFrame("缺少E连续性记录或车辆未停稳，不能采用旧E初值")
        if not self._same_wheel(record["e_motion_guard"],self._wheel_sample()):
            raise sync.WaitingForFrame("车辆已离开保存时E，或里程发生重置；不能使用旧E初始化")

    def _switch_planar(self,name,dimension,target):
        target=pose2(target)
        if not self.stopped(): raise RuntimeError("地图切换前车辆未停车")
        if dimension == "2d":
            self.client.switch_to_2d(name,target)
        elif dimension == "3d":
            self.client.expected_localization_dimension="3d"
            if int(self._status().get("statuCode",-1)) == 6:
                self._command(dict(cmd="switchMap3d",data=dict(mapName=name,x=target[0],y=target[1],yaw=target[2])))
            else:
                self._command(dict(cmd="startLocation3d",mapName=name))
        else: raise ValueError("定位模式无效")
        self._wait_planar(name,dimension,None)
        if dimension == "3d":
            self._command(dict(cmd="initPos3d",data=dict(x=target[0],y=target[1],yaw=target[2])))
        else:
            self._command(dict(cmd="initPos",data=dict(mapName=name,x=target[0],y=target[1],t=target[2])))
        self._wait_planar(name,dimension,target)

    def _wait_planar(self,name,dimension,target):
        deadline=time.monotonic()+float(self.mapping_config.get("localization_timeout_s",30))
        samples=[];last=None;last_seq=-1
        while time.monotonic()<deadline:
            try:
                current=self.current()
                valid=current.get("name")==name and current.get("localization_dimension")==dimension
                p=current.get("pose2d")
                if valid and target is None: return current
                seq=current.get("sample_seq")
                valid=(valid and isinstance(seq,int) and seq>last_seq
                       and p is not None and inside(p,target,self.cfg) and self.stopped())
                if valid:
                    last_seq=seq
                    samples.append(dict(pose=pose2(p),received_at=current.get("received_at",sync.now())))
                    samples=samples[-self.cfg["stable_samples"]:]
                    if len(samples)>=self.cfg["stable_samples"]:
                        distance=max(sync.residual(s["pose"],samples[0]["pose"])[0] for s in samples)
                        angle=max(sync.residual(s["pose"],samples[0]["pose"])[1] for s in samples)
                        if distance<=self.cfg["anchor_position_span_m"] and angle<=math.radians(self.cfg["anchor_yaw_span_deg"]):
                            self.log.record_event("dm3d_planar_localized",map_name=name,dimension=dimension,
                                                  target=target,samples=samples,actual_accuracy="未独立验证")
                            return current
                else: samples=[]
                last=current
            except Exception as exc:
                samples=[];last=str(exc)
            time.sleep(self.cfg["sample_interval_s"])
        raise TimeoutError("地图身份或平面定位未稳定：%s；%r"%(name,last))
