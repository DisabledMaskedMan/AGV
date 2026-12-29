"""单箱动态车厢地图工作流。

地图生命周期和车辆动作通过回调解耦，便于离线测试地图协议，也避免把地图
切换逻辑散落到现有六箱流程中。
"""

from __future__ import annotations

import time
import uuid
import math
import json
from websocket import WebSocketTimeoutException
from dataclasses import dataclass, field
from enum import Enum

from ..config import CONFIG
from ..control.entry_voice import entry_warning
from ..transport.map_client import MapClient, MapResponseError
from ..transport.map3d_client import Map3DClient, pose6
from ..table_api import control_state_is_idle, get_agv_status, get_control_state


class DynamicSingleBoxState(str, Enum):
    GLOBAL_READY = "GLOBAL_READY"
    MAPPING_STARTED = "MAPPING_STARTED"
    MAPPING_ROUTE_IN = "MAPPING_ROUTE_IN"
    MAPPING_ROUTE_OUT = "MAPPING_ROUTE_OUT"
    MAP_SAVED = "MAP_SAVED"
    MAP_SWITCHED = "MAP_SWITCHED"
    LOCALIZED = "LOCALIZED"
    CARRIAGE_SCANNED = "CARRIAGE_SCANNED"
    BOX_PICKUP_CONFIRMED = "BOX_PICKUP_CONFIRMED"
    BOX_LOADED = "BOX_LOADED"
    BOX_EXITED = "BOX_EXITED"
    GLOBAL_MAP_RESTORED = "GLOBAL_MAP_RESTORED"
    TEMP_MAP_DELETED = "TEMP_MAP_DELETED"
    COMPLETED = "COMPLETED"
    FAILED = "FAILED"


@dataclass
class DynamicSingleBoxContext:
    global_map_name: str | None = None
    global_start_pose: tuple[float, float, float] | None = None
    start_yaw: float | None = None
    temp_map_name: str | None = None
    current_map_name: str | None = None
    local_work_start_pose: tuple[float, float, float] | None = None
    state: DynamicSingleBoxState = DynamicSingleBoxState.GLOBAL_READY
    state_history: list[str] = field(default_factory=lambda: [DynamicSingleBoxState.GLOBAL_READY.value])
    last_error: str | None = None
    boxes_completed: int = 0
    mapping_dimension: str = "2d"
    global_localization_dimension: str = "2d"
    global_start_pose_3d: tuple | None = None
    temp_localization_pose_3d: tuple | None = None


class DynamicSingleBoxWorkflow:
    """执行一次建图、单箱作业和地图清理闭环。"""

    def __init__(self, websocket, *, map_client=None, config=None, sleep=time.sleep):
        self.ws = websocket
        self.config = dict((config or CONFIG).get("dynamic_single_box", {}) or {})
        self.map_client = map_client or MapClient(websocket)
        self._sleep = sleep
        self.context = DynamicSingleBoxContext()
        self._mapping_active = False
        self._allow_stale_route_timeout = False
        self._motion_callbacks_started = False
        self._needs_global_restore = False
        self.context.mapping_dimension = "3d" if isinstance(self.map_client, Map3DClient) else "2d"

    @property
    def is_3d(self):
        return self.context.mapping_dimension == "3d"

    def _transition(self, state):
        self.context.state = DynamicSingleBoxState(state)
        self.context.state_history.append(self.context.state.value)

    def _event(self, recorder, name, **payload):
        if recorder is not None and hasattr(recorder, "record_event"):
            recorder.record_event(name, phase="dynamic_single_box", **payload)

    @staticmethod
    def _pose(value):
        values = tuple(float(item) for item in value)
        if len(values) != 3:
            raise ValueError("动态单箱位姿必须是(x,y,yaw)")
        return values

    def _new_temp_name(self):
        prefix = str(self.config.get("temp_map_prefix", "single_carriage")).strip()
        if not prefix:
            prefix = "single_carriage"
        existing = {str(value) for value in (self.map_client.get_all_maps() or [])}
        for _ in range(10):
            name = f"{prefix}_{time.strftime('%Y%m%d_%H%M%S')}_{uuid.uuid4().hex[:6]}"
            if name not in existing:
                return name
        raise RuntimeError("无法生成唯一临时地图名")

    @staticmethod
    def _map_name(data):
        """读取不同控制器固件使用的当前地图名称字段。"""
        if not isinstance(data, dict):
            return None
        for key in ("name", "mapName", "mapname", "map_name"):
            value = data.get(key)
            if value not in (None, ""):
                return value
        return None

    def _wait_map(self, map_name, *, timeout=None, expected_pose=None):
        timeout = float(
            self.config.get("localization_timeout_s", 30.0)
            if timeout is None else timeout
        )
        stable_needed = int(self.config.get("localization_stable_samples", 2))
        deadline = time.monotonic() + timeout
        stable = 0
        last = None
        while time.monotonic() < deadline:
            data = self.map_client.get_current_map()
            current = self._map_name(data)
            if str(current) == str(map_name):
                if self.is_3d and data.get("localization_dimension") != self.map_client.expected_localization_dimension:
                    stable = 0
                    self._sleep(.2)
                    continue
                if expected_pose is not None:
                    if len(expected_pose) == 6:
                        actual = data.get("pose6d")
                        if actual is None or any(abs(a-b) > .05 if i < 3 else
                                abs((a-b+math.pi) % (2*math.pi)-math.pi) > .05
                                for i,(a,b) in enumerate(zip(actual,expected_pose))):
                            stable = 0
                            self._sleep(.2)
                            continue
                    pose = data.get("pose") if isinstance(data.get("pose"), dict) else data
                    keys = ("x", "y", "t")
                    if not all(key in pose for key in keys):
                        keys = ("x", "y", "yaw")
                    if all(key in pose for key in keys):
                        actual = (float(pose[key]) for key in keys)
                        target = tuple(float(value) for value in expected_pose)
                        if len(target) == 3 and any(abs(a - b) > 0.05 for a, b in zip(actual, target)):
                            stable = 0
                            self._sleep(0.1)
                            continue
                stable += 1
                last = data
                if stable >= stable_needed:
                    self.context.current_map_name = str(map_name)
                    return data
            else:
                stable = 0
            self._sleep(0.1)
        raise TimeoutError(f"等待地图切换到{map_name}超时，最后数据={last}")

    def prepare(self, global_start_pose, *, global_map_name=None, recorder=None):
        current = self.map_client.get_current_map()
        detected_name = self._map_name(current)
        configured_name = self.config.get("global_map_name") or global_map_name
        name = str(configured_name or detected_name or "").strip()
        if not name:
            raise RuntimeError("无法确定当前全局地图名")
        if configured_name and detected_name and str(detected_name) != name:
            raise RuntimeError(f"当前地图{detected_name}与配置全局地图{name}不一致")
        pose = self._pose(global_start_pose)
        if self.is_3d:
            dimension = current.get("localization_dimension")
            if dimension not in ("2d", "3d"):
                raise RuntimeError("开始建图前未确认有效的全局定位模式")
            self.context.global_localization_dimension = dimension
            if dimension == "3d":
                self.context.global_start_pose_3d = pose6(current["pose6d"])
                p = self.context.global_start_pose_3d
                pose = (p[0],p[1],p[5])
            else:
                p = current["pose"]
                pose = (float(p["x"]),float(p["y"]),float(p["t"]))
        self.context.global_map_name = name
        self.context.global_start_pose = pose
        self.context.start_yaw = pose[2]
        self.context.current_map_name = name
        self._event(recorder, "dynamic_map_ready", map_name=name, pose=pose)
        return self.context

    def start_mapping(self, *, recorder=None, stationary_test=False):
        if self.context.state != DynamicSingleBoxState.GLOBAL_READY:
            raise RuntimeError(f"不能从{self.context.state.value}开始建图")
        self.context.temp_map_name = self._new_temp_name()
        response = self.map_client.start_mapping()
        self._mapping_active = True
        self._needs_global_restore = self.is_3d
        self._transition(DynamicSingleBoxState.MAPPING_STARTED)
        self._event(
            recorder, "mapping_started", temp_map_name=self.context.temp_map_name,
            response=response,
        )
        # 离线地图协议测试可以注入不含控制器连接的占位 websocket。
        if not hasattr(self.ws, "send"):
            return
        timeout = float(self.config.get("mapping_start_timeout_s", 10.0))
        deadline = time.monotonic() + timeout
        last_status = None
        while time.monotonic() < deadline:
            status = get_agv_status(self.ws)
            last_status = status
            errors = status.get("errorcode", status.get("errcode"))
            if isinstance(errors, (list, tuple, set)):
                error_values = errors
            elif errors in (None, 0, "0", "", False):
                error_values = ()
            else:
                error_values = (errors,)
            error_codes = set()
            for value in error_values:
                try:
                    code = int(value)
                except (TypeError, ValueError):
                    continue
                if code:
                    error_codes.add(code)
            if stationary_test:
                speed = status.get("agvSpeed") or {}
                if (status.get("movement") not in (0, False, "0")
                        or abs(float(speed.get("x", 999))) > .001
                        or abs(float(speed.get("t", 999))) > .001
                        or any(status.get(key) for key in (
                            "emgstop", "emgStop", "wheellock", "wheelLock",
                            "issoftpause", "isSoftPause"))):
                    raise RuntimeError("Stationary mapping requires a stopped vehicle and clear safety state")
                if 10032 in error_codes:
                    self._event(recorder, "stationary_mapping_historical_motor_code_ignored",
                                error_codes=[10032])
            hard_errors = error_codes - ({60001, 10032, 20202} if stationary_test else {60001, 20202})
            if hard_errors:
                if hard_errors == {10060} and self._allow_stale_route_timeout:
                    self._event(
                        recorder, "mapping_stale_route_timeout_allowed",
                        status=status,
                        reason="controlState为空闲，无活动路线",
                    )
                    if not stationary_test:
                        print(
                            "[动态建图] buildAMap返回历史10060，但建图前已确认无活动路线，继续等待inbuildmap",
                            flush=True,
                        )
                else:
                    raise RuntimeError(
                        "buildAMap后控制器仍有错误码: %s；未发送建图速度，"
                        "请先在控制器侧清除故障后重试" % sorted(hard_errors)
                    )
            in_build_map = (status.get("statuCode") in (5, "5")) if self.is_3d else status.get("inbuildmap")
            if (
                in_build_map is True
                or in_build_map == 1
                or (isinstance(in_build_map, str)
                    and in_build_map.strip().lower() in ("true", "1", "yes"))
            ):
                self._event(recorder, "mapping_mode_confirmed", status=status)
                return
            self._sleep(0.2)
        raise TimeoutError(
            ("buildMap3d后未确认statuCode=5" if self.is_3d else "buildAMap后未确认inbuildmap=true")
            + f"，最后状态={last_status}"
        )

    def mapping_preflight(self, *, recorder=None, require_clean_timeout=False):
        """清理并检查上一条路线残留状态，避免带着10060开始建图。"""
        self._allow_stale_route_timeout = False
        timeout = float(self.config.get("mapping_preflight_timeout_s", 3.0))
        response = None
        if not hasattr(self.ws, "send"):
            self._event(recorder, "mapping_preflight_skipped", reason="offline fake websocket")
            return
        if hasattr(self.ws, "send"):
            from .mapping_wall import send_zero_velocity
            try:
                send_zero_velocity(self.config)
            except Exception as exc:
                self._event(recorder, "mapping_preflight_zero_velocity_failed",
                            message=str(exc))
        control_state = None
        try:
            control_state = get_control_state(self.ws, timeout=min(timeout, 3.0))
        except Exception as exc:
            self._event(recorder, "mapping_preflight_control_state_failed", message=str(exc))
        control_idle = control_state_is_idle(control_state)
        active_route = not control_idle if control_state is not None else True
        if (self.config.get("mapping_preflight_clear_task", True)
                and hasattr(self.ws, "send") and (active_route or require_clean_timeout)):
            self.ws.send(json.dumps({"cmd": "clearTask"}))
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                try:
                    self.ws.settimeout(max(0.05, deadline - time.monotonic()))
                    item = json.loads(self.ws.recv())
                except Exception:
                    continue
                if isinstance(item, dict) and item.get("cmd") in (
                    "clearTask_result", "clearTaskResult",
                ):
                    response = item
                    break
            try:
                refreshed_control_state = get_control_state(
                    self.ws, timeout=min(timeout, 3.0),
                )
                if refreshed_control_state is not None:
                    control_state = refreshed_control_state
                    control_idle = control_state_is_idle(control_state)
            except Exception as exc:
                self._event(
                    recorder, "mapping_preflight_control_state_refresh_failed",
                    message=str(exc),
                )
        elif self.config.get("mapping_preflight_clear_task", True):
            self._event(
                recorder, "mapping_preflight_clear_task_skipped",
                reason="controlState无活动路线",
                control_state=control_state,
            )
        self._event(recorder, "mapping_preflight_clear_task", response=response)

        # clearTask 在部分固件上先返回，再经过数秒才终止旧路线并清除
        # 10060；必须持续确认“停车 + 无旧错误”后才能开始建图。
        status = None
        last_status = None
        stable_samples = 0
        required_samples = int(self.config.get("mapping_preflight_stable_samples", 3))
        last_zero_velocity = time.monotonic() - 1.0
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.ws.send(json.dumps({"cmd": "getAgvStatus"}))
            try:
                self.ws.settimeout(max(0.05, deadline - time.monotonic()))
                item = json.loads(self.ws.recv())
            except Exception:
                continue
            if isinstance(item, dict) and item.get("cmd") == "agvStatus_result":
                status = item.get("data") or {}
                last_status = status
                errors = status.get("errorcode", status.get("errcode"))
                if not isinstance(errors, (list, tuple, set)):
                    errors = [] if errors in (None, 0, "0", "", False) else [errors]
                codes = {int(value) for value in errors if str(value).isdigit() and int(value) != 0}
                movement = status.get("movement")
                stale_timeout = 10060 in codes and control_idle and not require_clean_timeout
                accepted_codes = codes - ({60001, 10060} if stale_timeout else {60001})
                if stale_timeout:
                    self._allow_stale_route_timeout = True
                    self._event(
                        recorder, "mapping_preflight_stale_route_timeout",
                        status=status,
                        control_state=control_state,
                    )
                if not accepted_codes:
                    if (movement in (None, 0, False, "0") and
                            not status.get("issoftpause") and
                            not status.get("isSoftPause") and
                            not status.get("wheellock") and
                            not status.get("wheelLock") and
                            not status.get("emgstop") and
                            not status.get("emgStop")):
                        stable_samples += 1
                        if stable_samples >= required_samples:
                            break
                    else:
                        stable_samples = 0
                else:
                    stable_samples = 0
                if (movement not in (None, 0, False, "0") and
                        hasattr(self.ws, "send") and
                        time.monotonic() - last_zero_velocity >= 0.5):
                    try:
                        from .mapping_wall import send_zero_velocity
                        send_zero_velocity(self.config)
                        last_zero_velocity = time.monotonic()
                    except Exception as exc:
                        self._event(recorder, "mapping_preflight_zero_velocity_failed",
                                    message=str(exc))
                time.sleep(0.2)
        self._event(recorder, "mapping_preflight_status", status=status)
        if not isinstance(status, dict) or status is not last_status:
            raise RuntimeError("建图前无法确认控制器已停车")
        errors = status.get("errorcode", status.get("errcode"))
        final_codes = set()
        raw_errors = errors if isinstance(errors, (list, tuple, set)) else [errors]
        for value in raw_errors:
            try:
                code = int(value)
            except (TypeError, ValueError):
                continue
            if code:
                final_codes.add(code)
        allowed_final = {60001}
        if self._allow_stale_route_timeout:
            allowed_final.add(10060)
        if final_codes - allowed_final:
            raise RuntimeError(
                "建图前控制器仍有错误码 %r（clearTask未清除）；"
                "请在控制器界面清除故障或重启底盘后再试" % (errors,)
            )
        if status.get("movement") not in (None, 0, False, "0"):
            raise RuntimeError("建图前车辆仍在运动，已阻止下发路线")
        if status.get("issoftpause") or status.get("isSoftPause"):
            raise RuntimeError("建图前仍处于软急停，请现场解除后再试")
        if status.get("wheellock") or status.get("wheelLock"):
            raise RuntimeError("建图前车轮仍处于锁定状态")
        # 有些控制器只在 buildAMap 后才重新上报历史 10060。建图前已经
        # 确认路线控制器空闲且底盘安全时，允许这个历史码在 start_mapping
        # 阶段出现；真正的活动路线或其他安全错误不会进入这里。
        self._allow_stale_route_timeout = bool(control_idle)
        if self._allow_stale_route_timeout:
            self._event(
                recorder, "mapping_stale_route_timeout_allowed",
                status=status,
                control_state=control_state,
                reason="建图前确认无活动路线，允许buildAMap后的历史10060",
            )

    def finish_mapping(self, *, recorder=None):
        if not self._mapping_active:
            raise RuntimeError("当前没有进行中的建图")
        if self.is_3d:
            return self._finish_mapping_3d(recorder=recorder)
        temp_name = self.context.temp_map_name
        floor = str(self.config.get("floor", "1"))
        timeout = float(self.config.get("map_save_timeout_s", 60.0))
        period = float(self.config.get("map_save_poll_s", 0.5))
        if not all(math.isfinite(v) and v > 0 for v in (timeout, period)):
            raise ValueError("地图保存超时和轮询周期必须为有限正数")
        before = {str(name) for name in self.map_client.get_all_maps()}
        candidates = [str(temp_name)]
        if floor:
            candidates.append(str(temp_name) + "_" + floor)
        if before.intersection(candidates):
            raise RuntimeError("待保存的临时地图名称已存在，已阻止覆盖")
        request = {"cmd": "saveBuildMap", "mapName": str(temp_name), "floor": floor}
        self._event(recorder, "mapping_save_requested", request=request)
        try:
            response = self.map_client.save_mapping_map(temp_name, floor)
        except Exception as exc:
            self._event(recorder, "mapping_save_failed", request=request,
                        response=getattr(self.map_client, "last_response", None), message=str(exc))
            raise
        self._event(recorder, "mapping_save_response", request=request, response=response)
        deadline = time.monotonic() + timeout
        last_error = None
        names = []
        resolved = None
        while time.monotonic() < deadline:
            try:
                names = [str(name) for name in self.map_client.get_all_maps()]
                visible = [name for name in candidates if name in names]
                if len(visible) > 1:
                    raise RuntimeError("保存出现多个候选临时地图，不能自动选择")
                if visible:
                    actual = visible[0]
                    saved = self.map_client.get_map_data(actual)
                    data = saved.get("data")
                    if not isinstance(data, dict) or self._map_name(data) != actual:
                        raise RuntimeError("保存地图返回空数据或名称不匹配")
                    resolved = actual
                    break
            except MapResponseError as exc:
                message = str(exc.response.get("data", ""))
                if exc.response.get("code") not in (-1, "-1") or not any(
                        text in message.lower() for text in ("找不到地图", "not found")):
                    self._event(recorder, "mapping_save_verify_failed", response=exc.response)
                    raise
                last_error = exc.response
            except (TimeoutError, OSError, WebSocketTimeoutException) as exc:
                last_error = str(exc)
            self._event(recorder, "mapping_save_waiting", temp_map_name=temp_name,
                        visible_candidates=[n for n in candidates if n in names], last_error=last_error)
            self._sleep(min(period, max(0.0, deadline - time.monotonic())))
        if resolved is None:
            self._event(recorder, "mapping_save_timeout", request=request, response=response,
                        maps=names, last_error=last_error)
            raise TimeoutError("临时地图保存未确认完成；请求=%r，保存响应=%r，地图列表=%r，最后错误=%r" %
                               (request, response, names, last_error))
        self.context.temp_map_name = resolved
        self._event(recorder, "mapping_save_verified", requested_name=temp_name, actual_name=resolved)
        self.map_client.end_mapping()
        self._mapping_active = False
        self._transition(DynamicSingleBoxState.MAP_SAVED)
        self._event(recorder, "mapping_saved", temp_map_name=resolved)

    def _finish_mapping_3d(self, *, recorder=None):
        name = self.context.temp_map_name
        timeout = float(self.config.get("map_save_timeout_s", 60))
        period = float(self.config.get("map_save_poll_s", .5))
        if not all(math.isfinite(v) and v > 0 for v in (timeout,period)):
            raise ValueError("Invalid 3D save wait settings")
        if name in self.map_client.get_all_maps() or name in self.map_client.get_projection_maps():
            raise RuntimeError("3D map/projection already exists; refusing overwrite")
        def wait_for(check, label):
            deadline = time.monotonic()+timeout
            last = None
            while time.monotonic()<deadline:
                try:
                    result = check()
                    if result:
                        return result
                except MapResponseError as exc:
                    message = str(exc.response.get("data", "")).lower()
                    if exc.response.get("code") not in (-1,"-1") or not any(
                            token in message for token in ("找不到地图", "not found")):
                        raise
                    last = str(exc)
                self._event(recorder,"mapping_save_waiting",dimension="3d",step=label,last_error=last)
                self._sleep(period)
            raise TimeoutError("3D map save confirmation timed out at %s: %s" % (label,last))
        self._event(recorder,"mapping_save_requested",request={"cmd":"saveMap3d","mapName":name})
        try:
            response = self.map_client.save_mapping_map(name)
        except Exception as exc:
            self._event(recorder,"mapping_save_failed",dimension="3d",
                        response=getattr(self.map_client,"last_response",None),message=str(exc))
            raise
        self._event(recorder,"mapping_save_response",dimension="3d",response=response)
        wait_for(lambda:name in self.map_client.get_all_maps(),"3D map list")
        response = self.map_client.save_projection(name)
        self._event(recorder,"mapping_projection_response",response=response,temp_map_name=name)
        def projection():
            if name not in self.map_client.get_projection_maps():
                return False
            data = self.map_client.get_map_data(name).get("data")
            if not isinstance(data,dict) or self._map_name(data)!=name:
                raise RuntimeError("3D projection is empty or has the wrong name")
            return data
        wait_for(projection,"2D projection readable")
        self.context.temp_localization_pose_3d = self.map_client.snapshot()["pose6d"]
        self.map_client.end_mapping()
        self._mapping_active = False
        self._transition(DynamicSingleBoxState.MAP_SAVED)
        self._event(recorder,"mapping_saved",dimension="3d",temp_map_name=name,
                    localization_pose_3d=self.context.temp_localization_pose_3d)

    def switch_to_local(self, *, recorder=None):
        temp_name = self.context.temp_map_name
        if not temp_name:
            raise RuntimeError("临时地图名为空，不能切换临时地图")
        target = self.context.temp_localization_pose_3d if self.is_3d else (0.,0.,0.)
        if target is None:
            raise RuntimeError("3D map lacks its saved localization pose")
        self.map_client.switch_map_fast(temp_name, target)
        # 命令已发出即把恢复目标记为临时图；即使状态轮询超时，异常恢复也会尝试回全局图。
        self.context.current_map_name = str(temp_name)
        self._wait_map(temp_name, timeout=self.config.get("map_switch_timeout_s", 30.0))
        self._transition(DynamicSingleBoxState.MAP_SWITCHED)
        self.map_client.init_position(temp_name, target)
        self._wait_map(temp_name, expected_pose=target)
        self._transition(DynamicSingleBoxState.LOCALIZED)
        self._event(recorder, "local_map_localized", map_name=temp_name, pose=target,
                    dimension=self.context.mapping_dimension)

    def switch_to_global(self, *, recorder=None):
        name = self.context.global_map_name
        pose = self.context.global_start_pose
        restoring_2d = self.is_3d and self.context.global_localization_dimension == "2d"
        if restoring_2d:
            self.map_client.switch_to_2d(name, pose)
        else:
            pose = self.context.global_start_pose_3d if self.is_3d else pose
            if pose is None:
                raise RuntimeError("3D global recovery lacks six-dimensional pose")
            self.map_client.switch_map_fast(name, pose)
        self._wait_map(name, timeout=self.config.get("map_switch_timeout_s", 30.0))
        if restoring_2d:
            self.map_client.init_2d_position(name, pose)
        else:
            self.map_client.init_position(name, pose)
        self._wait_map(name, expected_pose=pose)
        self.context.current_map_name = name
        self._transition(DynamicSingleBoxState.GLOBAL_MAP_RESTORED)
        self._needs_global_restore = False
        self._event(recorder, "global_map_restored", map_name=name, pose=pose)

    def delete_temp_map(self, *, recorder=None):
        if self.context.state != DynamicSingleBoxState.GLOBAL_MAP_RESTORED:
            raise RuntimeError("切回全局地图并确认后才能删除临时地图")
        current = self.map_client.get_current_map()
        current_name = self._map_name(current)
        if str(current_name) != str(self.context.global_map_name):
            raise RuntimeError(
                f"删除前当前地图不是全局地图: {current_name!r}"
            )
        temp_name = self.context.temp_map_name
        self.map_client.delete_map(temp_name)
        remaining = {str(value) for value in (self.map_client.get_all_maps() or [])}
        if str(temp_name) in remaining:
            raise RuntimeError(f"临时地图删除后仍存在: {temp_name}")
        self._transition(DynamicSingleBoxState.TEMP_MAP_DELETED)
        self._event(recorder, "temp_map_deleted", temp_map_name=temp_name)

    def recover(self, *, recorder=None):
        """异常时尽力结束建图并恢复全局图；原始异常由调用方继续抛出。"""
        if self._mapping_active:
            try:
                self.map_client.end_mapping()
            except Exception as exc:  # pragma: no cover - best effort path
                self._event(recorder, "mapping_end_failed", message=str(exc))
            self._mapping_active = False
        if self.is_3d and self._needs_global_restore:
            if self._motion_callbacks_started:
                self._event(recorder,"global_map_recovery_requires_manual_position",
                            message="Mapping motion failed before returning S; do not seed the original S pose")
                return
            try:
                self.switch_to_global(recorder=recorder)
            except Exception as exc:
                self._event(recorder,"global_map_recovery_failed",message=str(exc))
            return
        if (
            self.context.temp_map_name
            and self.context.global_map_name
            and self.context.current_map_name == self.context.temp_map_name
        ):
            try:
                self.switch_to_global(recorder=recorder)
            except Exception as exc:  # pragma: no cover - best effort path
                self._event(recorder, "global_map_recovery_failed", message=str(exc))

    def run(
        self,
        *,
        global_start_pose,
        mapping_route_in,
        mapping_route_out,
        execute_route,
        scan_carriage,
        execute_box,
        global_map_name=None,
        recorder=None,
    ):
        """执行闭环；动作函数签名为 ``callback(points, phase)`` 或相应单参。"""
        try:
            self.prepare(global_start_pose, global_map_name=global_map_name, recorder=recorder)
            self.start_mapping(recorder=recorder)
            self._transition(DynamicSingleBoxState.MAPPING_ROUTE_IN)
            execute_route(mapping_route_in, "mapping_route_in")
            self._transition(DynamicSingleBoxState.MAPPING_ROUTE_OUT)
            execute_route(mapping_route_out, "mapping_route_out")
            self.finish_mapping(recorder=recorder)
            self.switch_to_local(recorder=recorder)
            scan_result = scan_carriage()
            self._transition(DynamicSingleBoxState.CARRIAGE_SCANNED)
            self._event(recorder, "carriage_scanned", point_20=getattr(scan_result, "point_20", None))
            self._transition(DynamicSingleBoxState.BOX_PICKUP_CONFIRMED)
            execute_box(scan_result, self.context)
            self._transition(DynamicSingleBoxState.BOX_LOADED)
            self._transition(DynamicSingleBoxState.BOX_EXITED)
            self.switch_to_global(recorder=recorder)
            self.delete_temp_map(recorder=recorder)
            self._transition(DynamicSingleBoxState.COMPLETED)
            return self.context
        except Exception as exc:
            self.context.last_error = str(exc)
            self._transition(DynamicSingleBoxState.FAILED)
            self.recover(recorder=recorder)
            # 恢复动作可能短暂经过 GLOBAL_MAP_RESTORED；最终状态仍表示本次作业失败。
            self._transition(DynamicSingleBoxState.FAILED)
            raise


class DynamicMapBatchWorkflow(DynamicSingleBoxWorkflow):
    """六箱共享一张临时车厢地图的批次级状态机。

    继承地图协议和恢复逻辑，批次动作由入口注入，便于离线 fake 和现场
    分阶段调试。地图只在批次结束并确认全局图后才允许删除。
    """

    def _batch_config(self):
        return self.config

    def create_map(self, *, global_start_pose, global_map_name=None,
                   execute_forward, execute_backward, recorder=None, confirm_segment=None):
        self.prepare(global_start_pose, global_map_name=global_map_name, recorder=recorder)
        self.mapping_preflight(recorder=recorder)
        self.start_mapping(recorder=recorder)
        settle = float(self._batch_config().get("mapping_start_settle_s", 1.0))
        if settle > 0.0:
            self._sleep(settle)
        control_mode = str(self._batch_config().get(
            "mapping_control_mode", "wall_distance"
        )).lower()
        points = self._batch_config().get("mapping_points", {}) or {}
        def checkpoint(name, result):
            if not self._batch_config().get("mapping_confirm_segments", False):
                return
            self._event(recorder, "mapping_checkpoint", segment_name=name, result=result)
            message = "\n[分段验证] %s已停车，核对现场和日志后回车继续；Ctrl+C取消：" % name
            if confirm_segment is not None:
                confirm_segment(message)
            else:
                input(message)
        if control_mode == "wall_distance":
            # S->A只按实时雷达；回到S后单独停车，再倒车到C并返回。
            # 四段均不使用旧地图S/A/C坐标。
            legs = (
                (execute_forward, "mapping_s_to_a", "S->A"),
                (execute_backward, "mapping_a_to_s", "A->S"),
                (execute_backward, "mapping_s_to_c", "S->C"),
                (execute_forward, "mapping_c_to_s", "C->S"),
            )
            for execute, phase, label in legs:
                self._motion_callbacks_started = True
                state = (DynamicSingleBoxState.MAPPING_ROUTE_OUT
                         if phase in ("mapping_a_to_s", "mapping_s_to_c")
                         else DynamicSingleBoxState.MAPPING_ROUTE_IN)
                self._transition(state)
                print("[动态建图] 开始 %s；本段结束后确认停车" % label, flush=True)
                if phase == "mapping_s_to_a":
                    with entry_warning(self.ws):
                        result = execute([], phase)
                else:
                    result = execute([], phase)
                if phase in ("mapping_a_to_s", "mapping_c_to_s"):
                    self._motion_callbacks_started = False
                checkpoint(label, result)
            self._motion_callbacks_started = False
            print("[动态建图] 四段完成，开始保存临时地图", flush=True)
            self.finish_mapping(recorder=recorder)
            return self.context
        else:
            s = self._pose(points.get("S", global_start_pose))
            a = self._pose(points.get("A"))
            c = self._pose(points.get("C"))
        self._transition(DynamicSingleBoxState.MAPPING_ROUTE_IN)
        print("[动态建图] 开始 S->A 正向进库", flush=True)
        with entry_warning(self.ws):
            result = execute_forward([] if control_mode == "wall_distance" else [s, a],
                                     "mapping_s_to_a")
        checkpoint("S->A", result)
        self._transition(DynamicSingleBoxState.MAPPING_ROUTE_OUT)
        print("[动态建图] S->A 完成，开始 A->C 倒车出库", flush=True)
        result = execute_backward([] if control_mode == "wall_distance" else [a, c],
                                  "mapping_a_to_c")
        checkpoint("A->C", result)
        self._transition(DynamicSingleBoxState.MAPPING_ROUTE_IN)
        print("[动态建图] A->C 完成，开始 C->S 正向返回轮式起点", flush=True)
        result = execute_forward([] if control_mode == "wall_distance" else [c, s],
                                 "mapping_c_to_s")
        checkpoint("C->S", result)
        print("[动态建图] C->S 完成，开始保存临时地图", flush=True)
        self.finish_mapping(recorder=recorder)
        return self.context

    def switch_map(self, *, recorder=None):
        self.switch_to_local(recorder=recorder)
        return self.context

    def run_six(self, *, scan_carriage, execute_six, recorder=None):
        if self.context.state not in (
            DynamicSingleBoxState.LOCALIZED,
            DynamicSingleBoxState.CARRIAGE_SCANNED,
        ):
            raise RuntimeError("run-six要求当前已切入并初始化临时地图")
        current = self.map_client.get_current_map()
        current_name = self._map_name(current)
        if str(current_name) != str(self.context.temp_map_name):
            raise RuntimeError(f"run-six当前地图不是临时地图: {current_name!r}")
        if self.context.state != DynamicSingleBoxState.CARRIAGE_SCANNED:
            scan_result = scan_carriage()
            self._transition(DynamicSingleBoxState.CARRIAGE_SCANNED)
            self._event(recorder, "carriage_scanned_once", map_name=self.context.temp_map_name)
        else:
            scan_result = None
        self._transition(DynamicSingleBoxState.BOX_PICKUP_CONFIRMED)
        self._motion_callbacks_started = True
        result = execute_six(scan_result, self.context)
        self._motion_callbacks_started = False
        self.context.boxes_completed = 6
        self._transition(DynamicSingleBoxState.BOX_LOADED)
        self._transition(DynamicSingleBoxState.BOX_EXITED)
        return result

    def save_session(self, path):
        import json
        payload = {
            "global_map_name": self.context.global_map_name,
            "temp_map_name": self.context.temp_map_name,
            "global_start_pose": list(self.context.global_start_pose or ()),
            "start_yaw": self.context.start_yaw,
            "mapping_points": self._batch_config().get("mapping_points", {}),
            "state": self.context.state.value,
            "current_map_name": self.context.current_map_name,
            "state_history": list(self.context.state_history),
            "last_error": self.context.last_error,
            "boxes_completed": self.context.boxes_completed,
            "mapping_dimension": self.context.mapping_dimension,
            "global_localization_dimension": self.context.global_localization_dimension,
            "global_start_pose_3d": self.context.global_start_pose_3d,
            "temp_localization_pose_3d": self.context.temp_localization_pose_3d,
            "local_work_start_pose": self.context.local_work_start_pose,
        }
        with open(path, "w", encoding="utf-8") as handle:
            json.dump(payload, handle, ensure_ascii=False, indent=2)
        return payload

    @classmethod
    def from_session(cls, websocket, path, *, map_client=None, config=None,
                     sleep=time.sleep):
        import json
        with open(path, encoding="utf-8") as handle:
            payload = json.load(handle)
        machine = cls(websocket, map_client=map_client, config=config, sleep=sleep)
        if payload.get("mapping_dimension","2d") != machine.context.mapping_dimension:
            raise RuntimeError("Session map dimension differs; start a fresh mapping session")
        machine.context.global_localization_dimension = payload.get("global_localization_dimension","2d")
        for key in ("global_start_pose_3d","temp_localization_pose_3d"):
            value = payload.get(key)
            setattr(machine.context,key,pose6(value) if value is not None else None)
        value = payload.get("local_work_start_pose")
        machine.context.local_work_start_pose = machine._pose(value) if value else None
        machine.context.global_map_name = payload.get("global_map_name")
        pose = payload.get("global_start_pose")
        machine.context.global_start_pose = machine._pose(pose) if pose else None
        machine.context.start_yaw = payload.get("start_yaw")
        machine.context.temp_map_name = payload.get("temp_map_name")
        machine.context.current_map_name = payload.get("current_map_name")
        machine.context.boxes_completed = int(payload.get("boxes_completed", 0))
        state = payload.get("state", DynamicSingleBoxState.GLOBAL_READY.value)
        machine.context.state = DynamicSingleBoxState(state)
        machine._needs_global_restore = machine.is_3d and machine.context.state not in (
            DynamicSingleBoxState.GLOBAL_READY, DynamicSingleBoxState.GLOBAL_MAP_RESTORED,
            DynamicSingleBoxState.TEMP_MAP_DELETED, DynamicSingleBoxState.COMPLETED)
        machine._motion_callbacks_started = machine.context.state in (
            DynamicSingleBoxState.MAPPING_ROUTE_IN, DynamicSingleBoxState.MAPPING_ROUTE_OUT,
            DynamicSingleBoxState.BOX_PICKUP_CONFIRMED, DynamicSingleBoxState.BOX_LOADED)
        machine.context.state_history = list(payload.get("state_history", [state]))
        return machine


# 新批次名称的兼容别名；状态值沿用已落地的地图生命周期枚举。
DynamicMapBatchState = DynamicSingleBoxState


def configured_route_points(name, config=None):
    """将配置中的路线点转换为 ``(id, pose, route_type)`` 元组。"""
    source = ((config or CONFIG).get("dynamic_single_box", {}) or {}).get(name, [])
    result = []
    for index, item in enumerate(source, start=1):
        result.append((
            int(item.get("node_id", index)),
            tuple(float(value) for value in item["pose"]),
            int(item.get("route_type", 0)),
        ))
    return result


__all__ = [
    "DynamicSingleBoxContext", "DynamicSingleBoxState",
    "DynamicSingleBoxWorkflow", "DynamicMapBatchWorkflow", "DynamicMapBatchState",
    "configured_route_points", "execute_single_box",
]


def execute_single_box(ws, scan_result, context, *, recorder=None):
    """在临时地图中执行一次现有几何规则的单箱进出库。"""
    from .. import workflow
    from ..config import FORK_DOWN_HEIGHT, ROUTE_TIMEOUT
    from ..route_control import (
        rotate_in_place_to_yaw, set_fixed_loading_route2_parameters,
        set_fixed_return_parameters,
    )
    from ..table_api import read_car_pose_from_ws, set_fork_height, wait_for_fork
    from .turnaround import (
        _wait_camera_ok, apply_pickup_lateral_compensation,
        build_forward_route, build_return_route, build_turnaround_task,
    )

    from .turnaround import prepare_placement_tasks
    task = prepare_placement_tasks(scan_result)[0]
    mode = str((CONFIG.get("dynamic_single_box", {}) or {}).get("pickup_mode", "manual"))
    if mode == "camera":
        payload = _wait_camera_ok(1, log_prefix="动态地图单箱取货握手")
        if payload is not None:
            task, _ = apply_pickup_lateral_compensation(
                task, payload["map_y_error_m"],
                carriage_yaw=scan_result.carriage_angle,
                map_x_error_m=payload["map_x_error_m"],
                visual_lateral_error_m=payload["lateral_error_m"],
            )
    else:
        input("动态地图单箱：货物取起并确认后按回车继续：")

    pose = read_car_pose_from_ws(ws, context="动态地图单箱进库起点")
    start_pose = (float(pose["x"]), float(pose["y"]), float(pose["yaw"]))
    context.local_work_start_pose = start_pose
    set_fixed_loading_route2_parameters(ws)
    execute_route = workflow._execute_route
    timeout = float((CONFIG.get("dynamic_single_box", {}) or {}).get(
        "route_timeout_s", ROUTE_TIMEOUT,
    ))
    wait_mode = str(CONFIG.get("turnaround_wait_mode", "no_radar"))
    wait_args = ("no_radar", False, False) if wait_mode == "no_radar" else (
        task.wait_mode, task.wait_left_flag, task.wait_right_flag,
    )
    workflow._raise_fork_after_pickup(ws, 1)
    execute_route(
        ws, build_forward_route(task, start_pose), timeout, *wait_args,
        box_index=1, phase="dynamic_single_box_loading",
        route_name="动态地图单箱->16->17->18->20", recorder=recorder,
    )
    set_fork_height(ws, FORK_DOWN_HEIGHT)
    wait_for_fork(ws, 10, FORK_DOWN_HEIGHT)
    pose = read_car_pose_from_ws(ws, context="动态地图单箱POINT_20")
    actual20 = (float(pose["x"]), float(pose["y"]), float(pose["yaw"]))
    set_fixed_return_parameters(ws)
    execute_route(
        ws, build_return_route(task, actual20, return_pose=start_pose), timeout,
        *wait_args, box_index=1, phase="dynamic_single_box_exit",
        route_name="动态地图单箱退出", recorder=recorder,
    )
    rotate_in_place_to_yaw(
        ws, target_yaw=math.degrees(float(context.start_yaw)),
        timeout=float((CONFIG.get("rotate_in_place", {}) or {}).get("timeout", 120.0)),
    )
    return {"task": task, "start_pose": start_pose, "actual_point_20": actual20}
