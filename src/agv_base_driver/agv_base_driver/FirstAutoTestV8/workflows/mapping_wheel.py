"""Live-radar S->A->S, then wheel-only S->C->S, with rolling steering.

Only the dynamic mapping callbacks use this controller. No map pose, fork or
rotation commands are issued here. S is captured once after buildAMap.
"""

import math
import json
import threading
import time
from pathlib import Path

import websocket

from ..core.wheel_mapping import MappingLine, WheelContinuity, LineSteering, wheel_config, wrap
from ..table_api import read_wheel_pose_from_ws, RosScanSubscriber
from ..route_control import remoteControl
from .mapping_wall import WallDistanceMappingController, WallDistanceError, estimate_front_wall


class WheelMappingController(WallDistanceMappingController):
    def __init__(self, status_ws, config, *, pose_reader=None, wall_observer=None, **kwargs):
        super().__init__(status_ws, config, **kwargs)
        self.wheel = wheel_config(self.config)
        self.pose_reader = pose_reader or read_wheel_pose_from_ws
        self.wall_observer = wall_observer
        self.guard = WheelContinuity(self.wheel)
        self.line = None
        self.last_anchor = None  # accepted (longitudinal_position, wall_distance)
        self.reference_anchor = None  # stable initial wall range: return-to-S target
        self.radar_disabled = False
        self.completed_legs = []
        self._last_feedback_received = None
        self._radar_thread = None
        self._radar_stop = None
        self._observation_lock = threading.Lock()
        self._latest_observation = None
        self._last_observation_stamp = None
        self._radar_active = False
        self._trace = None
        self.outside_start_s = None
        self._radar_candidate = []
        self._last_radar_accepted_at = None
        self._last_good_radar = None
        self._radar_recovery_required = False
        self._latest_observation_meta = {}

    def _record(self, event, **payload):
        if self.recorder is not None:
            self.recorder.record_event(event, phase="mapping_wheel", **payload)

    def _sample(self, now, summary, **payload):
        # Keep all feedback in append-only JSONL; avoid rewriting an ever-growing
        # RunRecorder JSON document at the control frequency on the car's disk.
        if self.recorder is not None and hasattr(self.recorder, "log_dir"):
            if self._trace is None:
                path = Path(self.recorder.log_dir) / ("mapping_wheel_%s_%s_%d.jsonl" % (
                    self.recorder.run_id, payload["segment_name"], time.time_ns()))
                self._trace = path.open("x", encoding="utf-8")
                self._record("mapping_trace_file", segment_name=payload["segment_name"], path=str(path))
            self._trace.write(json.dumps({"received_at": now, **payload}, ensure_ascii=False) + "\n")
            self._trace.flush()
            if summary:
                self._record("mapping_wheel_sample", **payload)
        else:
            self._record("mapping_wheel_sample", **payload)

    def _pose(self):
        pose = self.pose_reader(self.status_ws, timeout=self.wheel["odom_read_timeout_s"])
        self.guard.accept(pose)
        now = self.clock()
        if not 0 <= now - pose["received_at"] <= self.wheel["feedback_timeout_s"]:
            raise RuntimeError("轮式里程计接收时间过期")
        self._last_feedback_received = now
        return pose

    def _mapping_status(self):
        status = self._status()
        is_3d = str(self.config.get("map_dimension", "2d")).lower() == "3d"
        active = status.get("statuCode") in (5, "5") if is_3d else status.get("inbuildmap") in (True, 1, "1")
        if not active:
            raise RuntimeError("未确认对应维度的建图状态，不发送建图速度")
        return status

    def _command_keepalive_loop(self, stop_event):
        period = max(0.03, float(self.control.get("command_period_s", 0.05)))
        while not stop_event.wait(period):
            with self._command_lock:
                speed, steering = self._desired_command
                try:
                    if speed and (self._last_feedback_received is None or
                                  self.clock() - self._last_feedback_received > self.wheel["feedback_timeout_s"]):
                        self._desired_command = (0.0, 0.0)
                        remoteControl(self.command_ws, 0.0, 0.0, 0.0)
                        self._command_error = RuntimeError("反馈超时，速度保持线程已发送零速")
                        return
                    remoteControl(self.command_ws, speed, steering, 0.0)
                except BaseException as exc:
                    self._command_error = exc
                    return

    def _send(self, speed, steering):
        with self._command_lock:
            if speed and self._command_error is not None:
                raise RuntimeError("速度保持线程异常，禁止继续发非零速度") from self._command_error
            self._desired_command = (float(speed), float(steering))
            remoteControl(self.command_ws, float(speed), float(steering), 0.0)

    def _start_radar(self):
        self._radar_active = True
        if self.wall_observer is not None:
            return
        self._radar_stop = threading.Event()
        self._radar_thread = threading.Thread(target=self._radar_loop, name="mapping-wall-observer", daemon=True)
        self._radar_thread.start()

    def _radar_loop(self):
        stop = self._radar_stop
        subscriber = None
        fitted_stamp, fitted_estimate = None, None
        try:
            while not stop.is_set():
                metadata = {}
                try:
                    if subscriber is None:
                        subscriber = RosScanSubscriber(
                            self.config.get("ros_scan_websocket_url") or self.scan_url or getattr(self.status_ws, "url", None),
                            topic=self.config.get("wall_distance_scan_topic", "/scan"),
                            scan_name=self.config.get("wall_distance_scan_name", "scan"), timeout=0.25,
                            latest_only=True, max_scan_age_s=self.wheel["radar_hard_age_s"],
                        )
                        with self._observation_lock:
                            self.scan_subscriber = subscriber
                    if stop.is_set():
                        break
                    packet = subscriber.read_packet()
                    if stop.is_set():
                        break
                    stamp = packet["scan_received_at"]
                    fitting_started = self.clock()
                    if stamp != fitted_stamp:
                        fitted_estimate = (self.tracker.estimate(packet, speed_m_s=0.0, timestamp=self.clock())
                                           if self.tracker is not None else estimate_front_wall(packet, direction=1, config=self.control))
                        fitted_stamp = stamp
                    metadata = {key: packet.get(key) for key in (
                        "message_received_at", "decode_duration_s", "scan_freshness_basis", "source_timeout_sec")}
                    metadata["fit_duration_s"] = self.clock() - fitting_started
                    metadata["observation_ready_at"] = self.clock()
                    observation = (stamp, fitted_estimate, None)
                except Exception as exc:
                    observation = (self.clock(), None, "%s: %s" % (type(exc).__name__, exc))
                    if isinstance(exc, (websocket.WebSocketException, OSError, json.JSONDecodeError)) and not isinstance(exc, TimeoutError):
                        self._disconnect_radar(subscriber)
                        subscriber = None
                with self._observation_lock:
                    if not stop.is_set():
                        self._latest_observation = observation
                        self._latest_observation_meta = metadata
                stop.wait(float(self.control.get("control_period_s", 0.1)))
        finally:
            self._disconnect_radar(subscriber)

    @staticmethod
    def _disconnect_radar(subscriber):
        if subscriber is None:
            return
        try:
            subscriber.close()
        except Exception:
            pass  # Radar loss causes a stopped wait in radar-controlled segments.

    def _stop_radar(self):
        self._radar_active = False
        if self._radar_stop is not None:
            self._radar_stop.set()
        if self.scan_subscriber is not None:
            self._disconnect_radar(self.scan_subscriber)
        if self._radar_thread is not None:
            self._radar_thread.join(timeout=1.0)
            if self._radar_thread.is_alive():
                raise RuntimeError("雷达读取线程未能退出")
        self._radar_thread = self._radar_stop = None
        self.scan_subscriber = None
        with self._observation_lock:
            self._latest_observation = None
        self._last_observation_stamp = None

    def _wall(self, longitudinal, pose):
        if not self._radar_active or self.radar_disabled:
            return None, "radar_disabled", None
        if self.wall_observer is not None:
            observation = self.wall_observer()
        else:
            with self._observation_lock:
                observation = self._latest_observation
                metadata = dict(self._latest_observation_meta)
        if observation is None:
            return None, "waiting_for_scan", None
        stamp, estimate, error = observation
        if stamp == self._last_observation_stamp:
            if (self.last_anchor is not None and self._last_radar_accepted_at is not None
                    and 0 <= self.clock() - self._last_radar_accepted_at <= self.wheel["radar_max_age_s"]):
                return self.last_anchor[1], "radar_cached", None
            return None, "no_new_scan", None
        self._last_observation_stamp = stamp
        raw = estimate.as_dict() if estimate is not None else None
        if raw is not None:
            raw.update(scan_received_at=stamp, scan_age_s=self.clock() - stamp)
            if self.wall_observer is None:
                raw.update(metadata)
        reason = error
        if not 0 <= self.clock() - stamp <= self.wheel["radar_max_age_s"]:
            reason = "stale_scan"
        if estimate is not None and not reason:
            value = estimate.distance_m
            if not math.isfinite(value) or value <= 0:
                reason = "invalid_distance"
            else:
                # Validate radar against radar, never against wheel prediction.
                gate = self.wheel["radar_jump_gate_m"]
                needs_confirmation = (self.last_anchor is None or self._radar_recovery_required or
                                      abs(value - self.last_anchor[1]) > gate)
                if needs_confirmation:
                    if self._radar_candidate and abs(value - self._radar_candidate[0]) > gate:
                        self._radar_candidate.clear()
                    self._radar_candidate.append(value)
                    if len(self._radar_candidate) < self.wheel["radar_stable_samples"]:
                        reason = "radar_stability_pending"
                else:
                    self._radar_candidate.clear()
        if reason or estimate is None:
            self._last_radar_accepted_at = None
            if reason != "radar_stability_pending":
                self._radar_candidate.clear()
            self._record("mapping_radar_rejected", reason=reason or "invalid_fit", raw_wall=raw,
                         wheel_pose=pose, longitudinal_m=longitudinal)
            return None, reason or "invalid_fit", raw
        self.last_anchor = (longitudinal, estimate.distance_m)
        self._last_radar_accepted_at = stamp
        self._last_good_radar = (stamp, estimate.distance_m)
        self._radar_recovery_required = False
        self._radar_candidate.clear()
        if self.reference_anchor is None:
            self.reference_anchor = self.last_anchor
            self._record("mapping_wall_reference", wheel_pose=pose,
                         longitudinal_m=longitudinal, distance_m=estimate.distance_m)
        return estimate.distance_m, "radar", raw

    def _delayed_wall(self, now, source, target_wall, direction):
        """A bounded slow interval, never an endpoint or an extrapolated range."""
        if self._last_good_radar is None or self._radar_recovery_required:
            return None
        if source not in ("no_new_scan", "stale_scan"):
            return None  # Invalid fits, jumps and explicit scanner faults stop immediately.
        stamp, distance = self._last_good_radar
        age = now - stamp
        if (self.wheel["radar_max_age_s"] < age <= self.wheel["radar_hard_age_s"]
                and direction * (distance - target_wall) > self.wheel["radar_delay_min_remaining_m"]):
            return distance
        return None

    def _origin(self):
        samples = []
        for _ in range(int(self.wheel["origin_samples"])):
            status = self._mapping_status()
            if status.get("movement") not in (0, False, "0"):
                raise RuntimeError("记录轮式起点前车辆未停车")
            samples.append(self._pose())
            self.sleep(float(self.control.get("control_period_s", 0.1)))
        first = samples[0]
        if (max(math.hypot(p["x"] - first["x"], p["y"] - first["y"]) for p in samples) > self.wheel["origin_position_span_m"]
                or max(abs(wrap(p["yaw"] - first["yaw"])) for p in samples) > math.radians(self.wheel["origin_yaw_span_deg"])):
            raise RuntimeError("建图起点轮式位姿不稳定，尚未开始运动")
        pose = samples[-1]
        self.line = MappingLine(pose["x"], pose["y"], pose["yaw"])
        self._record("mapping_wheel_origin", origin_pose=pose, samples=samples)
        return pose

    def _wait_initial_wall(self):
        deadline = self.clock() + self.wheel["initial_wall_timeout_s"]
        while self.clock() < deadline:
            self._mapping_status()
            pose = self._pose()
            longitudinal, _ = self.line.project(pose)
            distance, _, _ = self._wall(longitudinal, pose)
            if distance is not None:
                return
            self.sleep(float(self.control.get("control_period_s", 0.1)))
        raise WallDistanceError("尚未取得可靠初始墙距，未开始建图运动")

    def _confirm_stop(self):
        self.stop()
        deadline = self.clock() + self.wheel["stop_timeout_s"]
        previous = self._pose()
        stable = 0
        while self.clock() < deadline:
            self.sleep(float(self.control.get("control_period_s", 0.1)))
            status = self._mapping_status()
            pose = self._pose()
            step = math.hypot(pose["x"] - previous["x"], pose["y"] - previous["y"])
            yaw_step = abs(wrap(pose["yaw"] - previous["yaw"]))
            feedback_speed = float((status.get("agvSpeed") or {}).get("x", float("nan")))
            if (status.get("movement") in (0, False, "0") and math.isfinite(feedback_speed)
                    and abs(feedback_speed) <= self.wheel["stop_speed_m_s"]
                    and step <= self.wheel["stop_pose_step_m"]
                    and yaw_step <= math.radians(self.wheel["stop_yaw_step_deg"])):
                stable += 1
                if stable >= int(self.control.get("stable_samples", 5)):
                    return pose
            else:
                stable = 0
            previous = pose
        raise TimeoutError("建图段结束后未确认停车")

    def run_segment(self, name, target_distance_m=None, *, direction):
        sequence = ("mapping_s_to_a", "mapping_a_to_s", "mapping_s_to_c", "mapping_c_to_s")
        if len(self.completed_legs) >= len(sequence) or name != sequence[len(self.completed_legs)]:
            raise ValueError("Mapping order must be S->A, A->S, S->C, C->S")
        expected_direction = -1 if name in ("mapping_a_to_s", "mapping_s_to_c") else 1
        if direction != expected_direction:
            raise ValueError("Wrong mapping travel direction")
        is_entry = name == "mapping_s_to_a"
        uses_radar = name in ("mapping_s_to_a", "mapping_a_to_s")
        target_wall = float(self.config.get("wall_distance_targets_m", {}).get("A", 2.1))
        if not math.isfinite(target_wall) or target_wall <= 0:
            raise ValueError("A wall target must be finite and positive")
        if name == "mapping_a_to_s":
            target_wall = self.reference_anchor[1]
        if not uses_radar and self.outside_start_s is None:
            raise RuntimeError("Outside wheel reference must be captured at returned S")
        target_s = None if uses_radar else (self.outside_start_s - self.wheel["exit_past_start_m"]
                    if name == "mapping_s_to_c" else self.outside_start_s)
        initial_status = self._mapping_status()
        if initial_status.get("movement") not in (0, False, "0"):
            raise RuntimeError("Vehicle must be stopped before starting a segment")
        if self.line is not None:
            last = self.guard.previous
            self.guard = WheelContinuity(self.wheel)
            current = self._pose()
            if (math.hypot(current["x"] - last["x"], current["y"] - last["y"]) > self.wheel["origin_position_span_m"]
                    or abs(wrap(current["yaw"] - last["yaw"])) > math.radians(self.wheel["origin_yaw_span_deg"])):
                raise RuntimeError("Vehicle moved or odometry reset between segments")
        steering = LineSteering(self.wheel, self.control)
        self._open()
        self._last_feedback_received = self.clock()
        self._start_command_keepalive()
        started = self.clock()
        try:
            if self.line is None:
                self._origin()
            if uses_radar:
                self._start_radar()
            if is_entry:
                self._wait_initial_wall()
            pose = self._pose()
            start_s, _ = self.line.project(pose)
            distance_limits = is_entry and self.wheel["entry_distance_limits_enabled"]
            entry_path_m = 0.0
            motion_pose = pose
            self._record("mapping_segment_started", segment_name=name, wheel_pose=pose,
                         target_longitudinal_m=target_s, target_wall_m=target_wall if uses_radar else None,
                         initial_wall_m=self.last_anchor[1] if is_entry else None,
                         entry_max_distance_m=self.wheel["entry_max_distance_m"] if distance_limits else None,
                         entry_distance_limits_enabled=bool(distance_limits),
                         endpoint_source="live_radar" if uses_radar else "wheel_pose")
            print("[Mapping] %s started; endpoint=%s" % (name, "live radar" if uses_radar else target_s), flush=True)
            previous_time = self.clock()
            progress_s, progress_time = start_s, previous_time
            last_log = previous_time - float(self.control.get("progress_log_period_s", 1.0))
            correction_state = False
            target_samples = 0
            target_stamp = None
            waiting_for_radar = False
            delayed_radar = False
            while self.clock() - started < float(self.control.get("segment_timeout_s", 180.0)):
                if self._command_error is not None:
                    raise RuntimeError("Velocity keepalive failed") from self._command_error
                self._mapping_status()
                pose = self._pose()
                now = self.clock()
                longitudinal, lateral = self.line.project(pose)
                if is_entry:
                    entry_path_m += math.hypot(pose["x"] - motion_pose["x"], pose["y"] - motion_pose["y"])
                    motion_pose = pose
                dt = min(self.wheel["feedback_timeout_s"], max(0.0, now - previous_time))
                previous_time = now
                wall, source, raw_wall = self._wall(longitudinal, pose) if uses_radar else (None, "wheel_only", None)
                delayed = False
                if uses_radar and wall is None:
                    wall = self._delayed_wall(now, source, target_wall, direction)
                    if wall is not None:
                        delayed = True
                        source = "radar_delay_slow"
                        target_samples, target_stamp = 0, None
                if delayed != delayed_radar:
                    self._record("mapping_radar_delay", segment_name=name, active=delayed,
                                 last_valid_age_s=None if self._last_good_radar is None else now - self._last_good_radar[0])
                    delayed_radar = delayed
                # Missing/invalid radar means stop and wait. Wheel pose must never
                # supply a wall range or declare A reached.
                if uses_radar and wall is None:
                    self._send(0.0, 0.0)
                    self._radar_recovery_required = True
                    target_samples = 0
                    target_stamp = None
                    progress_s, progress_time = longitudinal, now
                    if not waiting_for_radar:
                        self._record("mapping_waiting_for_radar", segment_name=name, reason=source)
                    waiting_for_radar = True
                    self._sample(now, now - last_log >= 1.0, segment_name=name, wheel_pose=pose,
                                 longitudinal_m=longitudinal, lateral_error_m=lateral,
                                 raw_wall=raw_wall, used_wall_m=None, wall_source=source,
                                 remaining_m=None, speed_m_s=0.0, steering_rad=0.0,
                                 heading_correction=False)
                    if now - last_log >= 1.0:
                        print("[Mapping] waiting stopped for live radar: %s" % source, flush=True)
                        last_log = now
                    self.sleep(float(self.control.get("control_period_s", 0.1)))
                    continue
                if waiting_for_radar:
                    self._record("mapping_radar_resumed", segment_name=name, distance_m=wall)
                    waiting_for_radar = False
                remaining = direction * (wall - target_wall) if uses_radar else direction * (target_s - longitudinal)
                if distance_limits and remaining > float(self.control.get("distance_tolerance_m", 0.05)) and entry_path_m >= self.wheel["entry_max_distance_m"]:
                    raise RuntimeError("Independent entry distance limit reached without radar confirmation of A")
                tolerance = float(self.control.get("distance_tolerance_m", 0.05)) if uses_radar else 0.0
                reached = not delayed and remaining <= tolerance
                if uses_radar and reached:
                    self._send(0.0, 0.0)
                    if source == "radar" and target_stamp != self._last_radar_accepted_at:
                        target_stamp = self._last_radar_accepted_at
                        target_samples += 1
                    reached = target_samples >= int(self.wheel["radar_stable_samples"])
                    if not reached:
                        progress_s, progress_time = longitudinal, now
                        self.sleep(float(self.control.get("control_period_s", 0.1)))
                        continue
                else:
                    target_samples = 0
                    target_stamp = None
                if reached:
                    final = self._confirm_stop()
                    final_s, final_y = self.line.project(final)
                    if name == "mapping_a_to_s":
                        self.outside_start_s = final_s
                        self.radar_disabled = True
                        self._stop_radar()
                        self._record("mapping_radar_disabled", segment_name=name, wheel_pose=final,
                                     longitudinal_m=final_s, reason="returned_to_start_S")
                    result = {"segment_name": name, "wheel_pose": final,
                              "longitudinal_m": final_s, "lateral_error_m": final_y,
                              "heading_error_rad": wrap(self.line.yaw - final["yaw"]),
                              "target_longitudinal_m": target_s, "target_wall_m": target_wall if uses_radar else None,
                              "final_wall_m": wall if uses_radar else None,
                              "odom_distance_m": direction * (final_s - start_s),
                              "duration_s": self.clock() - started,
                              "stop_reason": "live_radar_target" if uses_radar else "wheel_target",
                              "entry_path_m": entry_path_m if is_entry else None,
                              "position_error_m": final_s - target_s if target_s is not None else None,
                              "tolerance_policy": "diagnostic_only"}
                    self._record("mapping_segment_completed", **result)
                    self.completed_legs.append(name)
                    print("[Mapping] %s completed; wheel s=%.3f, segment distance=%.3f" %
                          (name, final_s, result["odom_distance_m"]), flush=True)
                    return result
                if direction * (longitudinal - progress_s) >= self.wheel["no_progress_distance_m"]:
                    progress_s, progress_time = longitudinal, now
                elif now - progress_time > self.wheel["no_progress_timeout_s"]:
                    raise RuntimeError("Mapping has no motion progress")
                angle, yaw_error, correcting = steering.command(self.line, pose, lateral, direction, dt)
                if correcting != correction_state:
                    self._record("mapping_heading_correction", segment_name=name, active=correcting,
                                 wheel_pose=pose, heading_error_rad=yaw_error)
                    correction_state = correcting
                cap = min(float(self.control.get("max_speed_m_s", 0.2)), float(self.control.get(
                    "speed_forward_m_s" if direction == 1 else "speed_backward_m_s", 0.2)))
                if correcting:
                    cap = min(cap, self.wheel["correction_speed_m_s"])
                if delayed:
                    cap = min(cap, self.wheel["radar_delay_speed_m_s"])
                speed = min(cap, max(float(self.control.get("min_speed_m_s", 0.03)),
                                     float(self.control.get("distance_kp", 0.8)) * remaining))
                self._send(direction * speed, angle)
                self._sample(now, now - last_log >= float(self.control.get("progress_log_period_s", 1.0)),
                             segment_name=name, wheel_pose=pose,
                             longitudinal_m=longitudinal, lateral_error_m=lateral, heading_error_rad=yaw_error,
                             raw_wall=raw_wall, used_wall_m=wall, wall_source=source,
                             radar_age_s=None if self._last_good_radar is None else now - self._last_good_radar[0],
                             remaining_m=remaining, speed_m_s=direction * speed, steering_rad=angle,
                             heading_correction=correcting)
                if now - last_log >= float(self.control.get("progress_log_period_s", 1.0)):
                    print("[Mapping] %s wheel_s=%.3f remaining=%.3f source=%s wall=%s" %
                          (name, longitudinal, remaining, source, wall), flush=True)
                    last_log = now
                self.sleep(float(self.control.get("control_period_s", 0.1)))
            raise TimeoutError("Mapping segment timed out: " + name)
        except BaseException as exc:
            try:
                self.stop()
            finally:
                self._record("mapping_segment_failed", segment_name=name, error=str(exc), status="failed")
            raise
        finally:
            try:
                self.stop()
            finally:
                self._stop_command_keepalive()
                try:
                    self._stop_radar()
                finally:
                    try:
                        self._close()
                    finally:
                        if self._trace is not None:
                            self._trace.close()
                            self._trace = None
