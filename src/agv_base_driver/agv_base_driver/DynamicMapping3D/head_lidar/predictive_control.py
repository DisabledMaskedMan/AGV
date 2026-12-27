"""Early centering using observed wall references and measured wheel motion.

Raw Walls are never relabelled as valid predictions. Receive-time association,
prediction and actual entrance evidence are separate from scan validity.
"""
from dataclasses import asdict, replace
import math
from statistics import median
from .control import SideWallControl
from .geometry import wrap
from .reference import PoseHistory, WallReference, sensor_position


class PredictiveSideWallControl(SideWallControl):
    def __init__(self, config, entry_direction=1, *, feedback_timeout_s=1.0):
        super().__init__(config, entry_direction)
        self.history = PoseHistory(max(5.0, 2*config['max_scan_age_s']))
        self.feedback_timeout_s = feedback_timeout_s
        self.reference = self.reference_goal = None
        self.preview_acquired_progress = None
        self.last_valid_timestamp = self.last_valid_frame = None
        self.last_processed_id = None
        self._current_valid = False
        self._reacquiring = True
        self._stable_references = []
        self._offset = None
        self._association = None
        self._observation_reason = 'uninitialized'
        self._updated = False
        self._used_pose = None

    def begin_segment(self):
        super().begin_segment()
        self._clear_stable()
        self.last_processed_id = None
        self._current_valid = False
        self._reacquiring = True

    def _clear_stable(self):
        self.stable.clear()
        self._stable_references.clear()

    def _consistent(self, old, new, pose, offset):
        a, b = old.project(pose, offset), new.project(pose, offset)
        return (max(abs(a[k]-b[k]) for k in ('left_m', 'right_m'))
                <= self.cfg['max_wall_jump_m']
                and max(abs(wrap(a[k]-b[k])) for k in ('left_yaw', 'right_yaw'))
                <= math.radians(self.cfg['max_yaw_jump_deg']))

    def _observe(self, wall, pose, offset, now, phase, progress):
        """Accept each real frame once, using the pose at scan reception."""
        self._updated = False
        if wall.frame_id == self.last_processed_id:
            return self._current_valid
        scan_pose = self.history.at(wall.timestamp, self.feedback_timeout_s)
        # Association selects an existing real sample within 100 ms. It never
        # waits for bracketing samples or synthesizes a vehicle pose.
        if scan_pose is None and wall.valid:
            self._observation_reason = 'wall_pose_unavailable'
            self._current_valid = False
            self._reacquiring = True
            self._clear_stable()
            return False
        self.last_processed_id = wall.frame_id
        reason = wall.reason
        valid = (wall.valid and all(math.isfinite(v) for v in
                 (wall.left_m, wall.right_m, wall.width_m, wall.left_yaw, wall.right_yaw))
                 and min(wall.left_m, wall.right_m) > 0
                 and abs(wall.width_m-self.cfg['nominal_width_m']) <= self.cfg['width_tolerance_m']+1e-9
                 and abs(wrap(wall.left_yaw-wall.right_yaw)) <= math.radians(self.cfg['parallel_tolerance_deg']))
        if wall.valid and not valid:
            reason = 'invalid_wall_geometry'
        if valid and self.width is not None and abs(wall.width_m-self.width) > self.cfg['width_tolerance_m']:
            valid = False
            reason = 'wall_discontinuity'
        candidate = WallReference.from_observation(wall, scan_pose, offset) if valid else None
        if valid and self.reference_goal is not None:
            if (wall.timestamp <= self.last_valid_timestamp
                    or not self._consistent(self.reference_goal, candidate, scan_pose, offset)):
                valid = False
                reason = 'wall_discontinuity'
        if not valid:
            self._current_valid = False
            self._observation_reason = reason
            self._reacquiring = True
            self._clear_stable()
            return False

        if self.target is None or self._reacquiring:
            if self.stable:
                previous = self.stable[-1]
                if (not 0 < wall.timestamp-previous.timestamp <= self.cfg['max_scan_age_s']
                        or abs(wall.width_m-previous.width_m) > self.cfg['width_tolerance_m']
                        or not self._consistent(self._stable_references[-1], candidate, scan_pose, offset)):
                    self._clear_stable()
            self.stable.append(wall)
            self._stable_references.append(candidate)
            self.stable = self.stable[-256:]
            self._stable_references = self._stable_references[-256:]
            ready = (len(self.stable) >= self.cfg['stable_frames']
                     and wall.timestamp-self.stable[0].timestamp >= self.cfg['stable_duration_s']-1e-9)
            if not ready:
                self._current_valid = False
                self._observation_reason = 'wall_reacquiring'
                return False
            if self.target is None:
                self.width = median(w.width_m for w in self.stable)
                self.target = self.width/2
                self.preview_acquired_progress = progress
                self.reference = candidate
                self.state = 'BLENDING'
                self.blend_started = now
            elif self.state == 'WAIT_WALL':
                self.state = 'BLENDING'
                self.blend_started = now
            if self.reference is None:
                # Explicit continuation can restore a frozen target without a
                # saved world line. Rebuild it only from stable real scans.
                self.reference = candidate
            self._clear_stable()
            self._reacquiring = False

        self.reference_goal = candidate
        self.last_observation = wall
        self.last_valid_timestamp, self.last_valid_frame = wall.timestamp, wall.frame_id
        self._offset = offset
        self._association = scan_pose['association']
        self._used_pose = scan_pose
        self._current_valid = self._updated = True
        self._observation_reason = 'ok'
        # This is physical entrance evidence, independent of early target lock.
        if phase == 'entry' and wall.beside_sensor and self.acquired_progress is None:
            travel = ((pose['x']-scan_pose['x'])*math.cos(self.hold_yaw)
                      +(pose['y']-scan_pose['y'])*math.sin(self.hold_yaw))
            self.acquired_progress = progress-self.entry*travel
        return True

    def step(self, wall, *, now, yaw, progress, direction, phase, pose=None,
             laser_offset=None, scan_ok=True, fault='', bridge_straight=False):
        if phase not in ('entry', 'exit', 'outside') or direction not in (-1, 1):
            raise ValueError('invalid phase or direction')
        if not all(math.isfinite(v) for v in (now, yaw, progress)):
            raise ValueError('nonfinite feedback')
        dt = .05 if self.last_now is None else max(0.0, min(.5, now-self.last_now))
        self.last_now = now
        self._updated = False
        if self.hold_yaw is None:
            self.hold_yaw = yaw
        if fault:
            self.fatal_reason = fault
        if self.fatal_reason:
            self.state = 'FAULT'
            return self._decorate(self._stop(self.state, self.fatal_reason), now, pose)
        if pose is None or not 0 <= now-pose['received_at'] <= self.feedback_timeout_s:
            return self._decorate(self._stop(self.state, 'wheel_pose_unavailable'), now, None)
        self.history.add(pose)
        fresh = (wall is not None and bool(wall.frame_id) and math.isfinite(wall.timestamp)
                 and 0 <= now-wall.timestamp <= self.cfg['max_scan_age_s'])
        if phase != 'outside' and (not scan_ok or not fresh):
            self._clear_stable()
            self._reacquiring = True
            self._current_valid = False
            self.last_processed_id = None
            if self.target is not None:
                self.state = 'WAIT_WALL'
            return self._decorate(self._stop(self.state, 'scan_unavailable_or_stale'), now, pose)
        if phase == 'outside':
            if self.state != 'OUTSIDE_STRAIGHT':
                self.hold_yaw = yaw
            self.state = 'OUTSIDE_STRAIGHT'
        elif bridge_straight:
            if self.state not in ('BRIDGE_STRAIGHT', 'OUTSIDE_STRAIGHT') and phase == 'exit':
                self.hold_yaw = yaw
            self.state = 'BRIDGE_STRAIGHT'
            self._clear_stable()
            self._reacquiring = True
            self._current_valid = False
            self.last_processed_id = None
        elif self.state != 'OUTSIDE_STRAIGHT':
            if self.state == 'BRIDGE_STRAIGHT':
                self.state = 'WAIT_WALL' if self.target is not None else 'INITIAL_STRAIGHT'
            valid = self._observe(wall, pose, laser_offset, now, phase, progress)
            if self.target is not None and not valid:
                normal_exit = (phase == 'exit' and self.acquired_progress is not None
                               and progress <= self.acquired_progress
                               and self._observation_reason in ('missing_side_wall', 'width_or_parallel_mismatch'))
                if normal_exit:
                    self.state = 'OUTSIDE_STRAIGHT'
                    self.hold_yaw = yaw
                elif phase == 'entry' and self.acquired_progress is None and self.reference is not None:
                    # Scan is fresh but side fitting failed before physical entry.
                    # Keep the confirmed odom reference, never fabricate Walls.
                    self.state = 'BLENDING' if now-self.blend_started < self.cfg['blend_s'] else 'PREVIEW_TRACKING'
                else:
                    self.state = 'WAIT_WALL'
                    return self._decorate(self._stop(self.state, self._observation_reason), now, pose)

        base_error = wrap(self.hold_yaw-yaw)
        steering = self.cfg['steering_polarity']*direction*self.cfg['heading_kp']*base_error
        weight, error, yaw_error, correction = 0.0, 0.0, base_error, base_error
        reason = 'bridge_front_unavailable' if bridge_straight else self._observation_reason
        tracking = self.target is not None and self.state not in ('WAIT_WALL', 'OUTSIDE_STRAIGHT', 'BRIDGE_STRAIGHT')
        if tracking:
            # Use this control interval, including after a zero-speed wait;
            # elapsed waiting time must not instantly consume the new blend.
            weight_update = 1-math.exp(-dt/self.cfg['blend_s'])
            self.reference = self.reference.blend(self.reference_goal, weight_update,
                                                  sensor_position(pose, self._offset))
            p = self.reference.project(pose, self._offset)
            if min(p['left_m'], p['right_m']) <= 0:
                self.state = 'WAIT_WALL'
                return self._decorate(self._stop(self.state, 'predicted_outside_corridor'), now, pose)
            error = p['left_m']-self.target
            effective = math.copysign(max(0.0, abs(error)-self.cfg['center_tolerance_m']), error)
            bound = math.radians(self.cfg['max_heading_offset_deg'])
            offset = max(-bound, min(bound, direction*math.atan(self.cfg['distance_kp']*effective)))
            yaw_error = p['left_yaw']
            weight = min(1.0, max(0.0, (now-self.blend_started)/self.cfg['blend_s']))
            correction = (1-weight)*base_error+weight*(yaw_error+offset)
            steering = self.cfg['steering_polarity']*direction*self.cfg['heading_kp']*correction
            if weight >= 1:
                self.state = 'WALL_TRACKING' if self.acquired_progress is not None else 'PREVIEW_TRACKING'
            reason = 'ok' if self._current_valid else 'preview_odometry_prediction'
        return self._decorate(self._drive(self.state, direction, steering, dt, reason,
                                         error, yaw_error, weight, correction), now, pose)

    def pose_centerline_step(self, *, pose, now, direction):
        """Track the frozen entry reference using the current fused pose.

        This deliberately does not add to PoseHistory or extrapolate a pose.
        The TABLE 0x100 sample supplied by the caller is the control input.
        """
        if direction not in (-1, 1) or not isinstance(pose, dict):
            raise ValueError('invalid fused pose centerline input')
        if not all(math.isfinite(float(pose[k])) for k in ('x', 'y', 'yaw', 'received_at')):
            raise ValueError('nonfinite fused pose centerline input')
        if self.reference is None or self.target is None:
            return self._decorate(self._stop('WAIT_CENTERLINE', 'entry_centerline_unavailable'),
                                  now, pose, source_override='fused_pose_centerline')
        dt = .05 if self.last_now is None else max(0.0, min(.5, now-self.last_now))
        self.last_now = now
        projected = self.reference.project(pose, self._offset)
        error = projected['left_m'] - self.target
        effective = math.copysign(max(0.0, abs(error)-self.cfg['center_tolerance_m']), error)
        bound = math.radians(self.cfg['max_heading_offset_deg'])
        offset = direction * math.atan(self.cfg['distance_kp'] * effective)
        offset = max(-bound, min(bound, offset))
        yaw_error = projected['left_yaw']
        correction = yaw_error + offset
        steering = self.cfg['steering_polarity'] * direction * self.cfg['heading_kp'] * correction
        decision = self._drive('POSE_CENTERLINE', direction, steering, dt,
                               'fused_pose_centerline', error, yaw_error, 1.0, correction)
        return self._decorate(decision, now, pose, source_override='fused_pose_centerline')

    def _decorate(self, decision, now, pose, source_override=None):
        prediction = self.reference.project(pose, self._offset) if pose is not None and self.reference else None
        active = decision.speed != 0 and self.target is not None and decision.state not in ('WAIT_WALL', 'OUTSIDE_STRAIGHT', 'BRIDGE_STRAIGHT', 'FAULT')
        source = source_override or (('radar_update' if self._updated else 'odometry_prediction')
                                     if active else 'heading_only')
        return replace(decision, tracking_source=source, reference={
            'prediction': prediction,
            'odom_line': asdict(self.reference) if self.reference else None,
            'goal_odom_line': asdict(self.reference_goal) if self.reference_goal else None,
            'last_valid_frame_id': self.last_valid_frame,
            'last_valid_age_s': now-self.last_valid_timestamp if self.last_valid_timestamp is not None else None,
            'preview_acquired_progress_m': self.preview_acquired_progress,
            'entrance_progress_m': self.acquired_progress,
            'stage': 'inside' if self.acquired_progress is not None else 'before_entry',
            'observation_reason': self._observation_reason,
            'pose_association': self._association,
            'observation_wheel_pose': self._used_pose,
            'time_basis': 'host_receive_time_not_sensor_synchronized',
            'sensor_offset_xy': sensor_position({'x': 0, 'y': 0, 'yaw': 0}, self._offset),
            'active': active})
