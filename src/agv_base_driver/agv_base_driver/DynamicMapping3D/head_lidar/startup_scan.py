"""Independent startup orchestration copied from the deployed fixed-model scan.

Only scan projection/ROI calls differ. All sample counts, stability gates,
optimization, captures and result construction retain the reference flow.
The worker binds these globals after installing its geometry kernels.
The C++ backend also binds this worker for the six-box scan.
"""

def _scan_carriage_fixed_model(ws, *, slope=False, capture=None):
    """Fuse leveled scans and fit an open-rear carriage with size priors."""
    pipeline_started = time.perf_counter()
    phase_started = pipeline_started
    phase_timings_ms = {}
    fit_timings_ms = []

    def mark_phase(name):
        nonlocal phase_started
        now = time.perf_counter()
        phase_timings_ms[name] = round((now - phase_started) * 1000.0, 1)
        phase_started = now

    runtime.carriage_model_diagnostics = None
    model = _required_model_config()
    total_samples, discard_samples = _validate_scan_counts()
    try:
        min_successful_samples = int(CONFIG.get("scan_min_successful_samples", 1))
    except (TypeError, ValueError) as exc:
        raise ValueError("scan_min_successful_samples必须是整数") from exc
    retained_samples = total_samples - discard_samples
    if min_successful_samples < 1 or min_successful_samples > retained_samples:
        raise ValueError(
            "scan_min_successful_samples必须在1到参与计算次数之间"
        )
    frames = []
    frame_raw_packets = []
    attitudes = []
    poses = []
    sensor_origins = []
    extrinsics = []
    raw_point_counts = []
    roi_point_counts = []
    scan_sample_timings = []
    pose_yaws = []
    posture_samples = []
    yaw_span_deg = 0.0
    last_pose = None

    terminal.scan_detail(
        f"车厢扫描模式={'fixed_model_slope' if slope else 'fixed_model'}，固定内壁尺寸="
        f"{model['length_m']:.3f} x {model['width_m']:.3f} m",
        flush=True,
    )
    if not slope:
        terminal.scan_detail(
            "平地 fixed_model 使用旧版 TABLE 0x100 位姿；"
            "不读取高度/坡度，roll=0°、pitch=0°。",
            flush=True,
        )
    preflight_attempts = []
    slope_config = dict(CONFIG.get("slope_compensation", {}) or {}) if slope else {}
    slope_zero = None
    if slope:
        # Slope limits are relative to this run's level zero; do not reject a
        # fixed installation offset during the absolute preflight.
        preflight_model = dict(model)
        preflight_model["max_abs_tilt_deg"] = 180.0
        preflight_attempts = _preflight_controller_attitude(ws, preflight_model)
        slope_zero = _calibrate_slope_zero(ws, model, slope_config)
    read_laser4_from_ws_filter()
    read_laser_from_ws_filter(ws)
    sampler = ScanSampler(CONFIG, slope=slope, target=retained_samples)
    runtime.carriage_model_diagnostics = {"sampling": sampler.stats}
    for sample_index in range(total_samples):
        sample_started = time.perf_counter()
        packet = sampler.read(ws, read_laser_packet_from_ws,
                              discarded=sample_index < discard_samples)
        sample_number = sample_index + 1
        captured_frame = (
            capture.add_frame(packet, sample_number, sample_index < discard_samples)
            if capture is not None else None
        )
        sample_timing = {
            "sample_number": sample_number,
            "laser_request_ms": round((time.perf_counter() - sample_started) * 1000.0, 1),
        }
        if sample_index < discard_samples:
            terminal.scan_detail(f"扫描第{sample_number}次：丢弃", flush=True)
            sample_timing["discarded"] = True
            scan_sample_timings.append(sample_timing)
            continue
        sample_timing["discarded"] = False
        try:
            pose_started = time.perf_counter()
            pose = read_car_pose_from_ws(
                ws, context=f"fixed_model扫描第{sample_number}帧"
            )
            if captured_frame is not None:
                captured_frame["pose"] = {key: pose[key] for key in ("x", "y", "yaw")}
            if slope:
                vehicle = read_agv_pose_attitude_from_ws(ws)
                # Keep the TABLE pose as the sole map-pose source in both modes.
                raw_roll, raw_pitch = _read_raw_controller_attitude(vehicle["attitude"])
                attitude = {"roll": raw_roll, "pitch": raw_pitch}
                relative_limit = math.radians(float(
                    slope_config.get("max_relative_tilt_deg", 6.0)
                ))
                if any(abs(attitude[name] - slope_zero[name]) > relative_limit
                       for name in ("roll", "pitch")):
                    raise RuntimeError(
                        "相对平地零点坡度超过fixed_model_slope的±%.1f°限制"
                        % math.degrees(relative_limit)
                    )
                attitude_source, posture_present = "controller_posture", True
            else:
                # The accepted flat baseline only uses TABLE 0x100 and planar
                # laserOffset. Do not query getAgvStatus here: posture is not
                # part of the flat detector and a missing posture must not
                # interrupt the old working path.
                attitude = {"roll": 0.0, "pitch": 0.0}
                attitude_source, posture_present = "flat_default_zero", False
            if captured_frame is not None:
                captured_frame["attitude"] = dict(attitude)
            sample_timing["pose_read_ms"] = round(
                (time.perf_counter() - pose_started) * 1000.0, 1,
            )
        except Exception as exc:
            runtime.carriage_model_diagnostics = {
                "mode": "fixed_model_slope" if slope else "fixed_model",
                "corner_quality": "BAD",
                "failure_stage": "scan_attitude" if slope else "scan_pose",
                "failed_sample_number": sample_number,
                "attitude_preflight_attempts": preflight_attempts,
                "pose_source": "table_0x100",
            }
            raise RuntimeError(
                f"扫描第{sample_number}次位姿/姿态读取失败，拒绝输出POINT_20：{exc}"
            ) from exc
        extrinsic = packet["laser_offset"]
        if extrinsics:
            offset_delta = max(
                abs(float(extrinsic[name]) - float(extrinsics[0][name]))
                for name in ("x", "y", "yaw")
            )
            if offset_delta > 1e-6:
                raise RuntimeError("扫描期间控制器laserOffset发生变化，拒绝融合")
        extrinsics.append(dict(extrinsic))
        last_pose = dict(pose)
        terminal.scan_detail(
            f"扫描第{sample_number}次：pose_source=table_0x100，"
            f"pose=({pose['x']:.4f},{pose['y']:.4f},{math.degrees(pose['yaw']):.3f}°)，"
            f"laserOffset="
            f"({extrinsic['x']:.3f}, {extrinsic['y']:.3f}, "
            f"{math.degrees(extrinsic['yaw']):.3f}°)，"
            f"roll/pitch={math.degrees(attitude['roll']):.3f}°/"
            f"{math.degrees(attitude['pitch']):.3f}°",
            flush=True,
        )
        polar_points = native_scan_records(packet["scan"])
        raw_point_counts.append(len(polar_points))
        angle_min = float(model.get("roi_angle_min_deg", -100.0))
        angle_max = float(model.get("roi_angle_max_deg", 100.0))
        range_min = float(model.get("roi_range_min_m", 0.5))
        range_max = float(model.get("roi_range_max_m", 10.0))
        polar_points = native_roi_points(
            polar_points, angle_min, angle_max, range_min, range_max,
        )
        roi_point_counts.append(len(polar_points))
        if not polar_points:
            if not frames and not sampler.stats["empty_roi_frames"]:
                terminal.warning("[扫描] 暂未检测到车厢，扫描区域内没有有效点，正在继续采集。")
            sampler.record_empty_roi(min_successful_samples)
            terminal.scan_detail(f"扫描第{sample_number}次：模型ROI内没有有效点", flush=True)
            sample_timing["point_process_ms"] = round(
                (time.perf_counter() - sample_started) * 1000.0
                - sample_timing["laser_request_ms"]
                - sample_timing.get("pose_read_ms", 0.0), 1,
            )
            scan_sample_timings.append(sample_timing)
            continue
        xy = np.asarray([(point["x"], point["y"]) for point in polar_points])
        mapping_pose = dict(pose)
        transform = scan_points_to_map_slope if slope else scan_points_to_map
        transform_kwargs = {
            "pose": mapping_pose, "roll": attitude["roll"], "pitch": attitude["pitch"],
            "extrinsic": extrinsic,
        }
        if slope:
            transform_kwargs.update(
                reference_roll=slope_zero["roll"], reference_pitch=slope_zero["pitch"],
                laser_height_m=float(slope_config["two_d_laser_effective_height_m"]),
            )
        map_points = transform(xy, **transform_kwargs)
        sensor_origin = transform(np.zeros((1, 2), dtype=float), **transform_kwargs)[0]
        frames.append(map_points)
        frame_raw_packets.append(packet)
        attitudes.append((attitude["roll"], attitude["pitch"]))
        poses.append((float(pose["x"]), float(pose["y"])))
        pose_yaws.append(float(pose["yaw"]))
        posture_samples.append({
            "roll": math.degrees(attitude["roll"]),
            "pitch": math.degrees(attitude["pitch"]),
            "controller_posture_present": posture_present,
            "attitude_source": attitude_source,
            "pose": dict(pose),
            "mapping_pose": dict(mapping_pose),
        })
        sensor_origins.append(sensor_origin)
        sample_timing["point_process_ms"] = round(
            (time.perf_counter() - sample_started) * 1000.0
            - sample_timing["laser_request_ms"]
            - sample_timing.get("pose_read_ms", 0.0), 1,
        )
        scan_sample_timings.append(sample_timing)

    if sampler.enabled:
        terminal.scan_detail(
            f"不同点云={sampler.stats['retained']}/{retained_samples}，"
            f"跳过重复={sampler.stats['duplicates']}次，含预丢弃请求={sampler.stats['requests']}次",
            flush=True,
        )
    mark_phase("scan_capture_and_map_transform")

    if len(frames) < min_successful_samples:
        raise RuntimeError(
            "可用于车厢模型拟合的扫描帧不足："
            f"成功{len(frames)}帧，至少需要{min_successful_samples}帧"
        )
    attitudes_array = np.asarray(attitudes)
    tilt_span = np.ptp(attitudes_array, axis=0)
    if np.max(tilt_span) > math.radians(float(model.get("max_tilt_span_deg", 0.5))):
        raise RuntimeError(
            "扫描期间底盘姿态不稳定：roll/pitch跨度="
            f"{math.degrees(tilt_span[0]):.3f}°/{math.degrees(tilt_span[1]):.3f}°"
        )
    poses_array = np.asarray(poses)
    position_span = float(np.max(np.linalg.norm(poses_array - poses_array[0], axis=1)))
    if position_span > float(model.get("max_vehicle_position_span_m", 0.05)):
        raise RuntimeError(f"扫描期间车辆移动了{position_span:.3f}m，拒绝融合")
    if pose_yaws:
        yaw_reference = pose_yaws[0]
        yaw_deltas = [
            math.atan2(math.sin(value - yaw_reference), math.cos(value - yaw_reference))
            for value in pose_yaws
        ]
        yaw_span_deg = math.degrees(max(yaw_deltas) - min(yaw_deltas))
        if yaw_span_deg > float(model.get("max_vehicle_yaw_span_deg", 0.5)):
            raise RuntimeError(
                f"扫描期间地图yaw跨度为{yaw_span_deg:.3f}°，拒绝融合"
            )
    pre_voxel_point_count = int(sum(len(frame) for frame in frames))
    fused = voxel_downsample(np.vstack(frames), float(model.get("voxel_size_m", 0.025)))
    plot_prefix = datetime.now().strftime("fixed_model_%Y%m%d_%H%M%S_%f")
    diagnostic_plot_paths = _save_fixed_model_plots(
        fused, fused, None, model, prefix=plot_prefix,
    )
    mark_phase("voxel_fusion_and_before_plot")
    scan_diagnostics = {
        "mode": "fixed_model_slope" if slope else "fixed_model",
        "pose_source": "table_0x100",
        "attitude_source": posture_samples[-1]["attitude_source"],
        "carriage_length_m": float(model["length_m"]),
        "carriage_width_m": float(model["width_m"]),
        "roi_angle_min_deg": float(model.get("roi_angle_min_deg", -100.0)),
        "roi_angle_max_deg": float(model.get("roi_angle_max_deg", 100.0)),
        "roi_range_min_m": float(model.get("roi_range_min_m", 0.5)),
        "roi_range_max_m": float(model.get("roi_range_max_m", 10.0)),
        "raw_point_counts": list(raw_point_counts),
        "roi_point_counts": list(roi_point_counts),
        "pre_voxel_point_count": pre_voxel_point_count,
        "fused_point_count": int(len(fused)),
        "successful_frame_count": len(frames),
        "vehicle_position_span_m": position_span,
        "vehicle_yaw_span_deg": yaw_span_deg,
        "laser_offset": extrinsics[0],
        "pose_samples": [item["pose"] for item in posture_samples],
        "mapping_pose_samples": [item["mapping_pose"] for item in posture_samples],
        "scan_sample_timings_ms": scan_sample_timings,
        "sampling": sampler.stats,
    }
    terminal.scan_detail(
        "车厢点云统计："
        f"有效帧={len(frames)}/{retained_samples}，"
        f"各帧ROI点数={roi_point_counts}，"
        f"体素前点数={pre_voxel_point_count}，"
        f"体素后融合点数={len(fused)}，"
        f"体素尺寸={float(model.get('voxel_size_m', 0.025)):.3f}m",
        flush=True,
    )
    terminal.scan_detail(
        "扫描阶段耗时："
        f"getLaser={sum(item['laser_request_ms'] for item in scan_sample_timings):.0f}ms，"
        f"位姿读取={sum(item.get('pose_read_ms', 0.0) for item in scan_sample_timings):.0f}ms，"
        f"点云转换={sum(item.get('point_process_ms', 0.0) for item in scan_sample_timings):.0f}ms",
        flush=True,
    )
    try:
        frame_estimates = []
        frame_estimate_indices = []
        frame_failures = []
        frame_min_total = int(model.get(
            "frame_min_total_inliers",
            max(12, int(model.get("min_total_inliers", 24)) // 3),
        ))
        # Stationary scans frequently contain byte-for-byte duplicate clouds.
        # Fit each distinct cloud once, then reuse its estimate for the
        # duplicate frame indices so temporal consistency keeps all samples.
        unique_frames = []
        unique_frame_indices = []
        frame_to_unique = {}
        signatures = {}
        for frame_index, frame in enumerate(frames):
            signature = (frame.shape, frame.tobytes())
            unique_index = signatures.get(signature)
            if unique_index is None:
                unique_index = len(unique_frames)
                signatures[signature] = unique_index
                unique_frames.append(frame)
                unique_frame_indices.append(frame_index)
            frame_to_unique[frame_index] = unique_index
        unique_estimates = {}
        unique_failures = {}
        expected_yaws = [
            _expected_carriage_axis_yaw(
                model, posture_samples[index]["mapping_pose"], extrinsics[0],
            )
            for index in range(len(frames))
        ]
        def _run_fit_pass(active_model):
            nonlocal frame_estimates, frame_estimate_indices, frame_failures
            frame_estimates = []
            frame_estimate_indices = []
            frame_failures = []
            fused_fit_started = time.perf_counter()
            fast_estimate = None
            fast_accepted_indices = []
            fast_frame_quality = []
            fast_fit_failure = None
            fast_fused = None
            try:
                fast_result = _fit_fused_frame_estimate(
                    frames, sensor_origins, expected_yaws, active_model, frame_min_total,
                    fused_points=fused,
                )
                (fast_estimate, fast_accepted_indices, fast_fused,
                 fast_frame_quality, fast_frame_estimates) = fast_result
            except CarriageModelError as exc:
                fast_fit_failure = {"reason": exc.reason, "diagnostics": exc.diagnostics}
            fit_timings_ms.append({
                "fit_mode": "fused_cloud_frame_refine",
                "duration_ms": round((time.perf_counter() - fused_fit_started) * 1000.0, 1),
                "status": "ok" if fast_estimate is not None else "fallback",
                "point_count": int(len(fast_fused)) if fast_fused is not None else None,
            })
            if fast_estimate is not None:
                frame_estimate_indices = list(fast_accepted_indices)
                frame_estimates = list(fast_frame_estimates)
                frame_failures = [
                    {
                        "frame_index": item["frame_index"],
                        "reason": "该帧局部精修后的车厢模型质量不足",
                        "diagnostics": item,
                    }
                    for item in fast_frame_quality if not item["accepted"]
                ]
                scan_diagnostics["fused_fit_fast_path"] = True
                scan_diagnostics["fused_fit_frame_quality"] = fast_frame_quality
                scan_diagnostics["fused_fit_failure"] = None
            else:
                if fast_fit_failure is None:
                    fast_fit_failure = {
                        "reason": "融合模型未通过足够帧的独立质量检查",
                        "diagnostics": {"frame_quality": fast_frame_quality},
                    }
                scan_diagnostics["fused_fit_fast_path"] = False
                scan_diagnostics["fused_fit_frame_quality"] = fast_frame_quality
                scan_diagnostics["fused_fit_failure"] = fast_fit_failure
                for unique_index, frame in enumerate(unique_frames):
                    frame_index = unique_frame_indices[unique_index]
                    fit_started = time.perf_counter()
                    try:
                        unique_estimates[unique_index] = _fit_fixed_model_estimate(
                            frame,
                            sensor_origin=sensor_origins[frame_index],
                            model=active_model,
                            expected_yaw=expected_yaws[frame_index],
                            min_total_inliers=frame_min_total,
                            strict=True,
                        )
                    except CarriageModelError as exc:
                        unique_failures[unique_index] = {
                            "frame_index": frame_index,
                            "reason": exc.reason,
                            "diagnostics": exc.diagnostics,
                        }
                    fit_timings_ms.append({
                        "fit_mode": "individual_frame",
                        "unique_frame_index": unique_index,
                        "source_frame_index": frame_index,
                        "duration_ms": round((time.perf_counter() - fit_started) * 1000.0, 1),
                        "status": "ok" if unique_index in unique_estimates else "failed",
                        "point_count": int(len(frame)),
                    })
                for frame_index in range(len(frames)):
                    unique_index = frame_to_unique[frame_index]
                    if unique_index in unique_estimates:
                        frame_estimates.append(unique_estimates[unique_index])
                        frame_estimate_indices.append(frame_index)
                    elif unique_index in unique_failures:
                        failure = dict(unique_failures[unique_index])
                        failure["frame_index"] = frame_index
                        frame_failures.append(failure)
            mark_phase("unique_frame_fits")
            scan_diagnostics["unique_fit_frame_count"] = len(unique_frames)
            scan_diagnostics["ransac_fit_count"] = len(fit_timings_ms)
            if not frame_estimates:
                failure_diagnostics = {
                    "frame_fit_failures": frame_failures,
                }
                if frame_failures:
                    first_failure = frame_failures[0].get("diagnostics")
                    if isinstance(first_failure, dict):
                        # Keep the first concrete active_model diagnostic at the top
                        # level for existing log readers, while retaining all
                        # frame failures above for multi-frame analysis.
                        failure_diagnostics.update(first_failure)
                raise CarriageModelError(
                    "没有任何帧通过车厢三墙拟合",
                    failure_diagnostics,
                )
            estimate, consistent_estimates = _aggregate_frame_estimates(
                frame_estimates, active_model,
            )
            consistent_ids = {id(item) for item in consistent_estimates}
            consistent_corners = np.asarray(
                [item.front_left for item in consistent_estimates], dtype=float,
            )
            frame_corner_spread_m = float(np.max(np.linalg.norm(
                consistent_corners - np.asarray(estimate.front_left, dtype=float),
                axis=1,
            )))
            accepted_frame_indices = [
                frame_index
                for frame_index, frame_estimate in zip(
                    frame_estimate_indices, frame_estimates,
                )
                if id(frame_estimate) in consistent_ids
            ]
            if not accepted_frame_indices:
                raise CarriageModelError("一致帧没有可用点云", {})
            accepted_fused = voxel_downsample(
                np.vstack([frames[index] for index in accepted_frame_indices]),
                float(active_model.get("voxel_size_m", 0.025)),
            )
            fused_quality = evaluate_carriage_estimate(
                accepted_fused, estimate, length_m=float(active_model["length_m"]),
                width_m=float(active_model["width_m"]),
                threshold_m=float(active_model.get("ransac_threshold_m", 0.04)),
            )
            mark_phase("frame_aggregation_and_fused_quality")
            min_total = int(active_model.get("min_total_inliers", 24))
            min_front = float(active_model.get("min_front_coverage_m", 0.8))
            min_side = float(active_model.get("min_side_coverage_m", 1.0))
            max_rms_allowed = float(active_model.get("max_rms_error_m", 0.05))
            if (
                fast_estimate is not None
                and (
                    fused_quality["inlier_count"] < min_total
                    or fused_quality["rms"] > max_rms_allowed
                    or fused_quality["coverages"][0] < min_front
                    or fused_quality["coverages"][1] < min_side
                    or fused_quality["coverages"][2] < min_side
                )
            ):
                fast_quality = evaluate_carriage_estimate(
                    accepted_fused, fast_estimate, length_m=float(active_model["length_m"]),
                    width_m=float(active_model["width_m"]),
                    threshold_m=float(active_model.get("ransac_threshold_m", 0.04)),
                )
                if (
                    fast_quality["inlier_count"] >= min_total
                    and fast_quality["rms"] <= max_rms_allowed
                    and fast_quality["coverages"][0] >= min_front
                    and fast_quality["coverages"][1] >= min_side
                    and fast_quality["coverages"][2] >= min_side
                ):
                    estimate = fast_estimate
                    fused_quality = fast_quality
            if (
                fused_quality["inlier_count"] < min_total
                or fused_quality["rms"] > max_rms_allowed
                or fused_quality["coverages"][0] < min_front
                or fused_quality["coverages"][1] < min_side
                or fused_quality["coverages"][2] < min_side
            ):
                raise CarriageModelError(
                    "多帧聚合后的三墙模型质量不足",
                    {
                        "fused_quality": {
                            "inlier_count": fused_quality["inlier_count"],
                            "rms_error_m": fused_quality["rms"],
                            "front_coverage_m": fused_quality["coverages"][0],
                            "left_coverage_m": fused_quality["coverages"][1],
                            "right_coverage_m": fused_quality["coverages"][2],
                        },
                        "required_min_total_inliers": min_total,
                        "required_front_coverage_m": min_front,
                        "required_side_coverage_m": min_side,
                    },
                )
            # The frame median is the pose estimate.  Replace its quality fields
            # with the quality measured on the actually accepted fused cloud, then
            # save the after-fit image and expose the per-frame diagnostics.
            estimate = CarriageModelEstimate(
                front_left=estimate.front_left,
                yaw=estimate.yaw,
                rms_error_m=float(fused_quality["rms"]),
                inlier_count=int(fused_quality["inlier_count"]),
                front_coverage_m=float(fused_quality["coverages"][0]),
                left_coverage_m=float(fused_quality["coverages"][1]),
                right_coverage_m=float(fused_quality["coverages"][2]),
                point_count=len(accepted_fused),
                observed_side_distance_m=estimate.observed_side_distance_m,
                observed_length_m=estimate.observed_length_m,
            )
            return (estimate, consistent_estimates, frame_corner_spread_m,
                    accepted_frame_indices, accepted_fused, fused_quality)

        active_model = model
        try:
            (estimate, consistent_estimates, frame_corner_spread_m,
             accepted_frame_indices, accepted_fused, fused_quality) = _run_fit_pass(model)
        except CarriageModelError as tier1_exc:
            if slope:
                raise
            from FirstAutoTestV8.core.glare_guard import (
                make_glare_tier2_model, verify_glare_dropout,
            )
            tier2_model = make_glare_tier2_model(model)
            try:
                (estimate, consistent_estimates, frame_corner_spread_m,
                 accepted_frame_indices, accepted_fused, fused_quality) = _run_fit_pass(tier2_model)
            except CarriageModelError:
                raise tier1_exc
            glare_ok, glare_diag = verify_glare_dropout(
                [frame_raw_packets[i] for i in accepted_frame_indices],
                [posture_samples[i]['mapping_pose'] for i in accepted_frame_indices],
                [extrinsics[i] for i in accepted_frame_indices],
                estimate, model, fused_quality=fused_quality,
            )
            if not glare_ok:
                scan_diagnostics['glare_tier2_rejection'] = glare_diag
                raise tier1_exc
            active_model = tier2_model
            scan_diagnostics['glare_tier2_verification'] = glare_diag
            terminal.scan_detail(
                f"[反光印证通道] 物理零穿透验证通过：RMS={glare_diag['rms_error_m']*1000:.1f}mm，"
                f"前墙点密度={glare_diag['front_density_pts_m']:.0f}点/m，"
                f"穿透率(前/左/右)={glare_diag['walls']['front']['penetration_ratio']:.1%}/"
                f"{glare_diag['walls']['left']['penetration_ratio']:.1%}/"
                f"{glare_diag['walls']['right']['penetration_ratio']:.1%}",
                flush=True,
            )
        carriage_yaw, yaw_diagnostics = _select_carriage_yaw(
            [(frames[index], frame_estimate)
             for index, frame_estimate in zip(frame_estimate_indices, frame_estimates)
             if index in accepted_frame_indices],
            estimate, active_model,
        )
        estimate, carriage_yaw, yaw_diagnostics = _select_carriage_corner(
            accepted_fused, estimate, active_model, carriage_yaw, yaw_diagnostics,
        )
        diagnostic_plot_paths.extend(_save_fixed_model_plots(
            fused, accepted_fused, estimate, model, prefix=plot_prefix,
        ))
        mark_phase("after_fit_plot")
        scan_diagnostics.update({
            "frame_fit_count": len(frame_estimates),
            "frame_fit_failures": frame_failures,
            "consistent_frame_count": len(consistent_estimates),
            "frame_corner_spread_m": frame_corner_spread_m,
            "accepted_frame_indices": accepted_frame_indices,
            "accepted_fused_point_count": int(len(accepted_fused)),
            "frame_estimates": [
                {
                    "front_left": item.front_left,
                    "yaw": item.yaw,
                    "inlier_count": item.inlier_count,
                    "front_coverage_m": item.front_coverage_m,
                    "left_coverage_m": item.left_coverage_m,
                    "right_coverage_m": item.right_coverage_m,
                    "rms_error_m": item.rms_error_m,
                    "observed_side_distance_m": item.observed_side_distance_m,
                }
                for item in frame_estimates
            ],
            "diagnostic_plot_paths": diagnostic_plot_paths,
        })
    except CarriageModelError as exc:
        runtime.carriage_model_diagnostics = {
            **scan_diagnostics,
            "corner_quality": "BAD",
            "failure_stage": "model_fit",
            "model_failure_reason": exc.reason,
            "model_failure_diagnostics": exc.diagnostics,
        }
        diagnostics = exc.diagnostics or {}
        best = diagnostics.get("best_coverage_candidate")
        detail = ""
        if isinstance(best, dict):
            detail = (
                f"；最接近正面长度={float(best.get('front_length_m', 0.0)):.3f}m"
                f"；正面覆盖={float(best.get('front_coverage_m', 0.0)):.3f}m"
                f"；左侧覆盖={float(best.get('left_coverage_m', 0.0)):.3f}m"
                f"；右侧覆盖={float(best.get('right_coverage_m', 0.0)):.3f}m"
                f"；侧墙间距={float(best.get('side_distance_m', 0.0)):.3f}m"
            )
        terminal.scan_detail(
            "车厢拟合失败："
            f"候选线={diagnostics.get('line_candidates', '未知')}，"
            f"平行侧墙组合={diagnostics.get('side_pair_count', '未知')}，"
            f"垂直组合={diagnostics.get('orthogonal_pair_count', '未知')}，"
            f"最近侧墙间距={diagnostics.get('closest_side_distance_m', '未知')}，"
            f"最近侧墙间距误差={diagnostics.get('closest_side_distance_error_m', '未知')}，"
            f"最近正面长度={diagnostics.get('closest_front_length_m', '未知')}，"
            f"最接近候选={diagnostics.get('best_coverage_candidate', '无')}；"
            f"原因={exc.reason}{detail}", flush=True,
        )
        if isinstance(best, dict):
            rejected_paths = _save_fixed_model_plots(
                fused, fused, None, model,
                prefix=plot_prefix + "_rejected",
                rejected=best,
            )
            if rejected_paths:
                runtime.carriage_model_diagnostics["diagnostic_plot_paths"] = rejected_paths
                terminal.scan_detail("  最接近候选诊断图片=" + "，".join(rejected_paths), flush=True)
        if not frame_estimates:
            raise RuntimeError(
                "未检测到完整车厢轮廓：有点云，但未能识别前墙和两侧墙，请检查遮挡和停车位置后重扫"
            ) from exc
        raise RuntimeError(
            "车厢模型置信度不足，停止并要求重扫："
            f"{exc}；诊断={exc.diagnostics}"
        ) from exc

    point20_config = CONFIG.get("point20_base", {})
    point_20 = point_from_line_distances(
        carriage_yaw,
        float(point20_config.get("前后偏移", CONFIG["first_point_delX"])),
        float(point20_config.get("横向偏移", CONFIG["first_point_delY"])),
        estimate.front_left,
    )
    yaw_offset = math.radians(float(point20_config.get("yaw偏移", 0.0)))
    point_20 = (point_20[0], point_20[1], point_20[2] + yaw_offset)
    # 车厢模型的原始可见几何量和路线使用的 POINT_20 不能混为一谈。
    # front_left 是雷达拟合出来的车厢前左角；point_20 仅是在这个角上
    # 按 point20_base 的车厢局部前后/横向距离平移得到。后续取货误差
    # 补偿会在 workflow 中单独记录 before_points/after_points，不在此处
    # 改写扫描结果。
    point20_construction = {
        "raw_corner_front_left": estimate.front_left,
        "carriage_yaw_rad": carriage_yaw,
        "carriage_yaw_deg": math.degrees(carriage_yaw),
        "geometry_offset": {
            "longitudinal_m": float(point20_config.get(
                "前后偏移", CONFIG["first_point_delX"]
            )),
            "lateral_m": float(point20_config.get(
                "横向偏移", CONFIG["first_point_delY"]
            )),
            "yaw_offset_deg": float(point20_config.get("yaw偏移", 0.0)),
        },
        "point_20_after_geometry_offset": point_20,
        "later_pickup_compensation": "not_applied_at_scan",
    }
    front_left_sensor_xy = None
    if not slope:
        # Diagnostic only: compare scans taken from the same physical station
        # without mixing a changed map origin into the corner coordinates.
        sensor_map_origin = np.mean(sensor_origins, axis=0)
        map_yaw = math.atan2(
            float(np.mean([math.sin(item["mapping_pose"]["yaw"])
                           for item in posture_samples])),
            float(np.mean([math.cos(item["mapping_pose"]["yaw"])
                           for item in posture_samples])),
        )
        sensor_map_yaw = map_yaw + float(extrinsics[0]["yaw"])
        delta = np.asarray(estimate.front_left, dtype=float) - sensor_map_origin
        c, s = math.cos(sensor_map_yaw), math.sin(sensor_map_yaw)
        front_left_sensor_xy = (
            float(c * delta[0] + s * delta[1]),
            float(-s * delta[0] + c * delta[1]),
        )
    runtime.carriage_model_diagnostics = {
        **scan_diagnostics,
        "mode": "fixed_model_slope" if slope else "fixed_model",
        "attitude_preflight_attempts": preflight_attempts,
        "pose_source": "table_0x100",
        "attitude_source": posture_samples[-1]["attitude_source"] if posture_samples else None,
        "controller_posture_present": all(
            item["controller_posture_present"] for item in posture_samples
        ) if posture_samples else False,
        "pose_samples": [item["pose"] for item in posture_samples],
        "attitude_samples": posture_samples,
        "slope_reference": slope_zero,
        "two_d_laser_effective_height_m": (
            float(slope_config["two_d_laser_effective_height_m"])
            if slope else None
        ),
        "successful_frame_count": len(frames),
        "raw_point_counts": list(raw_point_counts),
        "roi_point_counts": list(roi_point_counts),
        "pre_voxel_point_count": pre_voxel_point_count,
        "fused_point_count": estimate.point_count,
        "inlier_count": estimate.inlier_count,
        "rms_error_m": estimate.rms_error_m,
        "front_coverage_m": estimate.front_coverage_m,
        "left_coverage_m": estimate.left_coverage_m,
        "right_coverage_m": estimate.right_coverage_m,
        "observed_side_distance_m": estimate.observed_side_distance_m,
        "observed_length_m": estimate.observed_length_m,
        "roll_samples_deg": [math.degrees(value[0]) for value in attitudes],
        "pitch_samples_deg": [math.degrees(value[1]) for value in attitudes],
        "vehicle_position_span_m": position_span,
        "vehicle_yaw_span_deg": yaw_span_deg,
        "laser_offset": extrinsics[0],
        "front_left": estimate.front_left,
        "front_left_sensor_xy": front_left_sensor_xy,
        "yaw": carriage_yaw,
        "yaw_selection": yaw_diagnostics,
        "point_20": point_20,
        "point20_construction": point20_construction,
        "phase_timings_ms": dict(phase_timings_ms),
        "fit_timings_ms": list(fit_timings_ms),
        "total_pipeline_ms": round((time.perf_counter() - pipeline_started) * 1000.0, 1),
    }
    _print_fixed_model_fit(estimate, model, diagnostic_plot_paths)
    CONFIG["CarriageAngle"] = carriage_yaw
    fitted_length = getattr(estimate, "observed_length_m", None) or float(model["length_m"])
    fitted_width = getattr(estimate, "observed_side_distance_m", None) or float(model["width_m"])
    CONFIG["CarriageLength"] = fitted_length
    CONFIG["CarriageWidth"] = fitted_width
    scan_pose = (last_pose["x"], last_pose["y"], last_pose["yaw"])
    terminal.scan_detail(
        "车厢模型拟合成功："
        f"点数={estimate.point_count}，内点={estimate.inlier_count}，"
        f"RMS={estimate.rms_error_m:.3f}m，"
        f"拟合尺寸={fitted_length:.3f}x{fitted_width:.3f}m，"
        f"前/左/右覆盖={estimate.front_coverage_m:.2f}/"
        f"{estimate.left_coverage_m:.2f}/{estimate.right_coverage_m:.2f}m，"
        f"yaw={math.degrees(estimate.yaw):.3f}°",
        flush=True,
    )
    left_yaw = yaw_diagnostics["left_wall_yaw_rad"]
    left_text = f"{math.degrees(left_yaw):.6f}°" if left_yaw is not None else "不可用"
    difference = yaw_diagnostics["yaw_difference_deg"]
    difference_text = f"{difference:+.6f}°" if difference is not None else "不可用"
    terminal.scan_detail(
        f"车厢航向：三墙={math.degrees(estimate.yaw):.6f}°，左墙={left_text}，"
        f"差值={difference_text}；采用{'左墙' if yaw_diagnostics['source'] == 'left_wall' else '三墙模型'}"
        f"={math.degrees(carriage_yaw):.6f}°",
        flush=True,
    )
    if not slope:
        terminal.scan_detail(
            "多帧角点稳定性："
            f"通过帧={len(consistent_estimates)}，"
            f"帧角点最大离散={frame_corner_spread_m * 1000.0:.1f}mm",
            flush=True,
        )
    total_pipeline_ms = round((time.perf_counter() - pipeline_started) * 1000.0, 1)
    phase_text = "，".join(
        f"{name}={duration:.0f}ms" for name, duration in phase_timings_ms.items()
    )
    fit_total_ms = sum(item["duration_ms"] for item in fit_timings_ms)
    terminal.scan_detail(
        "fixed_model耗时："
        f"总计={total_pipeline_ms:.0f}ms，"
        f"RANSAC={len(fit_timings_ms)}次/{fit_total_ms:.0f}ms，"
        f"输入唯一帧={len(unique_frames)}；阶段={phase_text}",
        flush=True,
    )
    terminal.scan_detail(
        "POINT_20构造（未做取货补偿）："
        f"原始前左角=({estimate.front_left[0]:.4f},{estimate.front_left[1]:.4f})"
        f" -> 局部偏移(前后={point20_construction['geometry_offset']['longitudinal_m']:.3f}m，"
        f"横向={point20_construction['geometry_offset']['lateral_m']:.3f}m)"
        f" -> 基础POINT_20=({point_20[0]:.4f},{point_20[1]:.4f},"
        f"{math.degrees(point_20[2]):.3f}°)",
        flush=True,
    )
    return CarriageScanResult(
        point_20=point_20, carriage_length=fitted_length,
        carriage_width=fitted_width, carriage_angle=carriage_yaw,
        scan_pose=scan_pose, front_left=estimate.front_left,
        wall_reference=yaw_diagnostics.get("wall_reference"),
    )

