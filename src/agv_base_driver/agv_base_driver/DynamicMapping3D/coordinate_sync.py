"""Per-batch SE(2) synchronization under an explicit start-frame convention.

New batches assume saving preserves the mapping frame. This is a recorded
operating assumption, not API proof. Older evidence-based batches keep their
original policy and cannot silently acquire this assumption.
"""
import copy
from dataclasses import asdict
from datetime import datetime, timezone
import json
import math
from pathlib import Path

from .map_transform import FrameRef, FramedData, MapTransform2D, digest, numbers, pose2
from .geometry import residual
from .session import WaitingForReturn

DEFAULTS = dict(enabled=False, points={}, routes={}, evidence_file=None,
                frame_policy="start_origin", save_position_tolerance_m=.05,
                save_yaw_tolerance_deg=2.)
GEOMETRY_KEYS = ("active_box_layout","box_layouts","point20_base","turnaround_use_yaw_correction",
                 "turnaround_box_geometry","turnaround_box_geometry_by_box","x_offset","y_offset","yaw_offset",
                 "point16_y_offset_from_point20","point17_y_offset_from_point20","point18_y_offset_from_point20",
                 "point18_to_point20_distance","second_box_point16_lateral_offset","point_4_confirmation_mode")


def geometry_signature(config):
    # Deliberately exclude measured CarriageAngle/Length/Width and scan settings.
    if config.get('六箱定位算法', 1) == 2:
        offsets = dict(config['point20_base_algorithm2'])
        if offsets.get('中线计算方式') == 1:
            offsets.pop('中线计算方式')  # Same geometry as snapshots taken before the switch existed.
        return digest(dict(algorithm='carriage_center_v2', offsets=offsets,
                           parameters={key: config.get(key) for key in GEOMETRY_KEYS}))
    return digest(dict(algorithm='carriage_frame_v1',
                       parameters={key: config.get(key) for key in GEOMETRY_KEYS}))


class WaitingForFrame(WaitingForReturn):
    """No final-frame evidence; keep map and session, return CLI exit code 3."""


def now():
    return datetime.now(timezone.utc).isoformat()


def enabled(cfg):
    return cfg.get("coordinate_sync", {}).get("enabled", False)


def validate_config(value):
    if not isinstance(value, dict) or set(value)-set(DEFAULTS):
        raise ValueError("coordinate_sync配置字段无效")
    result = copy.deepcopy(DEFAULTS)
    result.update(copy.deepcopy(value))
    if not isinstance(result["enabled"], bool):
        raise ValueError("coordinate_sync.enabled必须是布尔值")
    if result["frame_policy"] not in ("start_origin", "evidence"):
        raise ValueError("frame_policy只能为start_origin或evidence")
    for key in ("save_position_tolerance_m", "save_yaw_tolerance_deg"):
        value = result[key]
        if isinstance(value, bool) or not math.isfinite(float(value)) or float(value) <= 0:
            raise ValueError("保存坐标检查门限必须为有限正数："+key)
        result[key] = float(value)
    if result["evidence_file"] is not None and (not isinstance(result["evidence_file"], str) or not result["evidence_file"].strip()):
        raise ValueError("evidence_file必须是本机证据JSON路径或null")
    for category in ("points", "routes"):
        if not isinstance(result[category], dict):
            raise ValueError("同步点位及路线登记必须为对象")
        for name, item in result[category].items():
            if not isinstance(name, str) or not name or not isinstance(item, dict):
                raise ValueError("同步条目格式无效")
            if set(item) != {"map_id", "kind", "value"}:
                raise ValueError("同步条目需要map_id/kind/value")
            FrameRef(item["map_id"], "configuration")
            kind, value = item["kind"], item["value"]
            if category == "routes" and kind != "route":
                raise ValueError("路线必须显式标记route")
            if kind == "pose": pose2(value)
            elif kind in ("point", "vector"): numbers(value, 2)
            elif kind == "direction": pose2((0, 0, value))
            elif kind == "geometry": json.dumps(value, allow_nan=False)
            elif kind == "route":
                # Validate TABLE shape using an identity numeric transform.
                t = MapTransform2D(FrameRef("a", "config"), FrameRef("b", "config"), (0, 0), 0, "validate")
                t.transform_route(value)
            else: raise ValueError("未知同步类型："+str(kind))
    return result


def check_mode(session, cfg):
    record = session.coordinate_sync
    if record is not None and not enabled(cfg):
        raise ValueError("本批次启用了坐标同步，不能关闭配置绕过最终坐标检查")
    if enabled(cfg) and record is None and session.phase != "NEW":
        raise ValueError("旧批次缺少S_W/E_W和全局快照，不能中途启用坐标同步")
    if enabled(cfg) and cfg["pickup_mode"] not in ("manual", "ok_only"):
        raise ValueError("坐标同步支持manual或ok_only交接，未启动动作")
    if record is not None:
        frame_policy(record)  # Missing policy means an older evidence batch.


def start_record(session, cfg, scan=None):
    validate_bindings(session.global_map,cfg)
    source_items = {}
    for category in ("points", "routes"):
        for name, item in cfg["coordinate_sync"][category].items():
            source_items[category+"/"+name] = dict(kind=item["kind"], value=copy.deepcopy(item["value"]))
    if cfg["via_global_pose"] is not None:
        if cfg["via_global_map"] != session.global_map:
            raise ValueError("P所属全局地图不匹配")
        source_items["via/P"] = dict(kind="pose", value=pose2(cfg["via_global_pose"]))
    if scan is not None:
        source_items.update(copy.deepcopy(scan["items"]))
    return dict(schema_version=1, frame_policy=cfg["coordinate_sync"].get("frame_policy", "start_origin"),
                batch_id=session.batch_id, global_map=session.global_map,
                local_map=session.local_map, status="collecting", S_G=pose2(session.global_s),
                S_W=None, E_W=None, E_L=None, S_L=None, scan_global=copy.deepcopy(scan),
                original_items=source_items, observations={}, source_hash=digest(source_items),
                independent_validation="未独立验证", created_at=now())


def validate_bindings(global_map, cfg):
    for category in ("points", "routes"):
        for item in cfg["coordinate_sync"][category].values():
            if item["map_id"] != global_map:
                raise ValueError("登记点位所属地图与本批次全局地图不一致")


def scan_snapshot(scan, diagnostics):
    """Keep the detector contract: only front-left is directly exposed.

    Other corners are reconstructed with MODEL yaw, not selected left-wall yaw.
    """
    raw = asdict(scan)
    if not isinstance(diagnostics, dict) or diagnostics.get("mode") != "fixed_model":
        raise ValueError("同步扫描首轮要求fixed_model诊断，不能猜测角点")
    if scan.front_left is None:
        raise ValueError('扫描结果缺少物理前左角，禁止生成地图交接数据')
    front = numbers(scan.front_left, 2)
    recorded = numbers(diagnostics["front_left"], 2)
    if math.dist(front, recorded) > 1e-6:
        raise ValueError('扫描结果和诊断的前左角不一致')
    model_yaw = pose2((0, 0, diagnostics["yaw_selection"]["model_yaw_rad"]))[2]
    length, width = float(raw["carriage_length"]), float(raw["carriage_width"])
    if not all(math.isfinite(v) and v > 0 for v in (length, width)):
        raise ValueError("车厢尺寸无效")
    u = math.cos(model_yaw), math.sin(model_yaw)
    n = -u[1], u[0]
    corners = dict(front_left=front,
                   front_right=(front[0]+width*n[0], front[1]+width*n[1]),
                   rear_left=(front[0]+length*u[0], front[1]+length*u[1]),
                   rear_right=(front[0]+length*u[0]+width*n[0], front[1]+length*u[1]+width*n[1]))
    items = {"scan/corner/"+name: dict(kind="point", value=point) for name, point in corners.items()}
    items.update({"scan/base20": dict(kind="pose", value=pose2(raw["point_20"])),
                  "scan/pose": dict(kind="pose", value=pose2(raw["scan_pose"])),
                  "scan/carriage_yaw": dict(kind="direction", value=raw["carriage_angle"]),
                  "scan/model_yaw": dict(kind="direction", value=model_yaw),
                  "scan/dimensions": dict(kind="geometry", value=dict(length=length, width=width))})
    return dict(result=raw, items=items,
                corner_sources={name: "measured_fit" if name == "front_left" else "model_reconstructed" for name in corners},
                diagnostics=copy.deepcopy(diagnostics))


def capture_candidate(record, e_w, observation, *, motion_unchanged):
    record["E_W"] = pose2(e_w)
    record["observations"]["post_save"] = copy.deepcopy(observation)
    record["motion_unchanged"] = motion_unchanged is True
    record["candidate_id"] = candidate_key(record)
    p = observation.get("pose") if isinstance(observation, dict) else None
    if p is not None:
        distance, angle = residual(pose2(p), record["E_W"])
        record["candidate_delta"] = dict(position_m=distance, yaw_rad=angle,
                                         meaning="仅E处读数差异，不证明历史S有效")
    record["status"] = "candidate"


def candidate_key(record):
    return digest(dict(batch=record["batch_id"],map=record["local_map"],start=record["S_W"],
                       end=record["E_W"],saved=record.get("save_started_at"),
                       observation=record["observations"]["post_save"]))


def read_evidence(path):
    if not path:
        raise WaitingForFrame("最终E归属和W/L关系尚未确认；候选数据已保存")
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    except (OSError,ValueError) as exc:
        raise WaitingForFrame("最终坐标证据不可读取："+str(exc)) from exc
    if not isinstance(data, dict): raise ValueError("坐标证据必须是JSON对象")
    return data


def frame_policy(record):
    policy = record.get("frame_policy", "evidence")
    if policy not in ("start_origin", "evidence"):
        raise ValueError("本批次坐标约定无效")
    return policy


def resolve_record(record, cfg):
    """Use the policy persisted at batch creation, never a new config default."""
    if frame_policy(record) == "start_origin":
        return resolve_start_origin(record, cfg)
    return resolve(record, read_evidence(cfg["coordinate_sync"]["evidence_file"]), cfg)


def resolve_start_origin(record, cfg):
    result = copy.deepcopy(record)
    if frame_policy(result) != "start_origin":
        raise ValueError("旧证据批次不能自动改用S原点约定")
    if not result.get("S_W") or not result.get("E_W") or not result.get("candidate_id"):
        raise WaitingForFrame("缺少局部S、保存前E或保存后采样，保留地图等待核对")
    if result["candidate_id"] != candidate_key(result):
        raise ValueError("保存观测或锚点已改变")
    if result.get("motion_unchanged") is not True:
        raise WaitingForFrame("保存E期间车辆未确认持续停车，不能采用旧E初始化")
    observation = result["observations"]["post_save"]
    if (observation.get("phase") != "post_save_before_stop"
            or observation.get("source") != "sse/location3d"
            or not isinstance(observation.get("stable_samples"), list)
            or len(observation["stable_samples"]) < cfg["stable_samples"]):
        raise WaitingForFrame("保存完成后未取得稳定E采样，保留地图等待核对")
    try:
        e_l = pose2(observation["pose"])
        observed = datetime.fromisoformat(observation["received_at"])
        saved = datetime.fromisoformat(result["save_started_at"])
        if observed.tzinfo is None or saved.tzinfo is None or observed < saved:
            raise ValueError("采样时间不在保存之后")
    except (ValueError, TypeError, KeyError) as exc:
        raise WaitingForFrame("保存后的E读数或采样时间无效") from exc
    # Validate the whole stable window, not just its last sample.
    last_seq = -1
    for sample in observation["stable_samples"]:
        seq = sample.get("sample_seq")
        distance, angle = residual(pose2(sample["pose2d"]), e_l)
        if (not isinstance(seq, int) or seq <= last_seq
                or sample.get("name") != observation.get("name")
                or distance > cfg["anchor_position_span_m"]
                or angle > math.radians(cfg["anchor_yaw_span_deg"])):
            raise WaitingForFrame("保存后E采样不稳定或地图读数发生变化")
        last_seq = seq
    limits = dict(position_m=cfg["coordinate_sync"]["save_position_tolerance_m"],
                  yaw_deg=cfg["coordinate_sync"]["save_yaw_tolerance_deg"])
    distance, angle = residual(e_l, result["E_W"])
    if distance > limits["position_m"] or angle > math.radians(limits["yaw_deg"]):
        raise WaitingForFrame("保存前后E坐标变化超过门限；保留地图，不自动推算坐标校正")
    batch = result["batch_id"]
    work = FrameRef("W:"+batch, batch)
    global_, local = FrameRef(result["global_map"], batch), FrameRef(result["local_map"], batch)
    if global_ == local:
        raise ValueError("全局地图和临时地图不能相同")
    sampling_limits = {key: cfg[key] for key in
                       ("stable_samples", "anchor_position_span_m", "anchor_yaw_span_deg")}
    version = digest([result["candidate_id"], "assumed_start_origin", limits, sampling_limits])
    s_l = pose2(result["S_W"])
    lg = MapTransform2D.from_pose_pair(result["S_G"], s_l, global_, local, version=version)
    result.update(status="ready", relation="assumed_unchanged", frame_basis="assumed_start_origin",
                  frame_limits=limits, sampling_limits=sampling_limits, E_L=e_l, S_L=s_l,
                  T_LW=MapTransform2D(work, local, (0, 0), 0, version).to_dict(),
                  T_LG=lg.to_dict(), version=version, resolved_at=now(),
                  independent_validation="未独立验证")
    result["observations"]["E_L"] = dict(pose=e_l, observed_at=observation["received_at"],
        source=observation["source"], observed_map_id=observation.get("name"),
        assumed_map_id=result["local_map"], verification="按S原点保持约定采用，未证明控制器最终坐标语义")
    result["local_items"] = sync_items(result, lg)
    result["calculation_error"] = dict(S_pair_fit=residual(lg.transform_pose(result["S_G"]), s_l))
    result["anchor_correspondence_error"] = None
    result["actual_localization_error"] = None
    return result


def resolve(record, evidence, cfg):
    if frame_policy(record) != "evidence":
        raise ValueError("S原点批次不能通过外部证据改写坐标约定")
    result = copy.deepcopy(record)
    if not result.get("S_W") or not result.get("E_W") or not result.get("candidate_id"):
        raise WaitingForFrame("缺少独立采集的S_W/E_W及保存后候选观测")
    if result["candidate_id"] != candidate_key(result):
        raise ValueError("候选观测或锚点已改变，证据不能继续复用")
    for name in ("batch_id", "local_map", "candidate_id"):
        if evidence.get(name) != result[name]:
            raise ValueError("坐标证据的批次、地图或候选ID不匹配："+name)
    for name in ("final_map_verified", "same_physical_e", "same_reference_point", "work_frame_consistent"):
        if evidence.get(name) is not True:
            raise WaitingForFrame("坐标证据尚未确认："+name)
    if result.get("motion_unchanged") is not True:
        raise WaitingForFrame("E保存前后未证明保持停车，不能采用该锚点")
    if not isinstance(evidence.get("source"), str) or not evidence["source"].strip():
        raise ValueError("证据必须说明实际API语义或独立测量来源")
    relation = evidence.get("relation")
    if relation not in ("unchanged", "rigid"):
        raise WaitingForFrame("W/L关系未知或历史轨迹非刚性；本版不以E推算历史S")
    if evidence.get("rigid_history_verified") is not True:
        raise WaitingForFrame("尚未确认历史S与结束E适用同一刚体关系")
    try:
        observed=datetime.fromisoformat(evidence["observed_at"])
        saved=datetime.fromisoformat(result["save_started_at"])
        if observed.tzinfo is None or saved.tzinfo is None or observed<saved:
            raise ValueError("最终E采样时间早于保存或缺少时区")
    except (KeyError,ValueError,TypeError) as exc:
        raise WaitingForFrame("最终E需要保存之后、带时区的真实采样时间") from exc
    e_l = pose2(evidence.get("E_L"))
    batch = result["batch_id"]
    work, local, global_ = FrameRef("W:"+batch, batch), FrameRef(result["local_map"], batch), FrameRef(result["global_map"], batch)
    if local == global_: raise ValueError("全局地图和临时地图不能相同")
    version = digest([result["candidate_id"], evidence])
    if relation == "unchanged":
        distance, angle = residual(e_l, result["E_W"])
        if distance > cfg["anchor_position_span_m"] or angle > math.radians(cfg["anchor_yaw_span_deg"]):
            raise WaitingForFrame("证据声明坐标不变，但E读数不一致；请核对")
        lw = MapTransform2D(work, local, (0, 0), 0, version)
    else:
        lw = MapTransform2D.from_pose_pair(result["E_W"], e_l, work, local, version=version)
    s_l = lw.transform_pose(result["S_W"])
    lg = MapTransform2D.from_pose_pair(result["S_G"], s_l, global_, local, version=version)
    result.update(status="ready", relation=relation, E_L=e_l, S_L=s_l,
                  T_LW=lw.to_dict(), T_LG=lg.to_dict(), evidence=copy.deepcopy(evidence),
                  version=version, resolved_at=now())
    result["observations"]["E_L"]=dict(pose=e_l,observed_at=evidence["observed_at"],
                                        map_id=result["local_map"],source=evidence["source"],
                                        verification="外部证据声明，程序未自动证明控制器语义")
    result["local_items"] = sync_items(result, lg)
    result["calculation_error"] = dict(E_pair_fit=residual(lw.transform_pose(result["E_W"]), e_l),
                                       S_pair_fit=residual(lg.transform_pose(result["S_G"]), s_l))
    result["anchor_correspondence_error"] = None
    result["actual_localization_error"] = None
    return result


def sync_items(record, transform):
    if digest(record["original_items"]) != record["source_hash"]:
        raise ValueError("原始全局快照已改变")
    return {name: transform.apply(FramedData(name, transform.source, item["kind"], item["value"])).to_dict()
            for name, item in record["original_items"].items()}


def get_transform(session):
    record = session.coordinate_sync
    if not record or record.get("status") != "ready":
        raise WaitingForFrame("最终局部坐标尚未确认，禁止切图和作业")
    if record["batch_id"] != session.batch_id or record["local_map"] != session.local_map or record["global_map"] != session.global_map:
        raise ValueError("同步数据不属于本批次地图")
    transform = MapTransform2D.from_dict(record["T_LG"])
    expected = FrameRef(session.global_map, session.batch_id), FrameRef(session.local_map, session.batch_id)
    if (transform.source, transform.target) != expected or transform.version != record["version"]:
        raise ValueError("变换地图、方向或版本无效")
    if record["candidate_id"] != candidate_key(record):
        raise ValueError("已确认候选的锚点或保存观测发生变化")
    if record.get("motion_unchanged") is not True:
        raise WaitingForFrame("最终坐标关系未确认")
    lw=MapTransform2D.from_dict(record["T_LW"])
    if lw.source != FrameRef("W:"+session.batch_id,session.batch_id) or lw.target != expected[1] or lw.version != record["version"]:
        raise ValueError("W/L变换地图身份错误")
    if frame_policy(record) == "start_origin":
        limits = record["frame_limits"]
        if (record.get("frame_basis") != "assumed_start_origin" or record.get("relation") != "assumed_unchanged"
                or record["version"] != digest([record["candidate_id"], "assumed_start_origin", limits,
                                                record["sampling_limits"]])):
            raise ValueError("S原点约定或变换版本不一致")
        # Revalidate the persisted checks using the limits that produced this version.
        validation_cfg = {key: record["sampling_limits"][key] for key in
                          ("stable_samples", "anchor_position_span_m", "anchor_yaw_span_deg")}
        validation_cfg["coordinate_sync"] = dict(save_position_tolerance_m=limits["position_m"],
                                                 save_yaw_tolerance_deg=limits["yaw_deg"])
        checked = resolve_start_origin(record, validation_cfg)
        for key in ("S_L", "E_L", "T_LW", "T_LG"):
            if digest(record[key]) != digest(checked[key]):
                raise ValueError("最终锚点与S原点约定不一致："+key)
    else:
        evidence=record.get("evidence",{})
        if record["version"] != digest([record["candidate_id"],evidence]):
            raise ValueError("变换证据版本不一致")
        for key in ("final_map_verified","same_physical_e","same_reference_point","work_frame_consistent","rigid_history_verified"):
            if evidence.get(key) is not True: raise WaitingForFrame("坐标证据不完整："+key)
        if record.get("relation") not in ("unchanged","rigid"):
            raise WaitingForFrame("最终坐标关系未确认")
        if pose2(record["S_L"]) != pose2(lw.transform_pose(record["S_W"])) or pose2(record["E_L"]) != pose2(evidence["E_L"]):
            raise ValueError("最终锚点与保存校正证据不一致")
    # Rebuild from immutable global inputs. Never transform an old local copy.
    if digest(record["local_items"]) != digest(sync_items(record, transform)):
        raise ValueError("局部副本与全局原始快照不一致")
    if (pose2(session.global_s) != pose2(record["S_G"])
            or pose2(session.local_s) != pose2(record["S_L"])
            or pose2(session.local_e) != pose2(record["E_L"])):
        raise ValueError("session锚点与最终坐标记录不一致")
    computed = MapTransform2D.from_pose_pair(record["S_G"],record["S_L"],*expected,version=record["version"])
    if digest(computed.to_dict()) != digest(transform.to_dict()):
        raise ValueError("变换与锚点不一致")
    return transform


def observation_summary(record):
    return dict(status=record.get("status"), frame_policy=frame_policy(record),
                frame_basis=record.get("frame_basis"), candidate_id=record.get("candidate_id"),
                S_G=record.get("S_G"), S_W=record.get("S_W"), E_W=record.get("E_W"),
                E_L=record.get("E_L"), S_L=record.get("S_L"), candidate_delta=record.get("candidate_delta"),
                version=record.get("version"), local_items=record.get("local_items"),
                independent_validation=record.get("independent_validation", "未独立验证"))
