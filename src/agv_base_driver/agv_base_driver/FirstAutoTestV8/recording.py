"""FirstAutoTestV8 的轻量运行计时记录。"""

import csv
import html
import json
import os
import time
from datetime import datetime
from pathlib import Path

from .control.route_builder import decode_route_writes
from .core import terminal

CSV_FIELDS = (
    "run_id", "timestamp", "box_index", "phase", "event_type",
    "route", "start_time", "end_time", "duration_s", "status", "message",
)
PARAMETER_NAMES = (
    "最大速度", "最大转向角时线速度", "基本加速度", "基本减速度",
    "舵轮加速度", "最大减速距离", "一级减速距离", "一级减速速度",
    "二级减速距离", "二级减速速度", "节点速度",
)
REPORT_FIELDS = (
    "运行ID", "箱号", "路线阶段", "路线名称", "路线节点", "参数配置组",
    "路线状态", "开始时间", "结束时间", "耗时(s)", *PARAMETER_NAMES,
)


class RunRecorder:
    """只保存路线耗时、箱级耗时和运行状态，不参与路线控制。"""

    def __init__(self, log_dir=None, run_id=None, clock=None, wall_clock=None):
        log_dir = log_dir or Path(__file__).resolve().parent / "logs"
        self.log_dir = Path(log_dir)
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self._clock = clock or time.monotonic
        self._wall_clock = wall_clock or datetime.now
        stamp = str(run_id or self._wall_clock().strftime("%Y%m%d_%H%M%S"))
        candidate = self.log_dir / ("run_" + stamp)
        suffix = 1
        while candidate.with_suffix(".csv").exists() or candidate.with_suffix(".json").exists():
            candidate = self.log_dir / ("run_%s_%d" % (stamp, suffix))
            suffix += 1
        self.run_id = candidate.name[len("run_"):]
        self.csv_path = candidate.with_suffix(".csv")
        self.json_path = candidate.with_suffix(".json")
        self._csv_file = self.csv_path.open("w", newline="", encoding="utf-8")
        self._csv_writer = csv.DictWriter(
            self._csv_file, fieldnames=CSV_FIELDS, extrasaction="ignore"
        )
        self._csv_writer.writeheader()
        self._flush_csv()
        self._box_starts = {}
        self.active_route = None
        self.stop_phase = "启动"
        self._total_start = None
        self.data = {
            "run_id": self.run_id,
            "started_at": self._timestamp(),
            "events": [],
            "box_summaries": [],
            "total": None,
            "result": "running",
        }
        self._write_json()

    def _timestamp(self):
        return self._wall_clock().isoformat(timespec="seconds")

    @property
    def paths(self):
        return self.csv_path, self.json_path

    def _flush_csv(self):
        self._csv_file.flush()
        try:
            os.fsync(self._csv_file.fileno())
        except OSError:
            pass

    def _write_json(self):
        temp_path = self.json_path.with_suffix(".json.tmp")
        with temp_path.open("w", encoding="utf-8") as stream:
            json.dump(self.data, stream, ensure_ascii=False, indent=2)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temp_path, self.json_path)

    @staticmethod
    def _route_nodes(route_writes):
        nodes = []
        for write in route_writes or []:
            if str(write.get("address", "")).lower() == "24c":
                values = write.get("data", [])
                if values:
                    nodes.append(int(values[0]))
        return nodes

    @staticmethod
    def _route_points(route_writes):
        """Decode the exact poses encoded into TABLE route writes."""
        return [{"node_id": node.node_id, "pose": list(node.pose.as_tuple()),
                 "route_type": node.route_type, "point_type": node.point_type}
                for node in decode_route_writes(route_writes)]

    def _append(self, event_type, box_index=None, phase="", route="",
                start_time=None, end_time=None, duration_s=None,
                status="ok", message="", **extra):
        event = {
            "timestamp": self._timestamp(), "box_index": box_index,
            "phase": phase, "event_type": event_type, "route": route,
            "start_time": start_time, "end_time": end_time,
            "duration_s": None if duration_s is None else float(duration_s),
            "status": status, "message": message,
        }
        def safe(value):
            if isinstance(value, (tuple, list)):
                return [safe(item) for item in value]
            if isinstance(value, dict):
                return {str(key): safe(item) for key, item in value.items()}
            try:
                json.dumps(value)
                return value
            except (TypeError, ValueError):
                return str(value)
        event.update({key: safe(value) for key, value in extra.items()})
        self.data["events"].append(event)
        row = {"run_id": self.run_id, **event}
        self._csv_writer.writerow(row)
        self._flush_csv()
        self._write_json()
        return event

    def record_scan(self, *args, **kwargs):
        del args, kwargs

    def record_box_plan(self, *args, **kwargs):
        # 保留箱级规划信息，供搬箱模式复用。旧调用只传入task时也兼容。
        if len(args) < 4:
            return None
        box_index, row_index, point_4, task = args[:4]
        def pose(value):
            return [float(x) for x in value] if value is not None else None
        entry = {
            "box_index": int(box_index), "row_index": int(row_index),
            "planned_point_20": pose(task.point_20),
            "point_15": pose(getattr(task, "point_15", None)),
            "point_16": pose(task.point_16), "point_17": pose(task.point_17),
            "point_18": pose(task.point_18),
            "loading_entry": None,
            "pickup_point": None, "pickup_prepoint": None,
            "status": "planned",
        }
        self.data.setdefault("relocation_cache", {}).setdefault("boxes", {})[
            str(int(box_index))
        ] = entry
        self._write_json()
        return entry

    def record_placed_box(self, box_index, planned_point_20, actual_point_20,
                          point_16, point_17, point_18, loading_entry=None,
                          pickup_route=None, pickup_prepoint=None,
                          pickup_point=None, loading_route1=None,
                          loading_route2=None, return_route=None,
                          route_types=None, layout=None, source_mode="fixed",
                          final_return_route=None,
                          camera_pose=None):
        """原子持久化一个已完成放货箱，作为搬箱模式历史缓存。"""
        def serial(value):
            if value is None:
                return None
            if isinstance(value, (tuple, list)):
                return [serial(x) for x in value]
            if isinstance(value, dict):
                return {str(k): serial(v) for k, v in value.items()}
            try:
                return float(value)
            except (TypeError, ValueError):
                return value
        box = {
            "box_index": int(box_index), "status": "placed",
            "source_mode": str(source_mode),
            "planned_point_20": serial(planned_point_20),
            "actual_point_20": serial(actual_point_20),
            "point_16": serial(point_16), "point_17": serial(point_17),
            "point_18": serial(point_18), "loading_entry": serial(loading_entry),
            "pickup_route": serial(pickup_route),
            "pickup_prepoint": serial(pickup_prepoint),
            "pickup_point": serial(pickup_point),
            "loading_route1": serial(loading_route1),
            "loading_route2": serial(loading_route2),
            "return_route": serial(return_route), "route_types": serial(route_types),
            "final_return_route": serial(final_return_route),
            "camera_pose": serial(camera_pose),
        }
        cache = self.data.setdefault("relocation_cache", {})
        cache.setdefault("boxes", {})[str(int(box_index))] = box
        if layout is not None:
            cache["layout"] = str(layout)
        cache["updated_at"] = self._timestamp()
        self._write_json()
        return box

    @staticmethod
    def load_relocation_cache(path):
        """读取显式缓存或日志目录中最近一个包含已放货箱的运行记录。"""
        candidate = Path(path) if path else None
        if candidate is None:
            log_dir = Path(__file__).resolve().parent / "logs"
            candidates = sorted(log_dir.glob("run_*.json"),
                                key=lambda item: item.stat().st_mtime, reverse=True)
            for item in candidates:
                try:
                    payload = json.loads(item.read_text(encoding="utf-8"))
                except (OSError, ValueError):
                    continue
                cache = payload.get("relocation_cache") if isinstance(payload, dict) else None
                boxes = (cache or {}).get("boxes", {})
                if any(isinstance(v, dict) and v.get("status") == "placed"
                       for v in boxes.values()):
                    candidate = item
                    break
            if candidate is None:
                raise ValueError("未找到包含placed箱子的历史运行JSON缓存")
        with candidate.open("r", encoding="utf-8") as stream:
            data = json.load(stream)
        cache = data.get("relocation_cache") if isinstance(data, dict) else None
        boxes = (cache or {}).get("boxes", {})
        placed = {int(k): v for k, v in boxes.items()
                  if isinstance(v, dict) and v.get("status") == "placed"}
        if not placed:
            raise ValueError("缓存中没有状态为placed的箱子")
        return {"layout": (cache or {}).get("layout"), "boxes": placed}

    def start_box(self, box_index, phase="box", message="开始箱流程"):
        del phase, message
        started = self._clock()
        self._box_starts[int(box_index)] = (started, self._timestamp())
        return started

    def box_started(self, box_index):
        return int(box_index) in self._box_starts

    def finish_box(self, box_index, actual=None, phase="box",
                   status="completed", message=""):
        del actual
        started = self._box_starts.pop(int(box_index), None)
        start_clock, start_time = started if started else (None, None)
        duration = None if start_clock is None else max(0.0, self._clock() - start_clock)
        end_time = self._timestamp()
        self.data["box_summaries"].append({
            "box_index": int(box_index), "start_time": start_time,
            "end_time": end_time, "duration_s": duration, "status": status,
        })
        event = self._append(
            "box_completed", box_index=box_index, phase=phase,
            start_time=start_time, end_time=end_time, duration_s=duration,
            status=status, message=message,
        )
        terminal.detail("第%s箱总耗时：%.2f s" % (box_index, duration or 0.0))
        return event

    def start_total(self):
        """开始完整六箱流程计时（由确认键返回后调用）。"""
        if self._total_start is not None:
            return self._total_start[0]
        started = self._clock()
        start_time = self._timestamp()
        self._total_start = (started, start_time)
        self.data["total"] = {
            "start_time": start_time,
            "end_time": None,
            "duration_s": None,
            "status": "running",
        }
        self._append(
            "total_started", phase="total", start_time=start_time,
            status="running", message="六箱流程开始计时",
        )
        return started

    def finish_total(self, status="completed"):
        """结束完整六箱流程计时并持久化结果。未启动时不记录。"""
        if self._total_start is None:
            return None
        started, start_time = self._total_start
        duration = max(0.0, self._clock() - started)
        end_time = self._timestamp()
        self.data["total"] = {
            "start_time": start_time,
            "end_time": end_time,
            "duration_s": float(duration),
            "status": str(status),
        }
        event = self._append(
            "total_completed" if status == "completed" else "total_finished",
            phase="total", start_time=start_time, end_time=end_time,
            duration_s=duration, status=status,
            message="六箱流程总时长结束",
        )
        if status == "completed":
            terminal.detail("六箱流程总时长：%.2f s" % duration)
        else:
            terminal.detail("六箱流程计时结束（%s）：%.2f s" % (status, duration))
        self._total_start = None
        return event

    @staticmethod
    def _parameter_snapshot(profile):
        if not profile:
            return {name: "未修改/沿用上次值" for name in PARAMETER_NAMES}
        fixed_name = str(profile).removeprefix("fixed_")
        try:
            from .config import CONFIG
            values = CONFIG.get("fixed_route_parameters", {}).get(fixed_name)
        except Exception:
            values = None
        if values is not None:
            return {name: values.get(name, "未修改/沿用上次值") for name in PARAMETER_NAMES}
        known = {
            "manual_fast": {"最大转向角时线速度": 0.25, "基本加速度": 0.5, "基本减速度": 0.2},
            "manual_pickup": {"最大转向角时线速度": 1.0, "基本加速度": 1.0, "基本减速度": 1.0},
            "manual_return": {"最大转向角时线速度": 1.0, "基本加速度": 1.0, "基本减速度": 1.0},
            "manual_loading": {"最大转向角时线速度": 0.25, "基本加速度": 1.0, "基本减速度": 0.05},
            "camera_pickup": {"基本加速度": 0.3, "基本减速度": 0.05, "舵轮加速度": 0.3, "最大减速距离": 1.8, "一级减速距离": 1.8},
            "camera_loading": {"最大转向角时线速度": 0.25, "基本加速度": 1.0, "基本减速度": 0.05, "舵轮加速度": 1.0, "最大减速距离": 1.0, "一级减速距离": 1.0},
        }
        result = {name: "未修改/沿用上次值" for name in PARAMETER_NAMES}
        result.update(known.get(str(profile), {}))
        return result

    def start_route(self, box_index, phase, route_name, route_writes=None,
                    route_nodes=None, planned=None, parameter_profile=None):
        del planned
        nodes = route_nodes if route_nodes is not None else self._route_nodes(route_writes)
        points = self._route_points(route_writes)
        route = route_name or "->".join(str(node) for node in nodes)
        self.active_route = {"started": self._clock(), "start_time": self._timestamp(),
                "box_index": box_index, "phase": phase, "route": route,
                "parameter_profile": parameter_profile or "未指定",
                "parameters": self._parameter_snapshot(parameter_profile),
                "route_nodes": nodes, "route_points": points,
                "route_attempts": []}
        return self.active_route

    def record_route_attempt(self, token, route_writes):
        """Attach the exact TABLE route sent for each initial/retry attempt."""
        points = self._route_points(route_writes)
        token["route_points"] = points
        token.setdefault("route_attempts", []).append(points)
        return points

    def finish_route(self, token, actual=None, status="completed", message=""):
        if self.active_route is token:
            self.active_route = None
        duration = max(0.0, self._clock() - token["started"])
        end_time = self._timestamp()
        event_type = "route_completed" if status == "completed" else "route_failed"
        event = self._append(
            event_type, box_index=token["box_index"], phase=token["phase"],
            route=token["route"], start_time=token["start_time"],
            end_time=end_time, duration_s=duration, status=status,
            message=message,
            parameter_profile=token.get("parameter_profile", "未指定"),
            parameters=token.get("parameters", {}),
            route_nodes=token.get("route_nodes", []),
            route_points=token.get("route_points", []),
            route_attempts=token.get("route_attempts", []),
            actual_pose=actual,
        )
        if status == "completed":
            terminal.detail("第%s箱 路线 %s 完成，耗时 %.2f s" % (
                token["box_index"] or "", token["route"], duration))
        else:
            label = "中断" if status == "interrupted" else "失败"
            print("第%s箱 路线 %s %s，已耗时 %.2f s" % (
                token["box_index"] or "", token["route"], label, duration))
        return event

    def record_event(self, event_type, box_index=None, phase="", route_nodes=None,
                     status="ok", message="", **kwargs):
        route = (route_nodes if isinstance(route_nodes, str) else
                 "->".join(str(node) for node in (route_nodes or [])))
        return self._append(event_type, box_index=box_index, phase=phase,
                            route=route, status=status, message=message, **kwargs)

    def export_route_report(self):
        """导出本次运行的路线参数与耗时明细。"""
        rows = []
        for event in self.data.get("events", []):
            if event.get("event_type") not in ("route_completed", "route_failed"):
                continue
            params = event.get("parameters") or {}
            rows.append({
                "运行ID": self.run_id,
                "箱号": "" if event.get("box_index") is None else event.get("box_index"),
                "路线阶段": event.get("phase", ""),
                "路线名称": event.get("route", ""),
                "路线节点": "->".join(str(x) for x in event.get("route_nodes", [])),
                "参数配置组": event.get("parameter_profile", "未指定"),
                "路线状态": event.get("status", ""),
                "开始时间": event.get("start_time", ""),
                "结束时间": event.get("end_time", ""),
                "耗时(s)": event.get("duration_s", ""),
                **{name: params.get(name, "未修改/沿用上次值") for name in PARAMETER_NAMES},
            })
        csv_path = self.log_dir / ("run_%s_route_times.csv" % self.run_id)
        html_path = self.log_dir / ("run_%s_route_times.html" % self.run_id)
        with csv_path.open("w", newline="", encoding="utf-8-sig") as stream:
            writer = csv.DictWriter(stream, fieldnames=REPORT_FIELDS)
            writer.writeheader()
            writer.writerows(rows)
        groups = {}
        for row in rows:
            duration = row["耗时(s)"]
            item = groups.setdefault(row["参数配置组"], {"durations": [], "completed": 0, "failed": 0})
            if row["路线状态"] == "completed":
                item["completed"] += 1
            elif row["路线状态"] == "failed":
                item["failed"] += 1
            if isinstance(duration, (int, float)):
                item["durations"].append(float(duration))
        summary = []
        for group, item in groups.items():
            durations = item["durations"]
            if not durations:
                summary.append((group, 0, item["completed"], item["failed"], "", "", "", ""))
                continue
            summary.append((group, len(durations), item["completed"], item["failed"],
                            sum(durations), sum(durations) / len(durations),
                            min(durations), max(durations)))

        def table(headers, body):
            head = "".join("<th>%s</th>" % html.escape(str(x)) for x in headers)
            lines = ["<table><thead><tr>%s</tr></thead><tbody>" % head]
            for values in body:
                lines.append("<tr>%s</tr>" % "".join(
                    "<td>%s</td>" % html.escape(str(x)) for x in values))
            lines.append("</tbody></table>")
            return "\n".join(lines)

        detail_body = [[row[h] for h in REPORT_FIELDS] for row in rows]
        summary_headers = ("参数配置组", "路线次数", "完成次数", "失败次数", "总耗时(s)", "平均耗时(s)", "最短(s)", "最长(s)")
        html_text = (
            "<!doctype html><meta charset='utf-8'><title>路线参数与耗时</title>"
            "<style>body{font-family:Arial,sans-serif}table{border-collapse:collapse;"
            "margin:12px 0;font-size:13px}th,td{border:1px solid #bbb;padding:4px 7px;"
            "white-space:nowrap}th{background:#eee}</style>"
            "<h1>路线参数与耗时</h1><h2>路线明细</h2>%s"
            "<h2>参数组汇总</h2>%s" % (
                table(REPORT_FIELDS, detail_body),
                table(summary_headers, summary),
            )
        )
        html_path.write_text(html_text, encoding="utf-8")
        self.data["route_report"] = {
            "csv": str(csv_path), "html": str(html_path),
        }
        self._write_json()
        return csv_path, html_path

    def record_pose(self, *args, **kwargs):
        del args, kwargs

    def record_exception(self, exc, box_index=None, phase="unknown", pose=None):
        del pose
        status = "interrupted" if isinstance(exc, KeyboardInterrupt) else "failed"
        return self._append(
            "exception", box_index=box_index, phase=phase, status=status,
            message="%s: %s" % (type(exc).__name__, exc),
        )

    def finish(self, result):
        self.data["result"] = str(result)
        self._write_json()
        if terminal.active():
            duration = (self.data.get("total") or {}).get("duration_s")
            elapsed = f"{duration:.2f} 秒" if duration is not None else "未开始计时"
            label = {"completed": "完成", "failed": "失败", "interrupted": "中断",
                     "cancelled": "取消"}.get(str(result), str(result))
            print(f"[六箱{label}] 总耗时：{elapsed}｜详细日志：{self.json_path}", flush=True)

    def close(self):
        if not self._csv_file.closed:
            self._flush_csv()
            self._csv_file.close()
