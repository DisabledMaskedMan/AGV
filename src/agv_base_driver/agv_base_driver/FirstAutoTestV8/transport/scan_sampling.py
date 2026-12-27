"""Bounded acquisition for the flat carriage scan, before pose transforms."""
from contextlib import contextmanager
from contextvars import ContextVar
import math
import time

import websocket


_six_offsets = ContextVar("six_scan_extrinsics", default=(None, None, None))


@contextmanager
def six_scan_extrinsics(config, frame):
    """Scope absolute trial values to the global six-box flat scan."""
    x = y = yaw = None
    if (frame == "global_map" and config.get("六箱定位算法") == 2
            and config.get("carriage_detection_mode") == "fixed_model"):
        x = config.get("six_scan_x_m")
        y, yaw = config.get("six_scan_y_m"), config.get("six_scan_yaw_rad")
        if x is not None and (type(x) not in (int, float) or not math.isfinite(x)
                              or abs(x - .925) > .15):
            raise ValueError("六箱试验 X 无效或与原外参相差超过 15 cm，请复核米制数值")
        if yaw is not None and (type(yaw) not in (int, float) or not math.isfinite(yaw)
                                or abs(yaw + .0188) > math.radians(1)):
            raise ValueError("六箱试验 yaw 无效或与原外参相差超过 1°，请复核弧度值")
        if y is not None and (type(y) not in (int, float) or not math.isfinite(y)
                              or abs(y - .020) > .05):
            raise ValueError("六箱试验 Y 无效或与原外参相差超过 5 cm，请复核米制数值")
    token = _six_offsets.set((x, y, yaw))
    try:
        yield
    finally:
        _six_offsets.reset(token)


# Compatibility for saved replay scripts using the yaw-only entry point.
six_scan_yaw = six_scan_extrinsics


class ScanSampler:
    def __init__(self, config, *, slope, target):
        self.enabled = not slope and config.get("scan_require_unique_frames", False)
        self.seen = set()
        self.deadline = None
        self.stats = dict(deduplicate=self.enabled, target=target, requests=0,
                          duplicates=0, retained=0, empty_roi_frames=0)
        if self.enabled:
            self.timeout = float(config["scan_unique_timeout_s"])
            self.retry = float(config["scan_duplicate_retry_s"])
            if not all(math.isfinite(v) and v > 0 for v in (self.timeout, self.retry)):
                raise ValueError("去重采集超时和重复帧重试间隔必须是正的有限秒数")
            self.stats["timeout_s"] = self.timeout

    def record_empty_roi(self, minimum):
        """Reject early only if even the remaining frames cannot meet the minimum."""
        self.stats["empty_roi_frames"] += 1
        empty = self.stats["empty_roi_frames"]
        if empty == self.stats["retained"] and self.stats["target"] - empty < minimum:
            raise RuntimeError(
                f"未检测到车厢：连续{empty}帧扫描区域内没有有效点，请检查车厢位置和雷达后重扫"
            )

    def _remaining(self):
        left = self.deadline - time.monotonic()
        if left <= 0:
            hint = ("未检测到车厢：扫描区域内没有有效点，"
                    if self.seen and self.stats["empty_roi_frames"] == len(self.seen) else "")
            raise TimeoutError(
                f"{hint}车厢扫描超时（{self.timeout:g}秒）：不同点云仅收到"
                f"{len(self.seen)}/{self.stats['target']}帧，"
                f"已跳过{self.stats['duplicates']}次重复，停止拟合，请重扫"
            )
        return left

    def _read_timed(self, ws, reader):
        left = self._remaining()
        # getLaser uses the socket timeout, not the reader's timeout argument.
        if not hasattr(ws, "gettimeout"):
            return reader(ws)
        previous = ws.gettimeout()
        try:
            ws.settimeout(min(previous or 5.0, left))
            return reader(ws)
        except (TimeoutError, websocket.WebSocketTimeoutException):
            self._remaining()
            raise
        finally:
            ws.settimeout(previous)

    def read(self, ws, reader, *, discarded):
        packet = self._read_raw(ws, reader, discarded=discarded)
        x, y, yaw = _six_offsets.get()
        if discarded or (x is None and y is None and yaw is None):
            return packet
        effective = dict(packet["laser_offset"])
        for field, target, nominal, unit in (("x", x, .925, "m"), ("y", y, .020, "m"), ("yaw", yaw, -.0188, "rad")):
            if target is None:
                continue
            raw = float(effective[field])
            if not (math.isclose(raw, nominal, abs_tol=1e-6) or math.isclose(raw, target, abs_tol=1e-6)):
                raise RuntimeError(f"控制器雷达 {field} 已变化（{raw:.6f} {unit}），请先复核六箱试验外参")
            key = "six_scan_" + field
            trial = self.stats.get(key)
            if trial is None:
                self.stats[key] = {"raw_" + unit: raw, "effective_" + unit: target}
                print(f"[六箱扫描试验] 雷达 {field}（{unit}） 控制器 {raw:.6f} → 本次扫描 {target:.6f}", flush=True)
            elif abs(raw - trial["raw_" + unit]) > 1e-6:
                raise RuntimeError(f"六箱扫描期间控制器雷达 {field} 发生变化")
            effective[field] = target
        # Preserve the raw controller reply for replay.
        return dict(packet, laser_offset=effective)

    def _read_raw(self, ws, reader, *, discarded):
        if discarded or not self.enabled:
            packet = reader(ws)
            self.stats["requests"] += 1
            if not discarded:
                self.stats["retained"] += 1
            return packet
        if self.deadline is None:
            self.deadline = time.monotonic() + self.timeout
        while True:
            packet = self._read_timed(ws, reader)
            self.stats["requests"] += 1
            self._remaining()
            # Compare raw millimetre ranges, before map-pose jitter can
            # turn one cached scan into several different map clouds.
            key = tuple(packet["scan"])
            if not key:
                raise ValueError("未检测到车厢：主2D雷达返回空点云，请检查雷达后重扫")
            if key not in self.seen:
                self.seen.add(key)
                self.stats["retained"] = len(self.seen)
                return packet
            self.stats["duplicates"] += 1
            time.sleep(min(self.retry, self._remaining()))
