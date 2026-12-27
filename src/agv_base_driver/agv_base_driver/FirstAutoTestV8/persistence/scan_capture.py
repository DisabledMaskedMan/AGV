"""Keep the exact scan inputs for later replay, independently of the detector."""

from copy import deepcopy
from dataclasses import asdict
from datetime import datetime, timezone
import json
from pathlib import Path
import uuid


class ScanCapture:
    def __init__(self, config):
        self.directory = Path(config.get("log_dir") or Path(__file__).resolve().parents[1] / "logs") / "scan_captures"
        self.started_at = datetime.now(timezone.utc)
        self.frames = []
        self.settings = deepcopy({name: config.get(name) for name in (
            "carriage_detection_mode", "carriage_yaw_source", "carriage_corner_source", "carriage_model",
            "scan_total_samples", "scan_discard_samples", "scan_min_successful_samples",
            "scan_require_unique_frames", "scan_unique_timeout_s", "scan_duplicate_retry_s",
            "point20_base", "slope_compensation",
        )})

    def add_frame(self, packet, sample_number, discarded):
        laser = packet.get("raw_laser")
        if laser is None:
            laser = {key: value for key, value in packet.items() if key != "laser_offset"}
            laser["laserOffset"] = [packet["laser_offset"][key] for key in ("x", "y", "yaw")]
        frame = {
            "sample_number": sample_number,
            "captured_at": datetime.now(timezone.utc).isoformat(),
            "discarded": bool(discarded), "laser": deepcopy(laser), "pose": None,
        }
        self.frames.append(frame)
        return frame

    def save(self, *, result, error, diagnostics):
        """A failed diagnostic write must not change the scan's outcome."""
        temporary = None
        try:
            self.directory.mkdir(parents=True, exist_ok=True)
            name = "carriage_scan_" + self.started_at.strftime("%Y%m%d_%H%M%S_%f") + "_" + uuid.uuid4().hex[:8] + ".json"
            target = self.directory / name
            temporary = target.with_suffix(".json.tmp")
            payload = {
                "format": "FirstAutoTestV8.scan_capture.v1",
                "source": "production getLaser main 2D lidar; scan values in mm",
                "captured_at": self.started_at.isoformat(),
                "finished_at": datetime.now(timezone.utc).isoformat(),
                "status": "completed" if error is None else "interrupted" if isinstance(error, KeyboardInterrupt) else "failed",
                "error": None if error is None else type(error).__name__ + ": " + str(error),
                "config": self.settings,
                "frames": [f for f in self.frames if not f["discarded"] and f["pose"] is not None],
                "discarded_frames": [f for f in self.frames if f["discarded"]],
                "incomplete_frames": [f for f in self.frames if not f["discarded"] and f["pose"] is None],
                "scan_result": None if result is None else asdict(result),
                "diagnostics": diagnostics,
            }
            temporary.write_text(json.dumps(payload, ensure_ascii=False), encoding="utf-8")
            temporary.replace(target)
            print(f"二维点云已保存：{target}", flush=True)
            return str(target)
        except Exception as exc:
            if temporary is not None:
                try:
                    temporary.unlink(missing_ok=True)
                except OSError:
                    pass
            print(f"二维点云保存失败：{exc}", flush=True)
            return None
