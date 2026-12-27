"""速度诊断仅读取，保留0x20/40含义差异和原始证据。"""

import json

import pytest

from agv_base_driver.FirstAutoTestV8.diagnostics import speed_trace


class ReadOnlyWebSocket:
    def __init__(self):
        self.sent = []
        self.pending = []
        self.closed = False

    def send(self, raw):
        request = json.loads(raw)
        self.sent.append(request)
        cmd = request["cmd"]
        if cmd == "table":
            assert request["command"] == "get"
            values = {"20": 1.0, "40": 1.5, "220": 1.5, "224": 0.65, "211": 1}
            reply = {"cmd": "table_reads_result", "code": 0, "data": [
                {"address": row["address"], "value": [1.5, 0.1, 0.2, 0.137]
                 if row["address"] == "40" else [values.get(row["address"], 0)]}
                for row in request["reads"]]}
        elif cmd == "getAgvStatus":
            reply = {"cmd": "agvStatus_result", "data": {"agvSpeed": {"x": 0.97}}}
        elif cmd == "getControlState":
            reply = {"cmd": "controlState_result", "data": {
                "current_max_fv": 1.0, "collisionwarning": 0,
                "min_obs_slow_down_vel": 0.2, "freedetect": 2.3,
            }}
        else:
            pytest.fail(f"只读诊断不允许发送 {cmd}")
        self.pending.append(json.dumps(reply))

    def recv(self):
        return self.pending.pop(0)

    def settimeout(self, seconds):
        pass

    def close(self):
        self.closed = True


def test_different_feedback_sources_and_raw_evidence_preserved(tmp_path):
    ws = ReadOnlyWebSocket()
    path = tmp_path / "trace.jsonl"
    trace = speed_trace.SpeedTrace(ws, path)
    trace.mark("observe_only")
    trace.poll(force=True)
    trace.finish()
    records = [json.loads(line) for line in path.read_text().splitlines()]
    table = next(row for row in records if row["kind"] == "table_sample")
    assert table["values"]["20"] == 1.0
    assert table["values"]["40"] == 1.5
    assert table["vectors"]["40"] == [1.5, 0.1, 0.2, 0.137]
    read_output = next(row for row in ws.sent[0]["reads"] if row["address"] == "40")
    assert read_output["len"] == 16
    assert table["values"]["220"] == 1.5
    status = next(row for row in records if row.get("source") == "getAgvStatus")
    assert status["response"]["data"]["agvSpeed"]["x"] == 0.97
    control = next(row for row in records if row.get("source") == "getControlState")
    assert control["response"]["data"]["current_max_fv"] == 1.0
    assert len([row for row in records if row["kind"] == "send"]) == 3
    assert len([row for row in records if row["kind"] == "recv"]) == 3
    assert records[-1]["peak_abs_register_values"] == {"20": 1.0, "40": 1.5}


def test_table_failure_is_recorded_and_remains_read_only(tmp_path):
    class Rejected(ReadOnlyWebSocket):
        def send(self, raw):
            super().send(raw)
            if json.loads(raw)["cmd"] == "table":
                self.pending[-1] = json.dumps({"cmd": "table_reads_result", "code": -1})

    path = tmp_path / "failed.jsonl"
    trace = speed_trace.SpeedTrace(Rejected(), path)
    trace.poll(force=True)
    trace.finish()
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    assert any(row["kind"] == "read_error" and row["source"] == "table" for row in rows)
    assert rows[-1]["peak_abs_register_values"] == {}


def test_missing_feedback_never_uses_0x40_as_0x20(tmp_path):
    class NoFeedback(ReadOnlyWebSocket):
        def send(self, raw):
            super().send(raw)
            if json.loads(raw)["cmd"] == "table":
                reply = json.loads(self.pending[-1])
                reply["data"] = [row for row in reply["data"] if row["address"] != "20"]
                self.pending[-1] = json.dumps(reply)

    path = tmp_path / "missing.jsonl"
    trace = speed_trace.SpeedTrace(NoFeedback(), path)
    trace.poll(force=True)
    trace.finish()
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    sample = next(row for row in rows if row["kind"] == "table_sample")
    assert "20" in sample["missing"]
    assert "20" not in sample["values"]
    assert rows[-1]["peak_abs_register_values"] == {"40": 1.5}


def test_standalone_observer_never_sends_motion(monkeypatch, tmp_path):
    ws = ReadOnlyWebSocket()
    monkeypatch.setattr(speed_trace.websocket, "create_connection", lambda *args, **kwargs: ws)
    speed_trace.main(["--duration", "0.01", "--output", str(tmp_path / "observe.jsonl")])
    assert ws.closed
    assert [row["cmd"] for row in ws.sent] == ["table", "getAgvStatus", "getControlState"]


def test_leg_peaks_reset_and_overall_peaks_are_preserved(tmp_path):
    ws = ReadOnlyWebSocket()
    trace = speed_trace.SpeedTrace(ws, tmp_path / "legs.jsonl")
    trace.begin_leg(1, 3, 28)
    trace.poll(force=True)
    first = trace.end_leg()
    assert first["peaks"] == {"20": 1.0, "40": 1.5}
    trace.begin_leg(2, 28, 3)
    second = trace.end_leg()
    assert second["peaks"] == {}  # 没采到时不能继承前一程峰值
    assert trace.peaks == {"20": 1.0, "40": 1.5}
    trace.finish()
