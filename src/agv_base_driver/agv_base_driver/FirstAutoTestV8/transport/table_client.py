"""统一 TABLE/WebSocket 客户端。

客户端不在构造时连接网络；连接由调用方传入，因而可直接用 fake websocket
测试。底层协议的兼容细节集中在这里，业务层不再重复 ``send/recv/json``。
"""

import json
import time

import websocket


class TableClient:
    def __init__(self, websocket, *, timeout=8.0, retries=0, sleep=time.sleep):
        self.websocket = websocket
        self.timeout = float(timeout)
        self.retries = int(retries)
        self._sleep = sleep

    def request(self, payload, *, predicate=None, timeout=None):
        timeout = self.timeout if timeout is None else float(timeout)
        last_error = None
        for attempt in range(self.retries + 1):
            try:
                self.websocket.send(json.dumps(payload))
                deadline = time.monotonic() + timeout
                while True:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise TimeoutError("TABLE响应超时")
                    setter = getattr(self.websocket, "settimeout", None)
                    if setter is not None:
                        setter(max(0.01, remaining))
                    response = json.loads(self.websocket.recv())
                    if predicate is None or predicate(response):
                        return response
            except Exception as exc:  # 网络库的超时类型不统一，统一重试边界
                last_error = exc
                if attempt >= self.retries:
                    raise
                self._sleep(0.05)
        raise last_error or RuntimeError("TABLE请求失败")

    @staticmethod
    def _table_response(response, address=None):
        if response.get("code", 0) not in (0, "0", None):
            raise RuntimeError(f"TABLE请求失败: {response}")
        rows = response.get("data", [])
        if address is None:
            return rows
        wanted = str(address).lower().removeprefix("0x")
        for row in rows:
            if str(row.get("address", "")).lower().removeprefix("0x") == wanted:
                return row.get("value", row.get("data"))
        raise ValueError(f"TABLE响应缺少地址{address}")

    def read(self, address, length, value_type="float"):
        response = self.request({
            "cmd": "table", "command": "get",
            "reads": [{"address": str(address), "len": int(length),
                        "type": value_type, "cmd": "read"}],
        }, predicate=lambda item: item.get("cmd") == "table_reads_result")
        return self._table_response(response, address)

    def write(self, writes):
        response = self.request({
            "cmd": "table", "command": "set", "writes": list(writes),
        }, predicate=lambda item: item.get("cmd") in (
            "table_write_result", "table_writes_result", "table_set_result"
        ) or item.get("type") == "table_set_result")
        if response.get("code", 0) not in (0, "0", None):
            raise RuntimeError(f"TABLE写入失败: {response}")
        return response

    def read_pose(self):
        value = self.read("100", 12, "float")
        if not isinstance(value, (list, tuple)) or len(value) < 3:
            raise ValueError("0x100位姿响应不完整")
        return {"x": float(value[0]), "y": float(value[1]), "yaw": float(value[2])}

    def read_fork_height(self):
        return float(self.read("28", 4, "float")[0])

    def read_u8(self, address):
        value = self.read(address, 1, "uint8")
        if not isinstance(value, (list, tuple)) or not value:
            raise ValueError(f"TABLE 0x{address}读取返回空值")
        return int(value[0])

    def write_float(self, address, value):
        return self.write([{"address": str(address), "len": 4, "type": "float",
                            "data": [float(value)]}])

    def write_u8(self, address, value):
        return self.write([{"address": str(address), "len": 1, "type": "uint8",
                            "data": [int(value)]}])


__all__ = ["TableClient"]


# Compatibility readers migrated from table_api without changing the wire protocol.
def _table_address_key(address):
    if isinstance(address, int):
        return address
    text = str(address).strip().lower()
    if text.startswith("0x"):
        text = text[2:]
    if text.endswith("h"):
        text = text[:-1]
    try:
        return int(text, 16)
    except ValueError:
        return None

def _table_read_item(reply, address):
    requested = _table_address_key(address)
    data = reply.get("data", [])
    if requested is None or not isinstance(data, list):
        return None
    return next((
        item for item in data
        if isinstance(item, dict)
        and _table_address_key(item.get("address")) == requested
    ), None)

def read_table_u8(ws, address, timeout=1.0, retries=3, retry_delay=0.05):
    """读取TABLE寄存器值，并返回uint8结果。

    控制器偶尔会对0x211返回code=-1；有限重试吸收瞬态，持续失败仍抛出。
    """
    request = [{"address": str(address), "len": 1, "type": "uint8", "cmd": "read"}]
    deadline = time.monotonic() + max(0.0, float(timeout))
    last_error = None
    attempts = max(0, int(retries)) + 1
    per_attempt_timeout = max(0.05, float(timeout) / attempts)
    for attempt in range(attempts):
        if time.monotonic() >= deadline:
            break
        ws.send(json.dumps({"cmd": "table", "command": "get", "reads": request}))
        attempt_deadline = min(deadline, time.monotonic() + per_attempt_timeout)
        while time.monotonic() < attempt_deadline:
            ws.settimeout(max(0.05, attempt_deadline - time.monotonic()))
            try:
                reply = json.loads(ws.recv())
            except websocket.WebSocketTimeoutException:
                break
            if reply.get("cmd") != "table_reads_result":
                continue
            if reply.get("code") != 0:
                last_error = RuntimeError("TABLE读取失败：%s" % reply)
                break
            item = _table_read_item(reply, address)
            if item is None and reply.get("data"):
                continue
            data = reply.get("data", [])
            if not isinstance(data, list) or not data:
                last_error = RuntimeError("TABLE读取返回空数据：%s" % reply)
                break
            if item is None:
                continue
            value = item.get("value", [])
            if not value:
                last_error = RuntimeError("TABLE读取返回空value：%s" % reply)
                break
            return int(value[0])
        if attempt < max(0, int(retries)) and time.monotonic() < deadline:
            time.sleep(min(float(retry_delay), max(0.0, deadline - time.monotonic())))
    if last_error is not None:
        raise last_error
    raise TimeoutError("等待TABLE 0x%s读取结果超时。" % address)

def read_float_from_table(ws, address, timeout=1.0):
    """读取 TABLE 中的 float 值。"""
    payload = {
        "cmd": "table",
        "command": "get",
        "reads": [{"address": address, "len": 4, "type": "float", "cmd": "read"}],
    }
    ws.send(json.dumps(payload))
    deadline = time.time() + timeout
    while time.time() < deadline:
        ws.settimeout(max(0.1, deadline - time.time()))
        try:
            reply = json.loads(ws.recv())
        except websocket.WebSocketTimeoutException:
            continue
        if reply.get("cmd") == "table_reads_result":
            if reply.get("code") != 0:
                raise RuntimeError(f"TABLE读取失败：{reply}")
            item = _table_read_item(reply, address)
            if item is None and reply.get("data"):
                continue
            data = reply.get("data", [])
            if not data:
                raise RuntimeError(f"TABLE读取返回空数据：{reply}")
            if item is None:
                continue
            if not item.get("value"):
                raise RuntimeError(f"TABLE读取返回空value：{reply}")
            return float(item["value"][0])
    raise TimeoutError(f"等待TABLE 0x{address}读取结果超时")


import time as _time
import websocket as _websocket
from ..core import terminal

def wait_table_write_reply(ws, timeout, *, error_prefix="TABLE 写入失败：",
                           timeout_message="等待 TABLE 写入响应超时", clock=None,
                           websocket_module=None):
    """等待 TABLE 写入结果。"""
    time = clock or _time
    websocket = websocket_module or _websocket
    deadline = time.time() + timeout

    while time.time() < deadline:
        ws.settimeout(max(0.1, deadline - time.time()))
        try:
            reply = json.loads(ws.recv())
        except websocket.WebSocketTimeoutException:
            continue

        terminal.detail("收到:", json.dumps(reply, ensure_ascii=False))

        if reply.get("cmd") == "table_writes_result":
            if reply.get("code") != 0:
                raise RuntimeError(error_prefix + str(reply))
            return

        if reply.get("type") == "table_set_result":
            if reply.get("status") != 0:
                raise RuntimeError(error_prefix + str(reply))
            return

    raise TimeoutError(timeout_message)
