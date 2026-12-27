"""Controller map pose and status feedback; no drive commands."""
import json
import time
import websocket
from ..config import CONFIG
from .table_client import _table_read_item

def read_car_pose_from_ws(
    ws, timeout=5.0, retries=None, retry_delay=None, context="未指定"
):
    """
    向 ws://192.168.31.7:6060 发送读取命令，获取当前雷达 x, y, yaw。

    发送：
    {
      "cmd": "table",
      "command": "get",
      "reads": [{"address": "100", "len": 12, "type": "float", "cmd": "read"}]
    }

    返回示例：
    {
      "cmd": "table_reads_result",
      "code": 0,
      "data": [{"address": "100", "value": [-0.29573303, 0.39239883, -3.1283371]}]
    }

    其中 value 的前三个值分别为：x, y, yaw (弧度制)
    """

    payload = {
        "cmd": "table",
        "command": "get",
        "reads": [
            {
                "address": "100",
                "len": 12,
                "type": "float",
                "cmd": "read"
            }
        ]
    }
    explicit_retries = retries is not None
    if retries is None:
        # 撤回最近一轮现场诊断增强：默认恢复为单次读取；显式传入
        # retries 时仍保留兼容能力，避免影响已有调用和测试替身。
        retries = 0
    if retry_delay is None:
        retry_delay = CONFIG.get("pose_read_retry_delay", 0.1)
    # 默认运行不输出诊断；显式要求重试时保留调试输出，兼容定向排查调用。
    debug = bool(CONFIG.get("pose_read_debug", explicit_retries and int(retries) > 0))
    attempts = max(0, int(retries)) + 1
    timeout = max(0.0, float(timeout))
    deadline = time.monotonic() + timeout
    last_error = None

    for attempt in range(attempts):
        remaining = deadline - time.monotonic()
        if remaining <= 0.0 and attempt > 0:
            break

        # 为每次尝试保留一小段读取时间；总等待仍受timeout限制。
        attempts_left = max(1, attempts - attempt)
        attempt_timeout = remaining if attempt == attempts - 1 else max(
            0.05, remaining / attempts_left
        )
        attempt_deadline = time.monotonic() + attempt_timeout
        try:
            if debug:
                print(
                    f"[0x100位姿] context={context} "
                    f"attempt={attempt + 1}/{attempts}"
                )
            ws.send(json.dumps(payload))
            while time.monotonic() < attempt_deadline:
                ws.settimeout(max(0.05, attempt_deadline - time.monotonic()))
                try:
                    raw = ws.recv()
                except websocket.WebSocketTimeoutException as exc:
                    last_error = exc
                    if debug:
                        print(
                            f"[0x100位姿] context={context} "
                            "本次等待响应超时，继续重试"
                        )
                    break

                try:
                    response = json.loads(raw)
                except (TypeError, ValueError) as exc:
                    last_error = ValueError(f"读取AGV pose响应不是JSON：{raw!r}")
                    if debug:
                        print(f"[0x100位姿] 非JSON原始响应：{raw!r}")
                    continue

                # 同一连接上可能混有状态或其他TABLE响应，继续等待本次位姿响应。
                if response.get("cmd") != "table_reads_result":
                    if debug:
                        print(
                            "[0x100位姿] 忽略非目标响应：%s"
                            % json.dumps(response, ensure_ascii=False)
                        )
                    continue
                if response.get("code") != 0:
                    last_error = RuntimeError(
                        f"读取AGV pose失败：{response}"
                    )
                    if debug:
                        print(
                            "[0x100位姿] 控制器返回异常：%s"
                            % json.dumps(response, ensure_ascii=False)
                        )
                    break

                data_list = response.get("data", [])
                if not isinstance(data_list, list) or not data_list:
                    last_error = ValueError(
                        f"读取AGV pose失败，返回为空：{response}"
                    )
                    if debug:
                        print(
                            "[0x100位姿] 返回数据为空：%s"
                            % json.dumps(response, ensure_ascii=False)
                        )
                    break

                # 只取0x100条目，避免把同一连接上的0x211等响应误当位姿。
                data_item = _table_read_item(response, "100")
                if data_item is None:
                    last_error = ValueError(
                        f"读取AGV pose未返回0x100：{response}"
                    )
                    if debug:
                        print(
                            "[0x100位姿] 未找到0x100数据：%s"
                            % json.dumps(response, ensure_ascii=False)
                        )
                    continue

                values = data_item.get("value")
                if not isinstance(values, (list, tuple)) or len(values) < 3:
                    last_error = ValueError(
                        f"返回的 value 格式不正确：{values}"
                    )
                    if debug:
                        print(
                            "[0x100位姿] code=%s address=%s value=%s"
                            % (
                                response.get("code"),
                                data_item.get("address"),
                                values,
                            )
                        )
                        print(
                            "[0x100位姿] 无效位姿，完整原始响应：%s"
                            % json.dumps(response, ensure_ascii=False)
                        )
                        print("[0x100位姿] 继续等待有效数据")
                    break

                try:
                    x, y, yaw = [float(v) for v in values[:3]]
                except (TypeError, ValueError):
                    last_error = ValueError(
                        f"返回的 value 无法转换为位姿：{values}"
                    )
                    if debug:
                        print(
                            "[0x100位姿] 位姿值无法转换，完整原始响应：%s"
                            % json.dumps(response, ensure_ascii=False)
                        )
                        print("[0x100位姿] 继续等待有效数据")
                    break
                if debug:
                    print(
                        "[0x100位姿] 已获得有效位姿："
                        f"x={x:.4f}, y={y:.4f}, yaw={yaw:.6f}"
                    )
                return {
                    "x": x,
                    "y": y,
                    "yaw": yaw,
                    "raw": response,
                }
        except Exception as exc:
            last_error = exc
            if debug:
                print(
                    f"[0x100位姿] context={context} "
                    f"读取过程异常：{exc}"
                )

        if attempt < attempts - 1:
            remaining = deadline - time.monotonic()
            if remaining > 0.0:
                time.sleep(min(max(0.0, float(retry_delay)), remaining))

    if last_error is not None:
        if debug:
            print(
                f"[0x100位姿] context={context} "
                f"达到最大尝试次数，最终失败：{last_error}"
            )
        raise last_error
    raise TimeoutError("读取AGV pose超时。")

def get_agv_status(ws, timeout=5.0):
    """读取控制器状态（兼容旧 FirstAutoTestV8 测试和现场接口）。"""
    ws.send(json.dumps({"cmd": "getAgvStatus"}))
    deadline = time.time() + timeout
    while time.time() < deadline:
        ws.settimeout(max(0.05, deadline - time.time()))
        try:
            reply = json.loads(ws.recv())
        except websocket.WebSocketTimeoutException:
            continue
        if reply.get("cmd") == "agvStatus_result":
            return reply.get("data", {})
    raise TimeoutError("等待 agvStatus_result 超时")
