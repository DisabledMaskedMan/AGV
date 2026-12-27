"""Repeating independent warning requests; never shares the motion socket."""
import contextlib
import math
import threading
import time
import websocket
from ..config import CONFIG
from ..transport.table_client import TableClient


def _send_warning(ws, stop_event):
    voice = None
    try:
        url = getattr(ws, "url", None)
        if not isinstance(url, str) or not url.startswith(("ws://", "wss://")):
            try:
                import ssl
                sock = ws.sock
                host, port = sock.getpeername()[:2]
                host = "[" + host + "]" if ":" in host else host
                url = "%s://%s:%s" % ("wss" if isinstance(sock, ssl.SSLSocket) else "ws", host, port)
            except Exception:
                url = CONFIG.get("rotate_in_place", {}).get("table_url", "ws://192.168.31.7:6060")
        started = time.monotonic()
        voice = websocket.create_connection(url, timeout=2.0)
        if stop_event.is_set():
            return
        remaining = 2.0 - (time.monotonic() - started)
        if remaining <= 0:
            raise TimeoutError("语音连接超时")
        response = TableClient(voice, timeout=remaining, retries=0).write([
            {"address": "350", "len": 16, "type": "string", "cmd": "write", "data": ["be_safe.mp3"]}
        ])
        if response.get("code") not in (0, "0"):
            raise RuntimeError("语音未确认: %s" % response)
    except Exception as exc:
        if not stop_event.is_set():
            print("[进库语音] 播报请求失败或未确认：%s；继续当前流程。" % exc, flush=True)
    finally:
        if voice is not None:
            try:
                voice.close()
            except Exception:
                pass


@contextlib.contextmanager
def entry_warning(ws):
    """Start once immediately, repeat until the entry scope exits."""
    stop = threading.Event()
    try:
        interval = float(CONFIG.get("entry_voice_interval_s", 3.0))
        if not math.isfinite(interval) or interval <= 0:
            raise ValueError("entry_voice_interval_s must be finite and positive")
    except (ValueError, TypeError) as exc:
        print("[进库语音] 配置无效：%s；本次不播报。" % exc, flush=True)
        yield
        return

    def run():
        while not stop.is_set():
            started = time.monotonic()
            _send_warning(ws, stop)
            if stop.wait(max(0.0, interval - (time.monotonic() - started))):
                break

    thread = threading.Thread(target=run, name="entry-voice", daemon=True)
    try:
        thread.start()
    except Exception as exc:
        print("[进库语音] 无法启动：%s；继续当前流程。" % exc, flush=True)
        yield
        return
    try:
        yield
    finally:
        stop.set()
        thread.join(timeout=3.0)
        if thread.is_alive():
            print("[进库语音] 停止等待超时，后台请求仍在退出。", flush=True)
