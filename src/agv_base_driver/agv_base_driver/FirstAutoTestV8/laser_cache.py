"""激光雷达数据异步缓存，避免每次调用都读取WebSocket。"""

import threading
import time
import websocket
import json


class LaserCache:
    """后台线程持续更新激光雷达数据，提供最新缓存给主线程。"""

    def __init__(self, update_hz=20, max_age_s=0.5):
        """
        参数：
        update_hz: 后台更新频率（Hz）
        max_age_s: 数据最大有效期（秒），超过则认为过期
        """
        self.update_hz = update_hz
        self.max_age_s = max_age_s

        self._lock = threading.Lock()
        self._latest_data = None
        self._latest_timestamp = 0.0
        self._error = None

        self._stop_event = threading.Event()
        self._thread = None
        self._ws = None

    def start(self):
        """启动后台更新线程。"""
        if self._thread is not None:
            raise RuntimeError("LaserCache已经启动")

        self._stop_event.clear()
        self._thread = threading.Thread(target=self._update_loop, daemon=True, name="LaserCache")
        self._thread.start()

    def stop(self):
        """停止后台线程并清理资源。"""
        if self._thread is None:
            return

        self._stop_event.set()
        self._thread.join(timeout=2.0)

        if self._ws:
            try:
                self._ws.close()
            except Exception:
                pass
            self._ws = None

    def get(self):
        """
        获取最新的激光雷达数据。

        返回：
        laser_data: 雷达扫描数据（数组）
        age: 数据年龄（秒）

        抛出：
        TimeoutError: 数据过期
        RuntimeError: 后台线程错误
        """
        with self._lock:
            if self._error:
                raise RuntimeError(f"激光缓存错误：{self._error}")

            if self._latest_data is None:
                raise TimeoutError("激光缓存尚未初始化")

            age = time.monotonic() - self._latest_timestamp
            if age > self.max_age_s:
                raise TimeoutError(f"激光数据过期：{age:.3f}秒 > {self.max_age_s}秒")

            return self._latest_data, age

    def _update_loop(self):
        """后台线程：持续读取激光雷达数据。"""
        interval = 1.0 / self.update_hz

        try:
            # 建立持久WebSocket连接
            self._ws = websocket.create_connection(
                "ws://192.168.31.7:6060",
                timeout=5,
                skip_utf8_validation=True  # 提升性能
            )

            # 订阅ROS扫描话题
            payload = {"channel": "ros", "op": "subscribe_scan", "topic": "/scan"}
            self._ws.send(json.dumps(payload))

            # 跳过第一条状态消息
            self._ws.settimeout(2.0)
            first_msg = self._ws.recv()
            first_response = json.loads(first_msg)
            if first_response.get("op") == "status":
                # 这是连接状态消息，读取下一条
                pass

            while not self._stop_event.is_set():
                loop_start = time.monotonic()

                try:
                    # 设置短超时，避免阻塞过久
                    self._ws.settimeout(interval * 2)
                    raw = self._ws.recv()
                    response = json.loads(raw)

                    # 解析scan4数据
                    msg = response.get("msg", [])
                    if isinstance(msg, list):
                        for laser_data in msg:
                            if laser_data.get("rame_id") == "/scan4_link":
                                scan_array = laser_data.get("scan", [])
                                if scan_array:
                                    with self._lock:
                                        self._latest_data = scan_array
                                        self._latest_timestamp = time.monotonic()
                                        self._error = None
                                    break

                except websocket.WebSocketTimeoutException:
                    # 超时是正常的，继续等待
                    pass
                except Exception as exc:
                    with self._lock:
                        self._error = str(exc)
                    time.sleep(0.5)  # 错误后等待一下再重试

                # 保持更新频率
                elapsed = time.monotonic() - loop_start
                sleep_time = max(0, interval - elapsed)
                self._stop_event.wait(sleep_time)

        except Exception as exc:
            with self._lock:
                self._error = f"激光缓存线程崩溃：{exc}"
        finally:
            if self._ws:
                try:
                    self._ws.close()
                except Exception:
                    pass


# 全局单例
_global_laser_cache = None
_cache_lock = threading.Lock()


def get_laser_cache():
    """获取全局激光雷达缓存单例。"""
    global _global_laser_cache

    with _cache_lock:
        if _global_laser_cache is None:
            _global_laser_cache = LaserCache(update_hz=30, max_age_s=0.3)
            _global_laser_cache.start()

        return _global_laser_cache


def stop_laser_cache():
    """停止全局激光雷达缓存。"""
    global _global_laser_cache

    with _cache_lock:
        if _global_laser_cache is not None:
            _global_laser_cache.stop()
            _global_laser_cache = None
