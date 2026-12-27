"""优化的TABLE读取缓存，减少WebSocket阻塞。"""

import threading
import time


class TableCache:
    """缓存TABLE读取结果，避免高频重复读取相同地址。"""

    def __init__(self, ws, default_ttl=0.1):
        """
        参数：
        ws: WebSocket连接对象
        default_ttl: 默认缓存生存时间（秒）
        """
        self.ws = ws
        self.default_ttl = default_ttl

        self._lock = threading.Lock()
        # 缓存格式: {address: {'value': value, 'timestamp': timestamp, 'ttl': ttl}}
        self._cache = {}

    def read_u8(self, address, ttl=None, bypass_cache=False):
        """
        读取TABLE uint8值，优先使用缓存。

        参数：
        address: TABLE地址（字符串，如 "211"）
        ttl: 缓存时间（秒），None表示使用默认值
        bypass_cache: 是否绕过缓存强制读取

        返回：
        value: uint8值
        """
        from .table_api import read_table_u8

        if ttl is None:
            ttl = self.default_ttl

        now = time.monotonic()

        # 检查缓存
        if not bypass_cache:
            with self._lock:
                cached = self._cache.get(address)
                if cached:
                    age = now - cached['timestamp']
                    if age < cached['ttl']:
                        return cached['value']

        # 缓存未命中或已过期，执行实际读取
        try:
            value = read_table_u8(self.ws, address)
        except Exception:
            # 读取失败时，如果有过期缓存，返回过期缓存（降级策略）
            with self._lock:
                cached = self._cache.get(address)
                if cached:
                    print(f"⚠️ TABLE 0x{address}读取失败，使用过期缓存（年龄{now - cached['timestamp']:.2f}秒）")
                    return cached['value']
            raise

        # 更新缓存
        with self._lock:
            self._cache[address] = {
                'value': value,
                'timestamp': now,
                'ttl': ttl
            }

        return value

    def invalidate(self, address=None):
        """
        使缓存失效。

        参数：
        address: 特定地址，None表示清空所有缓存
        """
        with self._lock:
            if address is None:
                self._cache.clear()
            else:
                self._cache.pop(address, None)

    def get_stats(self):
        """获取缓存统计信息。"""
        with self._lock:
            now = time.monotonic()
            valid_count = sum(
                1 for cached in self._cache.values()
                if (now - cached['timestamp']) < cached['ttl']
            )
            return {
                'total_entries': len(self._cache),
                'valid_entries': valid_count,
                'expired_entries': len(self._cache) - valid_count
            }

