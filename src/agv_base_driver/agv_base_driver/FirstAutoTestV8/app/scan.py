"""车厢扫描应用服务。

扫描算法仍由兼容的 lidar/table 模块提供；本层只定义显式结果边界，
避免后续流程依赖 ``CONFIG`` 中的运行时字段。
"""

from ..core.models import CarriageScanResult


def scan_carriage(ws):
    """兼容调用旧扫描实现，返回 :class:`CarriageScanResult`。"""
    from ..main import scan_carriage as legacy_scan_carriage

    result = legacy_scan_carriage(ws)
    if isinstance(result, CarriageScanResult):
        return result
    if hasattr(result, "point_20"):
        return CarriageScanResult(
            result.point_20, result.carriage_length, result.carriage_width,
            result.carriage_angle, result.scan_pose,
        )
    point_20, length, width, angle, pose = result
    return CarriageScanResult(point_20, length, width, angle, pose)


__all__ = ["CarriageScanResult", "scan_carriage"]
