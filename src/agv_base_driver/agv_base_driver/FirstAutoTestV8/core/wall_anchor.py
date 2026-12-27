"""Anchor a rigid box layout to wall lines already produced by the scan."""
import math


def point_at_wall_distances(reference, front_distance, side_distance):
    """Lines use inward unit normals: n.x * x + n.y * y + d = distance."""
    if not isinstance(reference, dict):
        raise ValueError("缺少本次扫描的完整墙线，禁止生成首箱基准")
    rows = []
    for key, distance in (("front", front_distance), ("side", side_distance)):
        try:
            row = tuple(float(v) for v in reference[key])
            distance = float(distance)
            if len(row) != 3 or not all(math.isfinite(v) for v in (*row, distance)):
                raise ValueError()
            if abs(math.hypot(row[0], row[1]) - 1.) > 1e-6 or distance < 0:
                raise ValueError()
        except (KeyError, TypeError, ValueError, OverflowError) as exc:
            raise ValueError("墙线必须为有限单位法向，目标垂距必须非负") from exc
        rows.append((*row, distance - row[2]))
    a, b = rows
    det = a[0]*b[1] - a[1]*b[0]
    if abs(det) < 1e-6:
        raise ValueError("前墙与侧墙交点不可解")
    tolerance = float(reference.get("orthogonal_tolerance_deg", 8.))
    if not math.isfinite(tolerance) or not 0 < tolerance < 90:
        raise ValueError("墙线夹角容差无效")
    if abs(a[0]*b[0] + a[1]*b[1]) > math.sin(math.radians(tolerance)) + 1e-12:
        raise ValueError("前墙与侧墙夹角异常")
    return ((a[3]*b[1] - a[1]*b[3])/det,
            (a[0]*b[3] - a[3]*b[0])/det)


def wall_distances(reference, point):
    return tuple(sum(float(n)*float(p) for n,p in zip(reference[key][:2], point[:2]))
                 + float(reference[key][2]) for key in ("front", "side"))
