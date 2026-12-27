"""Carriage doorway geometry in the global map used for the current scan."""
from dataclasses import dataclass
import math
from .loading_safety import LoadingSafetyError


@dataclass(frozen=True)
class DoorZone:
    left: tuple
    axis: tuple
    across: tuple
    width: float
    inside: float
    outside: float

    @classmethod
    def from_scan(cls, scan, cfg):
        try:
            x, y = scan.front_left
            yaw = scan.carriage_angle
            length, width = scan.carriage_length, scan.carriage_width
            front = scan.wall_reference['front']
            side = scan.wall_reference['side']
            if not all(map(math.isfinite, (x, y, yaw, length, width, *front, *side))):
                raise ValueError('non-finite geometry')
            if length <= 0 or width <= 0:
                raise ValueError('non-positive carriage dimensions')
            ux, uy = math.cos(yaw), math.sin(yaw)
            alignment = ux * front[0] + uy * front[1]
            if abs(alignment) < .9:
                raise ValueError('long axis does not agree with front wall')
            if alignment < 0:
                ux, uy = -ux, -uy
            vx, vy = -uy, ux
            alignment = vx * side[0] + vy * side[1]
            if abs(alignment) < .9:
                raise ValueError('lateral axis does not agree with side wall')
            if alignment < 0:
                vx, vy = -vx, -vy
        except (KeyError, TypeError, ValueError) as exc:
            raise LoadingSafetyError('无法从本次扫描推算门口: ' + str(exc)) from exc
        return cls((x + length * ux, y + length * uy), (ux, uy), (vx, vy),
                   width, cfg.door_inside_m, cfg.door_outside_m)

    def xy(self, depth, offset):
        return tuple(self.left[i] + depth * self.axis[i] + offset * self.across[i]
                     for i in range(2))

    def describe(self):
        return dict(door_left=self.left, door_right=self.xy(0, self.width),
                    corners=[self.xy(depth, offset) for depth, offset in
                             ((-self.inside, 0), (-self.inside, self.width),
                              (self.outside, self.width), (self.outside, 0))],
                    inside_m=self.inside, outside_m=self.outside)

    def project(self, pose):
        dx, dy = pose[0] - self.left[0], pose[1] - self.left[1]
        if not math.isfinite(dx) or not math.isfinite(dy):
            raise LoadingSafetyError('门口检测的车辆位姿无效')
        return dx * self.axis[0] + dy * self.axis[1], dx * self.across[0] + dy * self.across[1]

    def within_width(self, offset):
        return -1e-6 <= offset <= self.width + 1e-6

    def travel(self, pose, returning):
        depth, offset = self.project(pose)
        return (depth if returning else -depth), offset

    def limits(self, returning):
        return (-self.inside, self.outside) if returning else (-self.outside, self.inside)

    def validate_route(self, poses, returning, *, allow_inside_stop=False):
        points = [self.travel(pose, returning) for pose in poses]
        entry, leave = self.limits(returning)
        # The two legs still cross the doorway, but may join at an inside
        # dropoff while a single suspended-detection task remains active.
        start_limit = 0.0 if allow_inside_stop and returning else entry
        end_limit = 0.0 if allow_inside_stop and not returning else leave
        if len(points) < 2 or points[0][0] >= start_limit or points[-1][0] <= end_limit:
            raise LoadingSafetyError('路线起止点未完整跨过门口检测区')
        for (a, y0), (b, y1) in zip(points, points[1:]):
            lo, hi = max(min(a, b), entry), min(max(a, b), leave)
            if lo > hi:
                continue
            offsets = (y0, y1) if a == b else (
                y0 + (y1-y0)*(lo-a)/(b-a), y0 + (y1-y0)*(hi-a)/(b-a))
            if b < a - 1e-6 or not all(map(self.within_width, offsets)):
                raise LoadingSafetyError('路线在门口检测区反向或超出有效门宽')
