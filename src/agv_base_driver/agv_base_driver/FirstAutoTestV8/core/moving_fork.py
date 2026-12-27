"""行驶中升叉的单次触发和观测；不连接设备、不创建线程。"""
from dataclasses import dataclass
import math


def finite_number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{name}必须是有限数值")
    return float(value)


@dataclass(frozen=True)
class MovingForkSample:
    at: float
    pose: tuple
    height: float
    route_active: bool
    moving: bool

    def __post_init__(self):
        values = tuple(self.pose)
        if len(values) != 3:
            raise ValueError("实时位姿必须是(x,y,yaw)")
        object.__setattr__(self, "pose", tuple(finite_number(v, "实时位姿") for v in values))
        object.__setattr__(self, "at", finite_number(self.at, "采样时间"))
        height = finite_number(self.height, "实际叉高")
        if height < 0:
            raise ValueError("实际叉高不能为负")
        object.__setattr__(self, "height", height)
        if type(self.route_active) is not bool or type(self.moving) is not bool:
            raise ValueError("路线和运动状态必须明确")


class MovingForkMonitor:
    """等待循环回调；仅发送一次命令，绝不在行驶时等待货叉到位。

    trigger(sample)由调用者提供：独立测试用全局X位移，后续六箱可用16点距离。
    升叉与行驶重叠需相邻样本同时有路线运行/运动标志，且位置和叉高均增加。
    """
    def __init__(self, *, sample, trigger, send_height, target_height=0.11,
                 emit=None):
        self.sample = sample
        self.trigger = trigger
        self.send_height = send_height
        self.target_height = finite_number(target_height, "目标叉高")
        if self.target_height < 0:
            raise ValueError("目标叉高不能为负")
        self.emit = emit or (lambda *_a, **_kw: None)
        self.triggered = False
        self.acknowledged = False
        self.overlap_observed = False
        self.last = None
        self.command_sample = None
        self.samples = 0

    def __call__(self, ws):
        current = self.sample(ws)
        if not isinstance(current, MovingForkSample):
            raise ValueError("行驶升叉采样格式无效")
        if self.last is not None and current.at <= self.last.at:
            raise ValueError("行驶升叉采样时间未递增")
        self.samples += 1
        self.emit("sample", at=current.at, pose=current.pose, height=current.height,
                  route_active=current.route_active, moving=current.moving)
        previous = self.last
        if self.acknowledged and previous is not None:
            travelled = math.hypot(current.pose[0] - previous.pose[0],
                                   current.pose[1] - previous.pose[1])
            rise = current.height - previous.height
            if (not self.overlap_observed and previous.route_active and current.route_active
                    and previous.moving and current.moving and travelled >= 0.005
                    and abs(rise) >= 0.003):
                self.overlap_observed = True
                self.emit("moving_lift_observed", from_at=previous.at, at=current.at,
                          travelled_m=travelled, fork_rise_m=rise)
        self.last = current
        if (not self.triggered and current.route_active and current.moving
                and self.trigger(current)):
            # 发送意图先落盘；即使应答丢失，也不能再次下发。
            self.triggered = True
            self.command_sample = current
            self.emit("lift_command_intent", at=current.at, pose=current.pose,
                      height=current.height, target_height=self.target_height)
            self.send_height(ws, self.target_height)
            self.acknowledged = True
            self.emit("lift_command_acknowledged", target_height=self.target_height)

    def require_verified(self):
        if not self.triggered:
            raise RuntimeError("测试未通过：行驶期间未触发抬叉（可能已到站）")
        if not self.acknowledged:
            raise RuntimeError("测试未通过：抬叉命令未确认")
        if not self.overlap_observed:
            raise RuntimeError("测试未通过：未观察到行驶和实际升叉重叠，命令成功不能证明边走边抬")
