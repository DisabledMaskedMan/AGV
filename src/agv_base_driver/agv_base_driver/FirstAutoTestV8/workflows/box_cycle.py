"""公共箱周期边界。

策略负责取货区差异，runner 负责公共的进库、货叉、记录和返回阶段。
当前迁移阶段保留旧 workflow 作为执行适配器，避免改变现场副作用顺序。
"""

from dataclasses import dataclass


@dataclass
class BoxCycleRunner:
    websocket: object
    strategy: object
    recorder: object = None

    def run(self, task, **kwargs):
        """调用既有箱周期实现；策略对象提供模式选择和取货阶段。"""
        from ..workflow import run_one_box_cycle
        return run_one_box_cycle(
            self.websocket, task, recorder=self.recorder, **kwargs
        )


class PickupStrategy:
    mode = ""

    def __init__(self, websocket, **context):
        self.websocket = websocket
        self.context = context


class ManualPickupStrategy(PickupStrategy):
    mode = "manual"


class FixedPickupStrategy(PickupStrategy):
    mode = "fixed"


class CameraPickupStrategy(PickupStrategy):
    mode = "camera"


def strategy_for_mode(mode, websocket, **context):
    strategies = {
        "manual": ManualPickupStrategy,
        "fixed": FixedPickupStrategy,
        "camera": CameraPickupStrategy,
    }
    try:
        return strategies[mode](websocket, **context)
    except KeyError as exc:
        raise ValueError(f"不支持的取货模式: {mode!r}") from exc


__all__ = [
    "BoxCycleRunner", "PickupStrategy", "ManualPickupStrategy",
    "FixedPickupStrategy", "CameraPickupStrategy", "strategy_for_mode",
]
