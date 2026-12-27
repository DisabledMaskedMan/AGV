"""只写入并核对定点配置的十项运动参数，不发送路线或货叉命令。"""

import argparse
import math

import websocket

from .config import TABLE_TIMEOUT
from .control.motion import MotionProfile
from .fixed_config import (
    MOTION_PARAMETER_READBACK_TIMEOUT,
    MOTION_PARAMETER_READBACK_TOLERANCE,
    ROUTE_PARAMETERS,
)
from .route_control import wait_until_route_idle
from .table_api import read_float_from_table, wait_for_emergency_release, write_table_float


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("websocket_url", nargs="?", default="ws://192.168.31.7:6060")
    parser.add_argument("--profile-name", choices=tuple(ROUTE_PARAMETERS), default="return")
    parser.add_argument("--dry-run", action="store_true", help="只打印十项配置，不连接车辆")
    args = parser.parse_args(argv)
    parameters = MotionProfile.from_mapping(ROUTE_PARAMETERS[args.profile_name]).as_table_values()
    if not all(math.isfinite(value) and value >= 0 for value in parameters.values()):
        raise ValueError("运动参数必须为有限非负数")

    print(f"准备参数组：{args.profile_name}；只写十项，不额外重写220，无固定等待。")
    for address, value in parameters.items():
        print(f"0x{address}：配置={value:g}")
    if args.dry_run:
        print("干运行未连接车辆，未写参数、未发送路线。")
        return

    ws = websocket.create_connection(args.websocket_url, timeout=TABLE_TIMEOUT)
    try:
        wait_until_route_idle(ws, pause_on_emergency=True)
        for address, value in parameters.items():
            wait_for_emergency_release(ws)
            write_table_float(ws, address, value)
            print(f"0x{address}写入成功：{value:g}")
        for address, value in parameters.items():
            wait_for_emergency_release(ws)
            actual = read_float_from_table(ws, address, timeout=MOTION_PARAMETER_READBACK_TIMEOUT)
            if not math.isfinite(actual) or not math.isclose(
                actual, value, rel_tol=0.0, abs_tol=MOTION_PARAMETER_READBACK_TOLERANCE,
            ):
                raise RuntimeError(f"0x{address}回读不一致：配置={value:g}，回读={actual:g}")
            print(f"0x{address}核对成功：配置={value:g}，回读={actual:g}")
        print("十项参数核对完成，关闭连接；未发送路线、未写250、未改变货叉。")
        print("下一步单独运行return_to_28_test --keep-controller-parameters测试第一程速度。")
    finally:
        ws.close()


if __name__ == "__main__":
    main()
