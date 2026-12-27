"""四程阶段切换测试：loading_route2往返一次，再配置return往返一次。"""

import argparse
import shlex
import subprocess
import sys

from .fixed_config import ROUTE_PARAMETERS, ROUTE_TIMEOUT_SECONDS


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("websocket_url", nargs="?", default="ws://192.168.31.7:6060")
    parser.add_argument("--return", dest="reverse_first", action="store_true",
                        help="每组先回原出发点再去28；默认每组先去28再回原出发点")
    parser.add_argument("--timeout", type=float, default=ROUTE_TIMEOUT_SECONDS)
    parser.add_argument("--dry-run", action="store_true", help="只打印四步命令，不连接或运行子程序")
    args = parser.parse_args(argv)
    for group_index, profile_name in enumerate(("loading_route2", "return"), start=1):
        direction = "当前点->2->28" if args.reverse_first else "当前点->28->2"
        speed = ROUTE_PARAMETERS[profile_name]["最大速度"]
        print(
            f"第{group_index}组（总第{group_index * 2 - 1}、{group_index * 2}程）："
            f"{direction}，参数组={profile_name}，配置最大速度={speed:g}m/s；"
            "完整写十项后往返一次，组内不再写运动参数。",
            flush=True,
        )
        prepare = [
            sys.executable, "-u", "-m", "agv_base_driver.FirstAutoTestV8.prepare_motion_parameters",
            args.websocket_url, "--profile-name", profile_name,
        ]
        execute = [
            sys.executable, "-u", "-m", "agv_base_driver.FirstAutoTestV8.return_to_28_test",
            args.websocket_url, "--keep-controller-parameters", "--profile-name", profile_name,
            "--timeout", str(args.timeout), "--round-trips", "1",
        ]
        if args.reverse_first:
            execute.append("--return")
        for command in (prepare, execute):
            print(shlex.join(command), flush=True)
            if not args.dry_run:
                subprocess.run(command, check=True)
    print(
        "干运行结束，未连接车辆。" if args.dry_run
        else "四程测试结束，请分别核对loading_route2和return各自去、回程的0x40速度统计。",
        flush=True,
    )


if __name__ == "__main__":
    main()
