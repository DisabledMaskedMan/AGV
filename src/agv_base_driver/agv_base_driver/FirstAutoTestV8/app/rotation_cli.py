"""Command-line interface for the public rotation function."""
import argparse
import json
import sys
from ..api.rotation import rotate

def main(argv=None):
    parser = argparse.ArgumentParser(description="AGV 原地旋转（角度单位：度）")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--angle", type=float, help="相对旋转角度：正逆时针，负顺时针")
    group.add_argument("--target-yaw", type=float, help="地图绝对目标航向（度）")
    parser.add_argument("--table-url", default="ws://192.168.31.7:6060")
    parser.add_argument("--drive-url", default="ws://192.168.31.7:1202")
    parser.add_argument("--speed", type=float, default=None, help="驱动速度设定，m/s")
    parser.add_argument("--timeout", type=float, default=None, help="超时时间，秒")
    args = parser.parse_args(argv)
    try:
        result = rotate(angle=args.angle, target_yaw=args.target_yaw,
                        table_url=args.table_url, drive_url=args.drive_url,
                        speed=args.speed, timeout=args.timeout)
    except (Exception, KeyboardInterrupt) as exc:
        print("旋转未完成：%s" % (str(exc) or type(exc).__name__), file=sys.stderr, flush=True)
        return 1
    print("RESULT_JSON " + json.dumps(result, ensure_ascii=False, allow_nan=False), flush=True)
    print("旋转完成：目标 %.2f°，实际 %.2f°，误差 %.2f°，用时 %.2f 秒" % (
        result["target_yaw_deg"], result["final_yaw_deg"],
        result["yaw_error_deg"], result["elapsed"]), flush=True)
    return 0

if __name__ == "__main__":
    raise SystemExit(main())
