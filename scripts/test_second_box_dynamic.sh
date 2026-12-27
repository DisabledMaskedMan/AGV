#!/bin/bash
# 第二箱独立动态范围测试；就绪后由操作员从外部调度软件发路线。
set -eo pipefail
test_workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$test_workspace/install/setup.bash"
export PYTHONPATH="$test_workspace/src/agv_base_driver:$test_workspace/src/agv_base_driver/agv_base_driver${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONDONTWRITEBYTECODE=1
# 第二箱直接使用TABLE 0x100坐标；不创建里程计补偿。
for test_arg in "$@"; do
    if [[ "$test_arg" == --cleanup ]]; then
        exec /usr/bin/python3 -m agv_base_driver.second_box_obstacle_test --external-dispatch "$@"
    fi
done
"$test_workspace/scripts/preflight_second_box_dynamic.py"
exec /usr/bin/python3 -m agv_base_driver.second_box_obstacle_test --external-dispatch "$@"
