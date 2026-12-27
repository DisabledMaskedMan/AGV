#!/bin/bash
# Read-only collector: no route, motion parameter, detector or stop commands.
set -eo pipefail
test_workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$test_workspace/install/setup.bash"
export PYTHONPATH="$test_workspace/src/agv_base_driver:$test_workspace/src/agv_base_driver/agv_base_driver${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONDONTWRITEBYTECODE=1
exec /usr/bin/python3 -m agv_base_driver.FirstAutoTestV8.second_box_motion_cli "$@"
