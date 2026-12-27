#!/bin/bash
# Read-only native ROS timing capture; never enables ROI or sends a route.
set -eo pipefail
test_workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export PYTHONPATH="$test_workspace/src/agv_base_driver${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONDONTWRITEBYTECODE=1
exec /usr/bin/python3 -m agv_base_driver.FirstAutoTestV8.diagnostics.native_motion_timing "$@"
