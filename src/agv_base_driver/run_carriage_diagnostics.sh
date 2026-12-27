#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")"
if [ "$#" -gt 0 ]; then
  echo "用法：$0（始终使用config.py中的新外参扫描补偿，无需参数）" >&2
  exit 2
fi
echo "二维扫描地图补偿：使用config.py中的固定参数；设备端应使用新3D外参"
stamp="$(date +%Y%m%d_%H%M%S_%N)"
json="/home/neardi/ws_livox/src/agv_base_driver/carriage_scan_${stamp}.json"
output_dir="/home/neardi/ws_livox/src/agv_base_driver/agv_base_driver/FirstAutoTestV8/diagnostics/output"
mkdir -p "$output_dir"

PYTHONPATH=. /bin/python3 -m agv_base_driver.FirstAutoTestV8.diagnostics.capture_scan \
  --frames 14 --discard 4 --output "$json"

for frame in $(seq 0 9); do
  PYTHONPATH=. /bin/python3 -m agv_base_driver.FirstAutoTestV8.diagnostics.plot_scan \
    "$json" --frame "$frame" --fit --map
done

echo "原始数据：$json"
echo "诊断图片目录：$output_dir"
