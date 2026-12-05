#!/usr/bin/env bash
# 独立的只读俯视地图。只监听定位/路径/状态，不启动飞行主控或调用任何服务。
set -eo pipefail
export MPLCONFIGDIR="${MPLCONFIGDIR:-/tmp/rmtt-map-mpl}"
MAP_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/noetic/setup.bash
if [[ -f "${MAP_ROOT}/devel_isolated/setup.bash" ]]; then
  source "${MAP_ROOT}/devel_isolated/setup.bash"
elif [[ -f "${MAP_ROOT}/devel/setup.bash" ]]; then
  source "${MAP_ROOT}/devel/setup.bash"
else
  printf '请先构建当前工作空间。\n' >&2
  exit 1
fi
exec /usr/bin/python3 "${MAP_ROOT}/src/competition/rmtt_mission/scripts/map_debug_node.py" "$@"
