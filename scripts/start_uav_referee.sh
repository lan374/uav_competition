#!/usr/bin/env bash
# 单独启动用户提供的原版裁判，不启动驱动或飞行主控。
set -eo pipefail
REFEREE_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
source /opt/ros/noetic/setup.bash
if [[ -f "$REFEREE_ROOT/devel_isolated/setup.bash" ]]; then
  source "$REFEREE_ROOT/devel_isolated/setup.bash"
fi
# 允许尚未重新构建时使用仓库内原版脚本；catkin构建/安装入口同时保留。
export ROS_PACKAGE_PATH="$REFEREE_ROOT/src/competition/rmtt_referee:${ROS_PACKAGE_PATH:-}"
exec roslaunch rmtt_referee score.launch "$@"
