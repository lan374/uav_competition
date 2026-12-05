#!/usr/bin/env bash
# 构建当前仓库，不加载旧 sim_ws/tt_ws；不启动任何 ROS 节点。
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
MODE="${1:-real}"
# 编译并行任务数，默认 2，避免同时编译大型仿真依赖占满内存。
JOBS="${JOBS:-2}"
case "$MODE" in
  -h|--help) printf 'Usage: %s [real|all]\nreal: competition and driver packages; all: also simulation and legacy packages.\n' "$0"; exit 0 ;;
  real) PACKAGES=(--only-pkg-with-deps rmtt_referee rmtt_mission rmtt_perception rmtt_navigation rmtt_driver rmtt_description rmtt_teleop) ;;
  all) PACKAGES=() ;;
  *) printf 'Error: unknown build mode: %s\n' "$MODE" >&2; exit 2 ;;
esac
[[ "$JOBS" =~ ^[1-9][0-9]*$ ]] || { printf 'Error: JOBS must be a positive integer.\n' >&2; exit 2; }
# 清除其他工作空间的覆盖路径，确保构建不悄悄依赖旧工程。
unset CMAKE_PREFIX_PATH ROS_PACKAGE_PATH PYTHONPATH LD_LIBRARY_PATH PKG_CONFIG_PATH
source /opt/ros/noetic/setup.bash
set -u
exec catkin_make_isolated -C "$ROOT" --merge "${PACKAGES[@]}" --no-color \
  --cmake-args -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release \
  --make-args "-j${JOBS}"
