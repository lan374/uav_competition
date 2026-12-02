#!/usr/bin/env bash
# 启动穿框无人机完整程序，不启动 Gazebo，也不自动发送任务开始请求。

set -eo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
SIM_WORKSPACE="${SIM_WORKSPACE:-${SCRIPT_DIR}/..}"
ENABLE_FLIGHT=true
START_TAKEOFF_LAND=true
FORWARD_ARGS=()

usage() {
  printf '%s\n' \
    "用法：$0 [选项] [launch参数:=值 ...]" \
    "" \
    "选项：" \
    "  --workspace 路径      指定仿真 catkin 工作空间" \
    "  --preview             禁止向无人机控制话题输出" \
    "  --no-takeoff-land     不启动适配包的起降桥接节点" \
    "  -h, --help            显示帮助" \
    "" \
    "本脚本只启动算法程序，不启动 Gazebo，也不会自动调用任务 start 服务。"
}

while (($# > 0)); do
  case "$1" in
    --workspace)
      if (($# < 2)); then
        printf '错误：--workspace 缺少路径。\n' >&2
        exit 2
      fi
      SIM_WORKSPACE="$2"
      shift 2
      ;;
    --preview)
      ENABLE_FLIGHT=false
      shift
      ;;
    --no-takeoff-land)
      START_TAKEOFF_LAND=false
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    --)
      shift
      FORWARD_ARGS+=("$@")
      break
      ;;
    *:=*)
      FORWARD_ARGS+=("$1")
      shift
      ;;
    *)
      printf '错误：未知参数 %s\n' "$1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

find_workspace_from() {
  local search_path="$1"
  local parent_path
  search_path="$(cd -- "${search_path}" 2>/dev/null && pwd)" || return 1
  while [[ "${search_path}" != "/" ]]; do
    if [[ -f "${search_path}/devel_isolated/setup.bash"
          || -f "${search_path}/devel/setup.bash"
          || -f "${search_path}/install_isolated/setup.bash"
          || -f "${search_path}/install/setup.bash" ]]; then
      printf '%s\n' "${search_path}"
      return 0
    fi
    parent_path="$(dirname -- "${search_path}")"
    [[ "${parent_path}" != "${search_path}" ]] || break
    search_path="${parent_path}"
  done
  return 1
}

# 默认使用本仓库；不自动寻找旧工作空间。
if [[ -z "${SIM_WORKSPACE}" ]]; then
  printf '错误：无法自动找到仿真 catkin 工作空间。\n' >&2
  printf '请使用 --workspace /实际路径/sim_ws。\n' >&2
  exit 1
fi

ROS_SETUP="/opt/ros/noetic/setup.bash"
if [[ ! -f "${ROS_SETUP}" ]]; then
  printf '错误：找不到 ROS Noetic 环境：%s\n' "${ROS_SETUP}" >&2
  exit 1
fi

WORKSPACE_SETUP=""
if [[ -f "${SIM_WORKSPACE}/devel_isolated/setup.bash" ]]; then
  WORKSPACE_SETUP="${SIM_WORKSPACE}/devel_isolated/setup.bash"
elif [[ -f "${SIM_WORKSPACE}/devel/setup.bash" ]]; then
  WORKSPACE_SETUP="${SIM_WORKSPACE}/devel/setup.bash"
elif [[ -f "${SIM_WORKSPACE}/install_isolated/setup.bash" ]]; then
  WORKSPACE_SETUP="${SIM_WORKSPACE}/install_isolated/setup.bash"
elif [[ -f "${SIM_WORKSPACE}/install/setup.bash" ]]; then
  WORKSPACE_SETUP="${SIM_WORKSPACE}/install/setup.bash"
else
  printf '错误：找不到仿真工作空间的 setup.bash：%s\n' "${SIM_WORKSPACE}" >&2
  printf '请先在仿真电脑上完成 catkin 工作空间编译。\n' >&2
  exit 1
fi

# ROS 的 setup 脚本可能读取未定义环境变量，因此在加载完毕后再启用 nounset。
source "${ROS_SETUP}"
source "${WORKSPACE_SETUP}"
set -u

# PythonRobotics 仅使用 A* 数值计算；强制使用无界面后端，避免容器依赖 tkinter。
export MPLBACKEND=Agg

if ! command -v roslaunch >/dev/null 2>&1; then
  printf '错误：加载环境后仍找不到 roslaunch。\n' >&2
  exit 1
fi
if ! rospack find rmtt_sim_adapter >/dev/null 2>&1; then
  printf '错误：ROS 环境中找不到 rmtt_sim_adapter。\n' >&2
  printf '请先运行 scripts/build.sh all 编译本仓库。\n' >&2
  exit 1
fi

printf '%s\n' \
  "启动穿框无人机程序：" \
  "  工作空间：${SIM_WORKSPACE}" \
  "  环境文件：${WORKSPACE_SETUP}" \
  "  控制输出：${ENABLE_FLIGHT}" \
  "  起降桥接：${START_TAKEOFF_LAND}" \
  "  说明：Gazebo 必须已由用户单独启动；本脚本不会自动起飞。"

exec roslaunch rmtt_sim_adapter gate_mission_sim.launch \
  enable_flight:="${ENABLE_FLIGHT}" \
  start_takeoff_land:="${START_TAKEOFF_LAND}" \
  "${FORWARD_ARGS[@]}"

