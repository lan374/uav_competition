#!/usr/bin/env bash
# 启动实机两阶段比赛程序；驱动与定位由用户启动，不自动发送任务开始请求。

set -eo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REAL_WORKSPACE="${REAL_WORKSPACE:-${SCRIPT_DIR}/..}"
ENABLE_FLIGHT=true
CONFIG_FILE="${SCRIPT_DIR}/../config/mission.yaml"
FORWARD_ARGS=()

usage() {
  printf '%s\n' \
    "用法：$0 [选项] [launch参数:=值 ...]" \
    "" \
    "选项：" \
    "  --workspace 路径      指定实机 catkin 工作空间" \
    "  --preview             禁止向无人机控制话题输出" \
    "  --config 路径         实机唯一参数文件，默认使用 mission.yaml" \
    "  -h, --help            显示帮助" \
    "" \
    "本脚本只启动算法程序，不启动驱动或定位节点，也不会自动调用任务 start 服务。"
}

while (($# > 0)); do
  case "$1" in
    --workspace)
      if (($# < 2)); then
        printf '错误：--workspace 缺少路径。\n' >&2
        exit 2
      fi
      REAL_WORKSPACE="$2"
      shift 2
      ;;
    --preview)
      ENABLE_FLIGHT=false
      shift
      ;;
    --config)
      if (($# < 2)); then
        printf '错误：--config 缺少路径。\n' >&2
        exit 2
      fi
      CONFIG_FILE="$2"
      shift 2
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

# 默认使用本仓库；不自动叠加旧工作空间。

if [[ -z "${REAL_WORKSPACE}" ]]; then
  printf '错误：无法自动找到实机 catkin 工作空间。\n' >&2
  printf '请使用 --workspace /实际路径/catkin_ws。\n' >&2
  exit 1
fi

if [[ ! -f "${CONFIG_FILE}" ]]; then
  printf 'Error: mission configuration does not exist: %s\n' "${CONFIG_FILE}" >&2
  exit 2
fi
CONFIG_FILE="$(cd -- "$(dirname -- "${CONFIG_FILE}")" && pwd)/$(basename -- "${CONFIG_FILE}")"

ROS_SETUP="/opt/ros/noetic/setup.bash"
if [[ ! -f "${ROS_SETUP}" ]]; then
  printf '错误：找不到 ROS Noetic 环境：%s\n' "${ROS_SETUP}" >&2
  exit 1
fi

WORKSPACE_SETUP=""
if [[ -f "${REAL_WORKSPACE}/devel_isolated/setup.bash" ]]; then
  WORKSPACE_SETUP="${REAL_WORKSPACE}/devel_isolated/setup.bash"
elif [[ -f "${REAL_WORKSPACE}/devel/setup.bash" ]]; then
  WORKSPACE_SETUP="${REAL_WORKSPACE}/devel/setup.bash"
elif [[ -f "${REAL_WORKSPACE}/install_isolated/setup.bash" ]]; then
  WORKSPACE_SETUP="${REAL_WORKSPACE}/install_isolated/setup.bash"
elif [[ -f "${REAL_WORKSPACE}/install/setup.bash" ]]; then
  WORKSPACE_SETUP="${REAL_WORKSPACE}/install/setup.bash"
else
  printf '错误：找不到实机工作空间的 setup.bash：%s\n' "${REAL_WORKSPACE}" >&2
  printf '请先在实机电脑上完成 catkin 工作空间编译。\n' >&2
  exit 1
fi

# 驱动与算法共用本仓库的构建环境；显式指定其他工作空间时才额外加载。
PROGRAM_WORKSPACE="$(find_workspace_from "${SCRIPT_DIR}" || true)"
PROGRAM_SETUP=""
if [[ -n "${PROGRAM_WORKSPACE}" && "${PROGRAM_WORKSPACE}" != "$(cd -- "${REAL_WORKSPACE}" && pwd -P)" ]]; then
  for setup_file in "${PROGRAM_WORKSPACE}"/{devel_isolated,devel,install_isolated,install}/setup.bash; do
    if [[ -f "${setup_file}" ]]; then
      PROGRAM_SETUP="${setup_file}"
      break
    fi
  done
fi

# ROS 的 setup 脚本可能读取未定义环境变量，因此在加载完毕后再启用 nounset。
source "${ROS_SETUP}"
source "${WORKSPACE_SETUP}"
if [[ -n "${PROGRAM_SETUP}" ]]; then
  source "${PROGRAM_SETUP}"
fi
# 保留实机驱动包的发现路径，算法 overlay 可能重置 ROS_PACKAGE_PATH。
export ROS_PACKAGE_PATH="${ROS_PACKAGE_PATH:-}:${REAL_WORKSPACE}/src"
set -u

# PythonRobotics 仅使用 A* 数值计算；强制使用无界面后端，避免容器依赖 tkinter。
export MPLBACKEND=Agg

if ! command -v roslaunch >/dev/null 2>&1; then
  printf '错误：加载环境后仍找不到 roslaunch。\n' >&2
  exit 1
fi
if ! rospack find rmtt_mission >/dev/null 2>&1; then
  printf '错误：ROS 环境中找不到 rmtt_mission。\n' >&2
  printf '请先在实机工作空间中编译 rmtt_mission、rmtt_navigation 和 rmtt_perception。\n' >&2
  exit 1
fi

printf '%s\n' \
  "启动实机两阶段程序（图像穿环 -> 定位毯导航）：" \
  "  工作空间：${REAL_WORKSPACE}" \
  "  环境文件：${WORKSPACE_SETUP}" \
  "  控制输出：${ENABLE_FLIGHT}" \
  "  算法环境：${PROGRAM_SETUP:-${WORKSPACE_SETUP}}" \
  "  唯一参数文件：${CONFIG_FILE}" \
  "  相机标定：使用上述参数文件中的内参" \
  "  说明：实机驱动和定位节点必须已由用户单独启动；本脚本不会自动起飞。"

exec roslaunch rmtt_mission gate_mission_real.launch \
  enable_flight:="${ENABLE_FLIGHT}" \
  mission_config:="${CONFIG_FILE}" \
  "${FORWARD_ARGS[@]}"

