#!/usr/bin/env bash
# 打开四窗格 tmux 控制台；命令只预填，不自动执行。

set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REAL_WORKSPACE="${REAL_WORKSPACE:-${SCRIPT_DIR}/..}"
SESSION_NAME="gate_uav_real"
CONFIG_FILE="${SCRIPT_DIR}/../config/mission.yaml"
POSE_TOPIC="/pose"
RESET_SESSION=false

usage() {
  printf '%s\n' \
    "Usage: $0 [--workspace PATH] [--config FILE] [--pose-topic TOPIC] [--session NAME] [--reset]" \
    "" \
    "Four panes are prepared:" \
    "  1. Start UAV program" \
    "  2. Start mission" \
    "  3. Mission: task, current position, target position" \
    "  4. Perception: detected gate position" \
    "" \
    "Commands are pre-filled but are not executed automatically." \
    "Select a pane and press Enter manually." \
    "--reset stops the existing session and creates four new panes."
}

while (($# > 0)); do
  case "$1" in
    --workspace)
      if (($# < 2)); then
        printf 'Error: --workspace requires a path.\n' >&2
        exit 2
      fi
      REAL_WORKSPACE="$2"
      shift 2
      ;;
    --pose-topic|--config)
      if (($# < 2)); then
        printf 'Error: %s requires a value.\n' "$1" >&2
        exit 2
      fi
      if [[ "$1" == --config ]]; then
        CONFIG_FILE="$2"
      else
        POSE_TOPIC="$2"
      fi
      shift 2
      ;;
    --session)
      if (($# < 2)); then
        printf 'Error: --session requires a name.\n' >&2
        exit 2
      fi
      SESSION_NAME="$2"
      shift 2
      ;;
    --reset)
      RESET_SESSION=true
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      printf 'Error: unknown option: %s\n' "$1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

if ! command -v tmux >/dev/null 2>&1; then
  printf '%s\n' \
    'Error: tmux is not installed.' \
    'Ubuntu/Debian: sudo apt install tmux' >&2
  exit 1
fi

find_workspace_from() {
  local search_path="$1"
  local parent_path
  search_path="$(cd -- "${search_path}" 2>/dev/null && pwd -P)" || return 1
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

if [[ -z "${REAL_WORKSPACE}" || ! -d "${REAL_WORKSPACE}" ]]; then
  printf 'Error: real UAV workspace not found; use --workspace PATH.\n' >&2
  exit 1
fi
REAL_WORKSPACE="$(cd -- "${REAL_WORKSPACE}" && pwd -P)"

if [[ ! -f "${CONFIG_FILE}" ]]; then
  printf 'Error: mission configuration does not exist: %s\n' "${CONFIG_FILE}" >&2
  exit 2
fi
CONFIG_FILE="$(cd -- "$(dirname -- "${CONFIG_FILE}")" && pwd)/$(basename -- "${CONFIG_FILE}")"

WORKSPACE_SETUP=""
for setup_file in \
    "${REAL_WORKSPACE}/devel_isolated/setup.bash" \
    "${REAL_WORKSPACE}/devel/setup.bash" \
    "${REAL_WORKSPACE}/install_isolated/setup.bash" \
    "${REAL_WORKSPACE}/install/setup.bash"; do
  if [[ -f "${setup_file}" ]]; then
    WORKSPACE_SETUP="${setup_file}"
    break
  fi
done
if [[ -z "${WORKSPACE_SETUP}" ]]; then
  printf 'Error: setup.bash not found in workspace: %s\n' "${REAL_WORKSPACE}" >&2
  exit 1
fi
if [[ ! -f /opt/ros/noetic/setup.bash ]]; then
  printf 'Error: /opt/ros/noetic/setup.bash not found.\n' >&2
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

if [[ ! "${SESSION_NAME}" =~ ^[a-zA-Z0-9_-]+$ ]]; then
  printf 'Error: session name may contain only letters, numbers, _ and -.\n' >&2
  exit 2
fi

if tmux has-session -t "${SESSION_NAME}" 2>/dev/null; then
  if [[ "${RESET_SESSION}" == true ]]; then
    printf 'Stopping and rebuilding tmux session: %s\n' "${SESSION_NAME}"
    tmux kill-session -t "${SESSION_NAME}"
  else
    printf 'Attaching to existing tmux session: %s\n' "${SESSION_NAME}"
    printf 'Use --reset only when the UAV is safe and the old session may be stopped.\n'
    exec tmux attach-session -t "${SESSION_NAME}"
  fi
fi

printf -v quoted_start_script '%q' "${SCRIPT_DIR}/start_uav_real_program.sh"
printf -v quoted_workspace '%q' "${REAL_WORKSPACE}"
printf -v quoted_ros_setup '%q' '/opt/ros/noetic/setup.bash'
printf -v quoted_workspace_setup '%q' "${WORKSPACE_SETUP}"

printf -v quoted_config '%q' "${CONFIG_FILE}"
printf -v quoted_pose_topic '%q' "${POSE_TOPIC}"

environment_command="source ${quoted_ros_setup} && source ${quoted_workspace_setup}"
if [[ -n "${PROGRAM_SETUP}" ]]; then
  printf -v quoted_program_setup '%q' "${PROGRAM_SETUP}"
  environment_command+=" && source ${quoted_program_setup}"
fi
start_command="${quoted_start_script} --workspace ${quoted_workspace} --config ${quoted_config} pose_topic:=${quoted_pose_topic}"

mission_start_command="${environment_command} && rosservice call /gate_mission/mission/start"
mission_status_command="${environment_command} && rosrun rmtt_mission console_monitor.py mission --pose-topic ${quoted_pose_topic}"
perception_status_command="${environment_command} && rosrun rmtt_mission console_monitor.py perception"

tmux new-session -d -s "${SESSION_NAME}" -n 'UAV Console' -c "${SCRIPT_DIR}"
pane_program="$(tmux display-message -p -t "${SESSION_NAME}:0.0" '#{pane_id}')"
pane_start="$(tmux split-window -h -P -F '#{pane_id}' -t "${pane_program}" -c "${SCRIPT_DIR}")"
pane_mission="$(tmux split-window -v -P -F '#{pane_id}' -t "${pane_program}" -c "${SCRIPT_DIR}")"
pane_perception="$(tmux split-window -v -P -F '#{pane_id}' -t "${pane_start}" -c "${SCRIPT_DIR}")"
tmux select-layout -t "${SESSION_NAME}:0" tiled >/dev/null

tmux set-option -t "${SESSION_NAME}" mouse on
tmux set-option -t "${SESSION_NAME}" pane-border-status top
tmux set-option -t "${SESSION_NAME}" pane-border-format ' #{pane_title} '
tmux select-pane -t "${pane_program}" -T '1 PROGRAM - PRESS ENTER'
tmux select-pane -t "${pane_start}" -T '2 START MISSION - PRESS ENTER'
tmux select-pane -t "${pane_mission}" -T '3 MISSION STATUS - PRESS ENTER'
tmux select-pane -t "${pane_perception}" -T '4 GATE POSITION - PRESS ENTER'

# 使用 -l 只输入文本，不发送回车键，确保所有动作均由用户手动确认。
tmux send-keys -t "${pane_program}" -l "${start_command}"
tmux send-keys -t "${pane_start}" -l "${mission_start_command}"
tmux send-keys -t "${pane_mission}" -l "${mission_status_command}"
tmux send-keys -t "${pane_perception}" -l "${perception_status_command}"
tmux select-pane -t "${pane_program}"

printf '%s\n' \
  "Created four-pane console: ${SESSION_NAME}" \
  'Select a pane and press Enter. Recommended order: 1 -> 3/4 -> 2.' \
  'tmux: Ctrl-b + arrow switches panes; Ctrl-b d detaches.'
exec tmux attach-session -t "${SESSION_NAME}"
