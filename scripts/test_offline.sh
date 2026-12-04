#!/usr/bin/env bash
# 离线测试及静态 launch 检查；不启动驱动、ROS 节点或飞行任务。
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
if [[ "${1:-}" == --help ]]; then printf 'Usage: %s\nRun offline tests after scripts/build.sh.\n' "$0"; exit 0; fi
[[ -f "$ROOT/devel_isolated/setup.bash" ]] || { printf 'Error: run scripts/build.sh first.\n' >&2; exit 1; }
unset CMAKE_PREFIX_PATH ROS_PACKAGE_PATH PYTHONPATH LD_LIBRARY_PATH PKG_CONFIG_PATH
source /opt/ros/noetic/setup.bash
source "$ROOT/devel_isolated/setup.bash"
set -u
export PYTHONDONTWRITEBYTECODE=1 MPLCONFIGDIR=/tmp/rmtt-mpl
/usr/bin/python3 "$ROOT/tools/verify_repository.py"
/usr/bin/python3 -m unittest discover -s "$ROOT/src/competition/rmtt_mission/tests" -p 'test_*.py'
roslaunch --nodes rmtt_mission gate_mission_real.launch
roslaunch --nodes rmtt_driver rmtt_bringup.launch
if rospack find rmtt_sim_adapter >/dev/null 2>&1; then
  roslaunch --nodes rmtt_sim_adapter gate_mission_sim.launch
  roslaunch --nodes rmtt_sim_adapter competition_flow_sim.launch \
    mission_config:="$ROOT/config/mission.yaml" \
    world_file:="$(rospack find hector_quadrotor_demo)/worlds/drone_rings.world" \
    model_file:="$(rospack find hector_quadrotor_description)/urdf/quadrotor_hokuyo_utm30lx.gazebo.xacro"
else
  printf 'Simulation launch check skipped: run scripts/build.sh all to build optional packages.\n'
fi
