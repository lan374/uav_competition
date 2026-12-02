#!/bin/bash

# ====================================
# ROS1 Gazebo Simulation Launcher
# ====================================

set -e

# 1. 加载 ROS 环境
source /opt/ros/noetic/setup.bash
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "${SCRIPT_DIR}/../devel_isolated/setup.bash"

# 2. 配置 Gazebo 模型路径
PKG="$(rospack find hector_quadrotor_demo)"

export GAZEBO_MODEL_PATH="$PKG/models${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"

# 3. 启动 Gazebo 服务端和无人机
echo "正在启动 Gazebo 和 Hector Quadrotor..."

roslaunch hector_quadrotor_demo \
    sim_drone_rings.launch gui:=false &

LAUNCH_PID=$!

# 退出时自动清理仿真进程
cleanup() {
    echo "正在关闭仿真..."
    kill "$LAUNCH_PID" 2>/dev/null || true
}

trap cleanup EXIT

# 4. 等待 Gazebo 真正启动
echo "正在等待 Gazebo 仿真时钟..."

READY=0

for i in $(seq 1 60); do

    if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
        echo "ROS Launch 已退出，启动失败。"
        exit 1
    fi

    if timeout -k 1s 2s rostopic echo -n 1 /clock \
        >/dev/null 2>&1; then

        READY=1
        break
    fi

    sleep 1

done

if [ "$READY" -ne 1 ]; then
    echo "错误：Gazebo 未能正常启动仿真时钟。"
    exit 1
fi

echo "Gazebo 启动成功！"

# 5. 最后打开图形界面
echo "正在打开 Gazebo GUI..."

gzclient --verbose

echo "Gazebo 已退出。"
