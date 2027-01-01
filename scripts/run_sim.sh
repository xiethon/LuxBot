#!/usr/bin/env bash
# 一键启动 LuxBot 光伏电站仿真环境 (Gazebo + ROS 2 桥接 + Foxglove)
# 用法:
#   ./scripts/run_sim.sh                 # 默认启动仿真与 Foxglove (8765)
#   ./scripts/run_sim.sh foxglove:=false # 仅启动仿真，不启 Foxglove 桥接

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [ ! -f /opt/ros/jazzy/setup.bash ]; then
  echo "[ERROR] 未找到 /opt/ros/jazzy/setup.bash，请在 Ubuntu 24.04 (pv-sim) 虚拟机中执行。"
  exit 1
fi

if [ ! -f "${ROOT_DIR}/install/setup.bash" ]; then
  echo "[WARN] 尚未编译工作空间，先自动执行编译..."
  "${ROOT_DIR}/scripts/build.sh"
fi

# 启动前先清理可能残留的旧仿真/Foxglove 进程，避免 8765 端口占用或 /clock 冲突
"${ROOT_DIR}/scripts/stop_sim.sh" --quiet

export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"

set +u
source /opt/ros/jazzy/setup.bash
source "${ROOT_DIR}/install/setup.bash"
set -u

echo "[LuxBot] 启动仿真环境 (RMW=${RMW_IMPLEMENTATION}, DOMAIN=${ROS_DOMAIN_ID})..."
echo "[LuxBot] Foxglove 连接地址: ws://localhost:8765 或 ws://pv-sim.orb.local:8765"
exec ros2 launch lux_sim_bringup sim_bringup.launch.py "$@"
