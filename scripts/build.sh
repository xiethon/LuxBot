#!/usr/bin/env bash
# 编译 LuxBot ROS 2 工作空间
# 用法:
#   ./scripts/build.sh                  # 全量编译所有功能包
#   ./scripts/build.sh lux_sim_bringup  # 仅编译指定功能包

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# 加载 ROS 2 Jazzy 基础环境
if [ ! -f /opt/ros/jazzy/setup.bash ]; then
  echo "[ERROR] 未找到 /opt/ros/jazzy/setup.bash，请在 Ubuntu 24.04 (pv-sim) 虚拟机中执行。"
  exit 1
fi

set +u
source /opt/ros/jazzy/setup.bash
set -u

cd "${ROOT_DIR}"

if [ $# -eq 0 ]; then
  echo "[LuxBot] 全量编译工作空间..."
  make build
else
  echo "[LuxBot] 单包编译: $1"
  make build-pkg PKG="$1"
fi

echo "[LuxBot] 编译完成！如需在当前终端直接使用 ros2 命令，可执行:"
echo "  source ${ROOT_DIR}/install/setup.bash"
