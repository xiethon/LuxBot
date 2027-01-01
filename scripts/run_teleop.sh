#!/usr/bin/env bash
# 启动键盘遥控节点，用于手动控制仿真中的 LuxBot 移动
# 用法:
#   ./scripts/run_teleop.sh

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [ ! -f /opt/ros/jazzy/setup.bash ]; then
  echo "[ERROR] 未找到 /opt/ros/jazzy/setup.bash，请在 Ubuntu 24.04 (pv-sim) 虚拟机中执行。"
  exit 1
fi

export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"

set +u
source /opt/ros/jazzy/setup.bash
[ -f "${ROOT_DIR}/install/setup.bash" ] && source "${ROOT_DIR}/install/setup.bash"
set -u

echo "=================================================="
echo " LuxBot 键盘遥控 (已接入防跌落安全链 /cmd_vel_nav)"
echo " 建议先按 3~4 下 [z] 将线速度降到 ~0.25 m/s"
echo "   [i] 前进   [k] 停止   [,] 后退 (前悬空时允许倒车脱困)"
echo "   [j] 左转   [l] 右转   [Ctrl+C] 退出"
echo "=================================================="

# 10 Hz 持续重发心跳 + 重映射到安全 MCU 输入话题 /cmd_vel_nav
exec ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args -p repeat_rate:=10.0 -r cmd_vel:=/cmd_vel_nav
