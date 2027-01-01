#!/usr/bin/env bash
# 一键清理所有残留的仿真与 Foxglove 后台进程
# 用法:
#   ./scripts/stop_sim.sh

set -euo pipefail

QUIET="${1:-}"

pkill -9 -f "foxglove_bridge|gz sim|gz-sim|xvfb-run|parameter_bridge|sim_world_visualizer_node|sim_safety_mcu_node|sim_rtk_injector_node|localization_node|map_server_node|planning_control_node|robot_state_publisher|map_to_odom_tf" 2>/dev/null || true

if [ "${QUIET}" != "--quiet" ]; then
  echo "[LuxBot] 已清理所有仿真与 Foxglove 残留进程。"
fi
