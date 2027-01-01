#!/usr/bin/env bash
# 一键触发 LuxBot 全自动弓字形清扫任务
# 用法: ./scripts/start_cleaning.sh

set -euo pipefail
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"

set +u
source /opt/ros/jazzy/setup.bash
source "${ROOT_DIR}/install/setup.bash"
set -u

ros2 service call /planning/start_cleaning std_srvs/srv/Trigger "{}"
