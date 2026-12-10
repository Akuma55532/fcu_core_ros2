#!/usr/bin/env bash
# 在香橙派 5 Max 上启动 fcu_core，使用 CPU4–7 的四个大核，由系统按负载调频。
set -eo pipefail

if ! tr '\0' '\n' </proc/device-tree/compatible | grep -qx 'rockchip,rk3588'; then
  echo "This launcher requires a Rockchip RK3588." >&2
  exit 1
fi

# 从脚本位置定位 fcu_core 工作空间，允许从任意目录启动。
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$SCRIPT_DIR/../../../../install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

# 沿用终端的 ROS 通信配置。launch、fcu_core 节点及其工作线程继承相同的 CPU 亲和性。
exec taskset -c 4-7 ros2 launch fcu_core fcu_core_launch.py "$@"
