#!/usr/bin/env bash
# 统一编译入口：处理本机 conda 对 ROS 编译环境的污染
#
#   ./scripts/build.sh                       # 全量编译
#   ./scripts/build.sh --packages-select rl_controller
#
set -e

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

source /opt/ros/humble/setup.bash

# conda 的 python3 会让 rosidl 找不到 empy；conda 的 libcurl 会和系统 libgdal 冲突
export PATH=/usr/bin:$PATH
export LD_LIBRARY_PATH="$(echo "${LD_LIBRARY_PATH:-}" | tr ':' '\n' | grep -v miniconda | paste -sd:)"

cd "$WS_DIR"
colcon build --symlink-install "$@"
