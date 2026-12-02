#!/usr/bin/env bash

set -e

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "$SCRIPT_DIR/.." && pwd)"

# Load the shared ROS 2 + Stretch MuJoCo environment.
source "$REPO_ROOT/setup/env.sh"

echo "=========================================="
echo "Starting Stretch 3 SLAM Toolbox"
echo "=========================================="
echo "ROS_DISTRO=$ROS_DISTRO"
echo "use_sim_time=false"
echo "=========================================="

exec ros2 launch stretch_nav2 online_async_launch.py \
    use_sim_time:=false
