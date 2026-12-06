#!/usr/bin/env bash

set -e

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "$SCRIPT_DIR/.." && pwd)"

# Load the shared ROS 2 + Stretch MuJoCo environment.
source "$REPO_ROOT/setup/env.sh"

SLAM_PARAMS_FILE="$REPO_ROOT/ros2/mapper_params_online_async.yaml"

if [ ! -f "$SLAM_PARAMS_FILE" ]; then
    echo "ERROR: SLAM parameter file not found:"
    echo "  $SLAM_PARAMS_FILE"
    exit 1
fi

echo "=========================================="
echo "Starting Stretch 3 SLAM Toolbox"
echo "=========================================="
echo "ROS_DISTRO=$ROS_DISTRO"
echo "SLAM_PARAMS_FILE=$SLAM_PARAMS_FILE"
echo "use_sim_time=false"
echo "=========================================="

exec ros2 launch stretch_nav2 online_async_launch.py \
    slam_params_file:="$SLAM_PARAMS_FILE" \
    use_sim_time:=false
