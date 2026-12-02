#!/usr/bin/env bash

# Stretch 3 MuJoCo + ROS 2 Humble environment
#
# Usage:
#   source setup/env.sh

STRETCH_MUJOCO_ROOT="${STRETCH_MUJOCO_ROOT:-$HOME/projects/stretch_mujoco}"
ROS_WS="${ROS_WS:-$HOME/ament_ws}"

if [ ! -f /opt/ros/humble/setup.bash ]; then
    echo "ERROR: ROS 2 Humble not found at /opt/ros/humble/setup.bash" >&2
    return 1 2>/dev/null || exit 1
fi

if [ ! -f "$ROS_WS/install/setup.bash" ]; then
    echo "ERROR: ROS workspace not found: $ROS_WS/install/setup.bash" >&2
    return 1 2>/dev/null || exit 1
fi

if [ ! -f "$STRETCH_MUJOCO_ROOT/pyproject.toml" ]; then
    echo "ERROR: Stretch MuJoCo project not found: $STRETCH_MUJOCO_ROOT" >&2
    return 1 2>/dev/null || exit 1
fi

# ROS 2 setup scripts are not compatible with Bash nounset (-u),
# so temporarily disable nounset while sourcing them.
_STRETCH_NOUNSET_WAS_ENABLED=false

case $- in
    *u*)
        _STRETCH_NOUNSET_WAS_ENABLED=true
        set +u
        ;;
esac

source /opt/ros/humble/setup.bash
source "$ROS_WS/install/setup.bash"

if [ "$_STRETCH_NOUNSET_WAS_ENABLED" = true ]; then
    set -u
fi

export STRETCH_MUJOCO_ROOT
export ROS_WS

# Preserve the existing ROS 2 Python environment.
# Append Stretch/MuJoCo dependencies after the ROS paths so that
# ROS 2 Python packages such as ros2cli are not shadowed.

STRETCH_PYTHONPATH="$STRETCH_MUJOCO_ROOT"
STRETCH_PYTHONPATH="$STRETCH_PYTHONPATH:$STRETCH_MUJOCO_ROOT/third_party/robosuite"
STRETCH_PYTHONPATH="$STRETCH_PYTHONPATH:$STRETCH_MUJOCO_ROOT/third_party/robocasa"

if [ -d "$STRETCH_MUJOCO_ROOT/.venv/lib/python3.10/site-packages" ]; then
    STRETCH_PYTHONPATH="$STRETCH_PYTHONPATH:$STRETCH_MUJOCO_ROOT/.venv/lib/python3.10/site-packages"
fi

if [ -d "$ROS_WS/python_deps" ]; then
    STRETCH_PYTHONPATH="$STRETCH_PYTHONPATH:$ROS_WS/python_deps"
fi

export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}$STRETCH_PYTHONPATH"

# Headless NVIDIA rendering.
export MUJOCO_GL="${MUJOCO_GL:-egl}"

echo "=========================================="
echo "Stretch 3 environment loaded"
echo "=========================================="
echo "ROS_DISTRO=$ROS_DISTRO"
echo "STRETCH_MUJOCO_ROOT=$STRETCH_MUJOCO_ROOT"
echo "ROS_WS=$ROS_WS"
echo "MUJOCO_GL=$MUJOCO_GL"
echo "=========================================="
