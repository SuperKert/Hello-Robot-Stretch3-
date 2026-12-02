#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "$SCRIPT_DIR/.." && pwd)"

source "$REPO_ROOT/setup/env.sh"

LAYOUT="L-shaped"
STYLE="Farmhouse"
USE_CAMERAS="false"

while [[ $# -gt 0 ]]; do
    case "$1" in

        --layout)
            LAYOUT="$2"
            shift 2
            ;;

        --style)
            STYLE="$2"
            shift 2
            ;;

        --cameras)
            USE_CAMERAS="true"
            shift
            ;;

        --help|-h)
            echo "Usage:"
            echo "  $0"
            echo "  $0 --layout 'L-shaped' --style Farmhouse"
            echo "  $0 --cameras"
            exit 0
            ;;

        *)
            echo "Unknown option: $1"
            exit 2
            ;;
    esac
done

echo "Starting Stretch 3 MuJoCo + RoboCasa"
echo "Layout:  $LAYOUT"
echo "Style:   $STYLE"
echo "Cameras: $USE_CAMERAS"

exec ros2 launch stretch_simulation \
    stretch_mujoco_driver.launch.py \
    mode:=navigation \
    use_robocasa:=true \
    use_mujoco_viewer:=false \
    use_rviz:=false \
    use_cameras:="$USE_CAMERAS" \
    robocasa_layout:="$LAYOUT" \
    robocasa_style:="$STYLE"
