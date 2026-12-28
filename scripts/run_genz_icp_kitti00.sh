#!/usr/bin/env bash
set -euo pipefail

CONFIG_NAME="${1:-genz_icp_kitti00.yaml}"
LIDAR_TOPIC="${2:-/velodyne_points}"
WS_DIR="${ROS2_WS:-$HOME/ros2_ws}"
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [[ ! -f "$REPO_DIR/configs/$CONFIG_NAME" ]]; then
  echo "Config not found: $REPO_DIR/configs/$CONFIG_NAME"
  exit 1
fi

ln -sf "$REPO_DIR/configs/$CONFIG_NAME" "$WS_DIR/src/genz-icp/ros/config/$CONFIG_NAME"

source /opt/ros/humble/setup.bash
source "$WS_DIR/install/setup.bash"

echo "Launching genz_icp with config=$CONFIG_NAME topic=$LIDAR_TOPIC"
ros2 launch genz_icp odometry.launch.py \
  topic:="$LIDAR_TOPIC" \
  config_file:="$CONFIG_NAME"