#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
scene="$root/../final_scene/hospital_lobby_shared_reach.usda"
export ROS_DOMAIN_ID=152 ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp
# Isaac Sim embeds Python 3.11. System Jazzy uses Python 3.12.
unset PYTHONHOME PYTHONPATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH
bridge="${ISAAC_SIM_ROOT:-$HOME/isaacsim}/exts/isaacsim.ros2.bridge/jazzy"
export PYTHONPATH="$bridge/rclpy"
export LD_LIBRARY_PATH="$bridge/lib"
export ROS_LOG_DIR="$root/ros_logs"
mkdir -p "$ROS_LOG_DIR"
playback=(--paused)
for arg in "$@"; do
  case "$arg" in
    --play|--paused) playback=(); break ;;
  esac
done
exec "${ISAAC_SIM_ROOT:-$HOME/isaacsim}/python.sh" "$root/lab_ws/src/lab_pkg/sim/load_lobby_carter_v5_light.py" \
  --lobby "$scene" --overview "${playback[@]}" --points-file "$root/calibrated_points.yaml" "$@"
