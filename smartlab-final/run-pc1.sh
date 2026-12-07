#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
hospital="$root/isaacpjt/hospital"
ws="$hospital/v5_light_zip/lab_ws"
export ISAAC_SIM_ROOT="${ISAAC_SIM_ROOT:-$HOME/isaacsim}"
export SMARTLAB_VISION_PYTHON="${SMARTLAB_VISION_PYTHON:-$root/.venv-vision/bin/python}"
unset ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET

case "${1:-}" in
  setup)
    if [[ ! -r /opt/ros/jazzy/setup.bash ]]; then
      echo "ROS 2 Jazzy needs to be installed at /opt/ros/jazzy." >&2
      exit 1
    fi
    source /opt/ros/jazzy/setup.bash
    cd "$ws"
    colcon build --packages-select lab_pkg
    /usr/bin/python3 -m venv --system-site-packages "$root/.venv-vision"
    cd "$root"
    if [[ "${2:-}" == cpu ]]; then
      index=https://download.pytorch.org/whl/cpu
    else
      index=https://download.pytorch.org/whl/cu128
    fi
    "$root/.venv-vision/bin/python" -m pip install --index-url "$index" torch==2.8.0 torchvision==0.23.0
    "$root/.venv-vision/bin/python" -m pip install -r "$root/requirements.txt"
    ;;
  integrated|integrated2|nav|listener|vision|monitor|lab-unit|lab-action)
    exec bash "$hospital/run_integration_final_local.sh" "$@"
    ;;
  *) echo 'Usage: bash run-pc1.sh {setup [cpu]|integrated|integrated2|nav|listener|vision|monitor|lab-unit|lab-action}'; exit 2 ;;
esac
