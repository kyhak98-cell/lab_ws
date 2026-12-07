#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/dashboard"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=152 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY
venv="../.venv-web"
case "${1:-}" in
  setup)
    /usr/bin/python3 -m venv --system-site-packages "$venv"
    exec "$venv/bin/python" -m pip install -r requirements.txt ;;
  photo-test) shift; exec "$venv/bin/python" photo_publish_demo.py "$@" ;;
  receiver) script=qr_receiver.py ;;
  monitor) script=ros_monitor.py ;;
  web) exec "$venv/bin/python" app.py --live --port 5003 ;;
  *) echo "Usage: bash run.sh {setup|receiver|monitor|web|photo-test [1|2]}"; exit 2 ;;
esac
exec "$venv/bin/python" "$script"
