# Source in the Nav2, goal listener, and command publisher terminals.
V5_LAB_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
source "$V5_LAB_DIR/lab_ws/install/local_setup.bash"
export ROS_DOMAIN_ID=152 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export LAB_POINTS_FILE="$V5_LAB_DIR/calibrated_points.yaml"
export ROS_LOG_DIR="$V5_LAB_DIR/ros_logs"
mkdir -p "$ROS_LOG_DIR"
