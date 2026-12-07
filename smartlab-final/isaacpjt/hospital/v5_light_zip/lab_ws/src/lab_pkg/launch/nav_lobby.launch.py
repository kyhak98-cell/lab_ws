import os
from hashlib import sha256
import tempfile
import atexit
import yaml
from lab_pkg.nav_safety import merge_calibration, footprint_inflation_radius
from lab_pkg.collision_zones import build_collision_monitor
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.conditions import IfCondition
from launch.actions import DeclareLaunchArgument, OpaqueFunction, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


LIDAR_POINTS_TOPIC = "/front_3d_lidar/lidar_points"
LIDAR_MIN_HEIGHT = 0.15
LIDAR_MAX_HEIGHT = 1.0


def generate_launch_description():
    pkg = get_package_share_directory("lab_pkg")
    nav2_bringup = get_package_share_directory("nav2_bringup")

    return LaunchDescription([
        DeclareLaunchArgument("collision_monitor", default_value="true", description="Enable final velocity safety filter (simulation)"),
        DeclareLaunchArgument("map", default_value=os.path.join(pkg, "maps", "hospital_lobby.yaml")),
        DeclareLaunchArgument("points_file", default_value=os.environ.get("LAB_POINTS_FILE", str(Path.home()/".ros/lab_pkg/calibrated_points.yaml"))),
        DeclareLaunchArgument("footprint_width", default_value="auto", description="auto uses calibrated geometry"),
        DeclareLaunchArgument("params_file", default_value=os.path.join(pkg, "config", "nav2_params.yaml")),
        DeclareLaunchArgument("use_rviz", default_value="false", description="Open the RViz navigation viewer"),
        DeclareLaunchArgument("rviz_config", default_value=os.path.join(nav2_bringup, "rviz", "nav2_default_view.rviz")),
        DeclareLaunchArgument("social_costmap", default_value="true", description="Enable LiDAR-derived graded personal-space costs"),
        OpaqueFunction(function=launch_nodes),
    ])


def launch_nodes(context):
    map_yaml = LaunchConfiguration("map")
    rviz_cfg = LaunchConfiguration("rviz_config")
    points = Path(LaunchConfiguration("points_file").perform(context)).expanduser().resolve()
    source = Path(LaunchConfiguration("params_file").perform(context)).expanduser()
    if not points.is_file():
        raise RuntimeError(f"Calibration missing: {points}; start Isaac Sim first and wait for [OK] Running.")
    width_arg = LaunchConfiguration("footprint_width").perform(context).strip().lower()
    width = None if width_arg == "auto" else float(width_arg)
    package_share = Path(get_package_share_directory("lab_pkg"))
    points_bytes = points.read_bytes()
    calibration = yaml.safe_load(points_bytes)
    params_text = source.read_text()
    merged, warnings = merge_calibration(yaml.safe_load(params_text), calibration, footprint_width=width)
    monitor_arg = LaunchConfiguration("collision_monitor").perform(context).strip().lower()
    if monitor_arg not in ("true", "false"):
        raise ValueError("collision_monitor must be true or false")
    monitor_enabled = monitor_arg == "true"
    local = merged['local_costmap']['local_costmap']['ros__parameters']
    controller = merged['controller_server']['ros__parameters']
    if (controller['controller_plugins'] != ['FollowPath'] or
            controller['FollowPath']['plugin'] != 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController'):
        raise ValueError('FollowPath requires the RPP plugin')
    local['inflation_layer']['inflation_radius'] = footprint_inflation_radius(
        local['footprint'], local['footprint_padding'], local['resolution'],
        local['inflation_layer']['inflation_radius'])
    if monitor_enabled:
        cm_file = package_share / 'config/collision_monitor.yaml'
        merged.update(build_collision_monitor(local['footprint'], local['footprint_padding'],
                                              yaml.safe_load(cm_file.read_text())))
        merged['collision_monitor']['ros__parameters']['cmd_vel_out_topic'] = '/cmd_vel_guard_input'
    bt = merged['bt_navigator']['ros__parameters'].get('default_nav_to_pose_bt_xml', '')
    if Path(bt).name == 'lidar_yield_replan.xml':
        merged['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = str(Path(get_package_share_directory('lab_pkg')) / 'config/lidar_yield_replan.xml')
    social_arg = LaunchConfiguration('social_costmap').perform(context).strip().lower()
    if social_arg not in ('true', 'false'):
        raise ValueError('social_costmap must be true or false')
    social_yaml = Path(get_package_share_directory('lab_pkg')) / 'config/social_costmap.yaml'
    social_cfg = yaml.safe_load(social_yaml.read_text())['social_costmap']['ros__parameters']
    with tempfile.NamedTemporaryFile(mode="w", prefix="lab_nav2_", suffix=".yaml", delete=False) as stream:
        yaml.safe_dump(merged, stream, sort_keys=False)
        params = stream.name
    atexit.register(lambda: Path(params).unlink(missing_ok=True))
    sim = {"use_sim_time": True}
    loc_nodes = ["map_server", "amcl"]
    nav_nodes = ["controller_server", "planner_server", "smoother_server", "behavior_server", "velocity_smoother", "bt_navigator"]
    if monitor_enabled:
        nav_nodes.insert(nav_nodes.index("bt_navigator"), "collision_monitor")
    monitor_nodes = [Node(package="nav2_collision_monitor", executable="collision_monitor",
                          name="collision_monitor", output="screen", parameters=[params, sim])] if monitor_enabled else []
    footprint = merged['local_costmap']['local_costmap']['ros__parameters']['footprint']
    social_cfg.update(sim, enabled=social_arg == 'true', footprint=footprint,
                      route_clearance_enabled=False, route_padding=local['footprint_padding'],
                      route_human_radius=.35,
                      route_human_margin=.10,
                      route_release_time=.50)
    return [LogInfo(msg=f"[lab_pkg] {package_share}"),
            LogInfo(msg=f"[calibration] {points} sha256={sha256(points_bytes).hexdigest()}"),
            LogInfo(msg="FollowPath=" + controller['FollowPath']['plugin'])] + [LogInfo(msg="[footprint] " + warning) for warning in warnings] + [
        LogInfo(msg="[footprint] effective: " + footprint),
        Node(
            package="pointcloud_to_laserscan", executable="pointcloud_to_laserscan_node",
            name="pointcloud_to_laserscan",
            remappings=[("cloud_in", LIDAR_POINTS_TOPIC), ("scan", "/scan")],
            parameters=[{
                "use_sim_time": True,
                "target_frame": "base_link",
                "transform_tolerance": 0.05,
                "min_height": LIDAR_MIN_HEIGHT,
                "max_height": LIDAR_MAX_HEIGHT,
                "angle_min": -3.14159,
                "angle_max": 3.14159,
                "angle_increment": 0.0087,
                "scan_time": 0.1,
                "range_min": 0.3,
                "range_max": 20.0,
                "use_inf": True,
            }],
        ),

        Node(package="lab_pkg", executable="scan_sanitizer", name="scan_sanitizer",
             output="screen", parameters=[sim, {"confirm_dist": 0.2, "min_inf_run": 30, "history": 2}]),

        Node(package="lab_pkg", executable="social_costmap", name="social_costmap",
             output="screen", parameters=[social_cfg]),

        Node(package="nav2_map_server", executable="map_server", name="map_server", output="screen",
             parameters=[params, {"yaml_filename": map_yaml}, sim]),
        Node(package="nav2_amcl", executable="amcl", name="amcl", output="screen", parameters=[params, sim]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_localization", output="screen",
             parameters=[sim, {"autostart": True, "node_names": loc_nodes}]),

        Node(package="nav2_controller", executable="controller_server", output="screen",
             parameters=[params, sim], remappings=[("cmd_vel", "cmd_vel_nav")]),
        Node(package="nav2_planner", executable="planner_server", name="planner_server", output="screen",
             parameters=[params, sim]),
        Node(package="nav2_smoother", executable="smoother_server", name="smoother_server", output="screen",
             parameters=[params, sim]),
        Node(package="nav2_behaviors", executable="behavior_server", name="behavior_server", output="screen",
             parameters=[params, sim], remappings=[("cmd_vel", "cmd_vel_nav")]),
        Node(package="nav2_velocity_smoother", executable="velocity_smoother", name="velocity_smoother",
             output="screen", parameters=[params, sim],
             remappings=[("cmd_vel", "cmd_vel_nav"), ("cmd_vel_smoothed", "/cmd_vel_smoothed" if monitor_enabled else "/cmd_vel_guard_input")]),
        *monitor_nodes,
        Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator", output="screen",
             parameters=[params, sim]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_navigation", output="screen",
             parameters=[sim, {"autostart": True, "node_names": nav_nodes}]),

        Node(package="rviz2", executable="rviz2", name="rviz2", output="screen",
             condition=IfCondition(LaunchConfiguration("use_rviz")),
             arguments=["-d", rviz_cfg], parameters=[sim]),
    ]
