"""Nav2 + RViz for Nova Carter in the hospital lobby (Isaac Sim publishes /clock, /tf, odom, lidar).

    ros2 launch lab_pkg nav_lobby.launch.py
"""
import os
import tempfile
import atexit
import yaml
from lab_pkg.nav_safety import merge_calibration
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory("lab_pkg")
    nav2_bringup = get_package_share_directory("nav2_bringup")

    return LaunchDescription([
        DeclareLaunchArgument("map", default_value=os.path.join(pkg, "maps", "hospital_lobby.yaml")),
        DeclareLaunchArgument("points_file", default_value=os.environ.get("LAB_POINTS_FILE", str(Path.home()/".ros/lab_pkg/calibrated_points.yaml"))),
        DeclareLaunchArgument("footprint_width", default_value="0.50", description="Verified total vehicle width in metres, excluding padding; auto restores measured geometry"),
        DeclareLaunchArgument("params_file", default_value=os.path.join(pkg, "config", "nav2_params.yaml")),
        DeclareLaunchArgument("rviz_config", default_value=os.path.join(nav2_bringup, "rviz", "nav2_default_view.rviz")),
        OpaqueFunction(function=launch_nodes),
    ])


def launch_nodes(context):
    map_yaml = LaunchConfiguration("map")
    rviz_cfg = LaunchConfiguration("rviz_config")
    points = Path(LaunchConfiguration("points_file").perform(context)).expanduser()
    source = Path(LaunchConfiguration("params_file").perform(context)).expanduser()
    if not points.is_file():
        raise RuntimeError(f"Calibration missing: {points}; start Isaac Sim first and wait for [OK] Running.")
    width_arg = LaunchConfiguration("footprint_width").perform(context).strip()
    width = None if width_arg.lower() == "auto" else float(width_arg)
    merged, warnings = merge_calibration(yaml.safe_load(source.read_text()), yaml.safe_load(points.read_text()), footprint_width=width)
    with tempfile.NamedTemporaryFile(mode="w", prefix="lab_nav2_", suffix=".yaml", delete=False) as stream:
        yaml.safe_dump(merged, stream, sort_keys=False)
        params = stream.name
    atexit.register(lambda: Path(params).unlink(missing_ok=True))
    sim = {"use_sim_time": True}
    loc_nodes = ["map_server", "amcl"]
    nav_nodes = ["controller_server", "planner_server", "smoother_server", "behavior_server", "velocity_smoother", "bt_navigator"]
    footprint = merged['local_costmap']['local_costmap']['ros__parameters']['footprint']
    return [LogInfo(msg="[footprint] " + warning) for warning in warnings] + [
        LogInfo(msg="[footprint] effective: " + footprint),

        # 3D lidar -> 2D /scan. Points closer than 0.5 m to base_link (the robot and its deck) are dropped.
        Node(
            package="pointcloud_to_laserscan", executable="pointcloud_to_laserscan_node",
            name="pointcloud_to_laserscan",
            remappings=[("cloud_in", "/front_3d_lidar/lidar_points"), ("scan", "/scan")],
            parameters=[{
                "use_sim_time": True,
                "target_frame": "base_link",
                "transform_tolerance": 0.05,
                "min_height": 0.15,       # ignore floor even if the chassis pitches a little
                "max_height": 1.0,
                "angle_min": -3.14159,
                "angle_max": 3.14159,
                "angle_increment": 0.0087,
                "scan_time": 0.1,
                "range_min": 0.5,
                "range_max": 20.0,
                "use_inf": True,
            }],
        ),

        # Localization
        Node(package="nav2_map_server", executable="map_server", name="map_server", output="screen",
             parameters=[params, {"yaml_filename": map_yaml}, sim]),
        Node(package="nav2_amcl", executable="amcl", name="amcl", output="screen", parameters=[params, sim]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_localization", output="screen",
             parameters=[sim, {"autostart": True, "node_names": loc_nodes}]),

        # Navigation: controller -> cmd_vel_nav -> velocity_smoother -> /cmd_vel (Isaac)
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
             remappings=[("cmd_vel", "cmd_vel_nav"), ("cmd_vel_smoothed", "/cmd_vel")]),
        Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator", output="screen",
             parameters=[params, sim]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_navigation", output="screen",
             parameters=[sim, {"autostart": True, "node_names": nav_nodes}]),

        Node(package="rviz2", executable="rviz2", name="rviz2", output="screen",
             arguments=["-d", rviz_cfg], parameters=[sim]),
    ]
