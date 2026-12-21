import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# Omit unspecified ROS parameters so the driver's JSON configuration survives.
PARAMETERS = {
    "capture_type": str,
    "source_ip": str,
    "udp_port": int,
    "pcap_path": str,
    "scan_topic": str,
    "pointcloud_topic": str,
    "frame_id": str,
    "angle_offset_deg": float,
    "range_min_m": float,
    "range_max_m": float,
    "safety_debug": bool,
    "http_host": str,
    "http_port": int,
    "http_timeout_ms": int,
    "safety_zones_topic": str,
    "safety_zones_status_topic": str,
    "safety_debug_period_s": float,
    "diagnostics_enabled": bool,
    "diagnostics_topic": str,
    "diagnostics_period_s": float,
    "no_data_timeout_s": float,
    "udp_reconnect_initial_ms": int,
    "udp_reconnect_max_ms": int,
}


def _driver(context):
    overrides = {}
    for name, value_type in PARAMETERS.items():
        value = LaunchConfiguration(name)
        if value.perform(context) != "":
            overrides[name] = ParameterValue(value, value_type=value_type)

    return [
        Node(
            package="mech_lidar_driver",
            executable="mech_driver",
            name=LaunchConfiguration("node_name"),
            namespace=LaunchConfiguration("namespace"),
            output="screen",
            arguments=["--config", LaunchConfiguration("config")],
            parameters=[overrides] if overrides else [],
        )
    ]


def generate_launch_description():
    share = get_package_share_directory("mech_lidar_driver")
    default_config = os.path.join(share, "configs", "default_udp_config.json")
    arguments = [
        DeclareLaunchArgument("config", default_value=default_config),
        DeclareLaunchArgument("node_name", default_value="lidar_driver"),
        DeclareLaunchArgument("namespace", default_value=""),
    ]
    arguments.extend(
        DeclareLaunchArgument(name, default_value="", description="Override JSON value")
        for name in PARAMETERS
    )
    return LaunchDescription(arguments + [OpaqueFunction(function=_driver)])
