import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory("mech_lidar_driver")
    default_config = os.path.join(share, "configs", "default_pcap_config.json")
    arguments = [
        DeclareLaunchArgument("config", default_value=default_config),
        DeclareLaunchArgument("node_name", default_value="lidar_driver_pcap"),
        DeclareLaunchArgument("namespace", default_value=""),
    ]
    # The included driver declares the optional parameter overrides.
    driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "driver.launch.py")),
        launch_arguments={
            argument.name: LaunchConfiguration(argument.name) for argument in arguments
        }.items(),
    )
    return LaunchDescription(arguments + [driver])
