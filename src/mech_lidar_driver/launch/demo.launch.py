import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("mech_lidar_driver")
    rviz = DeclareLaunchArgument(
        "rviz", default_value="true", description="Open RViz alongside the sample replay"
    )
    replay = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "pcap.launch.py")),
        launch_arguments={
            "pcap_path": os.path.join(share, "samples", "room_corridor.pcap"),
            "frame_id": "laser",
            "scan_topic": "/scan",
            "pointcloud_topic": "/points",
        }.items(),
    )
    # Give RViz a connected TF tree without claiming an odometry estimate.
    mount = Node(
        condition=IfCondition(LaunchConfiguration("rviz")),
        package="tf2_ros",
        executable="static_transform_publisher",
        name="demo_laser_mount",
        arguments=["--frame-id", "demo_base", "--child-frame-id", "laser"],
    )
    viewer = Node(
        condition=IfCondition(LaunchConfiguration("rviz")),
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", os.path.join(share, "rviz", "demo.rviz")],
        on_exit=Shutdown(reason="RViz closed"),
    )
    return LaunchDescription([rviz, replay, mount, viewer])
