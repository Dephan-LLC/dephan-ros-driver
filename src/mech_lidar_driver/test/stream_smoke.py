"""Shared subscriptions and full-scan checks for installed driver tests."""

import math

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2


def run_check(name, check):
    rclpy.init()
    node = rclpy.create_node(name)
    received = {}
    _subscriptions = [
        node.create_subscription(
            message, topic, lambda m, key=topic: received.update({key: m}), qos
        )
        for topic, message, qos in (
            ("/scan", LaserScan, qos_profile_sensor_data),
            ("/points", PointCloud2, qos_profile_sensor_data),
            ("/diagnostics", DiagnosticArray, 10),
        )
    ]
    try:
        check(received, lambda seconds: rclpy.spin_once(node, timeout_sec=seconds))
    finally:
        node.destroy_node()
        rclpy.shutdown()


def check_frame(scan, cloud):
    assert scan.header.frame_id == cloud.header.frame_id == "laser"
    assert len(scan.ranges) == len(scan.intensities) == cloud.width == 2300
    assert cloud.height == 1 and len(cloud.data) == 2300 * cloud.point_step
    assert scan.range_min == 0.0 and scan.range_max == 100.0
    assert math.isclose(scan.scan_time, 0.1, abs_tol=1e-5)
    assert math.isclose(
        scan.angle_max, scan.angle_min + 2299 * scan.angle_increment, abs_tol=1e-5
    )
