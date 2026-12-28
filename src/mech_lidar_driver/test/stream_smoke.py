"""Shared subscriptions and full-scan checks for installed driver tests."""

import math
import struct
import time

import rosgraph
import rospy
from diagnostic_msgs.msg import DiagnosticArray
from sensor_msgs.msg import LaserScan, PointCloud2


def run_check(name, check):
    deadline = time.monotonic() + 8
    while not rosgraph.is_master_online():
        if time.monotonic() > deadline:
            raise RuntimeError("roslaunch did not start a local ROS master")
        time.sleep(0.1)
    rospy.init_node(name)
    received = {}
    _subscriptions = [
        rospy.Subscriber(topic, message, lambda m, key=topic: received.update({key: m}))
        for topic, message in (
            ("/scan", LaserScan),
            ("/points", PointCloud2),
            ("/diagnostics", DiagnosticArray),
        )
    ]
    check(received, time.sleep)


def check_frame(scan, cloud, range_min_m=0.0):
    assert scan.header.frame_id == cloud.header.frame_id == "laser"
    assert len(scan.ranges) == len(scan.intensities) == cloud.width == 2300
    assert cloud.height == 1 and len(cloud.data) == 2300 * cloud.point_step
    assert math.isclose(scan.range_min, range_min_m, abs_tol=1e-7)
    assert scan.range_max == 100.0
    assert math.isclose(scan.scan_time, 0.1, abs_tol=1e-5)
    assert scan.angle_min == 0.0
    assert math.isclose(scan.angle_increment, math.tau / 2300, rel_tol=1e-6)
    assert math.isclose(
        scan.angle_max, scan.angle_min + 2299 * scan.angle_increment, abs_tol=1e-5
    )

    # Anchor both topics to the manual, independent of the reported scan angles.
    for i in (0, 575, 1150, 1725, 2299):
        angle = math.tau * i / 2300
        distance = scan.ranges[i]
        assert 0 < distance <= scan.range_max
        x, y, z = struct.unpack_from("<fff", cloud.data, i * cloud.point_step)
        assert math.isclose(x, distance * math.cos(angle), abs_tol=1e-4)
        assert math.isclose(y, distance * math.sin(angle), abs_tol=1e-4)
        assert z == 0.0
