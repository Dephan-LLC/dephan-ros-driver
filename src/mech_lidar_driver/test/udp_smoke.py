"""Feed synthetic 10 Hz revolutions to the installed node and check ROS output."""

import math
import socket
import struct
import time

import rosgraph
import rospy
from diagnostic_msgs.msg import DiagnosticArray
from sensor_msgs.msg import LaserScan, PointCloud2


def check_stream():
    deadline = time.monotonic() + 8
    while not rosgraph.is_master_online():
        if time.monotonic() > deadline:
            raise RuntimeError("roslaunch did not start a local ROS master")
        time.sleep(0.1)
    rospy.init_node("udp_smoke")
    received = {}
    subscriptions = [
        rospy.Subscriber(topic, message, lambda m, key=topic: received.update({key: m}))
        for topic, message in (
            ("/scan", LaserScan),
            ("/points", PointCloud2),
            ("/diagnostics", DiagnosticArray),
        )
    ]

    deadline = time.monotonic() + 15
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
        rotation = 0
        while time.monotonic() < deadline:
            for index in range(20):
                # Magic, version, rotation, speed, encoder, TS_FRAC and TS_SEC.
                now = time.time()
                header = struct.pack(
                    "<BBHHHII", 0x68, 0, rotation, 10, index * 115,
                    int((now % 1) * 2**32), int(now),
                )
                packet = header + struct.pack("<II", 2500, 100) * 115
                sender.sendto(packet, ("127.0.0.1", 51007))
                time.sleep(0.005)
            rotation += 1
            if len(received) == len(subscriptions) and any(
                status.hardware_id == "127.0.0.1" and status.message == "Streaming"
                for status in received["/diagnostics"].status
            ):
                break
        else:
            raise RuntimeError(f"No healthy stream. Received topics {sorted(received)}")

    scan = received["/scan"]
    cloud = received["/points"]
    assert scan.header.frame_id == cloud.header.frame_id == "laser"
    assert len(scan.ranges) == len(scan.intensities) == cloud.width == 2300
    assert cloud.height == 1 and len(cloud.data) == 2300 * cloud.point_step
    assert all(math.isclose(r, 2.5) for r in scan.ranges)
    assert scan.range_min == 0.0 and scan.range_max == 100.0
    assert math.isclose(scan.scan_time, 0.1, abs_tol=1e-5)
    assert math.isclose(
        scan.angle_max, scan.angle_min + 2299 * scan.angle_increment, abs_tol=1e-5
    )
    print("UDP passed. Received a full 2300-point scan, point cloud and diagnostics.")


if __name__ == "__main__":
    check_stream()
