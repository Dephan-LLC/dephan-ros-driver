"""Feed synthetic 10 Hz revolutions to the installed node and check ROS output."""

import math
import socket
import struct
import time

from stream_smoke import check_frame, run_check


def check_stream(received, poll):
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
                poll(0.005)
            rotation += 1
            if len(received) == 3 and any(
                status.hardware_id == "127.0.0.1" and status.message == "Streaming"
                for status in received["/diagnostics"].status
            ):
                break
        else:
            raise RuntimeError(f"No healthy stream. Received topics {sorted(received)}")

    scan = received["/scan"]
    cloud = received["/points"]
    check_frame(scan, cloud)
    assert all(math.isclose(r, 2.5) for r in scan.ranges)
    print("UDP passed. Received a full 2300-point scan, point cloud and diagnostics.")


if __name__ == "__main__":
    run_check("udp_smoke", check_stream)
