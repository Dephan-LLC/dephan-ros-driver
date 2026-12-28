"""Feed synthetic 10 Hz revolutions to the installed node and check ROS output."""

import math
import socket
import struct
import time

from stream_smoke import check_frame, run_check


def check_stream(received, poll):
    # Give every ray a unique range so a shifted or reversed scan cannot pass.
    samples = [(1000 + i, 100) for i in range(2300)]
    # Cross a packet boundary at the exact 200 mm cutoff. Include a missing echo.
    samples[113:118] = [(0, 50), (199, 51), (200, 52), (201, 53), (0xFFFFFFFF, 0)]
    payloads = [
        b"".join(struct.pack("<II", *s) for s in samples[first:first + 115])
        for first in range(0, 2300, 115)
    ]
    deadline = time.monotonic() + 15
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
        rotation = 0
        while time.monotonic() < deadline:
            for index, payload in enumerate(payloads):
                # Magic, version, rotation, speed, encoder, TS_FRAC and TS_SEC.
                now = time.time()
                header = struct.pack(
                    "<BBHHHII", 0x68, 0, rotation, 10, index * 115,
                    int((now % 1) * 2**32), int(now),
                )
                packet = header + payload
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
    check_frame(scan, cloud, range_min_m=0.2)
    for i, (mm, intensity) in enumerate(samples):
        distance = scan.ranges[i]
        xyz = struct.unpack_from("<fff", cloud.data, i * cloud.point_step)
        if mm < 200 or mm == 0xFFFFFFFF:
            assert distance == (-math.inf if mm < 200 else math.inf)
            assert scan.intensities[i] == 0.0
            assert all(math.isnan(value) for value in xyz)
        else:
            assert math.isclose(distance, mm / 1000, abs_tol=1e-6)
            assert scan.intensities[i] == intensity
            assert math.isclose(math.hypot(*xyz), distance, abs_tol=1e-6)
    print("UDP passed. Verified 2300 rays, minimum range, cloud and diagnostics.")


if __name__ == "__main__":
    run_check("udp_smoke", check_stream)
