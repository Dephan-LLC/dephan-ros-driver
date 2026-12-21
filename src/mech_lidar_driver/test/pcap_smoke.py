"""Check the headless demo against the PCAP bundled with the installed package."""

import math
import struct
import time
from pathlib import Path

from stream_smoke import check_frame, run_check


def check_replay(received, poll):
    deadline = time.monotonic() + 12
    previous = None
    last_stamp = None
    frames = 0
    while time.monotonic() < deadline:
        poll(0.01)
        scan, cloud = received.get("/scan"), received.get("/points")
        if scan is None or cloud is None or scan.header.stamp != cloud.header.stamp:
            continue
        stamp = scan.header.stamp.sec * 10**9 + scan.header.stamp.nanosec
        if stamp == last_stamp:
            continue
        check_frame(scan, cloud)
        if previous is not None:
            assert scan.ranges != previous.ranges, "Demo replay returned a frozen scan"
            # Allow for discovery and scheduling jitter. Count a contiguous 10 Hz run.
            if not 30_000_000 < stamp - last_stamp < 170_000_000:
                frames = 0
        previous, last_stamp = scan, stamp
        frames += 1

        # A cloud must represent the same moving scene as its matching scan.
        for i in (0, 575, 1150, 1725, 2299):
            angle = scan.angle_min + i * scan.angle_increment
            distance = scan.ranges[i]
            assert 0 < distance <= scan.range_max
            x, y, z = struct.unpack_from("<fff", cloud.data, i * cloud.point_step)
            assert math.isclose(x, distance * math.cos(angle), abs_tol=1e-4)
            assert math.isclose(y, distance * math.sin(angle), abs_tol=1e-4)
            assert z == 0.0

        diagnostics = received.get("/diagnostics")
        if frames >= 3 and diagnostics and any(
            Path(status.hardware_id).name == "room_corridor.pcap"
            and status.message == "Streaming"
            and any(v.key == "transport" and v.value == "PCAP" for v in status.values)
            for status in diagnostics.status
        ):
            print(f"PCAP passed. Verified {frames} changing scans, clouds and diagnostics.")
            return
    raise RuntimeError(f"No healthy replay. Matched {frames} frames on {sorted(received)}")


if __name__ == "__main__":
    run_check("pcap_smoke", check_replay)
