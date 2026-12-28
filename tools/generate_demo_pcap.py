#!/usr/bin/env python3
"""Regenerate the indoor DEPHAN demo capture using only the standard library."""

import argparse
import math
import random
import struct
from pathlib import Path

OUTPUT = Path(__file__).resolve().parents[1] / "src/mech_lidar_driver/samples/room_corridor.pcap"
HZ = 10
SECONDS = 30
CHANNELS = 115
PACKETS_PER_TURN = 20
RAYS = CHANNELS * PACKETS_PER_TURN
PERIOD_US = 1_000_000 // (HZ * PACKETS_PER_TURN)
SIGMA_MM = 10.0
SEED = 360
# Metres in a fixed world frame. The first rectangle bounds the entire scene.
# Other rectangles are solid and include the jambs of the two 1.5 m doors.
# The last column sets a relative return strength for each material.
BOXES = (
    (0, 0, 10, 8.6, 2900),
    (7.60, 0, 7.78, 1.05, 2750),
    (7.60, 2.55, 7.78, 6.38, 2750),
    (0, 6.20, 1.35, 6.38, 2750),
    (2.85, 6.20, 7.60, 6.38, 2750),
    # Shelves, sofa, table, chairs and cabinet in the room.
    (0, 2.70, 0.46, 5.55, 1600),
    (2.65, 0, 5.60, 0.68, 1050),
    (3.50, 3.15, 5.55, 4.25, 1950),
    (3.80, 4.35, 4.25, 4.82, 1100),
    (4.80, 4.35, 5.25, 4.82, 1100),
    (5.66, 3.47, 6.09, 3.92, 1100),
    (7.03, 3.65, 7.60, 5.62, 2000),
    # Recessed doors on the outer walls of the corridor.
    (9.83, 0, 10, 3.85, 2750),
    (9.83, 4.93, 10, 8.60, 2750),
    (0, 8.42, 4.48, 8.60, 2800),
    (5.64, 8.42, 10, 8.60, 2800),
)
# Round planters (centre, radius, relative return strength).
CIRCLES = ((0.90, 0.85, 0.27, 1400), (6.70, 5.80, 0.22, 1450),
           (8.28, 0.50, 0.21, 1250), (0.50, 7.90, 0.23, 1250))

# A rounded rectangle traversed counterclockwise, through both door centres.
RADIUS = 1.4
STRAIGHT_X, STRAIGHT_Y = 4.0, 2.9
ARC = math.pi * RADIUS / 2
LENGTH = 2 * (STRAIGHT_X + STRAIGHT_Y) + 4 * ARC


def position(s):
    """Position along the closed centreline, in metres of travel."""
    s %= LENGTH
    # The second half is a rotation through pi about the centre of the loop.
    if s >= LENGTH / 2:
        x, y = position(s - LENGTH / 2)
        return 11.0 - x, 9.3 - y
    if s < STRAIGHT_X:
        return 3.5 + s, 1.8
    s -= STRAIGHT_X
    if s < ARC:
        a = s / RADIUS
        return 7.5 + RADIUS * math.sin(a), 3.2 - RADIUS * math.cos(a)
    s -= ARC
    if s < STRAIGHT_Y:
        return 8.9, 3.2 + s
    a = (s - STRAIGHT_Y) / RADIUS
    return 7.5 + RADIUS * math.cos(a), 6.1 + RADIUS * math.sin(a)


def pose(t):
    """Smooth steering at straight/arc transitions, including the loop seam."""
    s = t * LENGTH / SECONDS
    x, y = position(s)
    x0, y0 = position(s - 0.22)
    x1, y1 = position(s + 0.22)
    return ((x0 + 2*x + x1) / 4, (y0 + 2*y + y1) / 4,
            math.atan2(y1 - y0, x1 - x0))


def trace(x, y, angle):
    """Find the nearest surface along this ray and the incidence cosine."""
    dx, dy = math.cos(angle), math.sin(angle)
    inv_x = 1 / dx if dx else math.inf
    inv_y = 1 / dy if dy else math.inf
    # Starting inside the outer rectangle, all other boxes are entered from outside.
    _, _, width, height, strength = BOXES[0]
    tx = (width - x if dx > 0 else -x) * inv_x if dx else math.inf
    ty = (height - y if dy > 0 else -y) * inv_y if dy else math.inf
    best, incidence = (tx, abs(dx)) if tx < ty else (ty, abs(dy))
    for left, bottom, right, top, value in BOXES[1:]:
        a, b = (left - x) * inv_x, (right - x) * inv_x
        c, d = (bottom - y) * inv_y, (top - y) * inv_y
        if a > b:
            a, b = b, a
        if c > d:
            c, d = d, c
        enter = max(a, c)
        if 0 < enter < best and enter <= min(b, d):
            best, strength = enter, value
            incidence = abs(dx) if a > c else abs(dy)
    for cx, cy, radius, value in CIRCLES:
        u, v = cx - x, cy - y
        disc = radius**2 - (u * dy - v * dx)**2
        if disc >= 0:
            along = math.sqrt(disc)
            hit = u * dx + v * dy - along
            if 0 < hit < best:
                best, strength, incidence = hit, value, along / radius
    return best, strength, incidence


def checksum(data):
    """Internet checksum of the even-sized IPv4 or UDP datagram."""
    total = sum(struct.unpack(f"!{len(data) // 2}H", data))
    while total >> 16:
        total = (total & 0xFFFF) + (total >> 16)
    return total ^ 0xFFFF


def ethernet_frame(payload, ident):
    # Locally administered MACs. 192.168.0.120:60001 -> 192.168.0.1:50007.
    eth = bytes.fromhex("020000000001 020000000078 0800")
    addrs = bytes((192, 168, 0, 120, 192, 168, 0, 1))
    size = 8 + len(payload)
    udp = struct.pack("!HHH", 60001, 50007, size)
    pseudo = addrs + struct.pack("!BBH", 0, 17, size)
    udp_sum = checksum(pseudo + udp + bytes(2) + payload) or 0xFFFF
    ip = struct.pack("!BBHHHBB", 0x45, 0, 20 + size, ident, 0, 64, 17)
    ip_sum = checksum(ip + bytes(2) + addrs)
    return (eth + ip + struct.pack("!H", ip_sum) + addrs +
            udp + struct.pack("!H", udp_sum) + payload)


def generate(path):
    rng = random.Random(SEED)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("wb") as stream:
        # Little-endian PCAP 2.4, microsecond timestamps, Ethernet link type.
        stream.write(struct.pack("<IHHIIII", 0xA1B2C3D4, 2, 4, 0, 0, 65535, 1))
        for index in range(SECONDS * HZ * PACKETS_PER_TURN):
            rotation, slot = divmod(index, PACKETS_PER_TURN)
            encoder = slot * CHANNELS
            # Device uptime is stamped at the first ray, capture time at packet end.
            sec, us = divmod(index * PERIOD_US, 1_000_000)
            payload = bytearray(struct.pack(
                "<HHHHII", 0x68, rotation + 1, HZ, encoder,
                (us << 32) // 1_000_000, 12 + sec,
            ))
            for channel in range(CHANNELS):
                t = (index * CHANNELS + channel) / (HZ * RAYS)
                x, y, yaw = pose(t)
                # Encoder zero points along the sensor's +X axis (direction of travel).
                angle = yaw + math.tau * (encoder + channel) / RAYS
                distance, strength, incidence = trace(x, y, angle)
                mm = round(1000 * distance + rng.gauss(0, SIGMA_MM))
                # Synthetic pulse widths vary with material, distance and incidence.
                gain = 0.46 + 0.54 * min(1.0, max(0.0, (distance - 1.7) / 1.6))
                width = strength * gain * (0.5 + 0.5 * math.sqrt(incidence))
                payload.extend(struct.pack("<II", mm, max(1, round(rng.gauss(width, 45)))))
            frame = ethernet_frame(payload, index)
            sec, us = divmod((index + 1) * PERIOD_US, 1_000_000)
            stream.write(struct.pack("<IIII", 1767225600 + sec, us, len(frame), len(frame)))
            stream.write(frame)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, nargs="?", default=OUTPUT)
    generate(parser.parse_args().output)
