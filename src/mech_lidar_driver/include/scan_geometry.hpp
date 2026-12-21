/**
 * @file scan_geometry.hpp
 * @brief ROS-independent angle and acquisition time calculations.
 */
#ifndef SCAN_GEOMETRY_HPP
#define SCAN_GEOMETRY_HPP

#include "packet_handler_mech.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace dephan_ros {
inline double ray_period_s(uint16_t frequency_hz) {
    // Older captures may not report the motor frequency.
    const double hz = frequency_hz == 0 ? 10.0 : frequency_hz;
    return 1.0 / (hz * pkt_hdl_Mech::POINTS_PER_REV);
}

struct ScanGeometry {
    float angle_min;
    float angle_max;
    float angle_increment;
    float scan_time;
    float time_increment;
};

inline ScanGeometry scan_geometry(
    double angle_offset_rad, uint16_t frequency_hz, size_t first_index,
    size_t count
) {
    const float step = pkt_hdl_Mech::RAD_RESOLUTION;
    const float start =
        static_cast<float>(angle_offset_rad + first_index * step);
    const double dt = ray_period_s(frequency_hz);
    return {
        start, start + (count - 1) * step, step, static_cast<float>(count * dt),
        static_cast<float>(dt)
    };
}

/**
 * The firmware clock can be uptime, NTP or PTP. Anchor the first ray in ROS
 * time at the receipt of a packet, after its last ray was acquired. For FULL,
 * account for packets preceding the first one received (UDP reordering).
 * Transport latency is unknown and remains in this host-side estimate.
 */
inline int64_t
first_ray_stamp_ns(int64_t received_ns, const pkt_hdl_Mech& packet, bool full) {
    const int last_ray =
        (full ? packet.first_point_index() : 0) + pkt_hdl_Mech::CHANNELS - 1;
    const int64_t elapsed_ns = std::llround(
        last_ray * ray_period_s(packet.rotation_frequency_hz()) * 1.0e9
    );
    return std::max<int64_t>(0, received_ns - elapsed_ns);
}
} // namespace dephan_ros

#endif
