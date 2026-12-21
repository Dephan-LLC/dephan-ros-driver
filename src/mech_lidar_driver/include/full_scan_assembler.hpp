/**
 * @file full_scan_assembler.hpp
 * @brief Assembly of LiDAR packets into one complete revolution.
 */

#ifndef FULL_SCAN_ASSEMBLER_HPP
#define FULL_SCAN_ASSEMBLER_HPP

#include "packet_handler_mech.hpp"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>

namespace dephan_ros {
/** Collect one packet per ENC position, keeping the last ROT across scans. */
class FullScanAssembler {
public:
    using Clock = std::chrono::steady_clock;
    static constexpr size_t PACKETS_PER_REV =
        pkt_hdl_Mech::POINTS_PER_REV / pkt_hdl_Mech::CHANNELS;

    /** Return true exactly once per complete revolution. */
    bool add_packet(
        const pkt_hdl_Mech& packet, int64_t received_ns = 0,
        Clock::time_point arrival = Clock::now()
    );

    /** Forget the stream on a socket reconnect or a PCAP rewind. */
    void reset();

    bool complete() const;
    size_t packet_count() const;
    uint16_t rotation_counter() const;
    uint16_t rotation_frequency_hz() const;

    /** Raw device timestamp of ENC=0, independent of the ROS clock. */
    uint32_t timestamp_seconds() const;
    uint32_t timestamp_fraction() const;

    /** Host-clock estimate of the acquisition time of ENC=0. */
    int64_t first_ray_ns() const;

    const std::array<float, pkt_hdl_Mech::POINTS_PER_REV>& ranges_mm() const;
    const std::array<float, pkt_hdl_Mech::POINTS_PER_REV>& intensities() const;
    size_t discarded_revolutions() const;

private:
    void begin_rotation(const pkt_hdl_Mech& packet, int64_t received_ns);

    bool has_rotation_              = false;
    bool complete_                  = false;
    uint16_t rotation_counter_      = 0;
    uint16_t rotation_frequency_hz_ = 0;
    uint32_t timestamp_seconds_     = 0;
    uint32_t timestamp_fraction_    = 0;
    int64_t first_ray_ns_           = 0;
    Clock::time_point last_progress_{};
    size_t packet_count_          = 0;
    size_t discarded_revolutions_ = 0;
    std::array<bool, PACKETS_PER_REV> received_{};
    std::array<float, pkt_hdl_Mech::POINTS_PER_REV> ranges_mm_{};
    std::array<float, pkt_hdl_Mech::POINTS_PER_REV> intensities_{};
};
} // namespace dephan_ros

#endif
