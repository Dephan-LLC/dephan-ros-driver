/**
 * @file full_scan_assembler.cpp
 * @brief Assembly of LiDAR packets into one complete revolution.
 */

#include "full_scan_assembler.hpp"
#include "scan_geometry.hpp"

#include <algorithm>
#include <limits>

namespace dephan_ros {
void FullScanAssembler::reset() {
    if (has_rotation_ && !complete_) {
        ++discarded_revolutions_;
    }
    has_rotation_ = false;
    complete_     = false;
    packet_count_ = 0;
}

void FullScanAssembler::begin_rotation(
    const pkt_hdl_Mech& packet, int64_t received_ns
) {
    reset();
    has_rotation_          = true;
    rotation_counter_      = packet.rotation_counter();
    rotation_frequency_hz_ = packet.rotation_frequency_hz();
    timestamp_seconds_     = packet.timestamp_seconds();
    timestamp_fraction_    = packet.timestamp_fraction();
    first_ray_ns_          = first_ray_stamp_ns(received_ns, packet, true);
    received_.fill(false);
    ranges_mm_.fill(std::numeric_limits<float>::infinity());
    intensities_.fill(0.0F);
}

bool FullScanAssembler::add_packet(
    const pkt_hdl_Mech& packet, int64_t received_ns, Clock::time_point arrival
) {
    // A restart may put ROT thousands of counts behind. Bound the time spent
    // rejecting older packets even if the restarted device streams
    // continuously. Only a *new* packet advances the timer, never a duplicate
    // or a stale ROT.
    if (has_rotation_) {
        const double timeout_s = std::max(
            0.25, 2.0 * pkt_hdl_Mech::POINTS_PER_REV *
                      ray_period_s(rotation_frequency_hz_)
        );
        if (arrival - last_progress_ >=
            std::chrono::duration<double>(timeout_s)) {
            reset();
        }
    }

    if (!has_rotation_) {
        begin_rotation(packet, received_ns);
    }
    else if (packet.rotation_counter() != rotation_counter_) {
        // Unsigned serial arithmetic handles 65535 -> 0 as a forward step.
        const uint16_t delta = static_cast<uint16_t>(
            packet.rotation_counter() - rotation_counter_
        );
        if (delta >= 0x8000U) {
            return false;
        }
        begin_rotation(packet, received_ns);
    }

    const size_t packet_index =
        packet.first_point_index() / pkt_hdl_Mech::CHANNELS;
    if (received_[packet_index]) {
        return false;
    }
    last_progress_ = arrival;

    if (packet.first_point_index() == 0) {
        rotation_frequency_hz_ = packet.rotation_frequency_hz();
        timestamp_seconds_     = packet.timestamp_seconds();
        timestamp_fraction_    = packet.timestamp_fraction();
    }

    for (size_t channel = 0; channel < pkt_hdl_Mech::CHANNELS; ++channel) {
        const size_t point_index  = packet.point_index(channel);
        ranges_mm_[point_index]   = packet.ranges[channel];
        intensities_[point_index] = packet.intensities[channel];
    }

    received_[packet_index] = true;
    ++packet_count_;
    complete_ = packet_count_ == PACKETS_PER_REV;
    return complete_;
}

int64_t FullScanAssembler::first_ray_ns() const {
    return first_ray_ns_;
}

bool FullScanAssembler::complete() const {
    return complete_;
}

size_t FullScanAssembler::packet_count() const {
    return packet_count_;
}

uint16_t FullScanAssembler::rotation_counter() const {
    return rotation_counter_;
}

uint16_t FullScanAssembler::rotation_frequency_hz() const {
    return rotation_frequency_hz_;
}

uint32_t FullScanAssembler::timestamp_seconds() const {
    return timestamp_seconds_;
}

uint32_t FullScanAssembler::timestamp_fraction() const {
    return timestamp_fraction_;
}

const std::array<float, pkt_hdl_Mech::POINTS_PER_REV>&
FullScanAssembler::ranges_mm() const {
    return ranges_mm_;
}

const std::array<float, pkt_hdl_Mech::POINTS_PER_REV>&
FullScanAssembler::intensities() const {
    return intensities_;
}

size_t FullScanAssembler::discarded_revolutions() const {
    return discarded_revolutions_;
}
} // namespace dephan_ros
