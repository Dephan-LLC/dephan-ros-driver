/**
 * Copyright (c) 2024, DEPHAN LLC, Aleksandr Plukchi, Anton Ledrov
 * All rights reserved.
 */

/**
 * @file packet_raw.hpp
 * @brief Raw packet from the LiDAR
 */

#ifndef PACKET_RAW_HPP
#define PACKET_RAW_HPP

#include <cstdint>
#include <memory>

namespace dephan_ros {
/**
 * Base Packet class
 */
struct packet {
public:
    /**
     * typedef for the raw_packet_t.
     */
    typedef std::unique_ptr<uint8_t[]> raw_packet_t;

    /**
     * Mechanical LiDAR's single packet length.
     */
    static const unsigned PKT_LEN = 936;
};
} // namespace dephan_ros

#endif
