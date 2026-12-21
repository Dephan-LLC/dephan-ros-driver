/**
 * Copyright (c) 2024, DEPHAN LLC, Anton Ledrov
 * All rights reserved.
 */

/**
 * @file ros_driver.hpp
 * @brief ROS driver for DEPHAN LLC LiDARs
 */

#ifndef DRIVER_HPP
#define DRIVER_HPP

#include <ros/ros.h>
#include <atomic>
#include <cstdint>
#include <diagnostic_msgs/DiagnosticArray.h>
#include <memory>
#include <mutex>
#include <string>
#include <sensor_msgs/LaserScan.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/String.h>
#include <visualization_msgs/MarkerArray.h>
#include <tins/sniffer.h>
#include <thread>
#include <chrono>

#include "full_scan_assembler.hpp"
#include "packet_raw.hpp"
#include "receiver_socket.hpp"
#include "packet_handler_mech.hpp"

namespace dephan_ros {
/**
 * Runtime ROS publication and debug options.
 */
struct DriverRuntimeOptions {
    /**
     * Topic for PointCloud2 data derived from LaserScan ranges.
     */
    std::string pointcloud_topic = "points";

    /**
     * Frame id written to LaserScan, PointCloud2 and safety debug messages.
     */
    std::string frame_id = "laser";

    /**
     * Angle offset in radians applied to scan angles and zone visualization.
     */
    double angle_offset_rad = 1.5707963267948966;

    /** Measurement limits in metres, independent of the current scene. */
    double range_min_m = 0.0;
    double range_max_m = 100.0;

    /**
     * Enables optional safety zone marker and status topic publication.
     */
    bool safety_debug = false;

    /**
     * HTTP endpoint used by safety debug polling.
     */
    std::string http_host;
    int http_port       = 80;
    int http_timeout_ms = 3000;

    /**
     * Safety debug topic names and polling period.
     */
    std::string safety_zones_topic  = "safety_zones_markers";
    std::string safety_status_topic = "safety_zones_status";
    double safety_debug_period_s    = 1.0;

    /** Standard diagnostics topic and no-data monitoring thresholds. */
    bool diagnostics_enabled      = true;
    std::string diagnostics_topic = "diagnostics";
    double diagnostics_period_s   = 1.0;
    double no_data_timeout_s      = 2.0;
    int udp_reconnect_initial_ms  = 250;
    int udp_reconnect_max_ms      = 5000;
    std::string transport;
};

/**
 * Base class for driver.
 */
class Driver {
private:
    /**
     * IP address of the LiDAR device.
     */
    std::string ip_addr;

    /**
     * Port of the LiDAR device.
     */
    unsigned port = 0;

    /**
     * Socket pointer for receiving data.
     */
    std::unique_ptr<receiver_socket> socket;

    FullScanAssembler assembler;

    /** PCAP playback is paced against a monotonic clock, even across seconds.
     */
    std::string pcap_path;
    std::unique_ptr<Tins::FileSniffer> pcap_sniffer;
    bool pcap_published      = false;
    bool pcap_has_timestamp  = false;
    int64_t pcap_previous_us = 0;
    std::chrono::steady_clock::time_point pcap_deadline;

    /**
     * Ros topic publisher for the ros laserscan data.
     */
    ros::Publisher laserscan_publisher;

    /**
     * Ros topic publisher for point cloud data derived from LaserScan points.
     */
    ros::Publisher pointcloud_publisher;

    /**
     * MarkerArray publisher for optional RViz safety zone visualization.
     */
    ros::Publisher safety_zones_publisher;

    /**
     * String publisher with raw /zones/status.json data.
     */
    ros::Publisher safety_status_publisher;

    /** Standard DiagnosticArray publisher for stream health. */
    ros::Publisher diagnostics_publisher;

    /**
     * Runtime ROS and optional debug settings.
     */
    DriverRuntimeOptions runtime_options;

    /**
     * Last wall-clock time when safety debug data was polled over HTTP.
     */
    std::chrono::steady_clock::time_point last_safety_debug_publish;

    /**
     * Background worker for safety debug polling.
     */
    std::atomic_bool safety_debug_running{false};
    std::thread safety_debug_thread;

    /** Background diagnostics state and stream counters. */
    std::atomic_bool diagnostics_running{false};
    std::thread diagnostics_thread;
    std::chrono::steady_clock::time_point started_at;
    std::chrono::steady_clock::time_point last_diagnostics_publish;
    std::atomic<int64_t> last_publish_ns{0};
    std::atomic<uint64_t> packets_received{0};
    std::atomic<uint64_t> messages_published{0};
    std::atomic<uint64_t> invalid_packets{0};
    std::atomic<uint64_t> discarded_revolutions{0};
    std::atomic_bool socket_recovering{false};
    std::atomic<uint64_t> socket_errors{0};
    std::atomic<uint64_t> socket_reconnects{0};
    std::atomic<int> socket_retry_delay_ms{0};
    mutable std::mutex socket_error_mutex;
    std::string last_socket_error;

    /**
     * Publish safety zone markers and status JSON when debug mode is enabled.
     */
    void publish_safety_debug();

    /** Publish current stream counters and no-data health state. */
    void publish_diagnostics();

    /** Record one successfully published LaserScan/PointCloud2 pair. */
    void record_published_message();

    /** Receive a UDP packet and recreate the socket after system errors. */
    bool receive_udp_packet(uint8_t* buffer, int length);

    /** Store an error for diagnostics without racing the diagnostics thread. */
    void record_socket_error(const std::string& message);

    void
    initialize_publishers(ros::NodeHandle& nh, const std::string& cloud_topic);

    bool receive_pcap_packet(uint8_t* buffer, int64_t& captured_us);
    bool pace_pcap(int64_t captured_us, uint16_t frequency_hz);
    void poll_scan(bool full);

public:
    /**
     * Stops optional background safety debug polling.
     */
    ~Driver();

    /**
     * Driver UDP mode constructor.
     *
     * @param[in] nh Ros handle node.
     * @param[in] ip_addr Expected source IPv4 address.
     * @param[in] port Local UDP destination port.
     * @param[in] topic_name Name of the LaserScan topic generated by the
     * Driver.
     * @param[in] runtime_options ROS publication and optional debug settings.
     */
    Driver(
        ros::NodeHandle nh, std::string ip_addr, unsigned port,
        std::string topic_name,
        DriverRuntimeOptions runtime_options = DriverRuntimeOptions()
    );

    /**
     * Driver PCAP mode constructor.
     *
     * @param[in] nh Ros handle node.
     * @param[in] pcap_path Path to the target PCAP file.
     * @param[in] topic_name Name of the LaserScan topic generated by the
     * Driver.
     * @param[in] runtime_options ROS publication and optional debug settings.
     */
    Driver(
        ros::NodeHandle nh, std::string pcap_path, std::string topic_name,
        DriverRuntimeOptions runtime_options = DriverRuntimeOptions()
    );

    /**
     * Receive and publish one packet.
     */
    void poll();

    /**
     * Receive and publish one complete revolution.
     */
    void poll_full();

    /**
     * Getter for the network parameters of the LiDAR device.
     */
    std::pair<std::string, unsigned> get_network_params();
};
} // namespace dephan_ros

#endif
