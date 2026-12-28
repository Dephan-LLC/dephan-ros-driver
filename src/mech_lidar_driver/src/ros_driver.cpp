/**
 * Copyright (c) 2024, DEPHAN LLC, Anton Ledrov
 * All rights reserved.
 */

/**
 * @file ros_driver.cpp
 * @brief ROS driver for DEPHAN LLC LiDARs
 */

#include "ros_driver.hpp"
#include "driver_diagnostics.hpp"
#include "scan_geometry.hpp"
#include "http_client.hpp"
#include "safety_zone_markers.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <nlohmann/json.hpp>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <stdexcept>
#include <optional>
#include <system_error>
#include <tins/rawpdu.h>
#include <tins/udp.h>
#include <utility>
#include <vector>

namespace dephan_ros {
namespace {
using json = nlohmann::json;

std::string default_pointcloud_topic(const std::string& laserscan_topic) {
    std::string result = laserscan_topic;
    size_t pos         = result.find("laserscan");
    if (pos != std::string::npos) {
        result.replace(pos, std::string("laserscan").size(), "pointcloud");
        return result;
    }
    return result + "_pointcloud";
}

sensor_msgs::PointCloud2
make_pointcloud_msg(const sensor_msgs::LaserScan& scan) {
    sensor_msgs::PointCloud2 cloud;
    cloud.header   = scan.header;
    cloud.height   = 1;
    cloud.width    = static_cast<uint32_t>(scan.ranges.size());
    cloud.is_dense = false;

    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(scan.ranges.size());

    sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");

    for (size_t i = 0; i < scan.ranges.size();
         ++i, ++iter_x, ++iter_y, ++iter_z) {
        float range = scan.ranges[i];
        if (!std::isfinite(range) || range > scan.range_max) {
            *iter_x = std::numeric_limits<float>::quiet_NaN();
            *iter_y = std::numeric_limits<float>::quiet_NaN();
            *iter_z = std::numeric_limits<float>::quiet_NaN();
            continue;
        }

        float angle =
            scan.angle_min + static_cast<float>(i) * scan.angle_increment;
        *iter_x = range * std::cos(angle);
        *iter_y = range * std::sin(angle);
        *iter_z = 0.0f;
    }

    return cloud;
}

} // namespace

Driver::Driver(
    ros::NodeHandle nh, std::string ip_addr, unsigned port,
    std::string cloud_topic, DriverRuntimeOptions options
) :
    ip_addr(ip_addr), port(port), runtime_options(std::move(options)),
    started_at(std::chrono::steady_clock::now()) {

    socket = std::make_unique<receiver_socket>(ip_addr, port);
    initialize_publishers(nh, cloud_topic);
}

Driver::Driver(
    ros::NodeHandle nh, std::string pcap_path, std::string cloud_topic,
    DriverRuntimeOptions options
) :
    pcap_path(pcap_path), runtime_options(std::move(options)),
    started_at(std::chrono::steady_clock::now()) {

    pcap_sniffer = std::make_unique<Tins::FileSniffer>(pcap_path);
    initialize_publishers(nh, cloud_topic);
}

void Driver::initialize_publishers(
    ros::NodeHandle& nh, const std::string& cloud_topic
) {
    laserscan_publisher = nh.advertise<sensor_msgs::LaserScan>(cloud_topic, 10);
    pointcloud_publisher = nh.advertise<sensor_msgs::PointCloud2>(
        runtime_options.pointcloud_topic.empty()
            ? default_pointcloud_topic(cloud_topic)
            : runtime_options.pointcloud_topic,
        10
    );
    if (runtime_options.safety_debug) {
        safety_zones_publisher = nh.advertise<visualization_msgs::MarkerArray>(
            runtime_options.safety_zones_topic, 1, true
        );
        safety_status_publisher = nh.advertise<std_msgs::String>(
            runtime_options.safety_status_topic, 1, true
        );
    }
    if (runtime_options.diagnostics_enabled) {
        diagnostics_publisher = nh.advertise<diagnostic_msgs::DiagnosticArray>(
            runtime_options.diagnostics_topic, 1, true
        );
    }
    if (runtime_options.safety_debug) {
        safety_debug_running = true;
        safety_debug_thread  = std::thread([this]() {
            while (ros::ok() && safety_debug_running.load()) {
                publish_safety_debug();
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
        });
    }
    if (runtime_options.diagnostics_enabled) {
        diagnostics_running = true;
        diagnostics_thread  = std::thread([this]() {
            while (ros::ok() && diagnostics_running.load()) {
                publish_diagnostics();
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
        });
    }
}

Driver::~Driver() {
    safety_debug_running = false;
    diagnostics_running  = false;
    if (safety_debug_thread.joinable()) {
        safety_debug_thread.join();
    }
    if (diagnostics_thread.joinable()) {
        diagnostics_thread.join();
    }
}

void Driver::poll() {
    poll_scan(false);
}

void Driver::poll_full() {
    poll_scan(true);
}

void Driver::publish_safety_debug() {
    if (!runtime_options.safety_debug) {
        return;
    }

    auto now        = std::chrono::steady_clock::now();
    double period_s = std::max(0.1, runtime_options.safety_debug_period_s);
    if (last_safety_debug_publish.time_since_epoch().count() != 0) {
        auto elapsed =
            std::chrono::duration<double>(now - last_safety_debug_publish);
        if (elapsed.count() < period_s) {
            return;
        }
    }
    last_safety_debug_publish = now;

    try {
        HttpClient client(
            runtime_options.http_host, runtime_options.http_port,
            runtime_options.http_timeout_ms
        );

        json status_json             = json::object();
        HttpResponse status_response = client.get("/zones/status.json");
        if (status_response.status_code >= 200 &&
            status_response.status_code < 300) {
            std_msgs::String status_msg;
            status_msg.data = status_response.body;
            safety_status_publisher.publish(status_msg);
            if (!status_response.body.empty()) {
                status_json = json::parse(status_response.body);
            }
        }

        HttpResponse zones_response = client.get("/zones.json");
        if (zones_response.status_code >= 200 &&
            zones_response.status_code < 300 && !zones_response.body.empty()) {
            visualization_msgs::MarkerArray markers = build_safety_zone_markers(
                json::parse(zones_response.body), status_json,
                runtime_options.frame_id, runtime_options.angle_offset_rad,
                ros::Time::now()
            );
            safety_zones_publisher.publish(markers);
        }
    }
    catch (const std::exception& ex) {
        ROS_WARN_STREAM_THROTTLE(
            5.0, "Safety debug polling failed: " << ex.what()
        );
    }
}

void Driver::record_published_message() {
    if (pcap_sniffer) {
        pcap_published = true;
    }
    ++messages_published;
    last_publish_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                          std::chrono::steady_clock::now().time_since_epoch()
    )
                          .count();
}

void Driver::record_socket_error(const std::string& message) {
    ++socket_errors;
    std::lock_guard<std::mutex> lock(socket_error_mutex);
    last_socket_error = message;
}

bool Driver::receive_udp_packet(uint8_t* buffer, int length) {
    while (ros::ok()) {
        try {
            if (socket->get_packet(buffer, length) == 0) {
                return true;
            }
        }
        catch (const std::system_error& ex) {
            assembler.reset();
            discarded_revolutions = assembler.discarded_revolutions();
            socket_recovering     = true;
            record_socket_error(ex.what());
            ROS_ERROR_STREAM_THROTTLE(
                5.0, "UDP socket failed; starting recovery: " << ex.what()
            );

            int retry_delay_ms =
                std::max(1, runtime_options.udp_reconnect_initial_ms);
            const int max_delay_ms =
                std::max(retry_delay_ms, runtime_options.udp_reconnect_max_ms);
            while (ros::ok()) {
                socket_retry_delay_ms = retry_delay_ms;
                int remaining_ms      = retry_delay_ms;
                while (remaining_ms > 0 && ros::ok()) {
                    const int step_ms = std::min(remaining_ms, 100);
                    std::this_thread::sleep_for(
                        std::chrono::milliseconds(step_ms)
                    );
                    remaining_ms -= step_ms;
                }
                if (!ros::ok()) {
                    return false;
                }

                try {
                    socket->reopen();
                    ++socket_reconnects;
                    socket_recovering     = false;
                    socket_retry_delay_ms = 0;
                    ROS_INFO("UDP socket recovered");
                    break;
                }
                catch (const std::exception& reopen_error) {
                    record_socket_error(reopen_error.what());
                    ROS_ERROR_STREAM_THROTTLE(
                        5.0, "UDP socket reopen failed: " << reopen_error.what()
                    );
                    retry_delay_ms +=
                        std::min(retry_delay_ms, max_delay_ms - retry_delay_ms);
                }
            }
        }
    }
    return false;
}

void Driver::publish_diagnostics() {
    const auto now        = std::chrono::steady_clock::now();
    const double period_s = std::max(0.1, runtime_options.diagnostics_period_s);
    if (last_diagnostics_publish.time_since_epoch().count() != 0 &&
        std::chrono::duration<double>(now - last_diagnostics_publish).count() <
            period_s) {
        return;
    }
    last_diagnostics_publish = now;

    diagnostic_msgs::DiagnosticArray message;
    message.header.stamp = ros::Time::now();

    diagnostic_msgs::DiagnosticStatus status;
    status.name        = ros::this_node::getName() + "/data_stream";
    status.hardware_id = diagnostic_hardware_id(
        ip_addr, pcap_path,
        runtime_options.http_host.empty() ? "0.0.0.0"
                                          : runtime_options.http_host
    );

    const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                               now.time_since_epoch()
    )
                               .count();
    const int64_t published_ns = last_publish_ns.load();
    const double age_s =
        published_ns == 0
            ? std::chrono::duration<double>(now - started_at).count()
            : static_cast<double>(now_ns - published_ns) / 1.0e9;

    if (socket_recovering.load()) {
        status.level   = diagnostic_msgs::DiagnosticStatus::ERROR;
        status.message = "UDP socket recovering";
    }
    else if (age_s > runtime_options.no_data_timeout_s) {
        status.level   = diagnostic_msgs::DiagnosticStatus::WARN;
        status.message = "No scan data";
    }
    else if (messages_published.load() == 0) {
        status.level   = diagnostic_msgs::DiagnosticStatus::OK;
        status.message = "Waiting for first scan";
    }
    else {
        status.level   = diagnostic_msgs::DiagnosticStatus::OK;
        status.message = "Streaming";
    }

    auto add_value = [&](const std::string& key, const std::string& value) {
        diagnostic_msgs::KeyValue item;
        item.key   = key;
        item.value = value;
        status.values.push_back(item);
    };
    add_value("transport", runtime_options.transport);
    add_value("last_scan_age_s", std::to_string(age_s));
    add_value("packets_received", std::to_string(packets_received.load()));
    add_value("messages_published", std::to_string(messages_published.load()));
    add_value("invalid_packets", std::to_string(invalid_packets.load()));
    add_value(
        "discarded_revolutions", std::to_string(discarded_revolutions.load())
    );
    add_value(
        "socket_state",
        socket ? (socket_recovering.load() ? "recovering" : "ready")
               : "not_applicable"
    );
    add_value("socket_errors", std::to_string(socket_errors.load()));
    add_value("socket_reconnects", std::to_string(socket_reconnects.load()));
    add_value(
        "socket_retry_delay_ms", std::to_string(socket_retry_delay_ms.load())
    );
    {
        std::lock_guard<std::mutex> lock(socket_error_mutex);
        add_value("socket_last_error", last_socket_error);
    }
    message.status.push_back(status);
    diagnostics_publisher.publish(message);
}

bool Driver::receive_pcap_packet(uint8_t* buffer, int64_t& captured_us) {
    while (ros::ok()) {
        Tins::Packet frame(pcap_sniffer->next_packet());
        if (!frame) {
            assembler.reset();
            discarded_revolutions = assembler.discarded_revolutions();
            if (!pcap_published) {
                throw std::runtime_error(
                    "PCAP contains no publishable scans. Check the UDP data "
                    "or try capture_type=SINGLE for partial revolutions."
                );
            }
            pcap_sniffer       = std::make_unique<Tins::FileSniffer>(pcap_path);
            pcap_has_timestamp = false;
            pcap_published     = false;
            continue;
        }

        // Mixed captures often contain ARP/TCP frames without a RawPDU.
        const auto* udp = frame.pdu()->find_pdu<Tins::UDP>();
        if (!udp) {
            continue;
        }
        const auto* raw = udp->find_pdu<Tins::RawPDU>();
        if (!raw || raw->payload().size() != packet::PKT_LEN) {
            ++invalid_packets;
            continue;
        }
        std::copy(raw->payload().begin(), raw->payload().end(), buffer);
        const auto& ts = frame.timestamp();
        captured_us =
            static_cast<int64_t>(ts.seconds()) * 1000000 + ts.microseconds();
        return true;
    }
    return false;
}

bool Driver::pace_pcap(int64_t captured_us, uint16_t frequency_hz) {
    using namespace std::chrono;
    if (pcap_has_timestamp) {
        const auto delta = std::max<int64_t>(0, captured_us - pcap_previous_us);
        pcap_deadline += microseconds(delta);
    }
    else {
        const bool rewind = pcap_deadline != steady_clock::time_point{};
        pcap_deadline     = steady_clock::now();
        if (rewind) {
            // Keep a packet interval across EOF, including single-packet files.
            pcap_deadline += microseconds(
                std::llround(
                    1.0e6 * pkt_hdl_Mech::CHANNELS * ray_period_s(frequency_hz)
                )
            );
        }
    }
    pcap_has_timestamp = true;
    pcap_previous_us   = captured_us;
    while (ros::ok()) {
        const auto now = steady_clock::now();
        if (now >= pcap_deadline) {
            return true;
        }
        std::this_thread::sleep_until(
            std::min(pcap_deadline, now + milliseconds(50))
        );
    }
    return false;
}

void Driver::poll_scan(bool full) {
    while (ros::ok()) {
        auto buffer         = std::make_unique<uint8_t[]>(packet::PKT_LEN);
        int64_t captured_us = 0;
        if (pcap_sniffer) {
            if (!receive_pcap_packet(buffer.get(), captured_us)) {
                return;
            }
        }
        else if (!receive_udp_packet(buffer.get(), packet::PKT_LEN)) {
            return;
        }

        std::optional<pkt_hdl_Mech> decoded;
        try {
            decoded.emplace(std::move(buffer));
        }
        catch (const std::runtime_error& ex) {
            ++invalid_packets;
            ROS_WARN_STREAM_THROTTLE(
                5.0, "Invalid LiDAR packet: " << ex.what()
            );
            continue;
        }
        const auto& pkt = *decoded;
        if (pcap_sniffer &&
            !pace_pcap(captured_us, pkt.rotation_frequency_hz())) {
            return;
        }
        const int64_t received_ns =
            static_cast<int64_t>(ros::Time::now().toNSec());
        ++packets_received;
        if (full) {
            const bool ready      = assembler.add_packet(pkt, received_ns);
            discarded_revolutions = assembler.discarded_revolutions();
            if (!ready) {
                continue;
            }
        }

        const size_t count =
            full ? pkt_hdl_Mech::POINTS_PER_REV : pkt_hdl_Mech::CHANNELS;
        const auto geometry = scan_geometry(
            runtime_options.angle_offset_rad,
            full ? assembler.rotation_frequency_hz()
                 : pkt.rotation_frequency_hz(),
            full ? 0 : pkt.first_point_index(), count
        );
        const int64_t stamp_ns =
            full ? assembler.first_ray_ns()
                 : first_ray_stamp_ns(received_ns, pkt, false);
        sensor_msgs::LaserScan scan;
        scan.header.stamp.fromNSec(static_cast<uint64_t>(stamp_ns));
        scan.header.frame_id = runtime_options.frame_id;
        scan.angle_min       = geometry.angle_min;
        scan.angle_max       = geometry.angle_max;
        scan.angle_increment = geometry.angle_increment;
        scan.scan_time       = geometry.scan_time;
        scan.time_increment  = geometry.time_increment;
        scan.range_min       = static_cast<float>(runtime_options.range_min_m);
        scan.range_max       = static_cast<float>(runtime_options.range_max_m);
        scan.ranges.resize(count);
        scan.intensities.resize(count);
        const float* ranges = full ? assembler.ranges_mm().data() : pkt.ranges;
        const float* intensities =
            full ? assembler.intensities().data() : pkt.intensities;
        for (size_t i = 0; i < count; ++i) {
            const float range_m = ranges[i] / 1000.0F;
            if (range_m < scan.range_min) {
                // REP 117: preserve the ray index and distinguish too close
                // (-Inf) from no return (+Inf).
                scan.ranges[i]      = -std::numeric_limits<float>::infinity();
                scan.intensities[i] = 0.0F;
            }
            else {
                scan.ranges[i]      = range_m;
                scan.intensities[i] = intensities[i];
            }
        }
        laserscan_publisher.publish(scan);
        pointcloud_publisher.publish(make_pointcloud_msg(scan));
        record_published_message();
        return;
    }
}

std::pair<std::string, unsigned> Driver::get_network_params() {
    return {ip_addr, port};
}
} // namespace dephan_ros
