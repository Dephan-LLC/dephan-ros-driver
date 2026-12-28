#include "driver_config.hpp"

#include <gtest/gtest.h>

#include <nlohmann/json.hpp>
#include <limits>
#include <stdexcept>

namespace {
using dephan_ros::CaptureType;
using dephan_ros::DriverMode;
using nlohmann::json;

json valid_udp_config() {
    return {
        {"mode", "UDP"},
        {"capture_type", "FULL"},
        {"ip", "0.0.0.0"},
        {"port", 50007},
        {"topic", "scan"}
    };
}
} // namespace

TEST(DriverConfig, ParsesRequiredUdpFieldsAndDefaults) {
    const auto result = dephan_ros::parse_driver_config(valid_udp_config());

    EXPECT_EQ(result.mode, DriverMode::UDP);
    EXPECT_EQ(result.capture_type, CaptureType::FULL);
    EXPECT_EQ(result.ip, "0.0.0.0");
    EXPECT_EQ(result.port, 50007);
    EXPECT_EQ(result.topic, "scan");
    EXPECT_EQ(result.pointcloud_topic, "points");
    EXPECT_EQ(result.frame_id, "laser");
    EXPECT_DOUBLE_EQ(result.angle_offset_deg, 0.0);
    EXPECT_DOUBLE_EQ(result.range_min_m, 0.0);
    EXPECT_DOUBLE_EQ(result.range_max_m, 100.0);
    EXPECT_TRUE(result.effective_http_host().empty());
    EXPECT_TRUE(result.diagnostics_enabled);
    EXPECT_EQ(result.diagnostics_topic, "diagnostics");
    EXPECT_EQ(result.udp_reconnect_initial_ms, 250);
    EXPECT_EQ(result.udp_reconnect_max_ms, 5000);
}

TEST(DriverConfig, PreservesExplicitAngleOffset) {
    auto config = valid_udp_config();
    config["angle_offset_deg"] = 90.0;
    const auto parsed = dephan_ros::parse_driver_config(config);
    EXPECT_DOUBLE_EQ(parsed.angle_offset_deg, 90.0);
    const auto saved = dephan_ros::driver_config_to_json(parsed);
    EXPECT_EQ(saved.at("angle_offset_deg"), 90.0);
}

TEST(DriverConfig, ImplicitHttpHostFollowsSourceOverrides) {
    json value = valid_udp_config();
    value["ip"] = "192.168.0.121";
    auto parsed = dephan_ros::parse_driver_config(value);
    EXPECT_EQ(parsed.effective_http_host(), "192.168.0.121");
    value = dephan_ros::driver_config_to_json(parsed);
    value["ip"] = "192.168.0.122";
    parsed = dephan_ros::parse_driver_config(value);
    EXPECT_EQ(parsed.effective_http_host(), "192.168.0.122");
    value["http_host"] = "rear.local";
    parsed = dephan_ros::parse_driver_config(value);
    EXPECT_EQ(parsed.effective_http_host(), "rear.local");
    EXPECT_EQ(dephan_ros::driver_config_to_json(parsed).at("http_host"), "rear.local");
}

TEST(DriverConfig, RejectsInvalidRangeLimits) {
    json value = valid_udp_config();
    value["range_min_m"] = -0.5;
    EXPECT_THROW(dephan_ros::parse_driver_config(value), std::invalid_argument);
    value["range_min_m"] = 1.0;
    for (double max_m : {0.5, 1.0, 1.0 + 1e-10, 1e40,
                         std::numeric_limits<double>::quiet_NaN(),
                         std::numeric_limits<double>::infinity()}) {
        value["range_max_m"] = max_m;
        EXPECT_THROW(dephan_ros::parse_driver_config(value), std::invalid_argument);
    }
    value["range_max_m"] = "100";
    EXPECT_THROW(dephan_ros::parse_driver_config(value), std::invalid_argument);
}

TEST(DriverConfig, ParsesPcapConfiguration) {
    const json value = {
        {"mode", "PCAP"},
        {"capture_type", "SINGLE"},
        {"pcap_path", "/tmp/lidar.pcap"},
        {"topic", "scan"}
    };

    const auto result = dephan_ros::parse_driver_config(value);

    EXPECT_EQ(result.mode, DriverMode::PCAP);
    EXPECT_EQ(result.capture_type, CaptureType::SINGLE);
    EXPECT_DOUBLE_EQ(result.angle_offset_deg, 0.0);
    EXPECT_EQ(result.pcap_path, "/tmp/lidar.pcap");
    EXPECT_TRUE(result.effective_http_host().empty());
}

TEST(DriverConfig, RejectsMissingModeSpecificField) {
    json value = valid_udp_config();
    value.erase("port");

    EXPECT_THROW(dephan_ros::parse_driver_config(value), std::invalid_argument);
}

TEST(DriverConfig, RejectsWrongTypesAndRanges) {
    json value = valid_udp_config();
    value["port"] = "50007";
    EXPECT_THROW(dephan_ros::parse_driver_config(value), std::invalid_argument);

    value = valid_udp_config();
    value["http_timeout_ms"] = 0;
    EXPECT_THROW(dephan_ros::parse_driver_config(value), std::invalid_argument);

    value = valid_udp_config();
    value["udp_reconnect_initial_ms"] = 1000;
    value["udp_reconnect_max_ms"] = 500;
    EXPECT_THROW(dephan_ros::parse_driver_config(value), std::invalid_argument);
}

TEST(DriverConfig, RejectsUnknownFields) {
    json value = valid_udp_config();
    value["udp_port_typo"] = 50007;

    EXPECT_THROW(dephan_ros::parse_driver_config(value), std::invalid_argument);
}

TEST(DriverConfig, RoundTripsValidatedConfiguration) {
    json input = valid_udp_config();
    input["range_min_m"] = 0.2;
    input["range_max_m"] = 50;
    const auto parsed = dephan_ros::parse_driver_config(input);
    const auto serialized = dephan_ros::driver_config_to_json(parsed);
    const auto round_trip = dephan_ros::parse_driver_config(serialized);

    EXPECT_EQ(round_trip.mode, parsed.mode);
    EXPECT_EQ(round_trip.capture_type, parsed.capture_type);
    EXPECT_EQ(round_trip.ip, parsed.ip);
    EXPECT_EQ(round_trip.port, parsed.port);
    EXPECT_DOUBLE_EQ(round_trip.range_min_m, 0.2);
    EXPECT_DOUBLE_EQ(round_trip.range_max_m, 50.0);
    EXPECT_EQ(round_trip.diagnostics_period_s, 1.0);
    EXPECT_EQ(round_trip.no_data_timeout_s, 2.0);
    EXPECT_EQ(round_trip.udp_reconnect_initial_ms, 250);
    EXPECT_EQ(round_trip.udp_reconnect_max_ms, 5000);
}
