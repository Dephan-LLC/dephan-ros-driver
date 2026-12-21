#include "driver_cli.hpp"
#include "driver_config.hpp"

#include <gtest/gtest.h>

#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unistd.h>
#include <vector>

namespace {
using dephan_ros::HttpCommandType;

class HttpConfigTest : public ::testing::Test {
protected:
    void SetUp() override {
        const int file = mkstemp(path);
        ASSERT_NE(file, -1);
        close(file);
    }

    void TearDown() override {
        std::remove(path);
    }

    void save() {
        std::ofstream output(path);
        output << config;
        output.close();
        ASSERT_TRUE(output.good());
    }

    char path[40] = "/tmp/mech-driver-test-XXXXXX";
    nlohmann::json config = {
        {"mode", "UDP"}, {"capture_type", "FULL"}, {"topic", "scan"},
        {"ip", "192.168.0.121"}, {"port", 50008},
        {"http_port", 8080}, {"http_timeout_ms", 6000}
    };
};

TEST(DriverCli, ProvidesBuiltInUdpDefaultsWithoutAConfigPath) {
    std::ostringstream output;
    const auto json = dephan_ros::load_driver_configuration(
        dephan_ros::parse_cli({"mech_driver"}), output
    );
    const auto config = dephan_ros::parse_driver_config(json);
    EXPECT_EQ(config.ip, "192.168.0.120");
    EXPECT_EQ(config.port, 50007);
    EXPECT_EQ(config.topic, "scan");
    EXPECT_EQ(config.pointcloud_topic, "points");
    EXPECT_EQ(config.frame_id, "laser");
    EXPECT_EQ(config.capture_type, dephan_ros::CaptureType::FULL);
}

TEST(DriverCli, RequiresExplicitTargetForAllWrites) {
    EXPECT_THROW(
        dephan_ros::parse_cli({"mech_driver", "--set-config", "motor_speed", "0"}),
        std::runtime_error
    );
    EXPECT_THROW(
        dephan_ros::parse_cli({"mech_driver", "--save-preset"}),
        std::runtime_error
    );
    EXPECT_THROW(
        dephan_ros::parse_cli(
            {"mech_driver", "--lidar-ip", "0.0.0.0", "--jump-to-bootloader"}
        ),
        std::runtime_error
    );
    const auto read = dephan_ros::parse_cli({"mech_driver", "--get-status"});
    EXPECT_EQ(read.http_host, "192.168.0.120");
    EXPECT_EQ(read.http_port, 80);
    EXPECT_EQ(read.http_timeout_ms, 3000);
}

TEST_F(HttpConfigTest, WriteUsesConfiguredIpPortAndTimeout) {
    save();
    const auto options = dephan_ros::parse_cli(
        {"mech_driver", "--config", path, "--set-config", "motor_speed", "0"}
    );
    EXPECT_EQ(options.http_host, "192.168.0.121");
    EXPECT_EQ(options.http_port, 8080);
    EXPECT_EQ(options.http_timeout_ms, 6000);
}

TEST_F(HttpConfigTest, ExplicitHostOverridesSourceAndCliOverridesFile) {
    config["http_host"] = "lidar.local";
    save();
    const auto from_file = dephan_ros::parse_cli(
        {"mech_driver", "--save-preset", "-c", path}
    );
    EXPECT_EQ(from_file.http_host, "lidar.local");
    const auto explicit_target = dephan_ros::parse_cli(
        {"mech_driver", "--lidar-ip", "192.168.0.122", "--http-port", "80",
         "--http-timeout-ms", "3000", "--config", path, "--get-status"}
    );
    EXPECT_EQ(explicit_target.http_host, "192.168.0.122");
    EXPECT_EQ(explicit_target.http_port, 80);
    EXPECT_EQ(explicit_target.http_timeout_ms, 3000);
}

TEST_F(HttpConfigTest, NeverFallsBackToDefaultIpForWildcardConfig) {
    config["ip"] = "0.0.0.0";
    save();
    EXPECT_THROW(
        dephan_ros::parse_cli({"mech_driver", "-c", path, "--get-status"}),
        std::runtime_error
    );
    EXPECT_THROW(
        dephan_ros::parse_cli({"mech_driver", "-c", path, "--save-preset"}),
        std::runtime_error
    );
    const auto explicit_target = dephan_ros::parse_cli(
        {"mech_driver", "-c", path, "--http-host", "rear.local", "--save-preset"}
    );
    EXPECT_EQ(explicit_target.http_host, "rear.local");
}

TEST(DriverCli, ParsesDriverConfigPath) {
    const auto options = dephan_ros::parse_cli(
        {"mech_driver", "--config", "/tmp/driver.json"}
    );

    EXPECT_TRUE(options.config_provided);
    EXPECT_EQ(options.config_path, "/tmp/driver.json");
    EXPECT_FALSE(dephan_ros::has_http_command(options));
}

TEST(DriverCli, ParsesHttpCommandAndConnectionOptions) {
    const auto options = dephan_ros::parse_cli({
        "mech_driver", "--lidar-ip", "192.168.0.42", "--http-port", "8080",
        "--get-contamination-status"
    });

    EXPECT_EQ(options.http_host, "192.168.0.42");
    EXPECT_EQ(options.http_port, 8080);
    EXPECT_EQ(options.http_command, HttpCommandType::Get);
    EXPECT_EQ(options.http_path, "/contamination/status.json");
}

TEST(DriverCli, StopsParsingAtRos2Arguments) {
    const auto options = dephan_ros::parse_cli({
        "mech_driver", "--config", "/tmp/driver.json", "--ros-args", "-r",
        "__node:=front_lidar", "--params-file", "/tmp/params.yaml"
    });

    EXPECT_EQ(options.config_path, "/tmp/driver.json");
}

TEST(DriverCli, BuildsConfigAndZoneRequestBodies) {
    const auto set_config = dephan_ros::parse_cli(
        {"mech_driver", "--lidar-ip", "192.168.0.42", "--set-config", "motor_speed", "10"}
    );
    EXPECT_EQ(set_config.http_command, HttpCommandType::SetConfig);
    EXPECT_EQ(set_config.config_name, "motor_speed");
    EXPECT_EQ(set_config.config_value, "10");

    const auto delete_zone = dephan_ros::parse_cli(
        {"mech_driver", "--lidar-ip", "192.168.0.42", "--delete-zone", "front"}
    );
    EXPECT_EQ(delete_zone.http_body, "{\"name\":\"front\"}");
}

TEST(DriverCli, RejectsConflictingCommandsAndInvalidPorts) {
    EXPECT_THROW(
        dephan_ros::parse_cli(
            {"mech_driver", "--get-config", "--get-status"}
        ),
        std::runtime_error
    );
    EXPECT_THROW(
        dephan_ros::parse_cli(
            {"mech_driver", "--http-port", "70000", "--get-config"}
        ),
        std::runtime_error
    );
}
} // namespace
