#include "packet_handler_mech.hpp"
#include "full_scan_assembler.hpp"
#include "scan_geometry.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>

namespace {
using dephan_ros::packet;
using dephan_ros::pkt_hdl_Mech;

void write_u16_le(uint8_t* data, uint16_t value) {
    data[0] = static_cast<uint8_t>(value);
    data[1] = static_cast<uint8_t>(value >> 8U);
}

void write_u32_le(uint8_t* data, uint32_t value) {
    data[0] = static_cast<uint8_t>(value);
    data[1] = static_cast<uint8_t>(value >> 8U);
    data[2] = static_cast<uint8_t>(value >> 16U);
    data[3] = static_cast<uint8_t>(value >> 24U);
}

packet::raw_packet_t make_packet(uint16_t encoder_index = 115) {
    auto raw = std::make_unique<uint8_t[]>(packet::PKT_LEN);
    raw[0]   = pkt_hdl_Mech::magic;
    raw[1]   = pkt_hdl_Mech::protocol_version;
    write_u16_le(raw.get() + 2, 0x1234);
    write_u16_le(raw.get() + 4, 10);
    write_u16_le(raw.get() + 6, encoder_index);
    write_u32_le(raw.get() + 8, 0x80000000U);
    write_u32_le(raw.get() + 12, 42U);
    write_u32_le(raw.get() + 16, 1250U);
    write_u32_le(raw.get() + 20, 77U);
    return raw;
}

packet::raw_packet_t
make_packet(uint16_t rotation, uint16_t encoder_index, uint32_t distance_mm) {
    auto raw = make_packet(encoder_index);
    write_u16_le(raw.get() + 2, rotation);
    write_u32_le(raw.get() + 16, distance_mm);
    return raw;
}
} // namespace

TEST(PacketHandlerMech, DecodesContractHeaderAndPointData) {
    pkt_hdl_Mech packet(make_packet());

    EXPECT_EQ(packet.rotation_counter(), 0x1234);
    EXPECT_EQ(packet.rotation_frequency_hz(), 10);
    EXPECT_EQ(packet.first_point_index(), 115);
    EXPECT_EQ(packet.point_index(114), 229);
    EXPECT_EQ(packet.timestamp_seconds(), 42U);
    EXPECT_EQ(packet.timestamp_fraction(), 0x80000000U);
    EXPECT_DOUBLE_EQ(packet.timestamp(), 42.5);
    EXPECT_FLOAT_EQ(packet.ranges[0], 1250.0F);
    EXPECT_FLOAT_EQ(packet.intensities[0], 77.0F);
}

TEST(PacketHandlerMech, ValidatesPacketChannelIndex) {
    pkt_hdl_Mech packet(make_packet(2185));

    EXPECT_EQ(packet.point_index(114), 2299);
    EXPECT_THROW(packet.point_index(115), std::out_of_range);
}

TEST(PacketHandlerMech, MapsNoObjectDistanceToInfinity) {
    auto raw = make_packet();
    write_u32_le(raw.get() + 16, std::numeric_limits<uint32_t>::max());

    pkt_hdl_Mech packet(std::move(raw));

    EXPECT_TRUE(std::isinf(packet.ranges[0]));
}

TEST(PacketHandlerMech, RejectsUnsupportedVersion) {
    auto raw = make_packet();
    raw[0]   = 0x67;

    EXPECT_THROW(pkt_hdl_Mech packet(std::move(raw)), std::runtime_error);
}

TEST(PacketHandlerMech, RejectsMisalignedEncoderIndex) {
    EXPECT_THROW(pkt_hdl_Mech packet(make_packet(116)), std::runtime_error);
}

TEST(FullScanAssembler, CompletesOnlyAfterAllUniquePacketPositions) {
    dephan_ros::FullScanAssembler assembler;

    for (size_t index = 0; index < assembler.PACKETS_PER_REV; ++index) {
        const uint16_t encoder = static_cast<uint16_t>(
            (assembler.PACKETS_PER_REV - index - 1) * pkt_hdl_Mech::CHANNELS
        );
        pkt_hdl_Mech packet(make_packet(7, encoder, encoder + 1000U));
        EXPECT_EQ(
            assembler.add_packet(packet), index + 1 == assembler.PACKETS_PER_REV
        );
    }

    ASSERT_TRUE(assembler.complete());
    EXPECT_EQ(assembler.packet_count(), assembler.PACKETS_PER_REV);
    EXPECT_EQ(assembler.rotation_counter(), 7);
    EXPECT_FLOAT_EQ(assembler.ranges_mm()[0], 1000.0F);
    EXPECT_FLOAT_EQ(assembler.ranges_mm()[2185], 3185.0F);
}

TEST(FullScanAssembler, IgnoresDuplicatesAndDropsIncompleteRevolution) {
    dephan_ros::FullScanAssembler assembler;
    pkt_hdl_Mech first(make_packet(10, 0, 1000));
    pkt_hdl_Mech duplicate(make_packet(10, 0, 2000));
    pkt_hdl_Mech next_rotation(make_packet(11, 115, 3000));
    pkt_hdl_Mech stale(make_packet(10, 230, 4000));

    EXPECT_FALSE(assembler.add_packet(first));
    EXPECT_FALSE(assembler.add_packet(duplicate));
    EXPECT_EQ(assembler.packet_count(), 1U);
    EXPECT_FALSE(assembler.add_packet(next_rotation));
    EXPECT_EQ(assembler.discarded_revolutions(), 1U);
    EXPECT_EQ(assembler.rotation_counter(), 11);
    EXPECT_FALSE(assembler.add_packet(stale));
    EXPECT_EQ(assembler.rotation_counter(), 11);
    EXPECT_EQ(assembler.packet_count(), 1U);
}

TEST(FullScanAssembler, StartsCleanlyAfterDeviceReboot) {
    using namespace std::chrono;
    dephan_ros::FullScanAssembler assembler;
    const auto t0 = dephan_ros::FullScanAssembler::Clock::time_point{};
    EXPECT_FALSE(
        assembler.add_packet(pkt_hdl_Mech(make_packet(1000, 0, 5000)), 0, t0)
    );
    for (size_t i = 0; i < assembler.PACKETS_PER_REV; ++i) {
        const auto encoder = static_cast<uint16_t>(i * pkt_hdl_Mech::CHANNELS);
        EXPECT_EQ(
            assembler.add_packet(
                pkt_hdl_Mech(make_packet(1, encoder, 1000)), 0,
                t0 + seconds(3) + milliseconds(5 * i)
            ),
            i + 1 == assembler.PACKETS_PER_REV
        );
    }
    EXPECT_EQ(assembler.rotation_counter(), 1);
    EXPECT_EQ(assembler.discarded_revolutions(), 1U);
    EXPECT_FLOAT_EQ(assembler.ranges_mm()[0], 1000.0F);
    EXPECT_FLOAT_EQ(assembler.ranges_mm()[115], 1000.0F);
}

TEST(FullScanAssembler, ContinuousStalePacketsCannotBlockRecovery) {
    using namespace std::chrono;
    dephan_ros::FullScanAssembler assembler;
    const auto t0 = dephan_ros::FullScanAssembler::Clock::time_point{};
    assembler.add_packet(pkt_hdl_Mech(make_packet(1000, 0, 5000)), 0, t0);
    for (int i = 1; i < 5; ++i) {
        assembler.add_packet(
            pkt_hdl_Mech(make_packet(1, 115 * i, 1000)), 0,
            t0 + milliseconds(50 * i)
        );
        EXPECT_EQ(assembler.rotation_counter(), 1000);
    }
    assembler.add_packet(
        pkt_hdl_Mech(make_packet(2, 0, 1000)), 0, t0 + milliseconds(260)
    );
    EXPECT_EQ(assembler.rotation_counter(), 2);
    EXPECT_EQ(assembler.packet_count(), 1U);
    EXPECT_EQ(assembler.discarded_revolutions(), 1U);
}

TEST(FullScanAssembler, ResetsPartialDataOnReconnectOrPcapRewind) {
    dephan_ros::FullScanAssembler assembler;
    assembler.add_packet(pkt_hdl_Mech(make_packet(9, 0, 5000)));
    assembler.reset();
    EXPECT_FALSE(assembler.complete());
    EXPECT_EQ(assembler.packet_count(), 0U);
    for (size_t i = 1; i < assembler.PACKETS_PER_REV; ++i) {
        const auto encoder = static_cast<uint16_t>(i * pkt_hdl_Mech::CHANNELS);
        EXPECT_FALSE(
            assembler.add_packet(pkt_hdl_Mech(make_packet(9, encoder, 1000)))
        );
    }
    EXPECT_TRUE(assembler.add_packet(pkt_hdl_Mech(make_packet(9, 0, 1000))));
    EXPECT_FLOAT_EQ(assembler.ranges_mm()[0], 1000.0F);
    assembler.reset();
    EXPECT_EQ(assembler.discarded_revolutions(), 1U);
}

TEST(FullScanAssembler, HandlesCounterWrapAndDoesNotRepublishDuplicates) {
    dephan_ros::FullScanAssembler assembler;
    assembler.add_packet(pkt_hdl_Mech(make_packet(65535, 0, 5000)));
    for (size_t i = 0; i < assembler.PACKETS_PER_REV; ++i) {
        const auto encoder = static_cast<uint16_t>(i * pkt_hdl_Mech::CHANNELS);
        EXPECT_EQ(
            assembler.add_packet(pkt_hdl_Mech(make_packet(0, encoder, 1000))),
            i + 1 == assembler.PACKETS_PER_REV
        );
    }
    EXPECT_FALSE(
        assembler.add_packet(pkt_hdl_Mech(make_packet(65535, 115, 5000)))
    );
    EXPECT_FALSE(assembler.add_packet(pkt_hdl_Mech(make_packet(0, 0, 5000))));
    EXPECT_TRUE(assembler.complete());
    EXPECT_EQ(assembler.rotation_counter(), 0);
    EXPECT_EQ(assembler.discarded_revolutions(), 1U);
    EXPECT_FLOAT_EQ(assembler.ranges_mm()[0], 1000.0F);
}

TEST(ScanGeometry, PacketAnglesFollowTheSameAxesAsFullScans) {
    const double quarter_turn = std::acos(-1.0) / 2.0;
    const auto full = dephan_ros::scan_geometry(0.0, 10, 0, 2300);
    EXPECT_FLOAT_EQ(full.angle_min, 0.0F);
    EXPECT_GT(full.angle_increment, 0.0F);
    for (size_t quadrant = 0; quadrant < 4; ++quadrant) {
        const auto first = quadrant * 575;
        const auto packet = dephan_ros::scan_geometry(0.0, 10, first, 115);
        EXPECT_NEAR(packet.angle_min, quadrant * quarter_turn, 1e-6);
        EXPECT_FLOAT_EQ(packet.angle_min, first * full.angle_increment);
    }
    const auto last = dephan_ros::scan_geometry(0.0, 10, 2185, 115);
    EXPECT_FLOAT_EQ(last.angle_max, full.angle_max);
    EXPECT_NEAR(full.angle_max, 4 * quarter_turn - full.angle_increment, 1e-6);
}

TEST(ScanGeometry, UsesLastRayAndConsistentPointTiming) {
    const auto full   = dephan_ros::scan_geometry(1.0, 10, 0, 2300);
    const auto single = dephan_ros::scan_geometry(1.0, 10, 2185, 115);
    EXPECT_FLOAT_EQ(full.angle_min, 1.0F);
    EXPECT_FLOAT_EQ(
        full.angle_max, full.angle_min + 2299 * full.angle_increment
    );
    EXPECT_FLOAT_EQ(single.angle_max, full.angle_max);
    EXPECT_FLOAT_EQ(full.scan_time, 0.1F);
    EXPECT_FLOAT_EQ(single.scan_time, 0.005F);
    EXPECT_FLOAT_EQ(single.time_increment, full.time_increment);
    EXPECT_FLOAT_EQ(full.time_increment, 0.1F / 2300);
    EXPECT_FLOAT_EQ(dephan_ros::scan_geometry(0.0, 0, 0, 2300).scan_time, 0.1F);
}

TEST(ScanGeometry, AnchorsFirstRayToHostTimeWhenPacketsAreReordered) {
    dephan_ros::FullScanAssembler assembler;
    const pkt_hdl_Mech second(make_packet(1, 115, 1000));
    // HZ=10, 2300 rays. The 230th ray is acquired 229/23000 s after ENC=0.
    const int64_t received_ns = 1000000000;
    EXPECT_EQ(
        dephan_ros::first_ray_stamp_ns(received_ns, second, false), 995043478
    );
    EXPECT_EQ(dephan_ros::first_ray_stamp_ns(0, second, true), 0);
    assembler.add_packet(second, received_ns);
    assembler.add_packet(
        pkt_hdl_Mech(make_packet(1, 0, 1000)), received_ns + 5000000
    );
    EXPECT_EQ(assembler.first_ray_ns(), 990043478);
    EXPECT_EQ(assembler.timestamp_seconds(), 42U);
}
