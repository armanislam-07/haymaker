#include "robot/adapters/px4_sitl.hpp"

#include "support/mock_flight_control.hpp"

#include <common/mavlink.h>
#include <gtest/gtest.h>

#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <thread>
#include <limits>
#include <stdexcept>

namespace robot {
namespace {

class UdpPeer {
public:
    UdpPeer()
    {
        fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        socklen_t size = sizeof(address);
        if (fd_ < 0 || ::bind(fd_, reinterpret_cast<const sockaddr*>(&address), size) < 0 ||
            ::getsockname(fd_, reinterpret_cast<sockaddr*>(&address), &size) < 0) {
            if (fd_ >= 0) {
                ::close(fd_);
            }
            throw std::runtime_error("test UDP setup failed");
        }
        port = ntohs(address.sin_port);
    }

    UdpPeer(const UdpPeer&) = delete;
    UdpPeer& operator=(const UdpPeer&) = delete;
    ~UdpPeer() { ::close(fd_); }

    bool send(const mavlink_message_t& packet, bool corrupt = false) const
    {
        std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> raw{};
        const auto length = mavlink_msg_to_send_buffer(raw.data(), &packet);
        if (corrupt) {
            raw[length - 1] ^= 1;
        }
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        address.sin_port = htons(destination);
        return ::sendto(fd_, raw.data(), length, 0, reinterpret_cast<const sockaddr*>(&address),
                        sizeof(address)) == length;
    }

    std::optional<mavlink_message_t> receive(int timeout = 100) const
    {
        pollfd ready{fd_, POLLIN, 0};
        if (::poll(&ready, 1, timeout) != 1) {
            return std::nullopt;
        }
        std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> raw{};
        const auto length = ::recv(fd_, raw.data(), raw.size(), 0);
        mavlink_message_t pending{};
        mavlink_status_t parser{};
        mavlink_message_t message{};
        mavlink_status_t status{};
        for (ssize_t i = 0; i < length; ++i) {
            if (mavlink_frame_char_buffer(&pending, &parser, raw[i], &message, &status) ==
                MAVLINK_FRAMING_OK) {
                return message;
            }
        }
        return std::nullopt;
    }

    std::uint16_t port{};
    std::uint16_t destination{};

private:
    int fd_{-1};
};

std::uint16_t free_port() { return UdpPeer{}.port; }

class Px4Transport : public ::testing::Test {
protected:
    void pump()
    {
        // macOS can deliver loopback datagrams asynchronously.
        for (int i = 0; i < 10; ++i) {
            ASSERT_TRUE(adapter.poll());
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }

    void heartbeat(std::uint32_t main_mode, std::uint8_t system = 1,
                   bool corrupt = false, std::uint8_t state = MAV_STATE_ACTIVE)
    {
        mavlink_message_t msg{};
        mavlink_msg_heartbeat_pack_status(system, 1, &encoder, &msg, MAV_TYPE_QUADROTOR,
            MAV_AUTOPILOT_PX4, MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, main_mode << 16U, state);
        ASSERT_TRUE(peer.send(msg, corrupt));
        pump();
    }

    void landed()
    {
        mavlink_message_t msg{};
        mavlink_msg_extended_sys_state_pack_status(1, 1, &encoder, &msg, 0, MAV_LANDED_STATE_ON_GROUND);
        ASSERT_TRUE(peer.send(msg));
        pump();
    }

    test::ManualClock clock;
    UdpPeer peer;
    Px4SitlConfig config{free_port(), peer.port, 1, 2000, 200, 2};
    Px4SitlFlightControl adapter{clock, config};
    mavlink_status_t encoder{};

    void SetUp() override { peer.destination = config.local_port; }
};

TEST_F(Px4Transport, ConvertsEnuVelocityAndYawToNedOnWire)
{
    heartbeat(6);
    ASSERT_EQ(adapter.submit({{1, -0.5, 0.25}, 0, 1, 100}), CommandResult::accepted);
    const auto message = peer.receive();
    ASSERT_TRUE(message);
    ASSERT_EQ(message->msgid, MAVLINK_MSG_ID_SET_POSITION_TARGET_LOCAL_NED);
    mavlink_set_position_target_local_ned_t setpoint{};
    mavlink_msg_set_position_target_local_ned_decode(&*message, &setpoint);
    EXPECT_EQ(setpoint.target_system, 1);
    EXPECT_EQ(setpoint.target_component, 1);
    EXPECT_EQ(setpoint.coordinate_frame, MAV_FRAME_LOCAL_NED);
    EXPECT_EQ(setpoint.type_mask, 0x09c7);
    EXPECT_FLOAT_EQ(setpoint.vx, -0.5F);
    EXPECT_FLOAT_EQ(setpoint.vy, 1);
    EXPECT_FLOAT_EQ(setpoint.vz, -0.25F);
    EXPECT_NEAR(setpoint.yaw, 1.57079632679, 1e-6);
}

TEST_F(Px4Transport, RejectsForeignAndCorruptHeartbeats)
{
    heartbeat(6, 2);
    EXPECT_FALSE(adapter.status().connected);
    heartbeat(6, 1, true);
    EXPECT_FALSE(adapter.status().connected);
    heartbeat(6);
    EXPECT_TRUE(adapter.status().connected);
    EXPECT_EQ(adapter.status().mode, FlightMode::offboard);
}

TEST_F(Px4Transport, PrimeIsGroundOnlyAndNeverResumesAfterManualOverride)
{
    heartbeat(3);
    EXPECT_EQ(adapter.prime(), CommandResult::rejected);
    landed();
    ASSERT_TRUE(adapter.status().landed);
    ASSERT_EQ(adapter.prime(), CommandResult::accepted);
    const auto prime = peer.receive();
    ASSERT_TRUE(prime);
    EXPECT_EQ(mavlink_msg_set_position_target_local_ned_get_type_mask(&*prime), 0x0dc7);
    EXPECT_FLOAT_EQ(mavlink_msg_set_position_target_local_ned_get_vz(&*prime), 0);
    heartbeat(6);
    ASSERT_EQ(adapter.submit({{}, 0, 1, 100}), CommandResult::accepted);
    ASSERT_TRUE(peer.receive());
    heartbeat(3);
    EXPECT_EQ(adapter.status().mode, FlightMode::manual);
    EXPECT_EQ(adapter.prime(), CommandResult::rejected);
    heartbeat(6);
    EXPECT_EQ(adapter.submit({{}, 0, 2, 100}), CommandResult::rejected);
    EXPECT_FALSE(peer.receive(0));
}

TEST_F(Px4Transport, EmergencyStateVetoesOffboardAndDuplicateSequenceIsRejected)
{
    heartbeat(6);
    ASSERT_EQ(adapter.submit({{}, 0, 1, 100}), CommandResult::accepted);
    ASSERT_TRUE(peer.receive());
    EXPECT_EQ(adapter.submit({{}, 0, 1, 100}), CommandResult::rejected);
    heartbeat(6, 1, false, MAV_STATE_EMERGENCY);
    EXPECT_EQ(adapter.status().mode, FlightMode::failsafe);
    EXPECT_EQ(adapter.submit({{}, 0, 2, 100}), CommandResult::rejected);
    EXPECT_FALSE(peer.receive(0));
}

TEST_F(Px4Transport, FreshSetpointsMaintainCadenceAndGapRevokesWithoutReplay)
{
    heartbeat(6);
    for (std::uint64_t i = 1; i <= 10; ++i) {
        clock.time += 50;
        ASSERT_EQ(adapter.submit({{}, 0, i, clock.time + 100}), CommandResult::accepted);
        const auto packet = peer.receive();
        ASSERT_TRUE(packet);
        EXPECT_EQ(mavlink_msg_set_position_target_local_ned_get_time_boot_ms(&*packet), i * 50);
    }
    clock.time += 201;
    EXPECT_FALSE(peer.receive(0));
    EXPECT_EQ(adapter.submit({{}, 0, 11, clock.time + 100}), CommandResult::timed_out);
    EXPECT_EQ(adapter.submit({{}, 0, 12, clock.time + 100}), CommandResult::rejected);
    EXPECT_FALSE(peer.receive(0));
}

TEST_F(Px4Transport, FailsClosedForStaleHeartbeatAndInvalidCommands)
{
    heartbeat(6);
    EXPECT_EQ(adapter.submit({{}, 0, 1, 0}), CommandResult::rejected);
    EXPECT_EQ(adapter.submit({{3, 0, 0}, 0, 1, 100}), CommandResult::rejected);
    EXPECT_EQ(adapter.submit({{}, std::numeric_limits<double>::infinity(), 1, 100}),
              CommandResult::rejected);
    EXPECT_FALSE(peer.receive(0));
    clock.time = 2001;
    EXPECT_FALSE(adapter.status().connected);
    EXPECT_EQ(adapter.submit({{}, 0, 1, 2100}), CommandResult::disconnected);
    heartbeat(6);
    EXPECT_EQ(adapter.submit({{}, 0, 1, 2100}), CommandResult::rejected);
}

TEST_F(Px4Transport, UsesIndependentTelemetryFreshnessAndDecodesPosition)
{
    heartbeat(6);
    landed();
    mavlink_message_t message{};
    mavlink_local_position_ned_t position{};
    position.x = 3;
    position.y = -2;
    position.z = -1;
    position.vz = -0.5;
    mavlink_msg_local_position_ned_encode_status(1, 1, &encoder, &message, &position);
    ASSERT_TRUE(peer.send(message));
    mavlink_battery_status_t battery{};
    battery.battery_remaining = 80;
    mavlink_msg_battery_status_encode_status(1, 1, &encoder, &message, &battery);
    ASSERT_TRUE(peer.send(message));
    pump();
    const auto enu = adapter.local_position();
    ASSERT_TRUE(enu);
    EXPECT_DOUBLE_EQ(enu->position_enu_m.x, -2);
    EXPECT_DOUBLE_EQ(enu->position_enu_m.y, 3);
    EXPECT_DOUBLE_EQ(enu->position_enu_m.z, 1);
    EXPECT_DOUBLE_EQ(enu->velocity_enu_mps.z, 0.5);
    EXPECT_EQ(adapter.status().battery_fraction, 0.8);
    clock.time = 1500;
    heartbeat(6);
    clock.time = 2001;
    EXPECT_TRUE(adapter.status().connected);
    EXPECT_FALSE(adapter.status().landed);
    EXPECT_FALSE(adapter.status().battery_fraction);
    EXPECT_FALSE(adapter.local_position());
}

}  // namespace
}  // namespace robot
