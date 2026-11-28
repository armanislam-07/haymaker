#include "robot/adapters/px4_sitl.hpp"

#include <common/mavlink.h>

#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#include <fcntl.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <system_error>

namespace robot {
namespace {

constexpr auto autopilot_component = MAV_COMP_ID_AUTOPILOT1;
constexpr std::uint8_t sender_system = 245;
constexpr auto sender_component = MAV_COMP_ID_ONBOARD_COMPUTER;
constexpr double pi = 3.14159265358979323846;
constexpr std::uint16_t velocity_mask = POSITION_TARGET_TYPEMASK_X_IGNORE |
    POSITION_TARGET_TYPEMASK_Y_IGNORE | POSITION_TARGET_TYPEMASK_Z_IGNORE |
    POSITION_TARGET_TYPEMASK_AX_IGNORE | POSITION_TARGET_TYPEMASK_AY_IGNORE |
    POSITION_TARGET_TYPEMASK_AZ_IGNORE | POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE;

sockaddr_in loopback(std::uint16_t port)
{
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(port);
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    return address;
}

FlightMode flight_mode(const mavlink_heartbeat_t& heartbeat)
{
    if (heartbeat.system_status == MAV_STATE_CRITICAL || heartbeat.system_status == MAV_STATE_EMERGENCY ||
        heartbeat.system_status == MAV_STATE_FLIGHT_TERMINATION) {
        return FlightMode::failsafe;
    }
    if ((heartbeat.base_mode & MAV_MODE_FLAG_CUSTOM_MODE_ENABLED) == 0) {
        return FlightMode::standby;
    }
    // PX4 v1.16.0 px4_custom_mode.h places main_mode in bits 16–23.
    switch ((heartbeat.custom_mode >> 16U) & 0xffU) {
    case 6: return FlightMode::offboard;
    case 1: case 2: case 3: case 5: case 7: case 8: return FlightMode::manual;
    case 10: return FlightMode::failsafe;
    default: return FlightMode::standby;
    }
}

}  // namespace

class Px4SitlFlightControl::Link {
public:
    Link(const IClock& clock_in, Px4SitlConfig configuration) : clock(clock_in), config(configuration)
    {
        if (config.local_port == 0 || config.peer_port == 0 || config.local_port == config.peer_port ||
            config.system_id == 0 || config.system_id == sender_system || config.telemetry_age == 0 ||
            config.stream_gap == 0 || config.stream_gap >= 500 || !std::isfinite(config.max_speed_mps) ||
            config.max_speed_mps <= 0 || config.max_speed_mps > std::numeric_limits<float>::max()) {
            throw std::invalid_argument("invalid PX4 SITL configuration");
        }
        fd = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (fd < 0) {
            throw std::system_error(errno, std::generic_category(), "PX4 SITL socket");
        }
        const auto local = loopback(config.local_port);
        const auto peer = loopback(config.peer_port);
        if (::fcntl(fd, F_SETFL, O_NONBLOCK) < 0 ||
            ::bind(fd, reinterpret_cast<const sockaddr*>(&local), sizeof(local)) < 0 ||
            ::connect(fd, reinterpret_cast<const sockaddr*>(&peer), sizeof(peer)) < 0) {
            const auto error = errno;
            ::close(fd);
            throw std::system_error(error, std::generic_category(), "PX4 SITL loopback setup");
        }
    }

    ~Link() { ::close(fd); }

    bool fresh(std::optional<Milliseconds> time) const noexcept
    {
        const auto now = clock.now();
        return time && *time <= now && now - *time <= config.telemetry_age;
    }

    FlightStatus report() const noexcept
    {
        if (!fresh(heartbeat_at)) {
            return {};
        }
        auto oldest = *heartbeat_at;
        if (fresh(landed_at)) {
            oldest = std::min(oldest, *landed_at);
        }
        const auto remaining = fresh(battery_at) ? battery : std::nullopt;
        if (remaining) {
            oldest = std::min(oldest, *battery_at);
        }
        return {oldest, mode, true, fresh(landed_at) && landed, remaining};
    }

    void receive(const mavlink_message_t& packet) noexcept
    {
        if (packet.sysid != config.system_id || packet.compid != autopilot_component) {
            return;
        }
        const auto now = clock.now();
        switch (packet.msgid) {
        case MAVLINK_MSG_ID_HEARTBEAT: {
            mavlink_heartbeat_t heartbeat{};
            mavlink_msg_heartbeat_decode(&packet, &heartbeat);
            if (heartbeat.autopilot != MAV_AUTOPILOT_PX4 || heartbeat.type != MAV_TYPE_QUADROTOR) {
                return;
            }
            const auto observed = flight_mode(heartbeat);
            if (mode == FlightMode::offboard &&
                (observed != FlightMode::offboard || !fresh(heartbeat_at))) {
                revoked = true;
            }
            mode = observed;
            heartbeat_at = now;
            break;
        }
        case MAVLINK_MSG_ID_EXTENDED_SYS_STATE:
            landed = mavlink_msg_extended_sys_state_get_landed_state(&packet) == MAV_LANDED_STATE_ON_GROUND;
            landed_at = now;
            break;
        case MAVLINK_MSG_ID_BATTERY_STATUS: {
            if (mavlink_msg_battery_status_get_id(&packet) != 0) {
                break;
            }
            const auto percent = mavlink_msg_battery_status_get_battery_remaining(&packet);
            battery = percent >= 0 && percent <= 100 ? std::optional<double>{percent / 100.0}
                                                    : std::nullopt;
            battery_at = now;
            break;
        }
        case MAVLINK_MSG_ID_LOCAL_POSITION_NED: {
            mavlink_local_position_ned_t point{};
            mavlink_msg_local_position_ned_decode(&packet, &point);
            if (!(std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z) &&
                  std::isfinite(point.vx) && std::isfinite(point.vy) && std::isfinite(point.vz))) {
                position.reset();
                break;
            }
            position = Px4LocalPosition{now, {point.y, point.x, -point.z},
                                             {point.vy, point.vx, -point.vz}};
            break;
        }
        default: break;
        }
    }

    bool poll() noexcept
    {
        std::array<std::uint8_t, 4096> bytes{};
        for (int i = 0; i != 128; ++i) {
            const auto count = ::recv(fd, bytes.data(), bytes.size(), 0);
            if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
                return true;
            }
            if (count < 0) {
                break;
            }
            mavlink_message_t pending{};
            mavlink_status_t parsing{};
            for (ssize_t j = 0; j < count; ++j) {
                mavlink_message_t packet{};
                mavlink_status_t result{};
                if (mavlink_frame_char_buffer(&pending, &parsing, bytes[j], &packet, &result) ==
                    MAVLINK_FRAMING_OK) {
                    receive(packet);
                }
            }
        }
        // A read error or sustained backlog makes receipt-based freshness unreliable.
        revoked |= mode == FlightMode::offboard;
        heartbeat_at.reset();
        landed_at.reset();
        battery_at.reset();
        position.reset();
        return false;
    }

    CommandResult send(Vector3 velocity, double yaw, std::uint16_t mask) noexcept
    {
        mavlink_message_t packet{};
        mavlink_msg_set_position_target_local_ned_pack_status(sender_system, sender_component,
            &encoder, &packet, static_cast<std::uint32_t>(clock.now()), config.system_id,
            autopilot_component, MAV_FRAME_LOCAL_NED, mask, 0, 0, 0,
            static_cast<float>(velocity.y), static_cast<float>(velocity.x),
            static_cast<float>(-velocity.z), 0, 0, 0, static_cast<float>(yaw), 0);
        std::array<std::uint8_t, MAVLINK_MAX_PACKET_LEN> bytes{};
        const auto size = mavlink_msg_to_send_buffer(bytes.data(), &packet);
        const auto sent = ::send(fd, bytes.data(), size, 0);
        if (sent == size) {
            return CommandResult::accepted;
        }
        revoked |= mode == FlightMode::offboard;
        return sent < 0 && (errno == EAGAIN || errno == EWOULDBLOCK) ? CommandResult::timed_out
                                                      : CommandResult::disconnected;
    }

    const IClock& clock;
    Px4SitlConfig config;
    int fd{-1};
    mavlink_status_t encoder{};
    std::optional<Milliseconds> heartbeat_at;
    std::optional<Milliseconds> landed_at;
    std::optional<Milliseconds> battery_at;
    std::optional<Milliseconds> last_motion;
    std::optional<double> battery;
    std::optional<Px4LocalPosition> position;
    FlightMode mode{FlightMode::standby};
    bool landed{};
    bool revoked{};
    std::uint64_t last_sequence{};
};

Px4SitlFlightControl::Px4SitlFlightControl(const IClock& clock, Px4SitlConfig config)
    : link_(std::make_unique<Link>(clock, config)) {}
Px4SitlFlightControl::~Px4SitlFlightControl() = default;
bool Px4SitlFlightControl::poll() noexcept { return link_->poll(); }
FlightStatus Px4SitlFlightControl::status() const noexcept { return link_->report(); }

std::optional<Px4LocalPosition> Px4SitlFlightControl::local_position() const noexcept
{
    if (!link_->position || !link_->fresh(link_->position->received_at)) {
        return std::nullopt;
    }
    return link_->position;
}

CommandResult Px4SitlFlightControl::prime() noexcept
{
    const auto telemetry = status();
    if (!telemetry.connected) {
        return CommandResult::disconnected;
    }
    if (link_->revoked || !telemetry.landed || telemetry.mode == FlightMode::offboard ||
        telemetry.mode == FlightMode::failsafe) {
        return CommandResult::rejected;
    }
    return link_->send({}, 0, velocity_mask | POSITION_TARGET_TYPEMASK_YAW_IGNORE);
}

CommandResult Px4SitlFlightControl::submit(const VelocitySetpoint& command) noexcept
{
    const auto now = link_->clock.now();
    const auto telemetry = status();
    if (!telemetry.connected) {
        link_->revoked |= link_->mode == FlightMode::offboard;
        return CommandResult::disconnected;
    }
    if (link_->revoked || telemetry.mode != FlightMode::offboard) {
        return CommandResult::rejected;
    }
    if (link_->last_motion && (now < *link_->last_motion ||
                              now - *link_->last_motion > link_->config.stream_gap)) {
        link_->revoked = true;
        return CommandResult::timed_out;
    }
    const auto velocity = command.velocity_enu_mps;
    const auto speed = std::hypot(velocity.x, velocity.y, velocity.z);
    if (command.sequence == 0 || command.sequence <= link_->last_sequence ||
        command.expires_at <= now || !std::isfinite(speed) ||
        speed > link_->config.max_speed_mps || !std::isfinite(command.yaw_enu_rad)) {
        return CommandResult::rejected;
    }
    const auto yaw = std::remainder(pi / 2 - std::remainder(command.yaw_enu_rad, 2 * pi), 2 * pi);
    const auto result = link_->send(velocity, yaw, velocity_mask);
    if (result == CommandResult::accepted) {
        link_->last_motion = now;
        link_->last_sequence = command.sequence;
    }
    return result;
}

}  // namespace robot
