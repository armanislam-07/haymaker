#include "robot/adapters/px4_sitl.hpp"

#include <chrono>
#include <cmath>
#include <iostream>
#include <string_view>
#include <thread>

namespace {
using namespace robot;
using namespace std::chrono_literals;

class SteadyClock final : public IClock {
public:
    Milliseconds now() const noexcept override
    {
        return std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - start_).count();
    }

private:
    std::chrono::steady_clock::time_point start_{std::chrono::steady_clock::now()};
};

int run(std::string_view scenario)
{
    SteadyClock clock;
    Px4SitlFlightControl flight{clock};
    std::optional<double> ground_altitude;
    std::optional<Milliseconds> prime_started;
    std::uint64_t sequence = 0;
    bool ready_reported = false;
    bool airborne = false;

    while (clock.now() < 40000) {
        flight.poll();
        const auto status = flight.status();
        const auto position = flight.local_position();
        const auto now = clock.now();
        if (status.connected && position) {
            if (scenario == "probe") {
                std::cout << "PX4 heartbeat and local position received\n";
                return 0;
            }
            if (!ground_altitude && status.landed) {
                ground_altitude = position->position_enu_m.z;
            }
            if (sequence == 0 && status.mode != FlightMode::offboard) {
                if (flight.prime() == CommandResult::accepted) {
                    if (!prime_started) {
                        prime_started = now;
                    } else if (!ready_reported && now - *prime_started >= 1200) {
                        std::cout << "prime ready\n" << std::flush;
                        ready_reported = true;
                    }
                } else {
                    prime_started.reset();
                }
            }
            if (ground_altitude && airborne && status.landed && scenario == "land" &&
                std::abs(position->position_enu_m.z - *ground_altitude) < 0.2) {
                std::cout << "simulated landing confirmed\n";
                return 0;
            }
            if (ground_altitude && ready_reported && status.mode == FlightMode::offboard) {
                const double height = position->position_enu_m.z - *ground_altitude;
                if (!airborne && height >= 0.8) {
                    airborne = true;
                    std::cout << "airborne\n" << std::flush;
                }
                if (!airborne || scenario != "loss") {
                    // PX4 v1.16.0 requires commanded descent >= 1.1 * LNDMC_Z_VEL_MAX
                    // to recognize ground contact in climb-rate control (default 0.25 m/s).
                    const double vertical = !airborne ? 0.4 : scenario == "land" ? -0.35 : 0;
                    if (flight.submit({{0, 0, vertical}, 0, ++sequence, now + 100}) !=
                        CommandResult::accepted) {
                        std::cerr << "setpoint dispatch rejected\n";
                        return 1;
                    }
                }
            } else if (airborne) {
                if (scenario == "loss" || (scenario == "override" && status.mode == FlightMode::manual)) {
                    if (flight.submit({{}, 0, sequence + 1, now + 100}) == CommandResult::accepted) {
                        std::cerr << "adapter sent after Offboard exit\n";
                        return 1;
                    }
                    std::cout << "Offboard exit confirmed\n";
                    return 0;
                }
            }
        }
        std::this_thread::sleep_for(50ms);
    }
    std::cerr << "SITL fixture timed out in " << scenario << '\n';
    return 1;
}

}  // namespace

int main(int argc, char** argv)
{
    const std::string_view scenario = argc == 2 ? argv[1] : "probe";
    if (argc > 2 || (scenario != "probe" && scenario != "loss" &&
                      scenario != "override" && scenario != "land")) {
        std::cerr << "usage: robot_px4_fixture [probe|loss|override|land]\n";
        return 2;
    }
    try {
        return run(scenario);
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
