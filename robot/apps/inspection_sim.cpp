#include "robot/sim/inspection_scenario.hpp"

#include <iostream>

namespace {

class ConsoleScanConsumer final : public robot::IAIScanConsumer {
public:
    void consume(const robot::InspectionScan& scan) override
    {
        std::cout << "scan " << scan.metadata.scan_id << " captured at "
                  << scan.cloud.captured_at << " ms with " << scan.cloud.points_m.size()
                  << " returns\n";
    }
};

}  // namespace

int main()
{
    ConsoleScanConsumer consumer;
    const auto report = robot::sim::run_inspection_scenario(
        robot::sim::default_inspection_route(), consumer);
    if (report.stop != robot::sim::ScenarioStop::completed) {
        std::cerr << "inspection stopped with reason " << static_cast<int>(report.stop) << '\n';
        return 1;
    }
    std::cout << "inspection complete, replans " << report.replans << ", delivered scans "
              << report.scan_stats.delivered << ", landed " << std::boolalpha << report.landed
              << ", minimum horizontal clearance " << report.min_clearance_m << " m\n";
}
