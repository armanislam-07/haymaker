# Hardware assumptions register

**ASSUMED for simulation.** Use synthetic property geometry, a fixed inspection altitude,
time-stepped point-mass dynamics and synthetic sensor ranges, latencies, limits and faults.
Each fixture will record its numeric settings and seed if it uses randomness.

**BLOCKED for hardware.** Record the selected Jetson module, carrier, JetPack and Linux
versions, thermal solution, power and throttle behavior. Confirm flight controller,
firmware, offboard transport and measured latency, jitter and throughput. Measure assembled
mass and centre of gravity, motor/prop thrust, braking and climb limits, wind envelope,
battery capacity under load and usable flight time. Measure LiDAR field of view, range,
precision, sample frequency, timestamp accuracy, extrinsics, blind zones and driver behavior.
Select and measure localization availability, latency, drift and accuracy near buildings,
including GPS-denied conditions. These values determine clearance, stopping envelope,
control deadlines and return reserve. No hardware measurements have been collected.

## Milestone 2 fixture

**ASSUMED for simulation.** The reference fixture uses a 100 ms step, a 0.5 s
velocity response time constant, 2 m/s² maximum commanded acceleration,
3 m/s maximum commanded speed, and 1 rad/s maximum yaw rate. Battery is
reported as full for the lifetime of the simulation. No random inputs are used.

**ASSUMED for Milestone 4 simulation.** The closed-loop test runs at 20 ms,
uses a 0.12 s vehicle response constant, and tracks references limited to
0.8 m/s, 1 m/s² and 3 m/s³. The 0.025 m and 0.025 m/s arrival tolerances are
fixture acceptance criteria.

**ASSUMED for Milestone 5 simulation.** The reference LiDAR fixture uses a
0.25 m inspection half-band, a 0.05–10 m synthetic return range, a 30 ms
scan age limit and exact pose timestamp matching. The free-space prior is
synthetic. Actual beam coverage, pose association error and clearing policy
require sensor and environment evidence.

**ASSUMED for Milestone 7 simulation.** The property fixture uses 1 m cells,
0.1 m horizontal clearance and a 1 m inspection plane. LiDAR reports scripted
point returns from known obstacle centers without range noise or occlusion.
The simulator uses a single 20 ms clock, synthetic battery and link faults,
and an explicit geofence estimate fault. No random seed is needed.
