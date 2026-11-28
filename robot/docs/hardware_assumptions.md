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
