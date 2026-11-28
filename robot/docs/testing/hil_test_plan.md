# HIL test plan

**PROPOSED.** Physical execution is **BLOCKED** pending hardware and approved procedures.
Use a bench fixture with motor power physically disconnected. Confirm manual override and
independent emergency stop before inserting faults. Log firmware, transport, software revisions,
fixture wiring, clock synchronization and test configuration.

| Case | Evidence and pass condition |
| --- | --- |
| Link latency and cadence | Capture send, receive and acknowledgment times and gaps. Compare latency and setpoint rate against verified firmware requirements and the configured budget. |
| Navigation and LiDAR timing | Record tick runtime, missed deadlines, LiDAR capture age and map age under load. Compare against agreed deadlines and confirm expiry transitions. |
| Sensor and pose loss | Disconnect the simulated feed and make localization stale. Verify setpoint veto and expected fallback. |
| Obstacle encounter | Inject an obstacle in the active corridor. Verify expiry, braking and valid detour or abort in the simulator. |
| Jetson communication loss | Interrupt the offboard stream and check the autopilot enters the configured independent failsafe. |
| Return and landing | Verify healthy return and confirmed landing in the simulator. Repeat with an obstructed return route and check alternate behavior. |
| Manual override | Confirm mode takeover preempts autonomy and that setpoint streaming does not regain control without authorization. |

Numeric thresholds require version-specific protocol evidence and measured hardware budgets.
Any motor-powered test requires a separately approved and secured test procedure.
