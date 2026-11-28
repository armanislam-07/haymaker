# Embedded autonomy requirements

**PROPOSED** requirements with milestones for verification.

| ID | Requirement and acceptance evidence | Milestone |
| --- | --- | --- |
| R1 | Configurable routes, scan points, dwell and recurrence produce deterministic due requests. Invalid requests and repeated triggers are rejected with reasons. | 1, 7 |
| R2 | Mission transitions expose cancellation, completion, fault and recovery outcomes through flight and localization abstractions. | 1, 2 |
| R3 | Geofenced shortest-path search enforces clearance and reports invalid endpoints and unreachable goals. | 3 |
| R4 | Trajectories respect configured speed, acceleration, jerk, altitude, yaw and arrival tolerance. Tracking verifies command and state limits and detects excessive errors or late ticks. | 4 |
| R5 | Validate LiDAR timestamps, frame, finite points and pose association. Map observed space and block motion into stale, occupied or unknown corridors. Test replan success and failure. | 5 |
| R6 | Asynchronous inspection records carry scan and pose provenance with bounded backlog and explicit backpressure. | 6 |
| R7 | Traverse an inspection route, react to an obstacle, submit scans and return home using modeled dynamics. Fault tests verify geofence, localization, sensor, communications, battery and deadlines. | 7 |
| R8 | PX4 adapter sends offboard setpoints and monitors transport and mode state. PX4 retains low-level stabilization and independent failsafes. | 8 |
| R9 | Bench HIL plans specify instrumentation, pass criteria, isolation and manual override. | 9 |

Scope covers embedded autonomy and the scan handoff. AI inference, property classification,
backend and mobile application are outside the embedded deliverable. Deployment target is
NVIDIA Jetson ARM64 Linux. Physical limits and launch authorization depend on measured hardware.
