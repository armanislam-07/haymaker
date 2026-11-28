# Embedded autonomy architecture

**PROPOSED.** Milestone 0 supplies the build and smoke test. The modules and algorithms below are design targets.

| Location under robot | Responsibility |
| --- | --- |
| `include/robot/` | Shared value types and abstract interfaces |
| `src/core/` | Mission scheduling, routes, geofence, planning, trajectory, motion control, safety supervision |
| `src/sensors/` | LiDAR validation, pose association, transforms, occupancy updates |
| `src/sim/` | Fixed-step vehicle, simulated localization and LiDAR, scenario fixtures |
| `src/adapters/` | PX4 transport and device-specific sensor drivers |
| `src/services/` | Bounded inspection scan handoff and diagnostic sinks |
| `tests/` | Deterministic unit, regression and scenario tests |

The mission manager validates scheduled requests and turns scan targets into an ordered route. The planner consumes an immutable map revision. It returns a path or a typed failure. Trajectory generation validates the path against configured motion limits. The motion controller follows a time-stamped trajectory and receives health and pose inputs each tick. The safety supervisor can veto mission setpoints. Return home uses the current map and the same route validation as inspection. PX4 owns attitude stabilization, actuation and its independent safety functions.

## Coordinates and timing

Use property-local east, north, up (ENU) in metres, body forward, left, up (FLU), seconds for model time and radians for angles. Positive yaw rotates east toward north. Timestamp samples on a common monotonic clock, with UTC metadata for scan records when a trusted mapping is available. Keep platform axis conversions in the adapter and test each axis and yaw sign. A LiDAR point maps into ENU as `p_world = R_world_body * (R_body_sensor * p_sensor + t_body_sensor) + t_world_body`. Pose association uses capture time and a bounded interpolation window. Include extrinsic calibration identity and coordinate frame in provenance.

## Planning and control

Use 2D four-connected A* at a fixed inspection altitude. Each edge costs one cell width and the heuristic is Manhattan distance times that width. Check start, goal and all traversed cells. Exclude unknown cells and cells outside the geofence. Inflate obstacles and the boundary by clearance accounting for vehicle size, localization uncertainty and tracking margin. Validate the swept trajectory against occupied and unknown space and the geofence. Use a revision and validity horizon to detect stale paths. Replan on corridor invalidation. Represent paths and collision queries in world coordinates so a future 3D planner can share downstream interfaces.

A proposed first trajectory is a quintic time law on each straight segment with zero velocity and acceleration at each corner. For normalized time `s = t/T`, position is `p0 + (p1 - p0) * (10s³ - 15s⁴ + 6s⁵)`. Choose segment duration from the maxima of its speed, acceleration and jerk. Check yaw, altitude and acceptance tolerances along with swept clearance. Use the current measured state when joining a replacement trajectory. Any join that cannot satisfy the limits triggers the safety supervisor.

The initial position outer loop uses `v_cmd = clamp_norm(v_ref + Kp * (p_ref - p_est), v_max)`, with `Kp` in inverse seconds. Limit setpoint slew and monitor position and velocity errors, setpoint age and elapsed tick time. For simulation, use a bounded acceleration point mass with `a = clamp_norm((v_cmd - v) / tau, a_max)`, followed by `v_next = v + a * dt` and `p_next = p + v_next * dt`. Treat vertical motion and yaw limits separately. Ground contact and stop behavior require explicit simulation rules. Derive all gains and limits for synthetic scenarios first.

## Safety and ownership

The control tick owns setpoint decisions and mission transitions. Planning and sensor processing publish bounded immutable snapshots. Every new trajectory is revalidated against current health and map revision before adoption. Navigation consumes validated obstacle observations. Inspection workers consume separately queued immutable scan data. Diagnostics use bounded event buffers. Worker overload can drop inspection data and diagnostics with counters. It cannot delay a control tick.

A blocked corridor, stale LiDAR, invalid pose, battery threshold, link fault or overrun revokes permission to advance. Hold requires healthy state estimation and a verified stopping envelope. Return requires an independently validated route and sufficient reserve. A safe landing or autopilot failsafe is selected according to capability and conditions. Manual override supersedes autonomy. Physical stop and fallback behavior remains **BLOCKED** pending measured capabilities and integration evidence.

## Milestone 2 simulator

The `robot_sim` library runs on an explicitly stepped monotonic clock. The
point-mass model has a flat ground plane at ENU z = 0 and yaw-only attitude.
Given velocity error `e = v_target - v`, the velocity increment is
`e * min(1, dt/tau, a_max*dt/|e|)` for nonzero error. Position advances
using the updated velocity. This bounds the free-space velocity increment by
`a_max*dt` and prevents overshooting the target velocity. Contact clamps
altitude and vertical velocity to zero. The modeled contact impulse is outside
the acceleration bound. Horizontal motion on the ground is unconstrained.

A setpoint must cover the entire fixed step. Without one, the simulator
targets zero velocity and holds yaw. With one, yaw follows the shortest
wrapped angular difference subject to a yaw-rate limit. This braking
behavior is a simulation convention. The model omits rotor and attitude
dynamics, wind, terrain, friction, battery depletion and actuator failures.

Localization explicitly captures either truth or truth with a configured
position bias. Biased samples report degraded health. Stale samples retain
their capture timestamp and report invalid health, and disconnection removes
the current sample. Capture resumes sampling. Vehicle stepping, capture and
reads are serialized by the caller.
