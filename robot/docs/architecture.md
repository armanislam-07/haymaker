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

## Milestone 3 occupancy grid and A*

The grid is a row-major map of free, occupied and unknown square cells at one
configured inspection altitude. Column increases east and row increases north.
For cell `(c,r)`, the ENU center is
`(west + (c+0.5)*resolution, south + (r+0.5)*resolution, altitude)` in metres.
The initial geofence is a grid-aligned rectangle with inclusive lower and
exclusive upper indices. Plan requests use cell indices. The path can be mapped
to ENU centers using the same snapshot. Arbitrary endpoints, polygon fences
and vertical clearance validation are future capabilities.

The snapshot excludes unknown and occupied cells. For positive clearance,
it also excludes any free cell whose whole square touches or lies within the
clearance of the fence boundary or of an occupied or unknown square. For
index offsets dx and dy, square separation is
`resolution * hypot(max(0, |dx|-1), max(0, |dy|-1))`. Zero clearance uses
the original occupancy and fence mask. The square test is conservative and
can rule out routes a continuous planner might find.

A* uses cardinal neighbors, a unit step cost and a Manhattan heuristic in
cell steps. This heuristic is consistent because one move changes its value
by at most one. Convert final cost to metres by multiplying the step count by
resolution. The queue breaks ties deterministically. The planner distinguishes
bad starts, bad goals and unreachable destinations. Path validation checks
revision, cell traversal, cardinal adjacency and cost. Callers assign a fresh
revision when geometry, clearance, fence or occupancy changes and explicitly
plan again against the new immutable snapshot.

The implementation caps snapshots at one million cells. Inflation work
grows with the number of blocked cells and the area of the clearance
neighborhood. Runtime deadlines, sensor-driven map updates and continuous
trajectory validation are future work. This planner establishes discrete
route feasibility for the configured map and clearance.

## Milestone 4 trajectory and motion control

The trajectory generator validates the grid path and map revision, then uses
straight, cardinal cell-center segments at the map altitude. Each segment of
length L in metres uses the quintic time law above. Its duration T in seconds
is at least the greatest of `1.875 L/v_max`,
`sqrt(10 L/(sqrt(3) a_max))` and `cbrt(60 L/j_max)`, from the derivative extrema.
Velocity and acceleration are continuous through a corner and equal zero
there. Jerk is bounded on each segment and can change discontinuously at a
join. A constant wrapped ENU heading is passed as the yaw target.

The controller combines velocity feedforward and position feedback, caps
command speed, and limits the change from the previously accepted command
by the configured acceleration times the tick interval. Tracking checks
bound position and velocity residuals and estimated altitude. The position
error ceiling is additionally capped at one quarter cell width so an estimate
within that radius stays inside the nominal corridor of adjacent traversable
squares. Configured map inflation must account for vehicle footprint and pose
uncertainty. The corridor check samples estimates at ticks. It provides no
bound on actual inter-tick travel or stopping distance.

Starting a trajectory requires an estimate near its first point with speed
below the arrival threshold. A moving join outside those tolerances is
infeasible. Arrival requires elapsed trajectory time and both position and
speed tolerances. A missed tick, invalid input, map revision mismatch,
tracking fault or command failure stops dispatch. Outstanding commands expire
according to their TTL and this milestone supplies no independent fallback.
The controller requires serialized calls and exclusive ownership of its
flight setpoint sequence. Hardware-specific timing, yaw response and recovery
remain unvalidated.

## Milestone 5 LiDAR mapping and replanning

The LiDAR pipeline transforms each finite, in-range return into ENU using the
sensor extrinsics and a healthy pose whose timestamp is within the configured
capture skew. The input uses one pose per scan and does not de-skew individual
points. A valid cloud must be nonempty and meet the point-count, frame, capture
age and sequence checks. An invalid return rejects the whole cloud. Scan silence
expires the snapshot according to capture time. Disconnection, invalid scans and
invalid pose association inhibit navigation immediately when observed.

Within the configured vertical band around inspection altitude, transformed hits
mark intersected grid squares occupied. The optional horizontal hit margin
expands each point to a square, and a hit on an exact grid edge marks both cells.
The grid then reapplies obstacle and fence inflation. The static prior is the
only source of free-space evidence. Sparse returns do not certify clear space.
Unknown cells remain blocked, and accumulated hits persist for the map session.
New occupancy increments the map revision. Repeated observations keep the same
revision and refresh scan age.

The caller serializes polling, planning and motion dispatch through the freshness
gate. Any changed revision vetoes the old trajectory. A replacement requires a
fresh snapshot, a traversable route, previous setpoint expiry, and a pose near
the new start with speed within the join tolerance. A blocked or unknown route
produces no replacement. Replanning uses the existing A* and does not run in the
motion tick. The test fixture scripts LiDAR returns and uses the point-mass model
for braking and tracking. Stopping distance, motion between samples, sensor
coverage and transport timing require separate evidence.

## Milestone 7 integrated inspection scenario

Run `build/host/robot_inspection_sim` after the host build. The scenario API
takes an ordered list of inspection cells and dwell times. The default route
visits three cells around a square house in a 9 m by 9 m property. A fixed-step
simulation starts on the ground, ascends in the home column, follows A* paths
at 1 m altitude, starts dwell on the tick after arrival, acquires timestamped scans when dwell expires, returns along a
validated path and descends at home. The mock inspection consumer receives
scans via the asynchronous handoff. The simulator forwards horizontal and
vertical commands through one sequence counter to the point mass.

A scripted obstacle appears 280 ms after initial tracking starts. The scenario
polls mapping and checks mission state on each 20 ms tick. It inhibits the
superseded trajectory and retries a replacement only within the existing
start and speed tolerances. The fixture audits sampled horizontal clearance
against the fence and occupied squares independently of the planner. A failed
route or a health fault ends the mission and the simulator observes setpoint
expiry over a further 500 ms. Fault exits test dispatch inhibition and
point-mass braking. They can end airborne. Takeoff and landing are specific
to the simulation, and the fixture supplies neither an airborne emergency
landing policy nor a physical flight adapter.

## Milestone 8 PX4 boundary

The optional PX4 SITL adapter implements the flight-control interface over
MAVLink UDP loopback. The adapter owns frame conversion and transport
freshness. The autonomy stack retains route and trajectory ownership. The
standalone fixture exercises the interface with simulator-local telemetry
and bounded velocity setpoints. See the [SITL checks](testing/px4_sitl.md).
