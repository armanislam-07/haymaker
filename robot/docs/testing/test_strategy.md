# Test strategy

**PROPOSED.** Run CTest after every build. Use Clang ASan and UBSan for first-party
code and add race testing as workers are introduced. Use Linux ARM64 CI to catch
portability regressions. Record environment and exact test commands in milestone reports.

Use fixed time steps and explicit fault schedules with independently computed expected values.
Use Manhattan distances on empty grids, hand-derived rigid transforms, analytic trajectory
extrema, and independent closed-loop invariants for containment and clearance. Record seeds
for randomized cases. Keep a regression fixture for each defect with direct observable assertions.

Inject stale and future-dated data, invalid pose, LiDAR loss, blocked home path, delay and
overrun, geofence breach, command rejection, battery faults, cancellation and scan backpressure.
Check outputs and mission states on the first affected tick and through recovery or termination.
Report host simulation, PX4 SITL, HIL and physical flight evidence separately.
