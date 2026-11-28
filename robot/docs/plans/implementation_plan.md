# Milestone plan

Milestone 0 is the foundation. Milestones 1–9 are **PROPOSED**. Begin Milestone 1 after architecture review.
Run the following baseline from the robot directory for each software milestone.

```sh
cmake -S . -B build/host -DCMAKE_BUILD_TYPE=Debug
cmake --build build/host --parallel
ctest --test-dir build/host --output-on-failure --no-tests=error
cmake -S . -B build/clang-san -DCMAKE_BUILD_TYPE=Debug -DCMAKE_CXX_COMPILER=clang++ -DROBOT_SANITIZERS=ON
cmake --build build/clang-san --parallel
ctest --test-dir build/clang-san --output-on-failure --no-tests=error
```

The following CTest labels are planned test entry points. Use
`ctest --test-dir build/host -L <label> --output-on-failure --no-tests=error`
with the label in the table. Labels for future milestones become available when their tests land.

| Milestone | Label | Acceptance evidence |
| --- | --- | --- |
| 0 Build and plan | `smoke` | C++17 compiles with strict target warnings. GoogleTest is discovered by CTest and passes in normal and sanitized builds. CI defines macOS and Linux ARM64 jobs. Review staged diff before publishing. |
| 1 Contracts and mission states | `mission` | Inject clock and mock flight control. Check transition table, repeat scheduling, cancellation, link rejection and duplicate requests. |
| 2 Simulation and localization | `dynamics` | Check rest, bounded acceleration, motion against analytic discrete examples, frame validity and lost/stale localization. |
| 3 Map and A* | `planning` | Match independent shortest-path costs. Check blocked endpoints, unknown cells, unreachable paths, obstacle inflation and geofence edges. |
| 4 Trajectory and control | `control` | Sample speed, acceleration and jerk limits and verify analytic extrema. Track goal through dynamics within tolerances. Exercise divergence, infeasible joins and deadline overruns. |
| 5 LiDAR and replanning | `lidar` | Check transforms against hand-derived points. Inject stale, invalid and disconnected data. Invalidate a corridor and check both reachable and blocked replans. |
| 6 Scan and diagnostics | `handoff` | Verify pose/timestamp provenance and observable drops at capacity, including stalled consumer and orderly shutdown. |
| 7 Integrated simulation | `scenario` | Inspect around house, encounter obstacle without violating clearance, replan, deliver scans, return and land. Inject localization, sensor, timing, geofence, battery, link and cancellation faults and assert transitions and commands. |
| 8 PX4 Offboard and SITL | `sitl` | Pin PX4 and transport versions. Test frame conversion, stream cadence, offboard loss, manual override and simulated landing. Configure with the adapter's documented build options once selected and run the SITL-labeled suite against the documented firmware and simulator fixture. |
| 9 HIL preparation | `hil-preflight` | Run configuration and telemetry validation against recorded or simulated bench inputs. Review isolation and instrumentation, then execute the physical cases in the HIL plan when approved hardware is available. |

Archive commands, versions, outcomes and limitations with each milestone verification report.
