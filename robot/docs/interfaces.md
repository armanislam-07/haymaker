# Interface contracts

**PROPOSED** contracts. Use explicit result statuses, monotonic deadlines and injected clocks.
Each sample carries a timestamp and frame identifier. Units follow the architecture document.

| Interface | Contract |
| --- | --- |
| Flight control | Reads link, mode, battery and command acknowledgements. Submits bounded setpoints with sequence and expiry. Distinguishes rejection, loss and timeout. |
| Localization | Supplies pose, orientation, velocity, timestamp, frame and health. Exposes invalid or stale state explicitly. |
| LiDAR source | Publishes captured points, sensor frame, sequence and timing metadata. Reports dropped frames and disconnection. |
| Obstacle map | Builds revisioned occupancy snapshots from pose-associated observations. Exposes conservative point, segment and swept-volume queries. |
| Planner | Takes start, goal, map snapshot, constraints and budget. Returns path, cost and snapshot revision or typed failure. |
| Trajectory generator | Takes a path and boundary state. Returns a time-sampled motion reference or an infeasibility reason. |
| Safety monitor | Evaluates freshness, tracking, link, battery, deadline and active corridor before motion dispatch. |
| AI scan handoff | Accepts an immutable inspection scan with associated pose, sensor calibration identity, timestamps, mission ID and scan ID. Producer gets a queued or dropped result. |
| Diagnostics | Emits bounded structured events with monotonic time, component, reason and mission ID. |

The AI worker owns calls to the consumer and can retain buffers only within an explicit memory budget.
Apply drop-newest backpressure on queue saturation and count drops. Avoid allocation, waiting on
the consumer, and synchronous file or network I/O on the control tick. Test a deliberately stalled consumer.
