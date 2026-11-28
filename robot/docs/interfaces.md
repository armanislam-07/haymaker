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

## Milestone 1 mission contract

The caller owns the clock, flight interface and mission manager. Calls are serialized on
one thread. Clock ticks, status timestamps, schedule times, dwell and setpoint expiry use
unsigned monotonic milliseconds from a shared epoch. Recurrence is session-local and
elapsed-time based. Calendar scheduling and persistence across restart are future work.

| From | Input and condition | To |
| --- | --- | --- |
| Idle or terminal | Valid request with a larger positive ID, with no pending recurrence | Scheduled |
| Scheduled or completed recurring | Due slot with fresh connected offboard status, adequate battery and landed flag | Inspecting |
| Inspecting | Matching run reports inspection complete with healthy flight status | Returning |
| Returning | Matching run reports return complete with healthy flight status and landed flag | Completed |
| Scheduled, inspecting, returning or completed recurring | Matching request cancellation | Cancelled |
| Active or eligible to start | Applicable clock, deadline, flight-status or execution fault | Faulted |

A due slot is the integer quotient of elapsed time since the first due time and the repeat
period. A late tick starts the latest eligible slot. Slots elapsed through completion are
skipped. The manager accepts a single request at a time and retains its ID as an in-process
replay watermark. Progress reports identify both the request and slot. A fault or cancellation
ends recurrence. Recovery is explicit submission of a new request.

Offboard plus landed is a synthetic readiness condition for tests. The manager reports
lifecycle state and consumes execution events. It issues no flight commands. In particular,
cancellation or fault is an orchestration outcome and requires a future executor and safety
supervisor to implement physical fallback. The mock stores telemetry and the last accepted
command without modeling motion. An adapter's timeout must be treated as an ambiguous
acknowledgment. Transport retry policy and hardware readiness remain open.

## Milestone 6 scan handoff and diagnostics

`ScanHandoff` accepts a sensor-frame inspection cloud and an associated
healthy ENU pose with a configurable timestamp skew limit. It preserves the
monotonic capture time, source sequence, mission, scan and calibration IDs,
and optional UTC capture time. The acquisition producer keeps ownership of its
input. Successful submission copies into preallocated slots for delivery through
`IAIScanConsumer` as a borrowed, immutable record. The callback must release its
view on return. A consumer that needs longer retention owns its copies and
their memory budget.

The handoff has one producer and one worker. Capacity includes an in-flight
callback. At capacity, the producer drops the newest valid submission and
increments a counter. Invalid inputs and callback exceptions have separate
counters. Live counters are individually atomic. Read them after close to
reconcile final totals. Submission scans and copies at most the configured
number of points, so it belongs on the acquisition side. The worker sleeps
for 1 ms when idle. The lifecycle owner stops the producer, then closes the
handoff to drain and join. Shutdown waits for callbacks to return, so it runs
outside the control loop. The consumer must outlive the handoff.

`IDiagnosticSink` accepts fixed-size events with a timestamp, mission ID,
component, severity and reason code. `DiagnosticBuffer` has one producer
and one independent reader. It drops the newest event on overflow, reports
drops, and performs no allocation or I/O when emitting. Queue construction
allocates capacity plus one sentinel slot. The handoff reserves up to its
configured point limit in each of those slots. Mission wiring, production
diagnostic export and AI inference remain separate from these interfaces.
