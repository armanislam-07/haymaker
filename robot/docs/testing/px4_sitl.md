# PX4 Offboard SITL

The optional adapter targets PX4 v1.16.0 at
`6ea3539157ca358c70a515878b77077af7d4611d` (the commit behind that tag) and uses the MAVLink C v2 generated
headers pinned by revision and archive hash in CMake. It uses an IPv4 loopback
socket, instance 0 defaults (PX4 14580 and companion 14540), and vehicle
system/component IDs 1/1 by default. No arm, mode change, mission upload or
failsafe configuration messages are sent by the adapter.

Velocity is encoded as NED north, east and down from ENU y, x and −z. Heading
uses wrapped `pi/2 - yaw_enu`. Position, acceleration and yaw-rate fields are
masked. Priming sends zero velocity with the yaw field masked and requires a
fresh landed indication outside Offboard or failsafe. The operator controls
mode entry. Normal setpoints require a fresh Offboard heartbeat, valid command
sequence and unexpired command. The adapter sends once per accepted submission
and latches dispatch inhibition after an observed Offboard exit, an excessive
command gap, or a link error during Offboard. Use a new fixture session after
such a stop. PX4 retains its independent link-loss behavior.

The caller serializes polling and submission. The fixture polls and sends at a
nominal 20 Hz. PX4 v1.16 requires a stream above 2 Hz and over one second of
priming before Offboard entry. Heartbeat, battery, landing state and position
expire independently. Timestamps are local monotonic receipt times and assume
a regularly drained loopback socket. Local position is expressed relative to
PX4's estimator origin and is provided for fixture observation. It does not
supply full property-frame localization.

## Checks

```sh
cmake -S . -B build/px4 -DCMAKE_BUILD_TYPE=Debug -DROBOT_PX4_SITL=ON
cmake --build build/px4 --parallel
ctest --test-dir build/px4 -L px4_transport --output-on-failure --no-tests=error
```

The packet tests use a scripted peer on a real loopback socket. On Linux, build
and run the pinned PX4 source with `make px4_sitl sihsim_quadx`. Run the
fixture in the same network namespace, without hardware attached. To register
the passive live telemetry test, reconfigure with `-DROBOT_PX4_LIVE_TEST=ON`
and run `ctest --test-dir build/px4 -L sitl --output-on-failure --no-tests=error`
while the simulator is running. To have CTest start fresh simulator instances
for all four cases, also set
`-DROBOT_PX4_BINARY=/path/to/PX4-Autopilot/build/px4_sitl_default/bin/px4`.
The automated takeover case uses the PX4 toolchain's `pymavlink` package
for simulated joystick input. The runner uses a temporary PX4 working directory, waits for the firmware's
ready indication and issues mode and arming requests from the simulated
console. Restart the simulator between active cases when running manually.

| Fixture argument | SITL procedure and evidence |
| --- | --- |
| `probe` | Observe a matching PX4 heartbeat and a local position sample. The fixture sends no setpoints. |
| `land` | Run `build/px4/robot_px4_fixture land`. Once it prints `prime ready`, use `commander mode offboard` and `commander arm` in the SITL console. The fixture commands a short climb and descent, and requires PX4's landing indication near the starting altitude. |
| `loss` | Start with the same console procedure. When the fixture reports airborne, it stops sending setpoints and requires PX4 to exit Offboard while telemetry remains available. Record the mode and failsafe action from the simulator log. |
| `override` | Provide simulated joystick input through the SITL GCS port, then use `commander mode altctl` in the SITL console after the fixture reports airborne. Require manual-mode telemetry and no later setpoint acceptance. |

The fixture is for software simulation. Hardware transport, property-frame
localization, and full mission integration with PX4 require separate evidence.

- [PX4 v1.16 Offboard mode](https://docs.px4.io/v1.16/en/flight_modes/offboard)
- [PX4 v1.16 SIH as SITL](https://docs.px4.io/v1.16/en/sim_sih/)
- [PX4 v1.16.0 mode definitions](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/src/modules/commander/px4_custom_mode.h)
- [PX4 v1.16.0 SITL UDP ports](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/ROMFS/px4fmu_common/init.d-posix/px4-rc.mavlink)
- [PX4 v1.16.0 multicopter landing detection](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/src/modules/land_detector/MulticopterLandDetector.cpp)
- [MAVLink common messages](https://mavlink.io/en/messages/common.html)
