"""Run one fixture case against a fresh local PX4 v1.16.0 SIH process."""

import errno
import os
from pathlib import Path
import pty
import selectors
import subprocess
import sys
import tempfile
import time


def stop(child):
    if child and child.poll() is None:
        child.terminate()
        try:
            child.wait(timeout=3)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait()


def run(binary, fixture, scenario):
    with tempfile.TemporaryDirectory(prefix="robot-px4-sitl-") as workdir:
        master, slave = pty.openpty()
        firmware = None
        client = None
        pilot = None
        try:
            try:
                firmware = subprocess.Popen(
                    [str(binary), "-s", "etc/init.d-posix/rcS",
                     str(binary.parent.parent / "etc")],
                    env=dict(os.environ, PX4_SIM_MODEL="sihsim_quadx", PX4_SIMULATOR="sihsim"),
                    cwd=workdir, stdin=slave, stdout=slave, stderr=slave,
                )
            finally:
                os.close(slave)
            client = subprocess.Popen(
                [str(fixture), scenario], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            )
            if scenario == "override":
                from pymavlink import mavutil
                pilot = mavutil.mavlink_connection("udpout:127.0.0.1:18570", source_system=255)
            with selectors.DefaultSelector() as selector:
                selector.register(master, selectors.EVENT_READ, "firmware")
                selector.register(client.stdout, selectors.EVENT_READ, "fixture")
                logs = {"firmware": b"", "fixture": b""}
                deadline = time.monotonic() + 48
                mode_requested = None
                armed_requested = False
                pilot_started = None
                next_pilot_message = 0
                override_requested = False
                while time.monotonic() < deadline:
                    for key, _ in selector.select(timeout=0.05):
                        try:
                            data = os.read(key.fd, 8192)
                        except OSError as error:
                            if error.errno != errno.EIO or key.data != "firmware":
                                raise
                            data = b""
                        if not data:
                            selector.unregister(key.fileobj)
                            continue
                        sys.stdout.buffer.write(data)
                        sys.stdout.buffer.flush()
                        logs[key.data] += data
                    now = time.monotonic()
                    if (mode_requested is None and b"prime ready" in logs["fixture"]
                            and b"Ready for takeoff!" in logs["firmware"]):
                        os.write(master, b"commander mode offboard\n")
                        mode_requested = now
                    if (mode_requested is not None and not armed_requested
                            and now - mode_requested >= 1):
                        os.write(master, b"commander arm\n")
                        armed_requested = True
                    if pilot and b"airborne" in logs["fixture"]:
                        if pilot_started is None:
                            pilot_started = now
                        if now >= next_pilot_message:
                            pilot.mav.manual_control_send(1, 0, 0, 500, 0, 0)
                            next_pilot_message = now + 0.05
                        if not override_requested and now - pilot_started >= 0.5:
                            os.write(master, b"commander mode altctl\n")
                            override_requested = True
                    if client.poll() is not None:
                        return client.returncode
                    if firmware.poll() is not None:
                        raise RuntimeError("PX4 exited before the fixture completed")
                raise RuntimeError("PX4 SITL deadline exceeded")
        finally:
            if pilot:
                pilot.close()
            stop(client)
            stop(firmware)
            os.close(master)


if __name__ == "__main__":
    firmware_path, fixture_path, case = sys.argv[1:]
    sys.exit(run(Path(firmware_path).resolve(), Path(fixture_path).resolve(), case))
