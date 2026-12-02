import os
import pty
import tty
import select
import subprocess
import tempfile
import time
import csv
from pathlib import Path

BASE = Path.cwd()
DEV = BASE / "timing_development"
TEST = Path(tempfile.mkdtemp(
    prefix="virtual_fpga_", dir=DEV))

EVENTS = [
    b"12345678\nABCDEF01\nEEEEEC01\n",
    b"11223344\n55667788\nEEEEEC01\n",
    b"ERR simulated event failure\n",
]

def run_test(binary, name, timed=False):
    master, slave = pty.openpty()
    tty.setraw(slave)
    device = os.ttyname(slave)

    assert device.startswith("/dev/pts/")

    env = os.environ.copy()
    env.pop("EICROC_EVENT_TIMING", None)

    timing = TEST / f"{name}_events.csv"

    if timed:
        env["EICROC_EVENT_TIMING"] = str(timing)

    raw = TEST / f"{name}.dat"
    err = TEST / f"{name}.err"

    commands = []
    event = 0
    pending = b""

    with raw.open("wb") as out, err.open("wb") as log:
        proc = subprocess.Popen(
            [str(binary), "-d", device,
             "-A", "0", "-m", "2", "-n", "3"],
            stdout=out, stderr=log, env=env
        )

        deadline = time.monotonic() + 15

        try:
            while proc.poll() is None:
                if time.monotonic() > deadline:
                    raise RuntimeError("Simulator timeout")

                ready, _, _ = select.select(
                    [master], [], [], 0.05)

                if not ready:
                    continue

                pending += os.read(master, 4096)

                while b"\n" in pending:
                    line, pending = pending.split(b"\n", 1)
                    cmd = line.decode().strip()
                    commands.append(cmd)

                    if cmd == "r 7":
                        os.write(master,
                                 b"R 7 = 0x9112026\n")

                    elif cmd == "R 1":
                        if event >= len(EVENTS):
                            raise RuntimeError("Extra event")
                        time.sleep(0.002)
                        os.write(master, EVENTS[event])
                        event += 1

                    else:
                        raise RuntimeError(
                            f"Unexpected command: {cmd}")

        finally:
            if proc.poll() is None:
                proc.kill()
            proc.wait()
            os.close(master)
            os.close(slave)

    (TEST / f"{name}_commands.txt").write_text(
        "\n".join(commands) + "\n")

    print(name, "exit:", proc.returncode)
    print(name, "commands:", commands)
    print(name, "events:", event)

    assert proc.returncode == 0
    assert event == 3

    return raw, timing, commands

print("Test directory:", TEST)

old, _, old_cmd = run_test(
    BASE / "zcu106", "original")

new, timing, new_cmd = run_test(
    DEV / "zcu106_timed_v2", "v2", True)

assert old_cmd == new_cmd
print("PASS: identical serial commands")

assert old.read_bytes() == new.read_bytes()
print("PASS: identical raw output")

with timing.open() as f:
    rows = list(csv.DictReader(f))

assert len(rows) == 3
assert [int(r["event_raw"]) for r in rows] == [0, 1, 2]
assert [int(r["words"]) for r in rows] == [3, 3, 0]
assert [int(r["trailer_ok"]) for r in rows] == [1, 1, 0]

previous_end = 0

for r in rows:
    start = int(r["mono_start_ns"])
    end = int(r["mono_end_ns"])

    assert end >= start >= previous_end
    assert int(r["utc_end_ns"]) >= int(r["utc_start_ns"])

    duration = (end - start) / 1e6
    assert abs(float(r["duration_ms"]) - duration) < 0.000001

    previous_end = end

    print("Event:", r["event_raw"],
          "duration_ms:", r["duration_ms"],
          "words:", r["words"],
          "trailer_ok:", r["trailer_ok"])

print("PASS: event timing and trailer validation")

marker = Path(str(timing) + ".markers.csv")

with marker.open() as f:
    markers = list(csv.DictReader(f))

expected = [
    "preflight_complete",
    "serial_open_start",
    "serial_open_end",
    "acquisition_start",
    "acquisition_end",
    "run_complete",
]

assert [r["stage"] for r in markers] == expected

times = [int(r["mono_ns"]) for r in markers]
assert times == sorted(times)

assert times[3] <= int(rows[0]["mono_start_ns"])
assert times[4] >= int(rows[-1]["mono_end_ns"])

print("PASS: acquisition marker validation")

print("\nALL VIRTUAL FPGA TESTS PASSED")
print("Results preserved in:", TEST)
