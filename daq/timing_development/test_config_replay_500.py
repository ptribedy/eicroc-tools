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
    prefix="config_replay_500_", dir=DEV))


import re

RAW = BASE / "runs_20261125_C3_daqepic4/R1_ped_W18_w4.dat"
N = 500

EVENTS = []
expected_lines = []
words = []
current = 0
next_index = 0

with RAW.open() as f:
    for line in f:
        m = re.fullmatch(
            r"Evt (\d+): (\d+) = 0x([0-9A-Fa-f]+)\n?",
            line
        )

        if not m:
            raise RuntimeError(f"Unexpected raw line: {line!r}")

        event, index = map(int, m.group(1, 2))
        word = m.group(3)

        if event >= N:
            break

        assert event == current
        assert index >= next_index

        while next_index < index:
            words.append("End\n")
            next_index += 1

        words.append(word + "\n")
        expected_lines.append(line)
        next_index += 1

        if word.upper() == "EEEEEC01":
            EVENTS.append("".join(words).encode())
            words = []
            current += 1
            next_index = 0

assert len(EVENTS) == N
assert not words

reference = TEST / "historical_reference.dat"
reference.write_text("".join(expected_lines))

print("Historical events:", len(EVENTS))
print("Historical raw lines:", len(expected_lines))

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
    registers = {7: 0x09112026}
    i2c = {}
    event = 0
    pending = b""

    with raw.open("wb") as out, err.open("wb") as log:
        proc = subprocess.Popen(
            [str(binary), "-d", device,
             "-A", "0", "-m", "3",
             "-C", str(BASE / "runs_20261201_C3_daqepic4/alex_reference.py"),
             "-t", "1", "-W", "18", "-w", "4",
             "-n", str(N)],
            stdout=out, stderr=log, env=env
        )

        deadline = time.monotonic() + 180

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

                    if not cmd:
                        continue

                    elif cmd == "b":
                        os.write(master,
                            b"SIMULATED SW\nSIMULATED V-all\nSIMULATED V-bit\n")

                    elif cmd.startswith("r "):
                        reg = int(cmd.split()[1])
                        val = registers.get(reg, 0)
                        os.write(master,
                            f"R {reg} = 0x{val:X}\n".encode())

                    elif cmd.startswith("w "):
                        r, v = cmd[2:].split(",")
                        reg, val = int(r, 0), int(v, 0)
                        registers[reg] = val
                        os.write(master,
                            f"R {reg} = 0x{val:X}\n".encode())

                    elif cmd.startswith("Ew "):
                        r, v = cmd[3:].split(",")
                        reg, val = int(r, 0), int(v, 0)
                        i2c[reg] = val
                        os.write(master,
                            f"EIC W 0x{reg:X},0x{val:X}: 0x0\n".encode())

                    elif cmd.startswith("Er "):
                        reg = int(cmd[3:], 0)
                        val = i2c.get(reg, 0)
                        os.write(master,
                            f"EIC R 0x{reg:X}: 0x{val:X}\n".encode())

                    elif cmd == "2d 0x08":
                        os.write(master, b"OK\n")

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
    assert event == N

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

assert len(rows) == N
assert [int(r["event_raw"]) for r in rows] == list(range(N))
assert [int(r["words"]) for r in rows] == [830] * N
assert [int(r["trailer_ok"]) for r in rows] == [1] * N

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
    "config_start",
    "config_end",
    "acquisition_start",
    "acquisition_end",
    "run_complete",
]

assert [r["stage"] for r in markers] == expected

times = [int(r["mono_ns"]) for r in markers]
assert times == sorted(times)

assert times[5] <= int(rows[0]["mono_start_ns"])
assert times[6] >= int(rows[-1]["mono_end_ns"])

print("PASS: acquisition marker validation")

print("\nALL VIRTUAL FPGA TESTS PASSED")
print("Results preserved in:", TEST)


assert reference.read_bytes() == old.read_bytes()
assert reference.read_bytes() == new.read_bytes()

print("PASS: exact historical raw data reproduction")

for name, raw in [
    ("reference", reference),
    ("original", old),
    ("v2", new)
]:
    table = TEST / f"{name}_table.txt"
    log = TEST / f"{name}_decoder.log"

    with raw.open("rb") as inp, \
         table.open("wb") as out, \
         log.open("wb") as err:

        subprocess.run(
            [str(BASE / "decoder"), "-E"],
            stdin=inp, stdout=out, stderr=err,
            check=True, timeout=30
        )

reference_table = (
    TEST / "reference_table.txt"
).read_bytes()

assert reference_table == (
    TEST / "original_table.txt"
).read_bytes()

assert reference_table == (
    TEST / "v2_table.txt"
).read_bytes()

lines = reference_table.decode().splitlines()
samples = [list(map(int, line.split())) for line in lines]

assert len(samples) == N * 16 * 8
assert all(len(row) == 7 for row in samples)

coordinates = {tuple(row[:4]) for row in samples}

assert len(coordinates) == N * 16 * 8
assert {row[0] for row in samples} == set(range(1, N+1))

print("PASS: identical decoded detector tables")
print("Decoded ADC samples:", len(samples))
print("Nonzero TDC:", sum(row[5] != 0 for row in samples))
print("Discriminator hits:", sum(row[6] != 0 for row in samples))

print("ALL HISTORICAL REPLAY TESTS PASSED")


print("Configuration duration ms:",
      (times[4] - times[3]) / 1e6)

assert "w 3,0x1204" in new_cmd
assert "Ew 3,0x94" in new_cmd

print("PASS: expected W18/w4 and Ctest ON commands")
print("ALL CONFIGURATION REPLAY TESTS PASSED")
