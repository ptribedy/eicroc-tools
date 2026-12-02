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
    prefix="benchmark_", dir=DEV))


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


import statistics

results = []

for repeat in range(5):
    order = ["original", "v2"]
    if repeat % 2:
        order.reverse()

    elapsed = {}
    outputs = {}
    transcripts = {}

    for name in order:
        binary = (
            BASE / "zcu106" if name == "original"
            else DEV / "zcu106_timed_v2"
        )

        start = time.monotonic()

        raw, timing, commands = run_test(
            binary, f"{name}_{repeat}",
            timed=(name == "v2")
        )

        elapsed[name] = time.monotonic() - start
        outputs[name] = raw
        transcripts[name] = commands

    assert outputs["original"].read_bytes() == reference.read_bytes()
    assert outputs["v2"].read_bytes() == reference.read_bytes()
    assert transcripts["original"] == transcripts["v2"]

    delta = elapsed["v2"] - elapsed["original"]

    results.append([
        repeat + 1,
        elapsed["original"],
        elapsed["v2"],
        delta,
        delta * 1000 / N
    ])

with (TEST / "benchmark.csv").open("w") as f:
    writer = csv.writer(f)
    writer.writerow([
        "repeat", "original_s", "v2_s",
        "delta_s", "delta_ms_per_event"
    ])
    writer.writerows(results)

print("\n=== BENCHMARK SUMMARY ===")

for r in results:
    print(
        f"Repeat {r[0]}: original={r[1]:.6f}s "
        f"v2={r[2]:.6f}s "
        f"delta/event={r[4]:+.6f}ms"
    )

print("Mean original seconds:",
      statistics.mean(r[1] for r in results))

print("Mean V2 seconds:",
      statistics.mean(r[2] for r in results))

print("Mean difference ms/event:",
      statistics.mean(r[4] for r in results))

print("SD difference ms/event:",
      statistics.stdev(r[4] for r in results))

print("ALL BENCHMARK RAW COMPARISONS PASSED")
print("Results:", TEST)
