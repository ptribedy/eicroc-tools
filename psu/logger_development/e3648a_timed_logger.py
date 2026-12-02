#!/usr/bin/env python3

import argparse
import csv
import hashlib
import json
import math
import socket
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

import e3648a_ctl as driver

# Isolate simulator state from existing PSU software.
driver.SIMFILE = str(HERE / "isolated_sim_state.json")

ALLOWED_WRITES = {
    "SYST:REM", "SYST:LOC",
    "INST:SEL OUT1", "INST:SEL OUT2"
}

ALLOWED_QUERIES = {
    "*IDN?", "OUTP?", "MEAS:VOLT?", "MEAS:CURR?",
    "VOLT?", "CURR?", "VOLT:RANG?",
    "VOLT:PROT?", "VOLT:PROT:STAT?",
    "VOLT:PROT:TRIP?",
    "STAT:QUES:INST:ISUM1:COND?",
    "STAT:QUES:INST:ISUM2:COND?"
}


class TimedLink:
    def __init__(self, link, writer, file):
        self.link = link
        self.writer = writer
        self.file = file
        self.channel = 0
        self.cycle = -1

    def w(self, cmd):
        if cmd not in ALLOWED_WRITES:
            raise PermissionError(cmd)
        self.link.w(cmd)
        if cmd.startswith("INST:SEL"):
            self.channel = int(cmd[-1])

    def q(self, cmd):
        if cmd not in ALLOWED_QUERIES:
            raise PermissionError(cmd)

        utc0 = time.time_ns()
        mono0 = time.monotonic_ns()
        response = ""
        error = ""

        try:
            response = self.link.q(cmd)
            return response
        except Exception as exc:
            error = repr(exc)
            raise
        finally:
            mono1 = time.monotonic_ns()
            utc1 = time.time_ns()

            self.writer.writerow([
                self.cycle, self.channel, cmd,
                utc0, utc1, mono0, mono1,
                (mono1 - mono0) / 1e6,
                response, error
            ])
            self.file.flush()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", action="store_true", required=True)
    ap.add_argument("--cycles", type=int, default=10)
    ap.add_argument("--interval", type=float, default=1)
    ap.add_argument("--csv", required=True)
    args = ap.parse_args()

    if args.cycles < 1 or not math.isfinite(args.interval) \
            or args.interval < 0:
        ap.error("Invalid cycles or interval")

    path = Path(args.csv)

    metadata = {
        "host": socket.gethostname(),
        "boot_id": Path(
            "/proc/sys/kernel/random/boot_id"
        ).read_text().strip(),
        "started_utc_ns": time.time_ns(),
        "simulation": True,
        "driver_sha256": hashlib.sha256(
            Path(driver.__file__).read_bytes()
        ).hexdigest(),
        "logger_sha256": hashlib.sha256(
            Path(__file__).read_bytes()
        ).hexdigest(),
        "timestamp_definition":
            "Host query call boundaries, not instrument sample time"
    }

    with path.open("x", newline="") as f:
        with Path(str(path) + ".json").open("x") as mf:
            json.dump(metadata, mf, indent=2)

        writer = csv.writer(f)
        writer.writerow([
            "cycle", "channel", "query",
            "utc_start_ns", "utc_end_ns",
            "mono_start_ns", "mono_end_ns",
            "duration_ms", "response", "error"
        ])
        f.flush()

        raw = driver.SimLink()
        link = TimedLink(raw, writer, f)

        try:
            link.w("SYST:REM")
            print("IDN:", link.q("*IDN?"))

            # Verify power-changing commands are rejected.
            for cmd in ["OUTP ON", "OUTP OFF",
                        "VOLT 1.2", "CURR 0.15"]:
                try:
                    link.w(cmd)
                except PermissionError:
                    pass
                else:
                    raise AssertionError(cmd)

            print("PASS: power-control commands blocked")

            for cycle in range(args.cycles):
                link.cycle = cycle
                link.channel = 0

                on = link.q("OUTP?")

                values = []

                for n in (1, 2):
                    link.w(f"INST:SEL OUT{n}")

                    v = float(link.q("MEAS:VOLT?"))
                    i = float(link.q("MEAS:CURR?"))

                    mode = link.q(
                        f"STAT:QUES:INST:ISUM{n}:COND?"
                    )

                    trip = link.q("VOLT:PROT:TRIP?")

                    values.append((v, i, mode, trip))

                print(cycle, on, values, flush=True)

                if cycle + 1 < args.cycles:
                    time.sleep(args.interval)

        finally:
            try:
                link.w("SYST:LOC")
            finally:
                raw.close()

    print("Completed:", path)


if __name__ == "__main__":
    main()
