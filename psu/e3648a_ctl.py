#!/usr/bin/env python3
"""
e3648a_ctl.py - terminal control of an Agilent E3648A dual-output supply over RS-232.
Needs only pyserial. Built-in simulator: add --sim to any command.

READ-ONLY commands
  status                      settings + readings of both outputs
  monitor [--interval 5]      live readings every N s, logged to CSV (Ctrl-C stops)

COMMANDS THAT CHANGE THE SUPPLY (each asks "Proceed? [y/N]" unless --yes)
  set N VOLTS                 output N set voltage (ramped at --rate if the output is on)
  limit N AMPS                output N current limit
  ovp N VOLTS | ovp N on|off  output N overvoltage protection level / state
  ovp-clear N                 clear an OVP trip on output N
  range N low|high            8 V/5 A or 20 V/2.5 A (output must be off)
  on                          output ON: both outputs ramp from 0 V to their set voltages
  off                         ramp both outputs down to 0 V, output OFF, set voltages restored
  off --now                   output OFF immediately (no ramp)

Ctrl-C during a ramp-up: ramps back down and switches off. Ctrl-C again: switches off at once.
Ctrl-C during a ramp-down: switches off at once.

Safety: never sends *RST; refuses ZCU106 serial ports; keeps every set voltage below its OVP
level; refuses to lower a current limit below 1.2x the present current while on (unless
--force); each command takes remote control only while it runs and returns the front panel
(LOCAL) at the end. Every command that changes something is logged to e3648a_ctl.log.

NOTE: the E3648A has ONE output switch: "on"/"off" always switch BOTH outputs.

Examples
  python3 e3648a_ctl.py status
  python3 e3648a_ctl.py monitor --interval 5 --label "run 12"
  python3 e3648a_ctl.py set 1 1.20
  python3 e3648a_ctl.py on --rate 0.1
  python3 e3648a_ctl.py --sim status
"""
import argparse
import csv
import datetime as dt
import glob
import json
import os
import random
import socket
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_PORT = "/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_B001EBB2-if00-port0"
PROTECTED = ("xilinx", "zcu106", "cp2108")
RANGES = {"P8V": (8.24, 5.15, "Low 8V/5A"), "P20V": (20.60, 2.575, "High 20V/2.5A")}
MODES = {"2": "CV", "1": "CC", "0": "OFF", "3": "FAIL"}
LOGFILE = os.path.join(HERE, "e3648a_ctl.log")
SIMFILE = os.path.join(HERE, "e3648a_sim_state.json")
VERSION = "1.0 (2026-11-25)"


def now():
    return dt.datetime.now().astimezone()


def ovp_margin(v):
    return max(0.05, 0.05 * v)


# ----------------------------------------------------------------------------- links
class SerialLink:
    def __init__(self, port, baud=9600, dsr="auto"):
        import serial
        self.port = port
        self.ser = serial.Serial(port, baudrate=baud, bytesize=8, parity="N",
                                 stopbits=serial.STOPBITS_TWO, timeout=2.0, write_timeout=2.0,
                                 xonxoff=False, rtscts=False, dsrdtr=False, exclusive=True)
        try:
            self.ser.dtr = True
        except OSError:
            pass
        time.sleep(0.3)
        self.ser.reset_input_buffer()
        try:
            dsr_now = bool(self.ser.dsr)
        except OSError:
            dsr_now = False
        self.wait_dsr = (dsr == "on") or (dsr == "auto" and dsr_now)

    def w(self, cmd):
        time.sleep(0.05)
        if self.wait_dsr:
            t0 = time.monotonic()
            while not self.ser.dsr:
                if time.monotonic() - t0 > 2.0:
                    raise IOError("supply never asserted DSR")
                time.sleep(0.005)
        self.ser.write((cmd + "\n").encode("ascii"))
        self.ser.flush()

    def q(self, cmd):
        self.ser.reset_input_buffer()
        self.w(cmd)
        raw = self.ser.readline()
        if not raw.endswith(b"\n"):
            raise TimeoutError(f"no reply to '{cmd}'. Is the supply set to RS-232 (I/O Config), "
                               "9600 baud, None/8, with a null-modem cable?")
        return raw.decode("ascii", "replace").strip()

    def close(self):
        self.ser.close()


class SimLink:
    """Simulated E3648A whose state persists in e3648a_sim_state.json between commands."""

    def __init__(self):
        self.port = "SIMULATOR"
        self.wait_dsr = False
        default = dict(remote=False, sel=1, on=False, track=False, errors=[],
                       out={"1": dict(rng="P8V", v=1.2, i=0.15, ovp=1.3, ovp_on=True,
                                      tripped=False, load=12.6),
                            "2": dict(rng="P8V", v=1.2, i=0.10, ovp=1.3, ovp_on=True,
                                      tripped=False, load=24.5)})
        try:
            with open(SIMFILE) as f:
                self.s = json.load(f)
        except (OSError, ValueError):
            self.s = default

    def close(self):
        with open(SIMFILE, "w") as f:
            json.dump(self.s, f, indent=1)

    def _act(self, n):
        o = self.s["out"][str(n)]
        if not self.s["on"] or o["tripped"]:
            return 0.0, 0.0, ("1" if (o["tripped"] and self.s["on"]) else "0")
        i = o["v"] / o["load"]
        if i > o["i"]:
            return o["i"] * o["load"], o["i"], "1"
        return o["v"], i, "2"

    def _ovp(self):
        for n, o in self.s["out"].items():
            if self.s["on"] and o["ovp_on"] and not o["tripped"] and self._act(n)[0] > o["ovp"]:
                o["tripped"] = True

    def w(self, cmd):
        time.sleep(0.005)
        self._do(cmd)

    def q(self, cmd):
        time.sleep(0.005)
        r = self._do(cmd)
        if r is None:
            raise TimeoutError(f"no reply to '{cmd}'")
        return r

    def _do(self, cmd):
        s = self.s
        head, _, arg = cmd.strip().upper().partition(" ")
        if head == "SYST:REM":
            s["remote"] = True; return None
        if head == "SYST:LOC":
            s["remote"] = False; return None
        if not s["remote"]:
            s["errors"].append('-550,"Command not allowed in local"'); return None
        o = s["out"][str(s["sel"])]
        f = lambda x: f"{x:+.5E}"
        if head == "*IDN?": return "Agilent Technologies,E3648A,0,SIMULATED"
        if head == "SYST:ERR?": return s["errors"].pop(0) if s["errors"] else '+0,"No error"'
        if head == "INST:SEL": s["sel"] = 1 if arg.endswith("1") else 2; return None
        if head == "OUTP": s["on"] = arg in ("ON", "1"); self._ovp(); return None
        if head == "OUTP?": return "1" if s["on"] else "0"
        if head == "OUTP:TRAC?": return "1" if s["track"] else "0"
        if head == "VOLT":
            v = float(arg)
            if not 0 <= v <= RANGES[o["rng"]][0]:
                s["errors"].append('-222,"Data out of range"'); return None
            o["v"] = v; self._ovp(); return None
        if head == "VOLT?": return f(o["v"])
        if head == "CURR":
            i = float(arg)
            if not 0 <= i <= RANGES[o["rng"]][1]:
                s["errors"].append('-222,"Data out of range"'); return None
            o["i"] = i; return None
        if head == "CURR?": return f(o["i"])
        if head == "VOLT:RANG":
            o["rng"] = {"LOW": "P8V", "HIGH": "P20V"}.get(arg, arg)
            o["v"] = min(o["v"], RANGES[o["rng"]][0]); o["i"] = min(o["i"], RANGES[o["rng"]][1])
            return None
        if head == "VOLT:RANG?": return o["rng"]
        if head == "VOLT:PROT": o["ovp"] = float(arg); self._ovp(); return None
        if head == "VOLT:PROT?": return f(o["ovp"])
        if head == "VOLT:PROT:STAT": o["ovp_on"] = arg in ("ON", "1"); self._ovp(); return None
        if head == "VOLT:PROT:STAT?": return "1" if o["ovp_on"] else "0"
        if head == "VOLT:PROT:TRIP?": return "1" if o["tripped"] else "0"
        if head == "VOLT:PROT:CLE": o["tripped"] = False; self._ovp(); return None
        if head == "MEAS:VOLT?": return f(self._act(s["sel"])[0] + random.gauss(0, 2e-4))
        if head == "MEAS:CURR?": return f(max(0.0, self._act(s["sel"])[1] + random.gauss(0, 2e-4)))
        if head.startswith("STAT:QUES:INST:ISUM") and head.endswith(":COND?"):
            return self._act(int(head[19]))[2]
        s["errors"].append(f'-113,"Undefined header ({head})"')
        return None


# ----------------------------------------------------------------------------- supply
class Supply:
    def __init__(self, link):
        self.L = link
        self.sel_n = None

    def remote(self):
        self.L.w("SYST:REM")
        self.sel_n = None

    def local(self):
        self.L.w("SYST:LOC")

    def sel(self, n):
        if self.sel_n != n:
            self.L.w(f"INST:SEL OUT{n}")
            self.sel_n = n

    def idn(self):
        return self.L.q("*IDN?")

    def is_on(self):
        return self.L.q("OUTP?").strip() in ("1", "ON")

    def track(self):
        try:
            return self.L.q("OUTP:TRAC?").strip() in ("1", "ON")
        except TimeoutError:
            return None

    def settings(self, n):
        self.sel(n)
        q = self.L.q
        return dict(rng=q("VOLT:RANG?").upper(), vset=float(q("VOLT?")), ilim=float(q("CURR?")),
                    ovp=float(q("VOLT:PROT?")), ovp_on=q("VOLT:PROT:STAT?") in ("1", "ON"))

    def meas(self, n):
        self.sel(n)
        q = self.L.q
        r = dict(v=float(q("MEAS:VOLT?")), i=float(q("MEAS:CURR?")),
                 trip=q("VOLT:PROT:TRIP?") == "1")
        try:
            r["mode"] = MODES.get(q(f"STAT:QUES:INST:ISUM{n}:COND?").split(".")[0], "?")
        except TimeoutError:
            r["mode"] = "?"
        return r

    def full(self):
        st = {"on": self.is_on()}
        for n in (1, 2):
            st[n] = {**self.settings(n), **self.meas(n)}
        return st

    def set_v(self, n, v):
        self.sel(n)
        self.L.w(f"VOLT {v:.4f}")

    def set_i(self, n, i):
        self.sel(n)
        self.L.w(f"CURR {i:.4f}")

    def set_ovp(self, n, v):
        self.sel(n)
        self.L.w(f"VOLT:PROT {v:.3f}")

    def set_ovp_state(self, n, on):
        self.sel(n)
        self.L.w("VOLT:PROT:STAT " + ("ON" if on else "OFF"))

    def clear_ovp(self, n):
        self.sel(n)
        self.L.w("VOLT:PROT:CLE")

    def set_range(self, n, rng):
        self.sel(n)
        self.L.w(f"VOLT:RANG {rng}")

    def output(self, on):
        self.L.w("OUTP ON" if on else "OUTP OFF")

    def errors(self):
        errs = []
        for _ in range(10):
            e = self.L.q("SYST:ERR?")
            if e.lstrip("+").startswith("0"):
                break
            errs.append(e)
        return errs


# ----------------------------------------------------------------------------- helpers
def log(args, text):
    line = (f"{now().isoformat(timespec='seconds')}  host={socket.gethostname()}  "
            f"port={'SIM' if args.sim else args.port}  {text}")
    with open(LOGFILE, "a") as f:
        f.write(line + "\n")


def print_status(st, idn=None, track=None):
    if idn:
        print(idn)
    print(f"Output switch (both outputs): {'ON' if st['on'] else 'OFF'}"
          + ("    !! TRACK mode is ON (OUT2 follows OUT1)" if track else ""))
    print(f"{'':6}{'range':>15} {'set V':>8} {'limit A':>8} {'OVP V':>7} {'OVP':>4}  "
          f"{'meas V':>8} {'meas A':>8} {'mode':>4} {'headroom':>8}  trip")
    for n in (1, 2):
        o = st[n]
        hr = f"{100 * (1 - o['i'] / o['ilim']):.0f}%" if o["ilim"] > 0 else "n/a"
        print(f"OUT{n}  {RANGES.get(o['rng'], (0, 0, o['rng']))[2]:>15} {o['vset']:8.4f} "
              f"{o['ilim']:8.4f} {o['ovp']:7.3f} {'on' if o['ovp_on'] else 'OFF':>4}  "
              f"{o['v']:8.4f} {o['i']:8.4f} {o['mode']:>4} {hr:>8}  "
              f"{'TRIPPED' if o['trip'] else '-'}")


def confirm(args, lines):
    if args.sim:
        lines = ["[SIMULATOR - the real supply is NOT touched]"] + list(lines)
    print("\n".join(lines))
    if args.yes:
        return True
    try:
        ok = input("Proceed (SIMULATOR)? [y/N] " if args.sim else
                   "Proceed - REAL SUPPLY? [y/N] ").strip().lower() in ("y", "yes")
    except EOFError:
        ok = False
    if not ok:
        print("cancelled - nothing was changed")
    return ok


def report_errors(sup, args, what):
    errs = sup.errors()
    for e in errs:
        print(f"!! instrument error after {what}: {e}")
        log(args, f"instrument error after {what}: {e}")
    return errs


def ramp(sup, segments, rate, rising, label):
    """segments: list of {n: (v0, v1)}. Returns ('done'|'cc'|'interrupted', {n: v_now})."""
    tick = 0.1
    cur = {}
    for seg in segments:
        span = max(abs(v1 - v0) for v0, v1 in seg.values())
        dur = span / rate if rate > 0 else 0
        print(f"{label}: " + ", ".join(f"OUT{n} {v0:.3f} -> {v1:.3f} V" for n, (v0, v1)
                                       in seg.items()) + f"  ({rate:g} V/s, {dur:.0f} s)")
        t0 = time.monotonic()
        last = -9.0
        try:
            while True:
                el = time.monotonic() - t0
                frac = 1.0 if dur <= 0 else min(1.0, el / dur)
                for n, (v0, v1) in seg.items():
                    v = round(v0 + (v1 - v0) * frac, 4)
                    sup.set_v(n, v)
                    cur[n] = v
                if el - last >= 1.0 or frac >= 1.0:
                    last = el
                    parts = []
                    cc = None
                    for n in seg:
                        m = sup.meas(n)
                        parts.append(f"OUT{n} set {cur[n]:.3f} meas {m['v']:.4f} V "
                                     f"{m['i']:.4f} A {m['mode']}")
                        if rising and m["mode"] == "CC":
                            cc = n
                    print("   " + " | ".join(parts), flush=True)
                    if cc:
                        print(f"!! OUT{cc} went into current limit (CC): ramp stopped, "
                              "voltage held. Use 'off' or 'off --now' if needed.")
                        return "cc", cur
                if frac >= 1.0:
                    break
                time.sleep(tick)
        except KeyboardInterrupt:
            return "interrupted", cur
    return "done", cur


def open_supply(args):
    if args.sim:
        return Supply(SimLink())
    port = args.port
    real = os.path.realpath(port)
    names = [port, real]
    for link in glob.glob("/dev/serial/by-id/*"):
        if os.path.realpath(link) == real:
            names.append(link)
    if any(h in n.lower() for n in names for h in PROTECTED):
        sys.exit(f"Refusing {port}: it is a ZCU106 port.")
    if not os.path.exists(port):
        sys.exit(f"{port} does not exist. Is the USB-serial adapter plugged in?")
    try:
        return Supply(SerialLink(port, args.baud, args.dsr))
    except Exception as ex:
        hint = ("\nAdd yourself to 'dialout': sudo usermod -aG dialout $USER"
                if "ermission" in str(ex) else "")
        sys.exit(f"Could not open {port}: {ex}{hint}")


# ----------------------------------------------------------------------------- commands
def cmd_status(sup, args):
    st = sup.full()
    print_status(st, sup.idn(), sup.track())
    for e in sup.errors():
        print(f"error queue: {e}")


def cmd_monitor(sup, args):
    idn = sup.idn()
    st = sup.full()
    print_status(st, idn, sup.track())
    sup.local()
    path = args.csv or os.path.join(HERE, now().strftime("e3648a_monitor_%Y%m%d_%H%M%S.csv"))
    with open(path, "w", newline="") as f:
        f.write(f"# e3648a_ctl monitor {VERSION}; host={socket.gethostname()}; "
                f"port={'SIM' if args.sim else args.port}; idn={idn}; label={args.label}; "
                f"started={now().isoformat()}\n")
        for n in (1, 2):
            o = st[n]
            f.write(f"# OUT{n}: range={o['rng']} vset={o['vset']:.4f} ilim={o['ilim']:.4f} "
                    f"ovp={o['ovp']:.3f} ovp_on={int(o['ovp_on'])}\n")
        wr = csv.writer(f)
        wr.writerow(["timestamp", "output_on", "out1_v", "out1_i", "out1_mode", "out1_trip",
                     "out2_v", "out2_i", "out2_mode", "out2_trip", "warning"])
        print(f"logging to {path}  (Ctrl-C to stop)")
        try:
            while True:
                sup.remote()
                on = sup.is_on()
                m = {n: sup.meas(n) for n in (1, 2)}
                sup.local()
                warn = []
                for n in (1, 2):
                    if m[n]["trip"]:
                        warn.append(f"OUT{n} OVP TRIPPED")
                    if on and m[n]["mode"] == "CC":
                        warn.append(f"OUT{n} IN CURRENT LIMIT")
                    elif st[n]["ilim"] > 0 and m[n]["i"] > args.warn_frac * st[n]["ilim"]:
                        warn.append(f"OUT{n} at {100 * m[n]['i'] / st[n]['ilim']:.0f}% of limit")
                t = now()
                print(f"{t.strftime('%H:%M:%S')}  {'ON ' if on else 'OFF'}  "
                      f"OUT1 {m[1]['v']:7.4f} V {m[1]['i']:7.4f} A {m[1]['mode']:<3} | "
                      f"OUT2 {m[2]['v']:7.4f} V {m[2]['i']:7.4f} A {m[2]['mode']:<3}"
                      + ("  !! " + "; ".join(warn) if warn else ""), flush=True)
                wr.writerow([t.isoformat(timespec="seconds"), int(on),
                             f"{m[1]['v']:.5f}", f"{m[1]['i']:.5f}", m[1]["mode"],
                             int(m[1]["trip"]), f"{m[2]['v']:.5f}", f"{m[2]['i']:.5f}",
                             m[2]["mode"], int(m[2]["trip"]), "; ".join(warn)])
                f.flush()
                time.sleep(args.interval)
        except KeyboardInterrupt:
            print("\nmonitor stopped")


def cmd_set(sup, args):
    n, v = args.n, args.value
    st = sup.full()
    o = st[n]
    vmax = RANGES[o["rng"]][0]
    if not 0 <= v <= vmax:
        sys.exit(f"OUT{n}: {v} V is outside 0..{vmax} V for range {o['rng']}")
    if o["ovp_on"] and v > o["ovp"] - ovp_margin(v):
        sys.exit(f"OUT{n}: {v:.4f} V is too close to OVP {o['ovp']:.3f} V (need at least "
                 f"{ovp_margin(v):.3f} V margin). Raise OVP first: ovp {n} <volts>")
    print_status(st)
    how = (f"ramp at {args.rate:g} V/s (output is ON)" if st["on"] and not args.no_ramp
           else "immediately" + (" (output is ON!)" if st["on"] else " (output is OFF)"))
    if not confirm(args, [f"\nOUT{n}: set voltage {o['vset']:.4f} -> {v:.4f} V, {how}."]):
        return
    log(args, f"set OUT{n} {o['vset']:.4f} -> {v:.4f} V ({how})")
    if st["on"] and not args.no_ramp:
        res, cur = ramp(sup, [{n: (o["vset"], v)}], args.rate, v > o["vset"], "ramp")
        if res == "interrupted":
            print(f"ramp stopped by Ctrl-C at {cur.get(n, o['vset']):.4f} V (held)")
        elif res == "cc":
            print(f"   OUT{n} held at {cur.get(n, o['vset']):.4f} V (target was {v:.4f} V, "
                  f"previous {o['vset']:.4f} V)")
        log(args, f"set OUT{n} ramp result {res}, now {cur.get(n, v):.4f} V")
    else:
        sup.set_v(n, v)
    report_errors(sup, args, "set")
    print_status(sup.full())


def cmd_limit(sup, args):
    n, i = args.n, args.value
    st = sup.full()
    o = st[n]
    imax = RANGES[o["rng"]][1]
    if not 0 < i <= imax:
        sys.exit(f"OUT{n}: {i} A is outside (0, {imax}] A for range {o['rng']}")
    if st["on"] and i < 1.2 * o["i"] and not args.force:
        sys.exit(f"OUT{n} draws {o['i']:.4f} A now; a {i:.4f} A limit would leave less than "
                 "20% headroom and could push it into CC. Use --force if you really mean it.")
    print_status(st)
    if not confirm(args, [f"\nOUT{n}: current limit {o['ilim']:.4f} -> {i:.4f} A."]):
        return
    log(args, f"limit OUT{n} {o['ilim']:.4f} -> {i:.4f} A")
    sup.set_i(n, i)
    report_errors(sup, args, "limit")
    print_status(sup.full())


def cmd_ovp(sup, args):
    n = args.n
    st = sup.full()
    o = st[n]
    val = args.value.lower()
    if val in ("on", "off"):
        on = val == "on"
        if on and o["vset"] > o["ovp"] - ovp_margin(o["vset"]):
            sys.exit(f"OUT{n}: OVP level {o['ovp']:.3f} V is not above the set voltage "
                     f"{o['vset']:.4f} V by enough; set the level first.")
        if not on and not args.force:
            sys.exit("Disabling OVP needs --force.")
        lines = [f"\nOUT{n}: OVP {'ENABLE' if on else 'DISABLE'}."]
        if not confirm(args, lines):
            return
        log(args, f"ovp OUT{n} state -> {'on' if on else 'OFF'}")
        sup.set_ovp_state(n, on)
    else:
        lvl = float(val)
        if not 1.0 <= lvl <= 22.0:
            sys.exit("OVP level must be 1.0 .. 22.0 V")
        if lvl < o["vset"] + ovp_margin(o["vset"]):
            sys.exit(f"OUT{n}: OVP {lvl:.3f} V must be at least {ovp_margin(o['vset']):.3f} V "
                     f"above the set voltage {o['vset']:.4f} V")
        if st["on"] and lvl < o["v"] + ovp_margin(o["v"]):
            sys.exit(f"OUT{n}: OVP {lvl:.3f} V is too close to the measured {o['v']:.4f} V")
        print_status(st)
        if not confirm(args, [f"\nOUT{n}: OVP level {o['ovp']:.3f} -> {lvl:.3f} V."]):
            return
        log(args, f"ovp OUT{n} level {o['ovp']:.3f} -> {lvl:.3f} V")
        sup.set_ovp(n, lvl)
    report_errors(sup, args, "ovp")
    print_status(sup.full())


def cmd_ovp_clear(sup, args):
    n = args.n
    st = sup.full()
    print_status(st)
    if not st[n]["trip"]:
        print(f"OUT{n}: OVP is not tripped; nothing to clear.")
        return
    if not confirm(args, [f"\nClear the OVP trip on OUT{n}? The output returns to its state "
                          "before the trip. Make sure the cause is understood."]):
        return
    log(args, f"ovp-clear OUT{n}")
    sup.clear_ovp(n)
    report_errors(sup, args, "ovp-clear")
    print_status(sup.full())


def cmd_range(sup, args):
    n = args.n
    rng = {"low": "P8V", "high": "P20V"}[args.value.lower()]
    st = sup.full()
    if st["on"]:
        sys.exit("Switch the output off before changing the range.")
    if st[n]["rng"] == rng:
        print(f"OUT{n} is already on {RANGES[rng][2]}.")
        return
    if not confirm(args, [f"OUT{n}: range {st[n]['rng']} -> {RANGES[rng][2]} "
                          "(the set voltage/limit may be clipped to the new range)."]):
        return
    log(args, f"range OUT{n} -> {rng}")
    sup.set_range(n, rng)
    report_errors(sup, args, "range")
    print_status(sup.full())


def _segments(targets, order):
    if order == "together":
        return [dict(targets)]
    first = 1 if order == "1first" else 2
    return [{n: targets[n]} for n in (first, 3 - first) if n in targets]


def _ramp_down_and_off(sup, args, start, targets_restore, order):
    rev = {"1first": "2first", "2first": "1first"}.get(order, order)
    segs = _segments({n: (v, 0.0) for n, v in start.items() if v > 0}, rev)
    res, cur = ramp(sup, segs, args.rate, False, "ramp down") if segs else ("done", {})
    sup.output(False)
    msg = "output OFF" + (" (Ctrl-C during ramp-down: switched off at once)"
                          if res == "interrupted" else " after ramp-down")
    for n, v in targets_restore.items():
        sup.set_v(n, v)
    print(msg + "; set voltages restored to " +
          ", ".join(f"OUT{n} {v:.4f} V" for n, v in targets_restore.items()))
    log(args, msg + f"; restored {targets_restore}")


def cmd_on(sup, args):
    st = sup.full()
    print_status(st, sup.idn(), sup.track())
    if st["on"]:
        print("\nOutput is already ON. Use 'set' to change a level, or 'off'.")
        return
    targets = {n: st[n]["vset"] for n in (1, 2)}
    for n in (1, 2):
        o = st[n]
        if o["trip"]:
            sys.exit(f"OUT{n} OVP is tripped; clear it first (ovp-clear {n}).")
        if o["ovp_on"] and o["vset"] > o["ovp"] - ovp_margin(o["vset"]):
            sys.exit(f"OUT{n}: set voltage {o['vset']:.4f} V too close to OVP {o['ovp']:.3f} V.")
    if not any(v > 0 for v in targets.values()):
        sys.exit("Both set voltages are 0 V; set them first (set 1 <V>, set 2 <V>).")
    lines = ["", "Switch the output ON (the E3648A switches BOTH outputs):"]
    for n in (1, 2):
        o = st[n]
        lines.append(f"  OUT{n}: 0 -> {o['vset']:.4f} V, limit {o['ilim']:.4f} A, OVP "
                     f"{o['ovp']:.3f} V {'on' if o['ovp_on'] else 'OFF'}")
    lines.append("  " + ("no ramp: full voltage at once" if args.no_ramp else
                         f"ramp {args.rate:g} V/s, order: {args.order}"))
    if not confirm(args, lines):
        return
    log(args, f"on: targets {targets}, ramp={'none' if args.no_ramp else args.rate}, "
              f"order={args.order}")
    if args.no_ramp:
        sup.output(True)
        report_errors(sup, args, "on")
        print_status(sup.full())
        log(args, "on: output ON (no ramp)")
        return
    for n in (1, 2):
        sup.set_v(n, 0.0)
    sup.output(True)
    segs = _segments({n: (0.0, v) for n, v in targets.items() if v > 0}, args.order)
    res, cur = ramp(sup, segs, args.rate, True, "ramp up")
    if res == "interrupted":
        print("\nCtrl-C: ramping back down and switching off (Ctrl-C again = off at once)")
        log(args, f"on: interrupted at {cur}; ramping down")
        start = {n: cur.get(n, 0.0) for n in (1, 2)}
        try:
            _ramp_down_and_off(sup, args, start, targets, args.order)
        except KeyboardInterrupt:
            sup.output(False)
            for n, v in targets.items():
                sup.set_v(n, v)
            print("output OFF at once; set voltages restored")
            log(args, "on: second Ctrl-C, output OFF at once")
    elif res == "cc":
        print("   set voltages are now held at " +
              ", ".join(f"OUT{n} {v:.4f} V" for n, v in cur.items()) +
              "; the original targets were " +
              ", ".join(f"OUT{n} {v:.4f} V" for n, v in targets.items()) +
              " (restore with 'set N V' after fixing the cause)")
        log(args, f"on: STOPPED IN CC, held at {cur}; original targets {targets}")
    else:
        log(args, f"on: ramp {res}, now {cur}")
    report_errors(sup, args, "on")
    print_status(sup.full())


def cmd_off(sup, args):
    st = sup.full()
    print_status(st)
    if not st["on"]:
        print("\nOutput is already OFF.")
        return
    targets = {n: st[n]["vset"] for n in (1, 2)}
    how = "AT ONCE (no ramp)" if args.now else f"after ramping down at {args.rate:g} V/s"
    if not confirm(args, ["", f"Switch the output OFF (both outputs) {how}."]):
        return
    log(args, f"off requested ({how}); set voltages {targets}")
    if args.now:
        sup.output(False)
        print("output OFF")
        log(args, "off: output OFF at once")
    else:
        try:
            _ramp_down_and_off(sup, args, targets, targets, args.order)
        except KeyboardInterrupt:
            sup.output(False)
            for n, v in targets.items():
                sup.set_v(n, v)
            print("output OFF at once; set voltages restored")
            log(args, "off: Ctrl-C, output OFF at once")
    report_errors(sup, args, "off")
    print_status(sup.full())


# ----------------------------------------------------------------------------- main
def main(argv=None):
    ap = argparse.ArgumentParser(description="Agilent E3648A terminal control (RS-232)",
                                 formatter_class=argparse.RawDescriptionHelpFormatter,
                                 epilog=__doc__.split("Examples")[1] if "Examples" in __doc__ else "")
    ap.add_argument("--sim", action="store_true", help="use the simulator (state kept in "
                                                       "e3648a_sim_state.json)")
    ap.add_argument("--port", default=DEFAULT_PORT)
    ap.add_argument("--baud", type=int, default=9600)
    ap.add_argument("--dsr", default="auto", choices=["auto", "on", "off"],
                    help="wait for DSR before sending (auto: only if DSR is high at start)")
    ap.add_argument("--yes", "-y", action="store_true", help="don't ask for confirmation")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("status")
    p = sub.add_parser("monitor")
    p.add_argument("--interval", type=float, default=5.0)
    p.add_argument("--label", default="")
    p.add_argument("--csv", default="")
    p.add_argument("--warn-frac", type=float, default=0.8)
    for name, typ in (("set", float), ("limit", float)):
        p = sub.add_parser(name)
        p.add_argument("n", type=int, choices=(1, 2))
        p.add_argument("value", type=typ)
        p.add_argument("--rate", type=float, default=0.1, help="ramp rate V/s (set)")
        p.add_argument("--no-ramp", action="store_true")
        p.add_argument("--force", action="store_true")
    p = sub.add_parser("ovp")
    p.add_argument("n", type=int, choices=(1, 2))
    p.add_argument("value", help="volts, or on/off")
    p.add_argument("--force", action="store_true")
    p = sub.add_parser("ovp-clear")
    p.add_argument("n", type=int, choices=(1, 2))
    p = sub.add_parser("range")
    p.add_argument("n", type=int, choices=(1, 2))
    p.add_argument("value", choices=("low", "high"))
    for name in ("on", "off"):
        p = sub.add_parser(name)
        p.add_argument("--rate", type=float, default=0.1, help="ramp rate V/s")
        p.add_argument("--order", default="together", choices=("together", "1first", "2first"))
        p.add_argument("--no-ramp", action="store_true", help="(on) switch on at full voltage")
        p.add_argument("--now", action="store_true", help="(off) switch off at once")
    args = ap.parse_args(argv)
    if getattr(args, "rate", 0.1) <= 0 or getattr(args, "rate", 0.1) > 5:
        sys.exit("--rate must be in (0, 5] V/s")

    sup = open_supply(args)
    if args.sim:
        print("=== SIMULATOR MODE: nothing is sent to the real E3648A ===")
    try:
        sup.remote()
        {"status": cmd_status, "monitor": cmd_monitor, "set": cmd_set, "limit": cmd_limit,
         "ovp": cmd_ovp, "ovp-clear": cmd_ovp_clear, "range": cmd_range, "on": cmd_on,
         "off": cmd_off}[args.cmd](sup, args)
    except TimeoutError as ex:
        print(f"ERROR: {ex}")
        return 2
    finally:
        try:
            sup.local()
        except Exception:
            pass
        sup.L.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
