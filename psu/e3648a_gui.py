#!/usr/bin/env python3
"""
e3648a_gui.py - front-panel style controller for the Agilent/Keysight E3648A
dual-output DC power supply (2 x 0-8 V/5 A or 0-20 V/2.5 A) over RS-232.

Features
  * VFD-style display of both outputs (measured V, I, CV/CC, range, OVP)
  * Per-output range, voltage, current limit and OVP settings
  * Software voltage ramp (default 0.1 V/s) for turn-on, turn-off and level changes
  * Output On/Off during a ramp-up ramps back down; pressed again, switches off at once
  * Emergency off (immediate OUTP OFF)
  * Live plot of V and I versus time (zoom/pan, save PNG) and CSV logging
  * Built-in simulator (--sim) for trying it without the instrument

Important instrument facts (E364xA User's and Service Guide, E3646-90001)
  * RS-232: DTE device -> use a NULL-MODEM cable. 1 start bit, 2 stop bits fixed,
    None/8 (default), Even/7 or Odd/7, 300-9600 baud (default 9600), DTR/DSR handshake.
  * SYSTem:REMote must be sent before other commands over RS-232 (error -550 otherwise).
  * *RST sets OVP to 22 V, range to Low, output OFF -> this program does NOT send *RST
    unless you ask for it.
  * There is ONE output on/off switch (OUTPut has no output selector); this program
    therefore treats OUTP ON/OFF as switching BOTH outputs, and holds any output you
    mark "not used" at 0 V.

Tested only against the built-in simulator, not against a real E3648A.

Usage
  python e3648a_gui.py                 # real instrument
  python e3648a_gui.py --sim           # simulator
  python e3648a_gui.py --scale 1.5     # bigger/smaller UI on high-DPI screens
  python e3648a_gui.py --geometry 1400x850
  python e3648a_gui.py --port /dev/serial/by-id/usb-FTDI_...-if00-port0
"""

import argparse
import csv
import datetime as dt
import glob
import os
import queue
import random
import re
import socket
import sys
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox, filedialog

try:
    import serial
    import serial.tools.list_ports
except ImportError:  # simulator still works without pyserial
    serial = None

import matplotlib
matplotlib.use("TkAgg")
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk

APP_VERSION = "1.0 (2026-11-24)"

# E3648A programming limits (User's Guide, SCPI reference): range -> (Vmax, Imax, label)
RANGES = {"P8V": (8.24, 5.15, "8V"), "P20V": (20.60, 2.575, "20V")}
OVP_MIN, OVP_MAX = 1.0, 22.0
MODE_NAMES = {2: "CV", 1: "CC", 0: "OFF", 3: "FAIL"}

# Ports that belong to the ZCU106 on this DAQ machine: refuse them by default.
PROTECTED_PORT_HINTS = ("xilinx", "zcu106", "cp2108")
PROTECTED_VIDPID = {(0x10C4, 0xEA71)}  # Silicon Labs CP2108 quad UART (ZCU106 J83)


# --------------------------------------------------------------------------- helpers
def parse_value(text, unit):
    """'1.2', '1.2V', '150m', '150 mA', '0.15' -> float in base units."""
    s = str(text).strip().replace(" ", "")
    m = re.fullmatch(r"([-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)([kmuµ]?)(?:%s|%s)?"
                     % (unit.upper(), unit.lower()), s)
    if not m:
        raise ValueError(f"cannot read '{text}' as a value in {unit}")
    scale = {"": 1.0, "k": 1e3, "m": 1e-3, "u": 1e-6, "µ": 1e-6}[m.group(2)]
    return float(m.group(1)) * scale


def fmt(x, nd=4):
    return "-" if x is None else f"{x:.{nd}f}"


def list_serial_ports():
    """Return list of (device, description, protected) tuples."""
    out, seen = [], set()
    vidpid = {}
    if serial is not None:
        for p in serial.tools.list_ports.comports():
            vidpid[os.path.realpath(p.device)] = (p.vid, p.pid, p.description or "")
    if sys.platform.startswith("linux"):
        for link in sorted(glob.glob("/dev/serial/by-id/*")):
            real = os.path.realpath(link)
            seen.add(real)
            vp = vidpid.get(real, (None, None, ""))
            prot = (any(h in link.lower() for h in PROTECTED_PORT_HINTS)
                    or (vp[0], vp[1]) in PROTECTED_VIDPID)
            out.append((link, f"{os.path.basename(link)} -> {real}", prot))
        for pat in ("/dev/ttyUSB*", "/dev/ttyACM*"):
            for dev in sorted(glob.glob(pat)):
                if dev not in seen:
                    vp = vidpid.get(dev, (None, None, ""))
                    out.append((dev, f"{dev} {vp[2]}", (vp[0], vp[1]) in PROTECTED_VIDPID))
                    seen.add(dev)
        for i in range(4):
            dev = f"/dev/ttyS{i}"
            if os.path.exists(dev) and dev not in seen:
                out.append((dev, f"{dev} (built-in serial)", False))
    elif serial is not None:
        for p in serial.tools.list_ports.comports():
            prot = (p.vid, p.pid) in PROTECTED_VIDPID or any(
                h in (p.description or "").lower() for h in PROTECTED_PORT_HINTS)
            out.append((p.device, f"{p.device} {p.description}", prot))
    return out


def port_is_protected(dev):
    real = os.path.realpath(dev)
    for d, _desc, prot in list_serial_ports():
        if prot and (d == dev or os.path.realpath(d) == real):
            return True
    return any(h in dev.lower() for h in PROTECTED_PORT_HINTS)


# --------------------------------------------------------------------------- transports
class SerialTransport:
    """RS-232 link to the E3648A. Paces commands and honours DTR/DSR in software."""

    def __init__(self, port, baud=9600, parity="N", wait_dsr=True, gap_s=0.05, timeout=2.0):
        if serial is None:
            raise RuntimeError("pyserial is not installed (pip install pyserial)")
        bytesize = serial.EIGHTBITS if parity == "N" else serial.SEVENBITS
        self.ser = serial.Serial(port, baudrate=baud, bytesize=bytesize, parity=parity,
                                 stopbits=serial.STOPBITS_TWO, timeout=timeout,
                                 write_timeout=timeout, xonxoff=False, rtscts=False,
                                 dsrdtr=False, exclusive=True)
        try:
            self.ser.dtr = True       # tell the supply we are ready to receive
        except OSError:               # port without modem-control lines
            pass
        self.wait_dsr = wait_dsr
        self.gap_s = gap_s
        self.timeout = timeout
        self._last = 0.0
        time.sleep(0.2)
        self.ser.reset_input_buffer()

    def _wait_ready(self):
        wait = self.gap_s - (time.monotonic() - self._last)
        if wait > 0:
            time.sleep(wait)
        if self.wait_dsr:
            t0 = time.monotonic()
            while not self.ser.dsr:
                if time.monotonic() - t0 > self.timeout:
                    raise IOError("supply never asserted DSR: check the null-modem cable, "
                                  "or untick 'Wait for DSR' on the Connection tab")
                time.sleep(0.005)

    def write(self, cmd):
        self._wait_ready()
        self.ser.write((cmd + "\n").encode("ascii"))
        self.ser.flush()
        self._last = time.monotonic()

    def query(self, cmd):
        self.ser.reset_input_buffer()
        self.write(cmd)
        line = self.ser.readline()
        self._last = time.monotonic()
        if not line.endswith(b"\n"):
            raise TimeoutError(f"no reply to '{cmd}' (baud/parity/cable? is RS-232 selected "
                               "in I/O Config?)")
        return line.decode("ascii", "replace").strip()

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass


class SimSupply:
    """Small model of an E3648A with a resistive load on each output (for --sim)."""

    def __init__(self, loads=(18.0, 18.0)):
        self.remote = False
        self.sel = 1
        self.on = False
        self.track = False
        self.errors = []
        self.out = {}
        for n in (1, 2):
            self.out[n] = dict(rng="P8V", v=0.0, i=5.0, ovp=22.0, ovp_on=True,
                               tripped=False, load=loads[n - 1])

    def actual(self, n):
        o = self.out[n]
        if not self.on or o["tripped"]:
            return 0.0, 0.0, (1 if o["tripped"] and self.on else 0)
        i = o["v"] / o["load"]
        if i > o["i"]:
            return o["i"] * o["load"], o["i"], 1
        return o["v"], i, 2

    def _check_ovp(self):
        for n, o in self.out.items():
            v, _, _ = self.actual(n)
            if self.on and o["ovp_on"] and not o["tripped"] and v > o["ovp"]:
                o["tripped"] = True

    def force_trip(self, n):
        self.out[n]["tripped"] = True

    def handle(self, cmd):
        c = cmd.strip().upper()
        head, _, arg = c.partition(" ")
        arg = arg.strip()
        if head in ("SYST:REM", "SYSTEM:REMOTE", "SYST:RWL"):
            self.remote = True
            return None
        if head in ("SYST:LOC", "SYSTEM:LOCAL"):
            self.remote = False
            return None
        if not self.remote:
            self.errors.append('-550,"Command not allowed in local"')
            return None
        o = self.out[self.sel]
        try:
            if head == "*IDN?":
                return "Agilent Technologies,E3648A,0,SIMULATED"
            if head == "*CLS":
                self.errors.clear(); return None
            if head == "*RST":
                self.on = False; self.track = False; self.sel = 1
                for x in self.out.values():
                    x.update(rng="P8V", v=0.0, i=5.0, ovp=22.0, ovp_on=True, tripped=False)
                return None
            if head == "SYST:ERR?":
                return self.errors.pop(0) if self.errors else '+0,"No error"'
            if head == "INST:SEL":
                self.sel = 1 if arg.endswith("1") else 2; return None
            if head == "INST:SEL?":
                return f"OUTP{self.sel}"
            if head == "VOLT":
                v = float(arg)
                if not 0 <= v <= RANGES[o["rng"]][0]:
                    self.errors.append('-222,"Data out of range"'); return None
                o["v"] = v; self._check_ovp(); return None
            if head == "VOLT?":
                return f"{o['v']:+.5E}"
            if head == "CURR":
                i = float(arg)
                if not 0 <= i <= RANGES[o["rng"]][1]:
                    self.errors.append('-222,"Data out of range"'); return None
                o["i"] = i; self._check_ovp(); return None
            if head == "CURR?":
                return f"{o['i']:+.5E}"
            if head == "VOLT:RANG":
                r = {"LOW": "P8V", "HIGH": "P20V"}.get(arg, arg)
                o["rng"] = r
                o["v"] = min(o["v"], RANGES[r][0]); o["i"] = min(o["i"], RANGES[r][1])
                return None
            if head == "VOLT:RANG?":
                return o["rng"]
            if head == "VOLT:PROT":
                o["ovp"] = float(arg); self._check_ovp(); return None
            if head == "VOLT:PROT?":
                return f"{o['ovp']:+.5E}"
            if head == "VOLT:PROT:STAT":
                o["ovp_on"] = arg in ("ON", "1"); self._check_ovp(); return None
            if head == "VOLT:PROT:STAT?":
                return "1" if o["ovp_on"] else "0"
            if head == "VOLT:PROT:TRIP?":
                return "1" if o["tripped"] else "0"
            if head == "VOLT:PROT:CLE":
                o["tripped"] = False; self._check_ovp(); return None
            if head in ("MEAS:VOLT?", "MEAS?"):
                v, _, _ = self.actual(self.sel)
                return f"{v + random.gauss(0, 0.0003):+.5E}"
            if head == "MEAS:CURR?":
                _, i, _ = self.actual(self.sel)
                return f"{max(0.0, i + random.gauss(0, 0.0002)):+.5E}"
            if head == "OUTP":
                self.on = arg in ("ON", "1"); self._check_ovp(); return None
            if head == "OUTP?":
                return "1" if self.on else "0"
            if head == "OUTP:TRAC?":
                return "1" if self.track else "0"
            m = re.fullmatch(r"STAT:QUES:INST:ISUM([12]):COND\?", head)
            if m:
                return str(self.actual(int(m.group(1)))[2])
        except ValueError:
            self.errors.append('-104,"Data type error"'); return None
        self.errors.append(f'-113,"Undefined header" ({head})')
        return None


class SimTransport:
    def __init__(self, supply=None, latency=0.01):
        self.sim = supply or SimSupply()
        self.latency = latency

    def write(self, cmd):
        time.sleep(self.latency)
        self.sim.handle(cmd)

    def query(self, cmd):
        time.sleep(self.latency * 2)
        r = self.sim.handle(cmd)
        if r is None:
            raise TimeoutError(f"no reply to '{cmd}'")
        return r

    def close(self):
        pass


# --------------------------------------------------------------------------- instrument
class E3648A:
    def __init__(self, transport):
        self.t = transport
        self._sel = None

    def init_remote(self, do_reset=False):
        self.t.write("SYST:REM")
        self.t.write("*CLS")
        if do_reset:
            self.t.write("*RST")
        self._sel = None
        return self.t.query("*IDN?")

    def local(self):
        self.t.write("SYST:LOC")

    def select(self, n):
        if self._sel != n:
            self.t.write(f"INST:SEL OUT{n}")
            self._sel = n

    def qf(self, cmd):
        return float(self.t.query(cmd))

    def read_settings(self, n):
        self.select(n)
        return dict(vset=self.qf("VOLT?"), ilim=self.qf("CURR?"),
                    rng=self.t.query("VOLT:RANG?").strip().upper(),
                    ovp=self.qf("VOLT:PROT?"),
                    ovp_on=self.t.query("VOLT:PROT:STAT?").strip() in ("1", "ON"))

    def read_fast(self, n):
        self.select(n)
        r = dict(vmeas=self.qf("MEAS:VOLT?"), imeas=self.qf("MEAS:CURR?"),
                 tripped=self.t.query("VOLT:PROT:TRIP?").strip() == "1")
        try:
            r["cond"] = int(float(self.t.query(f"STAT:QUES:INST:ISUM{n}:COND?")))
        except Exception:
            r["cond"] = None
        return r

    def output_state(self):
        return self.t.query("OUTP?").strip() in ("1", "ON")

    def track_state(self):
        try:
            return self.t.query("OUTP:TRAC?").strip() in ("1", "ON")
        except Exception:
            return None

    def set_output(self, on):
        self.t.write("OUTP ON" if on else "OUTP OFF")

    def set_voltage(self, n, v):
        self.select(n)
        self.t.write(f"VOLT {v:.4f}")

    def set_static(self, n, rng=None, ilim=None, ovp=None, ovp_on=None):
        self.select(n)
        if rng:
            self.t.write(f"VOLT:RANG {rng}")
        if ilim is not None:
            self.t.write(f"CURR {ilim:.4f}")
        if ovp is not None:
            self.t.write(f"VOLT:PROT {ovp:.3f}")
        if ovp_on is not None:
            self.t.write("VOLT:PROT:STAT " + ("ON" if ovp_on else "OFF"))

    def clear_ovp(self, n):
        self.select(n)
        self.t.write("VOLT:PROT:CLE")

    def errors(self):
        errs = []
        for _ in range(10):
            e = self.t.query("SYST:ERR?")
            if e.lstrip("+").startswith("0"):
                break
            errs.append(e)
        return errs

    def close(self):
        self.t.close()


# --------------------------------------------------------------------------- worker
class Worker(threading.Thread):
    """Owns the instrument. All I/O happens here; results go to out_q."""

    def __init__(self, inst, out_q, poll_s=1.0, do_reset=False):
        super().__init__(daemon=True)
        self.inst, self.out_q, self.poll_s, self.do_reset = inst, out_q, poll_s, do_reset
        self.cmd_q = queue.Queue()
        self.abort = threading.Event()
        self.reverse = threading.Event()   # On/Off pressed during a ramp-up: ramp back down
        self.stop_flag = threading.Event()
        self.settings = {1: {}, 2: {}}
        self.fast = {1: {}, 2: {}}
        self.on = False
        self.busy = ""
        self._full_counter = 0

    # -- messaging
    def post(self, kind, payload=None):
        self.out_q.put((kind, payload))

    def event(self, text):
        self.post("event", text)

    def snapshot(self, event=""):
        self.post("reading", dict(t=time.time(), on=self.on, busy=self.busy, event=event,
                                  out={n: {**self.settings[n], **self.fast[n]} for n in (1, 2)}))

    # -- polling
    def full_read(self):
        for n in (1, 2):
            self.settings[n] = self.inst.read_settings(n)
        self.on = self.inst.output_state()

    def fast_read(self, outs=(1, 2)):
        for n in outs:
            r = self.inst.read_fast(n)
            if r["tripped"] and not self.fast[n].get("tripped"):
                self.event(f"OUT{n}: OVERVOLTAGE PROTECTION TRIPPED")
                self.post("alert", f"OUT{n} overvoltage protection tripped.\n"
                                   "Find the cause before clearing it.")
            self.fast[n] = r

    def run(self):
        try:
            idn = self.inst.init_remote(self.do_reset)
            track = self.inst.track_state()
            self.full_read()
            self.fast_read()
            self.post("connected", dict(idn=idn, track=track))
            if "E3648A" not in idn.upper():
                self.post("alert", f"Instrument identifies as:\n{idn}\n\nThis program was "
                                   "written for the E3648A; ranges may differ.")
            if track:
                self.post("alert", "TRACK mode is ON on the supply: OUT2 follows OUT1.\n"
                                   "Turn tracking off on the front panel before using "
                                   "independent settings.")
            for e in self.inst.errors():
                self.event(f"instrument error queue: {e}")
            self.snapshot("connected")
        except Exception as ex:
            self.post("failed", str(ex))
            try:
                self.inst.close()
            except Exception:
                pass
            return

        next_poll = time.monotonic() + self.poll_s
        try:
            while not self.stop_flag.is_set():
                if self.abort.is_set():
                    self._emergency_off("emergency off")
                timeout = max(0.0, next_poll - time.monotonic())
                try:
                    item = self.cmd_q.get(timeout=timeout)
                except queue.Empty:
                    item = None
                if self.stop_flag.is_set():
                    break
                if item is not None:
                    try:
                        self._do(*item)
                    except Exception as ex:
                        self.busy = ""
                        self.post("error", f"{item[0]}: {ex}")
                    continue
                try:
                    self._full_counter += 1
                    if self._full_counter >= 10:
                        self._full_counter = 0
                        self.full_read()
                    else:
                        self.on = self.inst.output_state()
                    self.fast_read()
                    self.snapshot()
                except Exception as ex:
                    self.post("error", f"poll: {ex}")
                next_poll = time.monotonic() + self.poll_s
        finally:
            try:
                self.inst.local()
            except Exception:
                pass
            self.inst.close()
            self.post("disconnected", None)

    # -- commands
    def _emergency_off(self, why):
        self.abort.clear()
        try:
            self.inst.set_output(False)
        finally:
            self.on = False
            self.busy = ""
            while True:  # drop anything queued behind the emergency
                try:
                    self.cmd_q.get_nowait()
                except queue.Empty:
                    break
            self.event(f"OUTPUT OFF ({why})")
            try:
                self.full_read(); self.fast_read()
            except Exception:
                pass
            self.snapshot(why)

    def _check_errors(self, what):
        for e in self.inst.errors():
            self.event(f"instrument error after {what}: {e}")
            self.post("alert", f"Instrument reported an error after {what}:\n{e}")

    def _ramp(self, segments, rate, step, stop_on_cc, rising):
        """segments: list of {n: (v0, v1)}; each dict ramps its outputs together.
        Returns 'done', 'aborted', 'cc' or 'ovp'."""
        tick = max(step / rate, 0.1)
        for seg in segments:
            span = max(abs(v1 - v0) for v0, v1 in seg.values())
            dur = span / rate if rate > 0 else 0.0
            self.event("ramp " + ", ".join(f"OUT{n} {v0:.3f}->{v1:.3f} V" for n, (v0, v1)
                                           in seg.items()) + f" at {rate:g} V/s ({dur:.1f} s)")
            t0 = time.monotonic()
            last_meas = -1.0
            while True:
                if self.abort.is_set():
                    return "aborted"
                if rising and self.reverse.is_set():
                    self.reverse.clear()
                    return "reversed"
                el = time.monotonic() - t0
                frac = 1.0 if dur <= 0 else min(1.0, el / dur)
                for n, (v0, v1) in seg.items():
                    v = round(v0 + (v1 - v0) * frac, 4)
                    self.inst.set_voltage(n, v)
                    self.settings[n]["vset"] = v
                if el - last_meas >= 0.5 or frac >= 1.0:
                    last_meas = el
                    self.fast_read(tuple(seg))
                    self.snapshot()
                    for n in seg:
                        if self.fast[n].get("tripped"):
                            return "ovp"
                        if stop_on_cc and rising and self.fast[n].get("cond") == 1:
                            self.event(f"OUT{n} reached its current limit (CC) at "
                                       f"{self.settings[n]['vset']:.3f} V; ramp stopped")
                            self.post("alert", f"OUT{n} went into current limit (CC) during "
                                               f"the ramp at {self.settings[n]['vset']:.3f} V.\n"
                                               "The ramp was stopped and the voltage is held.\n"
                                               "Use OUTPUT OFF / EMERGENCY OFF if needed.")
                            return "cc"
                if frac >= 1.0:
                    break
                time.sleep(max(0.0, tick - ((time.monotonic() - t0) - el)))
        return "done"

    def _reverse_down(self, ramp):
        self.event("On/Off pressed during ramp-up: ramping back down")
        used = {n: self.settings[n].get("vset", 0.0) > 0 for n in (1, 2)}
        self._do("off", used, ramp)

    @staticmethod
    def _segments(targets, order):
        """targets {n:(v0,v1)} -> list of segments according to order."""
        ns = sorted(targets)
        if order == "simultaneous" or len(ns) < 2:
            return [dict(targets)]
        first = 1 if order == "OUT1 first" else 2
        seq = [first] + [n for n in ns if n != first]
        return [{n: targets[n]} for n in seq if n in targets]

    def _do(self, kind, *args):
        if kind == "static":            # n, rng, ilim, ovp, ovp_on
            n, rng, ilim, ovp, ovp_on = args
            vset = self.settings[n].get("vset", 0.0)
            # program OVP so it is never below the present set voltage
            if ovp is not None and ovp <= vset:
                self.post("alert", f"OUT{n}: new OVP {ovp:.3f} V is not above the present "
                                   f"set voltage {vset:.3f} V; lower the voltage first.")
                return
            if rng and rng != self.settings[n].get("rng") and self.on:
                self.post("alert", "Change the range only with the output OFF.")
                return
            self.inst.set_static(n, rng if rng != self.settings[n].get("rng") else None,
                                 ilim, ovp, ovp_on)
            self._check_errors(f"settings OUT{n}")
            self.full_read(); self.fast_read()
            self.event(f"OUT{n} settings: range {self.settings[n]['rng']}, limit "
                       f"{self.settings[n]['ilim']:.4f} A, OVP {self.settings[n]['ovp']:.3f} V "
                       f"({'on' if self.settings[n]['ovp_on'] else 'OFF'})")
            self.snapshot(f"OUT{n} settings applied")

        elif kind == "level":           # n, v_target, ramp(dict or None)
            n, v1, ramp = args
            v0 = self.settings[n].get("vset", 0.0)
            if ramp and self.on:
                self.busy = "RAMP UP" if v1 > v0 else "RAMP DOWN"
                res = self._ramp([{n: (v0, v1)}], ramp["rate"], ramp["step"],
                                 ramp["stop_on_cc"], v1 > v0)
                self.busy = ""
                if res == "aborted":
                    self._emergency_off("emergency off during ramp")
                    return
                if res == "reversed":
                    self._reverse_down(ramp)
                    return
            else:
                self.inst.set_voltage(n, v1)
            self._check_errors(f"OUT{n} level")
            self.full_read(); self.fast_read()
            self.event(f"OUT{n} set voltage now {self.settings[n]['vset']:.4f} V")
            self.snapshot(f"OUT{n} level")

        elif kind == "on":              # targets {n: v}, used {n: bool}, ramp or None
            targets, used, ramp = args
            for n in (1, 2):
                if not used[n]:
                    self.inst.set_voltage(n, 0.0)
                    self.settings[n]["vset"] = 0.0
            if ramp:
                for n in targets:
                    self.inst.set_voltage(n, 0.0)
                    self.settings[n]["vset"] = 0.0
                self.inst.set_output(True)
                self.on = True
                self.event("OUTPUT ON at 0 V")
                self.busy = "RAMP UP"
                segs = self._segments({n: (0.0, v) for n, v in targets.items()}, ramp["order"])
                res = self._ramp(segs, ramp["rate"], ramp["step"], ramp["stop_on_cc"], True)
                self.busy = ""
                if res == "aborted":
                    self._emergency_off("emergency off during ramp-up")
                    return
                if res == "reversed":
                    self._reverse_down(ramp)
                    return
                self.event(f"ramp-up finished ({res})")
            else:
                for n, v in targets.items():
                    self.inst.set_voltage(n, v)
                self.inst.set_output(True)
                self.on = True
                self.event("OUTPUT ON (no ramp)")
            self._check_errors("output on")
            self.full_read(); self.fast_read()
            self.snapshot("output on")

        elif kind == "off":             # used {n: bool}, ramp or None
            used, ramp = args
            if ramp and self.on:
                self.reverse.clear()
                self.busy = "RAMP DOWN"
                cur = {n: self.settings[n].get("vset", 0.0) for n in (1, 2) if used[n]}
                order = ramp["order"]
                rev = {"OUT1 first": "OUT2 first", "OUT2 first": "OUT1 first"}.get(order, order)
                segs = self._segments({n: (v, 0.0) for n, v in cur.items()}, rev)
                res = self._ramp(segs, ramp["rate"], ramp["step"], False, False)
                self.busy = ""
                if res == "aborted":
                    self._emergency_off("emergency off during ramp-down")
                    return
            self.inst.set_output(False)
            self.on = False
            self.event("OUTPUT OFF" + (" after ramp-down (set voltages left at 0 V)"
                                       if ramp else ""))
            self._check_errors("output off")
            self.full_read(); self.fast_read()
            self.snapshot("output off")

        elif kind == "clear_ovp":
            n = args[0]
            self.inst.clear_ovp(n)
            self._check_errors(f"OVP clear OUT{n}")
            self.full_read(); self.fast_read()
            self.event(f"OUT{n} OVP clear requested; tripped={self.fast[n].get('tripped')}")
            self.snapshot(f"OUT{n} OVP clear")

        elif kind == "estop":
            self._emergency_off("emergency off")

        elif kind == "errors":
            errs = self.inst.errors()
            self.post("info", "\n".join(errs) if errs else "No errors")

        elif kind == "refresh":
            self.full_read(); self.fast_read(); self.snapshot()


# --------------------------------------------------------------------------- GUI
VFD_BG, VFD_FG, VFD_DIM = "#071312", "#4ff0e0", "#17403c"
PANEL_BG, KEY_BG = "#e4e2dc", "#cfcdc6"


class App:
    def __init__(self, root, args):
        self.root, self.args = root, args
        self.worker = None
        self.out_q = queue.Queue()
        self.connected = False
        self.last = None
        self.selected = 1
        self.show_limits = False
        self.t0 = None
        self.data = {k: [] for k in ("t", "v1", "i1", "v2", "i2")}
        self.csv_file = None
        self.csv_writer = None
        self.csv_path = None
        self.ask = messagebox.askyesno        # replaceable in tests
        self.ask3 = messagebox.askyesnocancel
        self.warn = messagebox.showwarning
        self._dirty_plot = False

        root.title("E3648A Dual Output DC Power Supply - RS-232 control")
        root.configure(bg=PANEL_BG)
        root.protocol("WM_DELETE_WINDOW", self.on_close)
        self._build()
        self.refresh_ports()
        root.after(100, self._pump)
        root.after(1000, self._redraw_plot)

    # ---------------------------------------------------------------- layout
    def _build(self):
        st = ttk.Style()
        try:
            st.theme_use("clam")
        except tk.TclError:
            pass
        st.configure("Key.TButton", padding=(4, 4))
        st.configure("Big.TButton", padding=(8, 6), font=("TkDefaultFont", 10, "bold"))
        st.configure("Stop.TButton", padding=(8, 6), foreground="white",
                     background="#b3261e", font=("TkDefaultFont", 10, "bold"))
        st.map("Stop.TButton", background=[("active", "#d0342a")])
        st.configure("Sel.TLabelframe.Label", foreground="#0b6e66",
                     font=("TkDefaultFont", 10, "bold"))

        main = ttk.Frame(self.root, padding=8)
        main.pack(fill="both", expand=True)
        left = ttk.Frame(main)
        left.pack(side="left", fill="both", expand=True)
        right = ttk.Frame(main)
        right.pack(side="right", fill="y", padx=(8, 0))

        # --- title strip + VFD
        head = tk.Frame(left, bg="#2b2b2b", padx=10, pady=8)
        head.pack(fill="x")
        tk.Label(head, text="Agilent  E3648A   0-8V,5A / 0-20V,2.5A", bg="#2b2b2b",
                 fg="#e8e8e8", font=("Helvetica", 12, "bold")).pack(anchor="w")
        tk.Label(head, text="Dual Output DC Power Supply  (remote control over RS-232)",
                 bg="#2b2b2b", fg="#bdbdbd", font=("Helvetica", 9)).pack(anchor="w")
        vfd = tk.Frame(head, bg=VFD_BG, padx=12, pady=8, highlightthickness=2,
                       highlightbackground="#111")
        vfd.pack(fill="x", pady=(6, 0))
        self.vfd = {}
        mono = "Courier"
        for col, n in enumerate((1, 2)):
            f = tk.Frame(vfd, bg=VFD_BG)
            f.grid(row=0, column=col, sticky="nsew", padx=10)
            vfd.grid_columnconfigure(col, weight=1)
            t = tk.Label(f, text=f"OUT{n}", bg=VFD_BG, fg=VFD_FG, font=(mono, 11, "bold"))
            t.pack(anchor="w")
            v = tk.Label(f, text="--.---- V", bg=VFD_BG, fg=VFD_FG, font=(mono, 26, "bold"))
            v.pack(anchor="w")
            i = tk.Label(f, text="-.---- A", bg=VFD_BG, fg=VFD_FG, font=(mono, 20, "bold"))
            i.pack(anchor="w")
            ann = tk.Frame(f, bg=VFD_BG)
            ann.pack(anchor="w", pady=(2, 0))
            a = {}
            for key in ("CV", "CC", "8V", "20V", f"OVP{n}", "TRIP", "LIMIT"):
                a[key] = tk.Label(ann, text=key, bg=VFD_BG, fg=VFD_DIM,
                                  font=(mono, 9, "bold"), padx=3)
                a[key].pack(side="left")
            self.vfd[n] = dict(title=t, v=v, i=i, ann=a)
        g = tk.Frame(vfd, bg=VFD_BG)
        g.grid(row=1, column=0, columnspan=2, sticky="w", padx=10, pady=(6, 0))
        self.ann_global = {}
        for key in ("OFF", "ON", "RMT", "RAMP", "TRACK", "LOG", "SIM"):
            self.ann_global[key] = tk.Label(g, text=key, bg=VFD_BG, fg=VFD_DIM,
                                            font=(mono, 9, "bold"), padx=4)
            self.ann_global[key].pack(side="left")

        # --- keys (front panel)
        keys = tk.Frame(left, bg=PANEL_BG, pady=8)
        keys.pack(fill="x")
        kf = ttk.Frame(keys)
        kf.pack(fill="x")
        grp = ttk.LabelFrame(kf, text="Output", padding=4)
        grp.pack(side="left", padx=4)
        self.key_out = {}
        for n in (1, 2):
            self.key_out[n] = ttk.Button(grp, text=str(n), style="Key.TButton", width=3,
                                         command=lambda n=n: self.select_output(n))
            self.key_out[n].pack(side="left", padx=2)
        grp = ttk.LabelFrame(kf, text="Voltage Range", padding=4)
        grp.pack(side="left", padx=4)
        ttk.Button(grp, text="Low", style="Key.TButton", width=5,
                   command=lambda: self.key_range("P8V")).pack(side="left", padx=2)
        ttk.Button(grp, text="High", style="Key.TButton", width=5,
                   command=lambda: self.key_range("P20V")).pack(side="left", padx=2)
        ttk.Button(grp, text="Over\nVoltage", style="Key.TButton", width=8,
                   command=self.key_ovp).pack(side="left", padx=2)
        ttk.Button(grp, text="Display\nLimit", style="Key.TButton", width=8,
                   command=self.key_limit).pack(side="left", padx=2)
        grp = ttk.Frame(kf, padding=4)
        grp.pack(side="right", padx=4)
        self.btn_onoff = ttk.Button(grp, text="Output\nOn/Off", style="Big.TButton",
                                    command=self.key_onoff)
        self.btn_onoff.pack(side="left", padx=4)
        ttk.Button(grp, text="EMERGENCY\nOFF", style="Stop.TButton",
                   command=self.emergency).pack(side="left", padx=4)

        # --- plot
        dpi = max(60, int(self.root.winfo_fpixels("1i")))
        self.fig = Figure(figsize=(6.4, 3.0), dpi=dpi)
        self.ax_v = self.fig.add_subplot(211)
        self.ax_i = self.fig.add_subplot(212, sharex=self.ax_v)
        self.ax_v.set_ylabel("V")
        self.ax_i.set_ylabel("A")
        self.ax_i.set_xlabel("time since connect [s]")
        (self.l_v1,) = self.ax_v.plot([], [], label="OUT1")
        (self.l_v2,) = self.ax_v.plot([], [], label="OUT2")
        (self.l_i1,) = self.ax_i.plot([], [], label="OUT1")
        (self.l_i2,) = self.ax_i.plot([], [], label="OUT2")
        self.ax_v.legend(loc="upper left", fontsize="small")
        for ax in (self.ax_v, self.ax_i):
            ax.grid(True, alpha=0.3)
        self.fig.tight_layout()
        pf = ttk.Frame(left)
        pf.pack(fill="both", expand=True)
        self.canvas = FigureCanvasTkAgg(self.fig, master=pf)
        tb = NavigationToolbar2Tk(self.canvas, pf, pack_toolbar=False)
        tb.update()
        tb.pack(side="bottom", fill="x")
        ttk.Button(tb, text="Clear plot", command=self.clear_plot).pack(side="right")
        self.canvas.get_tk_widget().pack(fill="both", expand=True)

        # --- right-hand tabs
        nb = ttk.Notebook(right)
        nb.pack(fill="both", expand=True)
        self.nb = nb
        self._build_conn_tab(nb)
        self._build_settings_tab(nb)
        self._build_log_tab(nb)

        self.status = tk.StringVar(value="Not connected")
        ttk.Label(self.root, textvariable=self.status, anchor="w", relief="sunken",
                  padding=(6, 2)).pack(side="bottom", fill="x")

    def _build_conn_tab(self, nb):
        f = ttk.Frame(nb, padding=10)
        nb.add(f, text="Connection")
        ttk.Label(f, text="Serial port").grid(row=0, column=0, sticky="w")
        self.port_var = tk.StringVar(value=self.args.port or "")
        self.port_box = ttk.Combobox(f, textvariable=self.port_var, width=34)
        self.port_box.grid(row=1, column=0, columnspan=2, sticky="we")
        ttk.Button(f, text="Refresh", command=self.refresh_ports).grid(row=1, column=2, padx=4)
        self.port_desc = ttk.Label(f, text="", foreground="#555", wraplength=300)
        self.port_desc.grid(row=2, column=0, columnspan=3, sticky="w", pady=(2, 8))
        self.port_box.bind("<<ComboboxSelected>>", self._port_selected)

        ttk.Label(f, text="Baud").grid(row=3, column=0, sticky="w")
        self.baud_var = tk.StringVar(value="9600")
        ttk.Combobox(f, textvariable=self.baud_var, width=8, state="readonly",
                     values=["9600", "4800", "2400", "1200", "600", "300"]).grid(
            row=3, column=1, sticky="w")
        ttk.Label(f, text="Parity / data bits").grid(row=4, column=0, sticky="w")
        self.parity_var = tk.StringVar(value="None / 8")
        ttk.Combobox(f, textvariable=self.parity_var, width=10, state="readonly",
                     values=["None / 8", "Even / 7", "Odd / 7"]).grid(row=4, column=1,
                                                                      sticky="w")
        ttk.Label(f, text="Stop bits: 2 (fixed by the supply)").grid(row=5, column=0,
                                                                    columnspan=2, sticky="w")
        self.dsr_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(f, text="Wait for DSR (DTR/DSR handshake)",
                        variable=self.dsr_var).grid(row=6, column=0, columnspan=3, sticky="w")
        ttk.Label(f, text="Gap between commands [ms]").grid(row=7, column=0, sticky="w")
        self.gap_var = tk.StringVar(value="50")
        ttk.Entry(f, textvariable=self.gap_var, width=8).grid(row=7, column=1, sticky="w")
        ttk.Label(f, text="Poll interval [s]").grid(row=8, column=0, sticky="w")
        self.poll_var = tk.StringVar(value=str(self.args.poll))
        ttk.Entry(f, textvariable=self.poll_var, width=8).grid(row=8, column=1, sticky="w")
        self.rst_var = tk.BooleanVar(value=False)
        ttk.Checkbutton(f, text="Send *RST on connect", variable=self.rst_var).grid(
            row=9, column=0, columnspan=3, sticky="w", pady=(8, 0))
        ttk.Label(f, text="Off by default: *RST turns the output off,\nsets OVP to 22 V and the Low range.\n"
                          "Connecting normally changes nothing.",
                  foreground="#555").grid(row=10, column=0, columnspan=3, sticky="w")
        self.autolog_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(f, text="Start CSV logging on connect", variable=self.autolog_var
                        ).grid(row=11, column=0, columnspan=3, sticky="w", pady=(8, 0))
        self.btn_connect = ttk.Button(f, text="Connect (POWER)", style="Big.TButton",
                                      command=self.toggle_connect)
        self.btn_connect.grid(row=12, column=0, columnspan=3, sticky="we", pady=(12, 4))
        ttk.Button(f, text="Check errors (SYST:ERR?)", command=self.check_errors).grid(
            row=15, column=0, columnspan=3, sticky="we", pady=(4, 0))
        self.idn_var = tk.StringVar(value="")
        ttk.Label(f, textvariable=self.idn_var, wraplength=300, foreground="#0b6e66").grid(
            row=13, column=0, columnspan=3, sticky="w")
        ttk.Label(f, text="Supply: I/O Config -> RS-232, 9600 baud, None/8.\n"
                          "Cable: null-modem (crossover).",
                  foreground="#555").grid(row=14, column=0, columnspan=3, sticky="w",
                                         pady=(10, 0))

    def _build_settings_tab(self, nb):
        f = ttk.Frame(nb, padding=10)
        nb.add(f, text="Source")
        self.settings_tab = f
        self.ovars = {}
        self.oframes = {}
        cols = ttk.Frame(f)
        cols.pack(fill="x")
        for n in (1, 2):
            lf = ttk.LabelFrame(cols, text=f"OUT{n}", padding=8)
            lf.grid(row=0, column=n - 1, sticky="nsew", padx=3)
            self.oframes[n] = lf
            v = dict(use=tk.BooleanVar(value=True), rng=tk.StringVar(value="P8V"),
                     volt=tk.StringVar(value="0"), ilim=tk.StringVar(value="0.1"),
                     ovp=tk.StringVar(value="1.0"), ovp_on=tk.BooleanVar(value=True))
            self.ovars[n] = v
            ttk.Checkbutton(lf, text="Used (else held at 0 V)",
                            variable=v["use"]).grid(row=0, column=0, columnspan=2, sticky="w")
            ttk.Radiobutton(lf, text="Low 8V/5A", value="P8V",
                            variable=v["rng"]).grid(row=1, column=0, columnspan=2, sticky="w")
            ttk.Radiobutton(lf, text="High 20V/2.5A", value="P20V",
                            variable=v["rng"]).grid(row=2, column=0, columnspan=2, sticky="w")
            for r, (lab, key) in enumerate((("Voltage [V]", "volt"),
                                            ("I limit [A]", "ilim"),
                                            ("OVP [V]", "ovp")), start=3):
                ttk.Label(lf, text=lab).grid(row=r, column=0, sticky="w", pady=1)
                e = ttk.Entry(lf, textvariable=v[key], width=8)
                e.grid(row=r, column=1, sticky="w")
                if key == "ovp":
                    v["ovp_entry"] = e
            ttk.Checkbutton(lf, text="OVP enabled", variable=v["ovp_on"]).grid(
                row=6, column=0, columnspan=2, sticky="w")
            ttk.Button(lf, text=f"Apply OUT{n}", command=lambda n=n: self.apply(n)).grid(
                row=7, column=0, columnspan=2, sticky="we", pady=(6, 2))
            ttk.Button(lf, text="Clear OVP", command=lambda n=n: self.clear_ovp(n)).grid(
                row=8, column=0, columnspan=2, sticky="we")
            ttk.Label(lf, text="e.g. 1.2, 1200m, 150mA",
                      foreground="#777").grid(row=9, column=0, columnspan=2, sticky="w")

        rf = ttk.LabelFrame(f, text="Ramp", padding=8)
        rf.pack(fill="x", pady=(10, 0))
        self.ramp_on = tk.BooleanVar(value=True)
        ttk.Checkbutton(rf, text="Ramp the source", variable=self.ramp_on).grid(
            row=0, column=0, columnspan=2, sticky="w")
        ttk.Label(rf, text="Rate [V/s]").grid(row=1, column=0, sticky="w")
        self.ramp_rate = tk.StringVar(value="0.1")
        ttk.Entry(rf, textvariable=self.ramp_rate, width=8).grid(row=1, column=1, sticky="w")
        ttk.Label(rf, text="Step [V]").grid(row=2, column=0, sticky="w")
        self.ramp_step = tk.StringVar(value="0.01")
        ttk.Entry(rf, textvariable=self.ramp_step, width=8).grid(row=2, column=1, sticky="w")
        ttk.Label(rf, text="Order (turn-on)").grid(row=3, column=0, sticky="w")
        self.ramp_order = tk.StringVar(value="simultaneous")
        ttk.Combobox(rf, textvariable=self.ramp_order, state="readonly", width=13,
                     values=["simultaneous", "OUT1 first", "OUT2 first"]).grid(
            row=3, column=1, sticky="w")
        self.stop_cc = tk.BooleanVar(value=True)
        ttk.Checkbutton(rf, text="Stop ramp-up on CC",
                        variable=self.stop_cc).grid(row=4, column=0, columnspan=2, sticky="w")
        ttk.Label(rf, text="Turn-off ramps down in reverse order and\nleaves the set voltages at 0 V.\n"
                           "On/Off during ramp-up: ramps back down;\n"
                           "again (during ramp-down): immediate OFF.",
                  foreground="#555").grid(row=5, column=0, columnspan=2, sticky="w",
                                          pady=(4, 0))

    def _build_log_tab(self, nb):
        f = ttk.Frame(nb, padding=10)
        nb.add(f, text="Log")
        ttk.Label(f, text="Log folder").grid(row=0, column=0, sticky="w")
        self.logdir_var = tk.StringVar(value=self.args.logdir)
        ttk.Entry(f, textvariable=self.logdir_var, width=30).grid(row=1, column=0,
                                                                   sticky="we")
        ttk.Button(f, text="...", width=3, command=self._pick_logdir).grid(row=1, column=1)
        self.btn_log = ttk.Button(f, text="Start CSV logging", command=self.toggle_log)
        self.btn_log.grid(row=2, column=0, columnspan=2, sticky="we", pady=6)
        self.log_path_var = tk.StringVar(value="not logging")
        ttk.Label(f, textvariable=self.log_path_var, wraplength=300, foreground="#555").grid(
            row=3, column=0, columnspan=2, sticky="w")
        ttk.Label(f, text="Events").grid(row=4, column=0, sticky="w", pady=(10, 0))
        self.events = tk.Text(f, width=42, height=24, wrap="word", font=("Courier", 9))
        self.events.grid(row=5, column=0, columnspan=2, sticky="nsew")
        f.grid_rowconfigure(5, weight=1)

    # ---------------------------------------------------------------- ports
    def refresh_ports(self):
        self._ports = list_serial_ports()
        vals = [d for d, _, _ in self._ports]
        self.port_box["values"] = vals
        if not self.port_var.get():
            for d, _, prot in self._ports:
                if not prot:
                    self.port_var.set(d)
                    break
        self._port_selected()

    def _port_selected(self, *_):
        d = self.port_var.get()
        for dev, desc, prot in getattr(self, "_ports", []):
            if dev == d:
                self.port_desc.configure(
                    text=desc + ("\n!! ZCU106 interface: refused (JTAG/UART of the FPGA board)"
                                 if prot else ""),
                    foreground="#b3261e" if prot else "#555")
                return
        self.port_desc.configure(text="", foreground="#555")

    # ---------------------------------------------------------------- connect
    def toggle_connect(self):
        if self.connected or self.worker is not None:
            if self.last and self.last.get("on"):
                if not self.ask("Disconnect", "The output is ON. Disconnecting leaves it ON "
                                              "and returns the supply to front-panel control."
                                              "\n\nDisconnect anyway?"):
                    return
            self.disconnect()
            return
        try:
            poll = max(0.2, float(self.poll_var.get()))
            gap = max(0.0, float(self.gap_var.get())) / 1000.0
        except ValueError:
            self.warn("Connection", "Poll interval and gap must be numbers.")
            return
        if self.args.sim:
            transport = SimTransport()
            self.sim = transport.sim
        else:
            port = self.port_var.get().strip()
            if not port:
                self.warn("Connection", "Choose a serial port.")
                return
            if port_is_protected(port) and not self.args.allow_any_port:
                self.warn("Connection", f"{port}\nbelongs to the ZCU106 (FPGA JTAG/UART). "
                                        "Refusing to open it.\n\nUse the USB-serial adapter "
                                        "that is cabled to the E3648A.")
                return
            parity = {"None / 8": "N", "Even / 7": "E", "Odd / 7": "O"}[self.parity_var.get()]
            try:
                transport = SerialTransport(port, int(self.baud_var.get()), parity,
                                            self.dsr_var.get(), gap)
            except Exception as ex:
                hint = ""
                if "ermission" in str(ex):
                    hint = ("\n\nYour account may not be in the 'dialout' group:\n"
                            "  sudo usermod -aG dialout $USER   (then log out and in)")
                self.warn("Connection", f"Could not open {port}:\n{ex}{hint}")
                return
        if self.rst_var.get() and not self.ask(
                "*RST", "*RST turns the output OFF, sets OVP to 22 V and range Low on both "
                        "outputs. Continue?"):
            transport.close()
            return
        self.worker = Worker(E3648A(transport), self.out_q, poll, self.rst_var.get())
        self.worker.start()
        self.status.set("Connecting ...")
        self.btn_connect.configure(text="Connecting ...", state="disabled")

    def disconnect(self):
        if self.worker:
            self.worker.stop_flag.set()
            self.worker.cmd_q.put(("refresh",))
        self.btn_connect.configure(text="Disconnecting ...", state="disabled")

    # ---------------------------------------------------------------- queue pump
    def _pump(self):
        try:
            while True:
                kind, p = self.out_q.get_nowait()
                if kind == "connected":
                    self.connected = True
                    self.t0 = time.time()
                    self.clear_plot()
                    self.idn_var.set(p["idn"])
                    self.btn_connect.configure(text="Disconnect (LOCAL)", state="normal")
                    self.status.set(f"Connected: {p['idn']}")
                    self.log_event(f"connected: {p['idn']} "
                                   f"({'simulator' if self.args.sim else self.port_var.get()})")
                    if self.autolog_var.get() and not self.csv_writer:
                        self.start_log()
                elif kind == "failed":
                    self.worker = None
                    self.btn_connect.configure(text="Connect (POWER)", state="normal")
                    self.status.set("Connection failed")
                    self.warn("Connection failed", p)
                elif kind == "disconnected":
                    self.connected = False
                    self.worker = None
                    self.btn_connect.configure(text="Connect (POWER)", state="normal")
                    self.status.set("Disconnected (supply returned to LOCAL)")
                    self.log_event("disconnected")
                    self.stop_log()
                    self._update_display(None)
                elif kind == "reading":
                    first = self.last is None
                    self.last = p
                    if first:
                        self._load_fields_from(p)
                    self._update_display(p)
                    self._append(p)
                elif kind == "event":
                    self.log_event(p)
                elif kind == "error":
                    self.log_event("ERROR " + p)
                    self.status.set("Error: " + p)
                elif kind == "info":
                    self.log_event("error queue: " + p.replace("\n", " | "))
                    messagebox.showinfo("Instrument error queue", p)
                elif kind == "alert":
                    self.log_event("ALERT " + p.replace("\n", " "))
                    self.warn("E3648A", p)
        except queue.Empty:
            pass
        self.root.after(100, self._pump)

    # ---------------------------------------------------------------- display
    def _load_fields_from(self, p):
        for n in (1, 2):
            o = p["out"][n]
            v = self.ovars[n]
            v["rng"].set(o.get("rng", "P8V"))
            v["ilim"].set(f"{o.get('ilim', 0.1):.4g}")
            v["ovp"].set(f"{o.get('ovp', 22.0):.4g}")
            v["ovp_on"].set(bool(o.get("ovp_on", True)))
            if o.get("vset", 0.0) > 0:
                v["volt"].set(f"{o['vset']:.4g}")

    def _lit(self, lab, on, blink=False):
        lab.configure(fg=VFD_FG if on else VFD_DIM)

    def _update_display(self, p):
        for key, lab in self.ann_global.items():
            self._lit(lab, False)
        if p is None:
            for n in (1, 2):
                self.vfd[n]["v"].configure(text="--.---- V")
                self.vfd[n]["i"].configure(text="-.---- A")
                for lab in self.vfd[n]["ann"].values():
                    self._lit(lab, False)
            self._lit(self.ann_global["LOG"], self.csv_writer is not None)
            return
        g = self.ann_global
        self._lit(g["ON"], p["on"])
        self._lit(g["OFF"], not p["on"])
        self._lit(g["RMT"], True)
        self._lit(g["RAMP"], str(p.get("busy", "")).startswith("RAMP"))
        self._lit(g["LOG"], self.csv_writer is not None)
        self._lit(g["SIM"], self.args.sim)
        for n in (1, 2):
            o = p["out"][n]
            d = self.vfd[n]
            if self.show_limits:
                d["v"].configure(text=f"{o.get('vset', 0):7.4f} V")
                d["i"].configure(text=f"{o.get('ilim', 0):6.4f} A")
            else:
                d["v"].configure(text=f"{o.get('vmeas', 0):7.4f} V")
                d["i"].configure(text=f"{o.get('imeas', 0):6.4f} A")
            mode = self._mode(o, p["on"])
            a = d["ann"]
            self._lit(a["CV"], mode.startswith("CV"))
            self._lit(a["CC"], mode.startswith("CC") or o.get("tripped", False))
            self._lit(a["8V"], o.get("rng") == "P8V")
            self._lit(a["20V"], o.get("rng") == "P20V")
            self._lit(a[f"OVP{n}"], o.get("ovp_on", False))
            self._lit(a["TRIP"], o.get("tripped", False))
            self._lit(a["LIMIT"], self.show_limits)
            d["title"].configure(text=(f"OUT{n}  <" if n == self.selected else f"OUT{n}"))

    @staticmethod
    def _mode(o, on):
        c = o.get("cond")
        if c in MODE_NAMES:
            return MODE_NAMES[c]
        if not on:
            return "OFF"
        if o.get("ilim") and o.get("imeas", 0) >= 0.98 * o["ilim"]:
            return "CC?"
        return "CV?"

    # ---------------------------------------------------------------- data/plot/log
    def _append(self, p):
        if self.t0 is None:
            return
        t = p["t"] - self.t0
        o1, o2 = p["out"][1], p["out"][2]
        self.data["t"].append(t)
        self.data["v1"].append(o1.get("vmeas"))
        self.data["i1"].append(o1.get("imeas"))
        self.data["v2"].append(o2.get("vmeas"))
        self.data["i2"].append(o2.get("imeas"))
        if len(self.data["t"]) > 200000:
            for k in self.data:
                del self.data[k][:20000]
        self._dirty_plot = True
        self._write_row(p)

    def _redraw_plot(self):
        if self._dirty_plot:
            self._dirty_plot = False
            t = self.data["t"]
            self.l_v1.set_data(t, self.data["v1"])
            self.l_v2.set_data(t, self.data["v2"])
            self.l_i1.set_data(t, self.data["i1"])
            self.l_i2.set_data(t, self.data["i2"])
            for ax in (self.ax_v, self.ax_i):
                ax.relim()
                ax.autoscale_view()
            self.canvas.draw_idle()
        self.root.after(1000, self._redraw_plot)

    def clear_plot(self):
        for k in self.data:
            self.data[k].clear()
        if self.connected:
            self.t0 = time.time()
        self._dirty_plot = True

    def _pick_logdir(self):
        d = filedialog.askdirectory(initialdir=self.logdir_var.get() or os.getcwd())
        if d:
            self.logdir_var.set(d)

    def toggle_log(self):
        if self.csv_writer:
            self.stop_log()
        else:
            self.start_log()

    CSV_FIELDS = (["timestamp", "elapsed_s", "output_on", "busy", "event"]
                  + [f"out{n}_{k}" for n in (1, 2) for k in
                     ("vmeas", "imeas", "mode", "vset", "ilim", "range", "ovp", "ovp_on",
                      "ovp_tripped", "used")])

    def start_log(self):
        d = os.path.expanduser(self.logdir_var.get() or ".")
        try:
            os.makedirs(d, exist_ok=True)
            name = dt.datetime.now().strftime("e3648a_%Y%m%d_%H%M%S.csv")
            self.csv_path = os.path.join(d, name)
            self.csv_file = open(self.csv_path, "w", newline="")
        except OSError as ex:
            self.warn("Log", f"Cannot open log file:\n{ex}")
            return
        f = self.csv_file
        f.write(f"# e3648a_gui {APP_VERSION}; host={socket.gethostname()}; "
                f"port={'SIMULATOR' if self.args.sim else self.port_var.get()}; "
                f"idn={self.idn_var.get()}; started={dt.datetime.now().isoformat()}\n")
        self.csv_writer = csv.writer(f)
        self.csv_writer.writerow(self.CSV_FIELDS)
        f.flush()
        self.btn_log.configure(text="Stop CSV logging")
        self.log_path_var.set(self.csv_path)
        self.log_event(f"logging to {self.csv_path}")

    def stop_log(self):
        if self.csv_file:
            self.log_event(f"log closed: {self.csv_path}")   # last row, then close
            self.csv_file.close()
        self.csv_file = self.csv_writer = None
        self.btn_log.configure(text="Start CSV logging")
        self.log_path_var.set("not logging")

    def _write_row(self, p, event=None):
        if not self.csv_writer:
            return
        row = [dt.datetime.fromtimestamp(p["t"]).isoformat(timespec="milliseconds"),
               f"{p['t'] - (self.t0 or p['t']):.3f}", int(bool(p["on"])), p.get("busy", ""),
               event if event is not None else p.get("event", "")]
        for n in (1, 2):
            o = p["out"][n]
            row += [fmt(o.get("vmeas"), 5), fmt(o.get("imeas"), 5), self._mode(o, p["on"]),
                    fmt(o.get("vset"), 4), fmt(o.get("ilim"), 4), o.get("rng", ""),
                    fmt(o.get("ovp"), 3), int(bool(o.get("ovp_on"))),
                    int(bool(o.get("tripped"))), int(self.ovars[n]["use"].get())]
        self.csv_writer.writerow(row)
        self.csv_file.flush()

    def log_event(self, text):
        stamp = dt.datetime.now().strftime("%H:%M:%S")
        self.events.insert("end", f"{stamp}  {text}\n")
        self.events.see("end")
        if self.csv_writer and self.last:
            self._write_row(dict(self.last, t=time.time()), event=text)

    # ---------------------------------------------------------------- validation
    def _ramp_cfg(self):
        if not self.ramp_on.get():
            return None
        rate = parse_value(self.ramp_rate.get(), "V")
        step = parse_value(self.ramp_step.get(), "V")
        if not (0 < rate <= 5) or not (0 < step <= 1):
            raise ValueError("ramp rate must be in (0, 5] V/s and step in (0, 1] V")
        return dict(rate=rate, step=step, order=self.ramp_order.get(),
                    stop_on_cc=self.stop_cc.get())

    def _read_fields(self, n):
        v = self.ovars[n]
        rng = v["rng"].get()
        vmax, imax, _ = RANGES[rng]
        volt = parse_value(v["volt"].get(), "V")
        ilim = parse_value(v["ilim"].get(), "A")
        ovp = parse_value(v["ovp"].get(), "V")
        if not 0 <= volt <= vmax:
            raise ValueError(f"OUT{n}: voltage must be 0 .. {vmax} V in this range")
        if not 0 < ilim <= imax:
            raise ValueError(f"OUT{n}: current limit must be > 0 and <= {imax} A")
        if not OVP_MIN <= ovp <= OVP_MAX:
            raise ValueError(f"OUT{n}: OVP must be {OVP_MIN} .. {OVP_MAX} V")
        margin = max(0.05, 0.05 * volt)
        if v["ovp_on"].get() and ovp < volt + margin:
            raise ValueError(f"OUT{n}: OVP {ovp:.3f} V must be at least {margin:.3f} V above "
                             f"the set voltage {volt:.3f} V")
        return dict(rng=rng, volt=volt, ilim=ilim, ovp=ovp, ovp_on=v["ovp_on"].get(),
                    used=v["use"].get())

    def _need(self):
        if not self.connected or not self.worker:
            self.warn("E3648A", "Not connected.")
            return False
        return True

    # ---------------------------------------------------------------- actions
    def select_output(self, n):
        self.selected = n
        for m in (1, 2):
            self.oframes[m].configure(style="Sel.TLabelframe" if m == n else "TLabelframe")
        self.nb.select(self.settings_tab)
        if self.last:
            self._update_display(self.last)

    def key_range(self, rng):
        if self.last and self.last.get("on"):
            self.warn("Range", "Turn the output OFF before changing the range.")
            return
        self.ovars[self.selected]["rng"].set(rng)
        self.apply(self.selected)

    def key_ovp(self):
        n = self.selected
        if self.last and self.last["out"][n].get("tripped"):
            self.clear_ovp(n)
            return
        self.nb.select(self.settings_tab)
        self.ovars[n]["ovp_entry"].focus_set()

    def key_limit(self):
        self.show_limits = not self.show_limits
        if self.last:
            self._update_display(self.last)

    def apply(self, n):
        if not self._need():
            return
        try:
            s = self._read_fields(n)
            ramp = self._ramp_cfg()
        except ValueError as ex:
            self.warn("Settings", str(ex))
            return
        if not s["ovp_on"] and not self.ask("OVP", f"OVP will be DISABLED on OUT{n}. "
                                                   "Continue?"):
            return
        self.worker.cmd_q.put(("static", n, s["rng"], s["ilim"], s["ovp"], s["ovp_on"]))
        on = bool(self.last and self.last.get("on"))
        if on:
            if s["used"]:
                self.worker.cmd_q.put(("level", n, s["volt"], ramp))
        elif ramp is None:
            self.worker.cmd_q.put(("level", n, s["volt"] if s["used"] else 0.0, None))
        else:
            self.log_event(f"OUT{n} target {s['volt']:.4f} V stored; it is reached by the "
                           "ramp at Output On")

    def clear_ovp(self, n):
        if not self._need():
            return
        if not self.ask("Clear OVP", f"Clear the OVP trip on OUT{n}?\n\nThe output returns to "
                                     "its pre-trip state. Make sure the cause is understood "
                                     "and the set voltage is below the OVP level."):
            return
        self.worker.cmd_q.put(("clear_ovp", n))

    def key_onoff(self):
        if not self._need():
            return
        busy = (self.last or {}).get("busy", "")
        if busy == "RAMP UP":           # first press during ramp-up: ramp back down, then off
            self.worker.reverse.set()
            self.log_event("On/Off pressed during ramp-up: ramping back down")
            return
        if busy == "RAMP DOWN":         # press during ramp-down: switch off now
            self.emergency()
            return
        if self.last and self.last.get("on"):
            try:
                ramp = self._ramp_cfg()
            except ValueError as ex:
                self.warn("Ramp", str(ex))
                return
            used = {n: self.ovars[n]["use"].get() for n in (1, 2)}
            self.worker.cmd_q.put(("off", used, ramp))
            return
        try:
            s = {n: self._read_fields(n) for n in (1, 2)}
            ramp = self._ramp_cfg()
        except ValueError as ex:
            self.warn("Settings", str(ex))
            return
        used = {n: s[n]["used"] for n in (1, 2)}
        if not any(used.values()):
            self.warn("Output", "Neither output is marked as used.")
            return
        lines = []
        for n in (1, 2):
            if used[n]:
                lines.append(f"OUT{n}: {s[n]['volt']:.4f} V, limit {s[n]['ilim']:.4f} A, OVP "
                             f"{s[n]['ovp']:.3f} V {'on' if s[n]['ovp_on'] else 'OFF'}, "
                             f"range {RANGES[s[n]['rng']][2]}")
            else:
                lines.append(f"OUT{n}: not used -> held at 0 V")
        lines.append("Ramp: " + (f"{ramp['rate']:g} V/s, {ramp['order']}" if ramp
                                 else "none (outputs switch on at full voltage)"))
        lines.append("\nThe E3648A has one output switch: BOTH outputs turn on.")
        if not self.ask("Output ON", "Turn the output ON with:\n\n" + "\n".join(lines)):
            return
        for n in (1, 2):
            if not s[n]["ovp_on"] and not self.ask("OVP", f"OVP is DISABLED on OUT{n}. "
                                                          "Continue?"):
                return
            self.worker.cmd_q.put(("static", n, s[n]["rng"], s[n]["ilim"], s[n]["ovp"],
                                   s[n]["ovp_on"]))
        targets = {n: s[n]["volt"] for n in (1, 2) if used[n]}
        self.worker.cmd_q.put(("on", targets, used, ramp))

    def check_errors(self):
        if self._need():
            self.worker.cmd_q.put(("errors",))

    def emergency(self):
        if self.worker:
            self.worker.abort.set()
            self.worker.cmd_q.put(("estop",))
            self.log_event("EMERGENCY OFF pressed")

    # ---------------------------------------------------------------- close
    def on_close(self):
        if self.worker and self.last and self.last.get("on"):
            r = self.ask3("Quit", "The output is ON.\n\nYes: ramp down / switch off, then quit"
                                  "\nNo: leave it ON and quit (supply returns to LOCAL)"
                                  "\nCancel: stay")
            if r is None:
                return
            if r:
                try:
                    ramp = self._ramp_cfg()
                except ValueError:
                    ramp = None
                used = {n: self.ovars[n]["use"].get() for n in (1, 2)}
                self.worker.cmd_q.put(("off", used, ramp))
                self._quit_when_off()
                return
        self._finish()

    def _quit_when_off(self):
        self.status.set("Ramping down before quitting ...")
        if self.last and (self.last.get("on") or self.last.get("busy")):
            self.root.after(300, self._quit_when_off)
        else:
            self._finish()

    def _finish(self):
        if self.worker:
            self.worker.stop_flag.set()
            self.worker.cmd_q.put(("refresh",))
            self.worker.join(timeout=3)
        self.stop_log()
        self.root.destroy()


def main(argv=None):
    ap = argparse.ArgumentParser(description="Agilent E3648A RS-232 front-panel GUI")
    ap.add_argument("--sim", action="store_true", help="use the built-in simulator")
    ap.add_argument("--port", default="", help="serial port, e.g. /dev/serial/by-id/...")
    ap.add_argument("--scale", type=float, default=0.0,
                    help="UI scale factor, e.g. 1.5 (default: automatic)")
    ap.add_argument("--geometry", default="", help="window size, e.g. 1400x850")
    ap.add_argument("--poll", type=float, default=1.0, help="poll interval in s")
    ap.add_argument("--logdir", default=os.path.join(os.path.dirname(
        os.path.abspath(__file__)), "logs"), help="folder for CSV logs")
    ap.add_argument("--allow-any-port", action="store_true",
                    help="do not refuse ports that look like the ZCU106")
    args = ap.parse_args(argv)
    root = tk.Tk()
    if args.scale > 0:
        root.tk.call("tk", "scaling", args.scale * 96.0 / 72.0)
    app = App(root, args)
    if args.geometry:
        root.geometry(args.geometry)
    if args.sim:
        app.status.set("SIMULATOR mode: press Connect (POWER)")
    root.mainloop()
    return app


if __name__ == "__main__":
    main()
