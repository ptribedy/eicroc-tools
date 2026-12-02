#!/usr/bin/env python3
"""
e3648a_probe.py - first-contact, READ-ONLY check of an Agilent E3648A over RS-232.

What it does
  1. Opens the serial port (refuses ZCU106 ports), asserts DTR, shows the modem lines.
  2. Sends SYSTem:REMote (the supply shows RMT; required before any other RS-232 command).
  3. Asks *IDN?, the output state, track mode and, for each output: range, set voltage,
     current limit, OVP level/state/tripped, measured V and I, CV/CC status.
  4. Reads the error queue, then sends SYSTem:LOCal (front panel usable again).

It sends NO command that changes the output, a voltage, a current limit, OVP or the range.
No *RST, no *CLS.

Usage
  python e3648a_probe.py /dev/serial/by-id/usb-FTDI_FT232R_USB_UART_B001EBB2-if00-port0
  options: --baud 9600  --parity N|E|O  --no-dsr  --log probe.txt
"""
import argparse
import datetime as dt
import os
import socket
import sys
import time

import serial

PROTECTED = ("xilinx", "zcu106", "cp2108")

READ_ONLY = {"SYST:REM", "SYST:LOC", "*IDN?", "OUTP?", "OUTP:TRAC?", "SYST:ERR?",
             "INST:SEL OUT1", "INST:SEL OUT2", "VOLT:RANG?", "VOLT?", "CURR?",
             "VOLT:PROT?", "VOLT:PROT:STAT?", "VOLT:PROT:TRIP?", "MEAS:VOLT?",
             "MEAS:CURR?", "STAT:QUES:INST:ISUM1:COND?", "STAT:QUES:INST:ISUM2:COND?",
             "SYST:VERS?"}


class Probe:
    def __init__(self, port, baud, parity, wait_dsr, logf):
        self.logf = logf
        bytesize = serial.EIGHTBITS if parity == "N" else serial.SEVENBITS
        self.ser = serial.Serial(port, baudrate=baud, bytesize=bytesize, parity=parity,
                                 stopbits=serial.STOPBITS_TWO, timeout=2.0, write_timeout=2.0,
                                 xonxoff=False, rtscts=False, dsrdtr=False, exclusive=True)
        self.dtr_ok = True
        try:
            self.ser.dtr = True
        except OSError:          # adapter/port without modem-control lines
            self.dtr_ok = False
        self.wait_dsr = wait_dsr
        time.sleep(0.3)
        self.ser.reset_input_buffer()

    def log(self, text):
        line = f"{dt.datetime.now().strftime('%H:%M:%S.%f')[:-3]}  {text}"
        print(line, flush=True)
        self.logf.write(line + "\n")
        self.logf.flush()

    def lines(self):
        s = self.ser
        try:
            return (f"DTR(out)={int(s.dtr)} DSR(in)={int(s.dsr)} CTS(in)={int(s.cts)} "
                    f"CD(in)={int(s.cd)}")
        except OSError:
            return "modem lines not readable on this port"

    def _ready(self):
        time.sleep(0.05)
        if self.wait_dsr:
            t0 = time.monotonic()
            while not self.ser.dsr:
                if time.monotonic() - t0 > 2.0:
                    raise IOError("supply never asserted DSR (check cable; or try --no-dsr)")
                time.sleep(0.005)

    def write(self, cmd):
        assert cmd in READ_ONLY, f"refusing non-read-only command {cmd!r}"
        self._ready()
        self.ser.write((cmd + "\n").encode("ascii"))
        self.ser.flush()
        self.log(f">> {cmd}")

    def query(self, cmd):
        self.ser.reset_input_buffer()
        self.write(cmd)
        raw = self.ser.readline()
        if not raw.endswith(b"\n"):
            self.log(f"<< (no reply within 2 s; got {raw!r})")
            return None
        r = raw.decode("ascii", "replace").strip()
        self.log(f"<< {r}")
        return r


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("port")
    ap.add_argument("--baud", type=int, default=9600)
    ap.add_argument("--parity", default="N", choices="NEO")
    ap.add_argument("--no-dsr", action="store_true", help="don't wait for DSR")
    ap.add_argument("--log", default=dt.datetime.now().strftime("e3648a_probe_%Y%m%d_%H%M%S.txt"))
    a = ap.parse_args()

    real = os.path.realpath(a.port)
    if any(h in (a.port + real).lower() for h in PROTECTED):
        sys.exit(f"Refusing {a.port}: it looks like a ZCU106 port.")
    for link in (os.listdir("/dev/serial/by-id") if os.path.isdir("/dev/serial/by-id") else []):
        full = os.path.join("/dev/serial/by-id", link)
        if os.path.realpath(full) == real and any(h in link.lower() for h in PROTECTED):
            sys.exit(f"Refusing {a.port}: it is {link} (ZCU106).")

    with open(a.log, "w") as logf:
        logf.write(f"# e3648a_probe; host={socket.gethostname()}; user={os.environ.get('USER')}; "
                   f"port={a.port} -> {real}; baud={a.baud}; parity={a.parity}; "
                   f"wait_dsr={not a.no_dsr}; started={dt.datetime.now().isoformat()}\n")
        try:
            p = Probe(a.port, a.baud, a.parity, not a.no_dsr, logf)
        except Exception as ex:
            msg = str(ex)
            hint = ("\nHint: add yourself to 'dialout': sudo usermod -aG dialout $USER"
                    if "ermission" in msg else "")
            logf.write(f"OPEN FAILED: {msg}\n")
            sys.exit(f"Could not open {a.port}: {msg}{hint}")
        p.log(f"opened {a.port} -> {real}; modem lines: {p.lines()}")
        if not p.dtr_ok:
            p.log("NOTE: could not set DTR (no modem-control lines on this port)")
        try:
            dsr = p.ser.dsr
        except OSError:
            dsr = False
        if not dsr and not a.no_dsr:
            p.log("NOTE: DSR is low. If the next step fails, the cable may lack handshake lines "
                  "or the supply is not set to RS-232; rerun with --no-dsr to test.")
        ok = False
        try:
            p.write("SYST:REM")
            idn = p.query("*IDN?")
            if idn is None:
                p.log("RESULT: no reply to *IDN?. Check: I/O Config = RS-232 on the supply, "
                      "9600 baud, None/8, null-modem cable, correct adapter.")
                return 2
            ok = True
            p.query("SYST:VERS?")
            p.query("OUTP?")
            p.query("OUTP:TRAC?")
            for n in (1, 2):
                p.log(f"--- OUT{n} ---")
                p.write(f"INST:SEL OUT{n}")
                for c in ("VOLT:RANG?", "VOLT?", "CURR?", "VOLT:PROT?", "VOLT:PROT:STAT?",
                          "VOLT:PROT:TRIP?", "MEAS:VOLT?", "MEAS:CURR?",
                          f"STAT:QUES:INST:ISUM{n}:COND?"):
                    p.query(c)
            p.log("--- error queue ---")
            for _ in range(10):
                e = p.query("SYST:ERR?")
                if e is None or e.lstrip("+").startswith("0"):
                    break
            p.log("RESULT: " + ("instrument answered: " + idn if ok else "no answer"))
        except Exception as ex:
            p.log(f"ERROR: {ex}")
            return 1
        finally:
            try:
                p.write("SYST:LOC")
            except Exception:
                pass
            p.ser.close()
            p.log(f"closed; log saved to {os.path.abspath(a.log)}")
    return 0 if ok else 2


if __name__ == "__main__":
    sys.exit(main())
