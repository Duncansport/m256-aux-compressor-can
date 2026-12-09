#!/usr/bin/env python3
"""Interactive Web Cockpit for Mercedes M256 Electric Auxiliary Compressor (M60/1).

Drives the Teensy 4.1 (`m60_crack.ino` v2 on CAN3 @ 500 kbps) over USB serial while
serving a live browser dashboard at http://127.0.0.1:8060 (stdlib http.server).

Features:
  - Live telemetry gauges & 30 s scrolling chart (Target vs Actual Speed, 48V Bus, Current, Temp)
  - 3 Control Modes:
      1) Deadman Pedal (Hold W / Up-Arrow or button; auto-ramps to 0 on release)
      2) Cruise Slider (Latched 16-bit LE target speed 0x0000..0x0180 + fine steps & presets)
      3) Bench Pulse   (Timed 300-500 ms spin pulse -> clean 00..00 ramp-down)
  - Slew Rate control (soft-start / gentle-decel in counts per 10 ms)
  - 1-Click CAN FAULT80! Reset (00 00 04 00) & Contactor-Safe 0 RPM indicator
  - Safety interlocks: Spacebar E-Stop, 1.5 s UI heartbeat watchdog, 0.4 s deadman watchdog,
    40 V..OV-trip arming gate, and Teensy-side 54.0 V hardware overvoltage guard
  - 1-Click 10 Hz CSV telemetry recording into captures/
  - --sim mode for offline testing without hardware

Usage:
  python m60_cockpit.py --serial auto --port 8060
  python m60_cockpit.py --sim --port 8060
"""
import argparse
import collections
import csv
import datetime
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
import pathlib
import re
import sys
import threading
import time
import webbrowser

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = None
    list_ports = None

ROOT = pathlib.Path(__file__).resolve().parent
CAPTURES_DIR = ROOT / "captures"
CAPTURES_DIR.mkdir(exist_ok=True)

LINE_RE = re.compile(
    r"6B=([0-9A-Fa-f ]{23})\s+\[spd16=0x([0-9A-Fa-f]+)\s+cur=(\d+)([^\]]*)\]"
    r"(?:\s+T=(-?\d+)C\(0x([0-9A-Fa-f]+)\)\s+V=(\d+\.\d+))?"
)


def find_teensy_port():
    if list_ports is None:
        raise RuntimeError("pyserial is not installed.")
    for p in list_ports.comports():
        if p.vid == 0x16C0:
            return p.device
    return None


class M60Controller:
    """Thread-safe controller bridging browser commands to Teensy `m60_crack v2` (or --sim)."""

    def __init__(self, port_arg="auto", sim=False, ov_trip_v=54.0, rpm_per_count=275.0):
        self.port_arg = port_arg
        self.sim = sim
        self.ov_trip_v = ov_trip_v
        self.rpm_per_count = rpm_per_count

        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._ser = None
        self._port_name = "SIM" if sim else None
        self._connected = False
        self._in_run_mode = False

        # Control state
        self.armed = False
        self.mode = "pedal"          # "pedal" | "cruise"
        self.target_cmd = 0          # desired 16-bit LE speed when active
        self.active_cmd = 0          # currently commanded 16-bit LE speed
        self.slew_step = 3           # counts per 10 ms on Teensy
        self.pedal_held = False
        self.pedal_last_ts = 0.0
        self.ui_last_ts = time.time()
        self._pending_clear = False
        self._pending_pulse = None   # (ms, cmd16)
        self._last_sent_cmd = -1
        self._last_sent_slew = -1

        # Telemetry
        self.t_rx = 0.0
        self.raw_6b = "00 00 00 00 00 00 00 3F"
        self.spd16 = 0
        self.cur_raw = 0
        self.volts = 47.50 if sim else 0.0
        self.temp_c = 24 if sim else 0
        self.temp_raw = 0x40 if sim else 0
        self.therm_c = 23 if sim else 0
        self.flag_miss = False
        self.flag_uv48 = False
        self.flag_actv = False
        self.flag_fault80 = False
        self.flag_nocmd = False
        self.vmin_session = 99.0
        self.vmax_session = 0.0
        self.peak_spd16 = 0
        self.last_event = "Simulator ready" if sim else "Connecting to Teensy..."
        self.history = collections.deque(maxlen=300)  # ~30 s @ 10 Hz

        # Simulator internals
        self._sim_align_t = 0.0
        self._sim_spd = 0.0

        # CSV recording
        self._rec_file = None
        self._rec_writer = None
        self.rec_name = None

        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    # ---------------- UI Actions ----------------
    def heartbeat(self):
        with self._lock:
            self.ui_last_ts = time.time()

    def set_arm(self, want_arm):
        with self._lock:
            self.ui_last_ts = time.time()
            if not want_arm:
                self.armed = False
                self.pedal_held = False
                self.active_cmd = 0
                self.last_event = "Disarmed -> 0x0000"
                return True, self.last_event
            if not self._connected:
                return False, "Teensy not connected"
            if self.flag_fault80:
                return False, "FAULT80! is latched — click Clear FAULT80 first"
            if self.volts < 40.0 or self.volts >= self.ov_trip_v:
                return False, f"48V rail out of arming window ({self.volts:.2f} V; need 40.0..{self.ov_trip_v:.1f} V)"
            self.armed = True
            self.active_cmd = 0
            self.last_event = "ARMED (0x0000 standby heartbeat active)"
            return True, self.last_event

    def estop(self, reason="E-STOP"):
        with self._lock:
            self.armed = False
            self.pedal_held = False
            self.active_cmd = 0
            self.target_cmd = 0
            self._pending_pulse = None
            self.last_event = f"{reason} -> forced 0x0000"

    def set_control(self, mode=None, target_cmd=None, slew_step=None, pedal_held=None):
        with self._lock:
            now = time.time()
            self.ui_last_ts = now
            if mode in ("pedal", "cruise"):
                if mode != self.mode:
                    self.mode = mode
                    self.pedal_held = False
                    if mode == "pedal":
                        self.active_cmd = 0
            if target_cmd is not None:
                self.target_cmd = max(0, min(0x0200, int(target_cmd)))
            if slew_step is not None:
                self.slew_step = max(1, min(20, int(slew_step)))
            if pedal_held is not None:
                self.pedal_held = bool(pedal_held)
                if self.pedal_held:
                    self.pedal_last_ts = now
            self._recompute_active_locked(now)

    def clear_fault80(self):
        with self._lock:
            self.ui_last_ts = time.time()
            if self.spd16 > 0:
                return False, "Wait for 0 RPM before clearing FAULT80!"
            self.armed = False
            self.active_cmd = 0
            self._pending_clear = True
            self.last_event = "Pulsing CAN Fault Clear (00 00 04 00)..."
            return True, self.last_event

    def trigger_pulse(self, ms=360, cmd16=None):
        with self._lock:
            self.ui_last_ts = time.time()
            if not self.armed:
                return False, "Arm the controller first"
            if self.flag_fault80:
                return False, "FAULT80! latched — clear first"
            if self.spd16 > 0:
                return False, "Wait for rotor to reach 0 RPM before pulsing"
            ms = max(300, min(800, int(ms)))
            c = self.target_cmd if cmd16 is None else max(0x0020, min(0x0200, int(cmd16)))
            if c < 0x0020:
                c = 0x0100
            self._pending_pulse = (ms, c)
            self.last_event = f"Bench pulse: 0x{c:04X} for {ms} ms"
            return True, self.last_event

    def reset_peaks(self):
        with self._lock:
            self.vmin_session = self.volts if self.volts > 0 else 99.0
            self.vmax_session = self.volts
            self.peak_spd16 = self.spd16

    def toggle_record(self):
        with self._lock:
            if self._rec_file is not None:
                self._rec_file.close()
                self._rec_file = None
                self._rec_writer = None
                name = self.rec_name
                self.rec_name = None
                self.last_event = f"Saved {name}"
                return False, name
            ts = datetime.datetime.now().strftime("m60_%Y%m%d_%H%M%S.csv")
            path = CAPTURES_DIR / ts
            self._rec_file = open(path, "w", newline="")
            self._rec_writer = csv.writer(self._rec_file)
            self._rec_writer.writerow([
                "unix_s", "armed", "mode", "active_cmd_hex", "spd16", "est_rpm",
                "cur_raw", "volts_48", "temp_c", "fault80", "uv48", "raw_6b",
            ])
            self.rec_name = ts
            self.last_event = f"Recording -> captures/{ts}"
            return True, ts

    def _recompute_active_locked(self, now):
        if not self.armed or self.flag_fault80:
            self.active_cmd = 0
            return
        if self.mode == "pedal":
            if self.pedal_held and (now - self.pedal_last_ts) <= 0.45:
                self.active_cmd = self.target_cmd
            else:
                self.pedal_held = False
                self.active_cmd = 0
        else:
            self.active_cmd = self.target_cmd

    def snapshot(self):
        with self._lock:
            now = time.time()
            return {
                "connected": self._connected,
                "port": self._port_name or "--",
                "sim": self.sim,
                "armed": self.armed,
                "mode": self.mode,
                "target_cmd": self.target_cmd,
                "active_cmd": self.active_cmd,
                "slew_step": self.slew_step,
                "pedal_held": self.pedal_held,
                "spd16": self.spd16,
                "est_rpm": int(round(self.spd16 * self.rpm_per_count)),
                "peak_spd16": self.peak_spd16,
                "cur_raw": self.cur_raw,
                "volts": round(self.volts, 2),
                "vmin": round(self.vmin_session, 2) if self.vmin_session < 90 else 0.0,
                "vmax": round(self.vmax_session, 2),
                "ov_trip_v": self.ov_trip_v,
                "temp_c": self.temp_c,
                "temp_raw": self.temp_raw,
                "therm_c": self.therm_c,
                "flags": {
                    "miss": self.flag_miss,
                    "uv48": self.flag_uv48,
                    "actv": self.flag_actv,
                    "fault80": self.flag_fault80,
                    "nocmd": self.flag_nocmd,
                },
                "contactor_safe": self.spd16 == 0 and not self.armed,
                "raw_6b": self.raw_6b,
                "rx_age_ms": int((now - self.t_rx) * 1000) if self.t_rx else 9999,
                "recording": self.rec_name,
                "last_event": self.last_event,
                "history": list(self.history)[-150:],
            }

    # ---------------- Background Loop ----------------
    def _open_serial(self):
        port = find_teensy_port() if self.port_arg == "auto" else self.port_arg
        if not port:
            return False
        try:
            s = serial.Serial(port, 115200, timeout=0.05)
            time.sleep(0.35)
            s.reset_input_buffer()
            # Ensure we are at top-level prompt, set OV guard, then enter 100Hz armed `run` console
            s.write(b"q\n")
            time.sleep(0.2)
            s.reset_input_buffer()
            s.write(f"ovtrip {self.ov_trip_v:.1f}\n".encode())
            time.sleep(0.15)
            s.write(b"run\n")
            time.sleep(0.35)
            s.read(8192)
            with self._lock:
                self._ser = s
                self._port_name = port
                self._connected = True
                self._in_run_mode = True
                self._last_sent_cmd = -1
                self._last_sent_slew = -1
                self.last_event = f"Connected to Teensy on {port} (100 Hz armed standby)"
            return True
        except Exception as exc:
            with self._lock:
                self._connected = False
                self.last_event = f"Waiting for Teensy ({exc})"
            return False

    def _parse_line(self, line):
        if "OVERVOLTAGE GUARD TRIPPED" in line:
            with self._lock:
                self.armed = False
                self.active_cmd = 0
                self.last_event = line.strip()
            return
        m = LINE_RE.search(line)
        if not m:
            return
        raw_6b = m.group(1).strip()
        spd16 = int(m.group(2), 16)
        cur = int(m.group(3))
        flags_txt = m.group(4) or ""
        temp_c = int(m.group(5)) if m.group(5) is not None else None
        temp_raw = int(m.group(6), 16) if m.group(6) is not None else None
        volts = float(m.group(7)) if m.group(7) is not None else None
        b_parts = raw_6b.split()
        therm_c = (int(b_parts[7], 16) - 40) if len(b_parts) >= 8 else self.therm_c

        now = time.time()
        with self._lock:
            self.t_rx = now
            self.raw_6b = raw_6b
            self.spd16 = spd16
            self.cur_raw = cur
            self.therm_c = therm_c
            self.flag_miss = "MISS" in flags_txt
            self.flag_uv48 = "UV48" in flags_txt
            self.flag_actv = "ACTV" in flags_txt
            self.flag_fault80 = "FAULT80!" in flags_txt
            self.flag_nocmd = "NOCMD" in flags_txt
            if temp_c is not None:
                self.temp_c = temp_c
                self.temp_raw = temp_raw
            if volts is not None:
                self.volts = volts
                if volts > 1.0:
                    self.vmin_session = min(self.vmin_session, volts)
                    self.vmax_session = max(self.vmax_session, volts)
            if spd16 > self.peak_spd16:
                self.peak_spd16 = spd16
            if self.flag_fault80 and self.armed:
                self.armed = False
                self.active_cmd = 0
                self.last_event = "FAULT80! latched — disarmed automatically"

    def _record_point(self, now):
        with self._lock:
            pt = [
                round(now, 2),
                self.active_cmd,
                self.spd16,
                round(self.volts, 2),
                self.cur_raw,
            ]
            self.history.append(pt)
            if self._rec_writer is not None:
                self._rec_writer.writerow([
                    f"{now:.3f}", int(self.armed), self.mode, f"0x{self.active_cmd:04X}",
                    self.spd16, int(round(self.spd16 * self.rpm_per_count)),
                    self.cur_raw, f"{self.volts:.2f}", self.temp_c,
                    int(self.flag_fault80), int(self.flag_uv48), self.raw_6b,
                ])
                self._rec_file.flush()

    def _sim_tick(self, dt):
        now = time.time()
        with self._lock:
            self._connected = True
            self.t_rx = now
            if self._pending_clear:
                self._pending_clear = False
                self.flag_fault80 = False
                self.last_event = "SIM: FAULT80! cleared via 00 00 04 00"
            if self._pending_pulse:
                ms, c = self._pending_pulse
                self._pending_pulse = None
                self._sim_spd = min(0xDD, c * 0.85)
                self.volts = 49.0
                self.last_event = f"SIM: pulsed 0x{c:04X} for {ms} ms"
            if self.armed and (now - self.ui_last_ts) > 1.5:
                self.armed = False
                self.active_cmd = 0
                self.last_event = "UI heartbeat timeout -> disarmed"
            self._recompute_active_locked(now)

            if self.active_cmd >= 0x0018 and not self.flag_fault80:
                if self._sim_spd < 5 and self._sim_align_t < 0.27:
                    self._sim_align_t += dt
                    self.cur_raw = 2
                else:
                    target = self.active_cmd * 0.92 if self.active_cmd >= 0x0060 else 0x16
                    err = target - self._sim_spd
                    self._sim_spd = max(0.0, self._sim_spd + err * min(1.0, dt * 4.5))
                    self.cur_raw = max(0, min(16, int(abs(err) * 0.12 + (2 if target >= 0x55 else 0))))
                    self.volts = 47.5 - self.cur_raw * 0.15 if err >= 0 else min(53.0, 47.5 + abs(err) * 0.08)
            else:
                self._sim_align_t = 0.0
                self._sim_spd = max(0.0, self._sim_spd - dt * 110.0)
                self.cur_raw = 0
                self.volts = 47.5 + (self._sim_spd * 0.025 if self._sim_spd > 20 else 0.0)

            self.spd16 = int(round(self._sim_spd))
            self.flag_actv = self.spd16 > 0 and self.active_cmd == 0
            self.peak_spd16 = max(self.peak_spd16, self.spd16)
            self.vmin_session = min(self.vmin_session, self.volts)
            self.vmax_session = max(self.vmax_session, self.volts)
            b0 = 0x01 if self.flag_actv else 0x00
            b1 = 0x80 if self.flag_fault80 else 0x00
            self.raw_6b = f"{b0:02X} {b1:02X} {(self.spd16>>8)&0xFF:02X} {self.spd16&0xFF:02X} 00 {self.cur_raw:02X} 00 3F"

    def _loop(self):
        buf = ""
        last_poll = 0.0
        last_hist = 0.0
        while not self._stop.is_set():
            now = time.time()
            if self.sim:
                self._sim_tick(0.1)
                self._record_point(now)
                time.sleep(0.1)
                continue

            if not self._connected:
                if not self._open_serial():
                    time.sleep(1.0)
                    continue

            try:
                # Watchdogs
                with self._lock:
                    if self.armed and (now - self.ui_last_ts) > 1.5:
                        self.armed = False
                        self.pedal_held = False
                        self.active_cmd = 0
                        self.last_event = "UI heartbeat timeout -> forced 0x0000"
                    self._recompute_active_locked(now)
                    want_clear = self._pending_clear
                    self._pending_clear = False
                    want_pulse = self._pending_pulse
                    self._pending_pulse = None
                    cmd = self.active_cmd
                    slew = self.slew_step

                if want_clear:
                    self._ser.write(b"c\n")
                    self._last_sent_cmd = 0
                elif want_pulse:
                    ms, c16 = want_pulse
                    b2, b3 = c16 & 0xFF, (c16 >> 8) & 0xFF
                    self._ser.write(f"p {ms} 00 00 {b2:02X} {b3:02X} 00 00 00\n".encode())
                    self._last_sent_cmd = 0
                elif cmd != self._last_sent_cmd or slew != self._last_sent_slew:
                    if cmd == 0 and self._last_sent_cmd <= 0:
                        self._ser.write(b"z\n")
                    else:
                        self._ser.write(f"spd {cmd:04X} {slew}\n".encode())
                    self._last_sent_cmd = cmd
                    self._last_sent_slew = slew

                if now - last_poll >= 0.10:
                    self._ser.write(b"s\n")
                    last_poll = now

                chunk = self._ser.read(4096)
                if chunk:
                    buf += chunk.decode(errors="replace")
                    while "\n" in buf:
                        line, buf = buf.split("\n", 1)
                        self._parse_line(line)

                if now - last_hist >= 0.10:
                    self._record_point(now)
                    last_hist = now
                time.sleep(0.02)
            except Exception as exc:
                with self._lock:
                    self._connected = False
                    self.armed = False
                    self.active_cmd = 0
                    self.last_event = f"Serial lost ({exc}) — reconnecting..."
                try:
                    if self._ser:
                        self._ser.close()
                except Exception:
                    pass
                self._ser = None
                time.sleep(0.8)

    def close(self):
        self._stop.set()
        if self._ser:
            try:
                self._ser.write(b"q\n")
                time.sleep(0.3)
                self._ser.close()
            except Exception:
                pass
        if self._rec_file:
            self._rec_file.close()


HTML_PAGE = r"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width,initial-scale=1" />
<title>M60/1 eBooster Cockpit</title>
<style>
  :root {
    --bg:#0b0f17; --card:#131a26; --border:#233046; --text:#e6edf7; --muted:#8fa3bf;
    --accent:#38bdf8; --ok:#22c55e; --warn:#f59e0b; --bad:#ef4444;
  }
  * { box-sizing:border-box; font-family: system-ui, -apple-system, Segoe UI, Roboto, sans-serif; }
  body { margin:0; background:var(--bg); color:var(--text); }
  .wrap { max-width:1120px; margin:0 auto; padding:16px; }
  header { display:flex; flex-wrap:wrap; align-items:center; justify-content:space-between; gap:12px;
           border-bottom:1px solid var(--border); padding-bottom:12px; margin-bottom:14px; }
  h1 { margin:0; font-size:20px; letter-spacing:.3px; }
  .sub { color:var(--muted); font-size:12px; }
  .pill { display:inline-flex; align-items:center; gap:6px; padding:4px 10px; border-radius:999px;
          font-size:12px; font-weight:600; background:#1c2638; border:1px solid var(--border); }
  .pill.ok { background:rgba(34,197,94,.14); border-color:var(--ok); color:#86efac; }
  .pill.warn { background:rgba(245,158,11,.14); border-color:var(--warn); color:#fcd34d; }
  .pill.bad { background:rgba(239,68,68,.18); border-color:var(--bad); color:#fca5a5; }
  .grid { display:grid; grid-template-columns: repeat(auto-fit, minmax(175px, 1fr)); gap:10px; margin-bottom:14px; }
  .card { background:var(--card); border:1px solid var(--border); border-radius:12px; padding:12px 14px; }
  .k { color:var(--muted); font-size:11px; text-transform:uppercase; letter-spacing:.6px; }
  .v { font-size:26px; font-weight:700; margin-top:2px; font-variant-numeric: tabular-nums; }
  .v small { font-size:13px; color:var(--muted); font-weight:500; }
  .two { display:grid; grid-template-columns: 1.15fr 1fr; gap:12px; }
  @media (max-width:860px) { .two { grid-template-columns:1fr; } }
  button { cursor:pointer; border:1px solid var(--border); background:#1a2436; color:var(--text);
           padding:9px 13px; border-radius:8px; font-weight:600; font-size:13px; transition:.12s; }
  button:hover { background:#23314a; }
  button.primary { background:#0284c7; border-color:#38bdf8; }
  button.primary:hover { background:#0369a1; }
  button.arm-on { background:#15803d; border-color:#22c55e; }
  button.estop { background:#b91c1c; border-color:#ef4444; font-size:15px; padding:12px 18px; width:100%; }
  button.estop:hover { background:#991b1b; }
  button.pedal { background:#1d4ed8; border-color:#60a5fa; font-size:15px; padding:16px; width:100%; user-select:none; }
  button.pedal.held { background:#22c55e; border-color:#86efac; color:#052e16; }
  button.warnbtn { background:#92400e; border-color:#f59e0b; }
  button.active-tab { background:#0284c7; border-color:#38bdf8; }
  .row { display:flex; flex-wrap:wrap; gap:8px; align-items:center; margin-top:10px; }
  input[type=range] { width:100%; accent-color:var(--accent); }
  canvas { width:100%; height:230px; background:#090d14; border-radius:8px; border:1px solid var(--border); display:block; }
  .mono { font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace; font-size:12px; color:var(--muted); }
  .event { margin-top:10px; padding:8px 10px; background:#0d131f; border-radius:8px; border:1px solid var(--border); font-size:12px; }
</style>
</head>
<body>
<div class="wrap">
  <header>
    <div>
      <h1>Mercedes M256 M60/1 eBooster Cockpit</h1>
      <div class="sub">BorgWarner 48V Electric Supercharger · CAN3 500 kbps · CRC-8 0x1D/0x05 · Bytes 2..3 LE</div>
    </div>
    <div style="display:flex;gap:8px;flex-wrap:wrap;align-items:center;">
      <span id="pillConn" class="pill">Connecting...</span>
      <span id="pillArm" class="pill">DISARMED</span>
      <span id="pillFault" class="pill ok">NO FAULT</span>
      <span id="pillSafe" class="pill ok">0 RPM · CONTACTOR SAFE</span>
    </div>
  </header>

  <div class="grid">
    <div class="card"><div class="k">Actual Speed</div><div class="v" id="vRpm">0 <small>RPM</small></div><div class="mono" id="vSpdRaw">raw 0x0000 · peak 0x0000</div></div>
    <div class="card"><div class="k">Command Target</div><div class="v" id="vCmd">0x0000</div><div class="mono" id="vActive">active 0x0000 · slew 3/10ms</div></div>
    <div class="card"><div class="k">48V Bus Voltage</div><div class="v" id="vVolts">0.00 <small>V</small></div><div class="mono" id="vVmm">min -- · max --</div></div>
    <div class="card"><div class="k">Current Raw (0x6B b5)</div><div class="v" id="vCur">0</div><div class="mono" id="vFlags">flags: --</div></div>
    <div class="card"><div class="k">Inverter PCB Temp</div><div class="v" id="vTemp">-- <small>°C</small></div><div class="mono" id="vTherm">0x17B b2=-- · model=--°C</div></div>
  </div>

  <div class="two">
    <div class="card">
      <div style="display:flex;justify-content:space-between;align-items:center;gap:8px;">
        <div class="k">Drive &amp; Safety Controls</div>
        <div style="display:flex;gap:6px;">
          <button id="btnArm" onclick="toggleArm()">ARM (48V)</button>
          <button class="warnbtn" onclick="clearFault()">Clear FAULT80!</button>
        </div>
      </div>

      <div class="row">
        <button id="tabPedal" class="active-tab" onclick="setMode('pedal')">Deadman Pedal</button>
        <button id="tabCruise" onclick="setMode('cruise')">Cruise Slider</button>
        <button onclick="sendPulse(360)">Bench Pulse (360 ms)</button>
        <button id="btnRec" onclick="toggleRec()">Record CSV</button>
      </div>

      <div style="margin-top:14px;">
        <div style="display:flex;justify-content:space-between;">
          <span class="k">Target Speed (bytes 2..3 LE)</span>
          <span class="mono" id="lblSlider">0x0060 (96)</span>
        </div>
        <input id="rngCmd" type="range" min="0" max="384" step="4" value="96" oninput="onSlider(this.value)" />
        <div class="row">
          <button onclick="setTarget(0x0000)">OFF (0x00)</button>
          <button onclick="setTarget(0x0060)">Floor (0x60)</button>
          <button onclick="setTarget(0x0080)">0x80</button>
          <button onclick="setTarget(0x00A0)">0xA0</button>
          <button onclick="setTarget(0x0100)">0x100</button>
          <button onclick="nudge(-8)">-8</button>
          <button onclick="nudge(8)">+8</button>
        </div>
      </div>

      <div style="margin-top:14px;">
        <div style="display:flex;justify-content:space-between;">
          <span class="k">Gateway Slew Rate (Soft-Start / Gentle Decel)</span>
          <span class="mono" id="lblSlew">3 counts / 10 ms</span>
        </div>
        <input id="rngSlew" type="range" min="1" max="15" step="1" value="3" oninput="onSlew(this.value)" />
      </div>

      <div id="pedalBox" style="margin-top:14px;">
        <button id="btnPedal" class="pedal"
          onmousedown="pedal(true)" onmouseup="pedal(false)" onmouseleave="pedal(false)"
          ontouchstart="event.preventDefault();pedal(true)" ontouchend="pedal(false)">
          HOLD FOR BOOST (or hold W / Up-Arrow)
        </button>
      </div>

      <div style="margin-top:12px;">
        <button class="estop" onclick="estop()">SPACEBAR · INSTANT E-STOP (0x0000)</button>
      </div>

      <div class="event" id="evBox">Ready.</div>
    </div>

    <div class="card">
      <div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:8px;">
        <div class="k">Live Telemetry (30 s) — <span style="color:#38bdf8">Actual Spd</span> · <span style="color:#a78bfa">Target</span> · <span style="color:#22c55e">48V</span></div>
        <button style="padding:4px 8px;font-size:11px;" onclick="resetPeaks()">Reset Peaks</button>
      </div>
      <canvas id="chart" width="520" height="230"></canvas>
      <div class="mono" style="margin-top:10px;" id="rawFrame">0x6B: --</div>
      <div class="sub" style="margin-top:6px;">
        <b>Bench note:</b> 1-quadrant lab PSUs cannot sink regen above ~0x0060; use <i>Bench Pulse</i> on a lab PSU and <i>Cruise / Pedal</i> on a 48V battery pack. Always wait for <code>0 RPM</code> before opening the 48V contactor.
      </div>
    </div>
  </div>
</div>

<script>
let state = { armed:false, mode:'pedal', target_cmd:0x60, slew_step:3 };
let pedalDown = false;

async function post(url, body={}) {
  const r = await fetch(url, { method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(body) });
  return r.json();
}

function toggleArm() { post('/api/arm', { arm: !state.armed }); }
function clearFault() { post('/api/clear_fault'); }
function estop() { pedalDown = false; post('/api/estop'); }
function resetPeaks() { post('/api/reset_peaks'); }
function toggleRec() { post('/api/record'); }
function sendPulse(ms) { post('/api/pulse', { ms, cmd16: state.target_cmd }); }

function setMode(m) {
  state.mode = m;
  pedalDown = false;
  post('/api/control', { mode: m, pedal_held: false });
}
function onSlider(v) {
  v = parseInt(v, 10);
  state.target_cmd = v;
  document.getElementById('lblSlider').textContent = `0x${v.toString(16).toUpperCase().padStart(4,'0')} (${v})`;
  post('/api/control', { target_cmd: v });
}
function setTarget(v) {
  document.getElementById('rngCmd').value = v;
  onSlider(v);
}
function nudge(d) {
  const v = Math.max(0, Math.min(384, (state.target_cmd || 0) + d));
  setTarget(v);
}
function onSlew(v) {
  v = parseInt(v, 10);
  state.slew_step = v;
  document.getElementById('lblSlew').textContent = `${v} counts / 10 ms`;
  post('/api/control', { slew_step: v });
}
function pedal(down) {
  if (state.mode !== 'pedal') return;
  pedalDown = down;
  document.getElementById('btnPedal').classList.toggle('held', down);
  post('/api/control', { pedal_held: down, target_cmd: state.target_cmd });
}

window.addEventListener('keydown', (e) => {
  if (e.code === 'Space') { e.preventDefault(); estop(); }
  if ((e.code === 'KeyW' || e.code === 'ArrowUp') && !e.repeat) { e.preventDefault(); pedal(true); }
});
window.addEventListener('keyup', (e) => {
  if (e.code === 'KeyW' || e.code === 'ArrowUp') { pedal(false); }
});

// Keep deadman pedal & browser heartbeat alive every 200 ms
setInterval(() => {
  if (pedalDown && state.mode === 'pedal') {
    post('/api/control', { pedal_held: true, target_cmd: state.target_cmd });
  } else {
    post('/api/heartbeat');
  }
}, 200);

function drawChart(hist) {
  const c = document.getElementById('chart');
  const ctx = c.getContext('2d');
  const W = c.width, H = c.height;
  ctx.clearRect(0, 0, W, H);
  // Grid
  ctx.strokeStyle = '#1b2638'; ctx.lineWidth = 1;
  for (let i = 1; i < 4; i++) {
    const y = (H * i) / 4;
    ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(W, y); ctx.stroke();
  }
  if (!hist || hist.length < 2) return;
  const n = hist.length;
  const plot = (idx, maxV, minV, color) => {
    ctx.strokeStyle = color; ctx.lineWidth = 2; ctx.beginPath();
    for (let i = 0; i < n; i++) {
      const x = (i / (n - 1)) * W;
      const norm = Math.max(0, Math.min(1, (hist[i][idx] - minV) / (maxV - minV)));
      const y = H - 8 - norm * (H - 16);
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    }
    ctx.stroke();
  };
  plot(3, 56, 40, '#22c55e');   // 48V bus (40..56 V)
  plot(1, 320, 0, '#a78bfa');   // Target cmd (0..320)
  plot(2, 320, 0, '#38bdf8');   // Actual spd16 (0..320)
}

async function poll() {
  try {
    const r = await fetch('/api/status');
    const d = await r.json();
    state.armed = d.armed;
    state.mode = d.mode;
    const pConn = document.getElementById('pillConn');
    pConn.textContent = d.connected ? (d.sim ? 'SIMULATOR' : `TEENSY ${d.port}`) : 'DISCONNECTED';
    pConn.className = 'pill ' + (d.connected ? (d.sim ? 'warn' : 'ok') : 'bad');

    const pArm = document.getElementById('pillArm');
    pArm.textContent = d.armed ? 'ARMED' : 'DISARMED';
    pArm.className = 'pill ' + (d.armed ? 'ok' : '');

    const pFlt = document.getElementById('pillFault');
    pFlt.textContent = d.flags.fault80 ? 'FAULT80! LATCHED' : (d.flags.uv48 ? '48V UNDERVOLT' : 'NO FAULT');
    pFlt.className = 'pill ' + (d.flags.fault80 ? 'bad' : (d.flags.uv48 ? 'warn' : 'ok'));

    const pSafe = document.getElementById('pillSafe');
    pSafe.textContent = d.contactor_safe ? '0 RPM · CONTACTOR SAFE' : 'ROTOR ACTIVE / ARMED';
    pSafe.className = 'pill ' + (d.contactor_safe ? 'ok' : 'warn');

    const bArm = document.getElementById('btnArm');
    bArm.textContent = d.armed ? 'DISARM' : 'ARM (48V)';
    bArm.className = d.armed ? 'arm-on' : 'primary';

    document.getElementById('tabPedal').className = d.mode === 'pedal' ? 'active-tab' : '';
    document.getElementById('tabCruise').className = d.mode === 'cruise' ? 'active-tab' : '';
    document.getElementById('pedalBox').style.display = d.mode === 'pedal' ? 'block' : 'none';
    document.getElementById('btnRec').textContent = d.recording ? `Stop Rec (${d.recording})` : 'Record CSV';

    document.getElementById('vRpm').innerHTML = `${d.est_rpm.toLocaleString()} <small>RPM*</small>`;
    document.getElementById('vSpdRaw').textContent = `raw 0x${d.spd16.toString(16).toUpperCase().padStart(4,'0')} · peak 0x${d.peak_spd16.toString(16).toUpperCase().padStart(4,'0')}`;
    document.getElementById('vCmd').textContent = `0x${d.target_cmd.toString(16).toUpperCase().padStart(4,'0')}`;
    document.getElementById('vActive').textContent = `active 0x${d.active_cmd.toString(16).toUpperCase().padStart(4,'0')} · slew ${d.slew_step}/10ms`;
    document.getElementById('vVolts').innerHTML = `${d.volts.toFixed(2)} <small>V</small>`;
    document.getElementById('vVmm').textContent = `min ${d.vmin.toFixed(2)} V · max ${d.vmax.toFixed(2)} V`;
    document.getElementById('vCur').textContent = d.cur_raw;
    const fl = Object.entries(d.flags).filter(([,v])=>v).map(([k])=>k.toUpperCase()).join(' ') || 'OK';
    document.getElementById('vFlags').textContent = `flags: ${fl} · rx ${d.rx_age_ms}ms`;
    document.getElementById('vTemp').innerHTML = `${d.temp_c} <small>°C</small>`;
    document.getElementById('vTherm').textContent = `0x17B b2=0x${d.temp_raw.toString(16).toUpperCase().padStart(2,'0')} · model=${d.therm_c}°C`;
    document.getElementById('rawFrame').textContent = `0x6B: ${d.raw_6b}`;
    document.getElementById('evBox').textContent = d.last_event;
    drawChart(d.history);
  } catch (e) {}
}
setInterval(poll, 120);
poll();
</script>
</body>
</html>
"""


def make_handler(ctrl, port):
    allowed_hosts = {f"127.0.0.1:{port}", f"localhost:{port}"}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass

        def _check_host(self):
            if self.headers.get("Host") not in allowed_hosts:
                self.send_error(HTTPStatus.FORBIDDEN, "Localhost only")
                return False
            return True

        def _json(self, obj, code=HTTPStatus.OK):
            data = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if not self._check_host():
                return
            if self.path == "/" or self.path.startswith("/?"):
                body = HTML_PAGE.encode()
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif self.path == "/api/status":
                self._json(ctrl.snapshot())
            else:
                self.send_error(HTTPStatus.NOT_FOUND)

        def do_POST(self):
            if not self._check_host():
                return
            ln = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(ln) if ln else b"{}"
            try:
                body = json.loads(raw.decode() or "{}")
            except Exception:
                body = {}
            if self.path == "/api/heartbeat":
                ctrl.heartbeat()
                self._json({"ok": True})
            elif self.path == "/api/arm":
                ok, msg = ctrl.set_arm(bool(body.get("arm")))
                self._json({"ok": ok, "msg": msg})
            elif self.path == "/api/estop":
                ctrl.estop("Browser E-STOP")
                self._json({"ok": True})
            elif self.path == "/api/clear_fault":
                ok, msg = ctrl.clear_fault80()
                self._json({"ok": ok, "msg": msg})
            elif self.path == "/api/pulse":
                ok, msg = ctrl.trigger_pulse(body.get("ms", 360), body.get("cmd16"))
                self._json({"ok": ok, "msg": msg})
            elif self.path == "/api/control":
                ctrl.set_control(
                    mode=body.get("mode"),
                    target_cmd=body.get("target_cmd"),
                    slew_step=body.get("slew_step"),
                    pedal_held=body.get("pedal_held"),
                )
                self._json({"ok": True})
            elif self.path == "/api/reset_peaks":
                ctrl.reset_peaks()
                self._json({"ok": True})
            elif self.path == "/api/record":
                rec, name = ctrl.toggle_record()
                self._json({"ok": True, "recording": rec, "file": name})
            else:
                self.send_error(HTTPStatus.NOT_FOUND)

    return Handler


def main():
    ap = argparse.ArgumentParser(description="M60/1 eBooster Interactive Web Cockpit")
    ap.add_argument("--serial", default="auto", help="Teensy COM port (default: auto)")
    ap.add_argument("--port", type=int, default=8060, help="Local HTTP port (default: 8060)")
    ap.add_argument("--ov-trip", type=float, default=54.0, help="Overvoltage guard in V (default: 54.0)")
    ap.add_argument("--sim", action="store_true", help="Run offline simulator with no Teensy")
    ap.add_argument("--no-browser", action="store_true", help="Do not auto-open browser")
    args = ap.parse_args()

    ctrl = M60Controller(port_arg=args.serial, sim=args.sim, ov_trip_v=args.ov_trip)
    srv = ThreadingHTTPServer(("127.0.0.1", args.port), make_handler(ctrl, args.port))
    url = f"http://127.0.0.1:{args.port}"
    print(f"M60/1 eBooster Cockpit running at {url}  (mode={'SIM' if args.sim else args.serial})")
    if not args.no_browser:
        threading.Timer(0.5, lambda: webbrowser.open(url)).start()
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        ctrl.close()
        srv.server_close()


if __name__ == "__main__":
    main()
