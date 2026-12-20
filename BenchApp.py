#!/usr/bin/env python3
"""
BMW F30 6WA — Desktop Bench Application. CAN logic, scaling, and timing run on Arduino Nano.

Architecture:
    [Desktop application (Python/Tk)] -- USB, 115200 baud, JSON --> [Arduino Nano + MCP2515] -- CAN --> [Instrument cluster]

The desktop application sends commands and displays telemetry. The Arduino library
owns CAN frames, scaling, calibration, timing, warning states, and button handling.
The bridge periodically reports cluster state (ST), the active warning list (CCLIST),
and Check Control events reported by the instrument cluster (CC).

Usage:
    python3 BenchApp.py                 Automatically selects the first /dev/ttyUSB* or /dev/ttyACM* port.
    python3 BenchApp.py /dev/ttyUSB0    Uses the specified serial port.

Serial support uses pyserial when installed (python -m pip install pyserial).
On Linux and macOS, the built-in serial implementation can be used without pyserial.
"""
from __future__ import annotations

import datetime
import glob
import json
import math
import os
import queue
import sys
import threading
import time
import tkinter as tk
from tkinter import ttk

BAUD = 115200
ONLINE_TIMEOUT_S = 1.5      # No ST telemetry during this interval means the connection is stale.
SEND_GAP_S = 0.012          # Delay between lines (the Nano RX buffer is 64 bytes).


CC_SERIAL_NAMES: dict[int, str] = {
    2: "speed_limiter_red",
    3: "speed_limiter_yellow",
    4: "trailer_rear_lights",
    6: "trailer_turn_signals",
    8: "trailer_brake_lights",
    9: "trailer_fog_light",
    10: "chassis_fault_yellow",
    11: "chassis_fault_red",
    14: "front_right_door_open",
    15: "front_left_door_open",
    16: "rear_left_door_open",
    17: "rear_right_door_open",
    18: "hood_open",
    19: "trunk_open",
    21: "starter_fault",
    24: "parking_brake_warning_yellow",
    25: "glow_plugs_preheating_wait",
    27: "engine_oil_level_low_red",
    28: "add_engine_oil_yellow",
    32: "fuel_filler_door_close",
    34: "check_engine_fault",
    36: "dsc_off",
    38: "key_not_recognized",
    39: "engine_overheating_red",
    40: "press_brake_to_start_engine",
    41: "vehicle_service_due",
    42: "abs_fault",
    70: "steering_assistance_increased_effort",
    71: "parking_brake_warning_red",
    75: "tow_bar_electrical_system",
    77: "driver_seat_belt_warning",
    78: "set_speed_exceeded",
    85: "cruise_control_warning",
    90: "trailer_reverse_light",
    91: "fasten_seat_belts",
    94: "rear_safety_system",
    97: "passive_safety_system",
    103: "transmission_temperature_high",
    104: "transmission_temperature_very_high",
    105: "clutch_temperature_high",
    109: "passenger_safety_system",
    113: "position_lights_on_information",
    114: "rear_fog_light",
    115: "reverse_light",
    116: "rear_left_turn_signal",
    118: "right_tail_light",
    119: "front_right_turn_signal",
    120: "left_low_beam",
    121: "right_low_beam",
    122: "front_left_turn_signal",
    123: "left_tail_light",
    125: "rear_right_turn_signal",
    126: "front_fog_light",
    128: "left_high_beam",
    130: "right_high_beam",
    131: "position_light",
    134: "right_brake_light",
    136: "left_brake_light",
    139: "tire_pressure_loss_front_left",
    140: "tire_pressure_loss_rear_right",
    141: "tire_pressure_loss_rear_left",
    143: "tire_pressure_loss_front_right",
    147: "tire_pressure_loss_all_tires",
    148: "brake_light_control_fault",
    149: "tpms_monitoring_fault",
    150: "armored_door_or_trunk_open",
    170: "drivetrain_fault",
    173: "transmission_fault_drive_carefully",
    174: "select_park_only_when_stopped",
    175: "secure_vehicle_against_rolling_yellow",
    181: "airbag_warning_light_no_message",
    183: "wiper_fault",
    185: "gear_indicator_warning",
    186: "steering_lock_fault",
    192: "tpms_reset_in_progress",
    193: "emergency_exit_fault",
    195: "parking_assist_manual_parking_required",
    201: "auto_hold_brake_manually_red",
    203: "secure_vehicle_against_rolling_red",
    206: "press_start_again_to_start_engine",
    209: "key_left_in_vehicle",
    210: "parking_brake_fault_p",
    212: "engine_oil_pressure_red",
    213: "battery_charging_fault",
    215: "dsc_warning",
    217: "hold_key_at_steering_column",
    221: "gas_alarm_leave_vehicle",
    223: "electrical_system_fault",
    224: "high_voltage_insulation_fault",
    225: "front_window_unlocked",
    226: "fire_suppression_system_fault",
    229: "battery_discharged_yellow",
    231: "lighting_fault_red",
    232: "safety_systems_fault",
    233: "communication_fault",
    234: "panic_alarm_fault",
    240: "parking_brake_fault_yellow",
    250: "press_brake_to_engage_gear",
}



# ======================================================================================
# CHECK CONTROL CATALOG (UI descriptions only; Arduino transmits numeric codes).
# ======================================================================================
CC_CATALOG: list[tuple[str, list[tuple[int, str]]]] = [
    ("Doors, lids and body", [
        (15,  "Left front door open"),
        (14,  "Right front door open"),
        (16,  "Left rear door open"),
        (17,  "Right rear door open"),
        (18,  "Bonnet open"),
        (19,  "Boot lid open"),
        (32,  "Close fuel filler flap"),
        (225, "Front window unlocked"),
    ]),
    ("Engine", [
        (34,  "Engine fault (Check Engine)"),
        (170, "Drivetrain fault"),
        (21,  "Starter fault"),
        (25,  "Preheating — wait (glow plugs)"),
        (39,  "Engine overheating (red)"),
        (212, "Engine oil pressure (red)"),
        (27,  "Oil below minimum — top up (red)"),
        (28,  "Top up oil (yellow)"),
    ]),
    ("Starting and key", [
        (40,  "Press the brake to start the engine"),
        (206, "Press Start again to start the engine"),
        (38,  "Key not recognised"),
        (217, "Hold key against steering column"),
        (209, "Key left inside vehicle"),
        (186, "Steering lock faulty"),
    ]),
    ("Transmission", [
        (250, "Press brake to engage a gear"),
        (174, "Select P only when stopped"),
        (173, "Transmission fault — drive carefully"),
        (185, "Gear indicator warning (!)"),
        (103, "High transmission temperature"),
        (104, "Very high transmission temperature"),
        (105, "High clutch temperature"),
    ]),
    ("Brakes and driving stability", [
        (42,  "ABS fault (plus parking brake warning)"),
        (215, "DSC warning"),
        (36,  "DSC disabled"),
        (24,  "Parking brake warning (yellow)"),
        (240, "Parking brake faulty (yellow)"),
        (71,  "Parking brake warning (red)"),
        (210, "Parking brake faulty — P"),
        (201, "Auto Hold — brake manually (red)"),
        (175, "Secure vehicle against rolling (yellow)"),
        (203, "Secure vehicle against rolling (red)"),
    ]),
    ("Steering and chassis", [
        (70,  "Steering assistance — increased effort"),
        (10,  "Chassis fault (yellow)"),
        (11,  "Chassis fault (red)"),
    ]),
    ("Tyre pressure monitoring (RDC)", [
        (139, "Pressure loss — front left"),
        (143, "Pressure loss — front right"),
        (141, "Pressure loss — rear left"),
        (140, "Pressure loss — rear right"),
        (147, "Pressure loss — all tyres"),
        (149, "Tyre pressure monitoring fault"),
        (192, "RDC reset in progress"),
    ]),
    ("Speed and cruise control", [
        (2,   "Speed limiter (red)"),
        (3,   "Speed limiter (yellow)"),
        (78,  "Set speed exceeded"),
        (85,  "Cruise control"),
    ]),
    ("Front lights", [
        (120, "Left low beam"),
        (121, "Right low beam"),
        (128, "Left high beam"),
        (130, "Right high beam"),
        (131, "Position light"),
        (126, "Front fog light"),
        (122, "Front left turn signal"),
        (119, "Front right turn signal"),
    ]),
    ("Rear lights", [
        (123, "Left tail light"),
        (118, "Right tail light"),
        (136, "Left brake light"),
        (134, "Right brake light"),
        (148, "Brake light control fault"),
        (116, "Rear left turn signal"),
        (125, "Rear right turn signal"),
        (115, "Reverse light"),
        (114, "Rear fog light"),
        (113, "Position lights on (information)"),
    ]),
    ("Trailer and tow bar", [
        (75,  "Tow bar electrical system"),
        (4,   "Trailer — rear lights"),
        (6,   "Trailer — turn signals"),
        (8,   "Trailer — brake lights"),
        (9,   "Trailer — fog light"),
        (90,  "Trailer — reverse light"),
    ]),
    ("Seat belts and airbags", [
        (77,  "Driver seat belt warning"),
        (91,  "Fasten seat belts"),
        (109, "Passenger safety system"),
        (94,  "Rear safety system"),
        (97,  "Passive safety system"),
        (181, "Airbag warning light (without message)"),
    ]),
    ("Battery and electrical system (hybrid)", [
        (213, "Battery charging fault"),
        (229, "Battery discharged (yellow)"),
        (223, "Electrical system fault"),
        (224, "Insulation fault (high voltage)"),
        (233, "Communication fault"),
    ]),
    ("Service and comfort", [
        (41,  "Service due"),
        (183, "Wiper fault"),
        (195, "Parking assistant — park manually"),
    ]),
    ("Special vehicles (armoured)", [
        (150, "Armoured door / boot open"),
        (193, "Emergency exit faulty"),
        (226, "Fire suppression system fault"),
        (221, "Gas alarm — leave vehicle"),
        (232, "Protection systems faulty"),
        (234, "Panic alarm faulty"),
        (231, "Lighting fault (red)"),
    ]),
]


# ======================================================================================
#  SERIAL CONNECTION TO ARDUINO
# ======================================================================================
def list_ports() -> list[str]:
    ports: list[str] = []
    try:
        from serial.tools import list_ports as lp  # type: ignore
        ports = [p.device for p in lp.comports()]
    except Exception:
        pass
    for pat in ("/dev/ttyUSB*", "/dev/ttyACM*", "/dev/cu.usbserial*", "/dev/cu.wchusbserial*"):
        for p in sorted(glob.glob(pat)):
            if p not in ports:
                ports.append(p)
    usb = [p for p in ports if "USB" in p or "ACM" in p or "usb" in p or p.upper().startswith("COM")]
    return usb or ports


class _TermiosPort:
    """Minimal Linux/macOS serial-port implementation that does not require pyserial."""

    def __init__(self, path: str, baud: int) -> None:
        import termios
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(self.fd)
        speed = getattr(termios, f"B{baud}")
        attrs[0] = 0                                                # iflag
        attrs[1] = 0                                                # oflag
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL     # cflag
        attrs[3] = 0                                                # lflag
        attrs[4] = attrs[5] = speed
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        termios.tcflush(self.fd, termios.TCIOFLUSH)

    def read(self, timeout: float = 0.05) -> bytes:
        import select
        r, _, _ = select.select([self.fd], [], [], timeout)
        if not r:
            return b""
        try:
            return os.read(self.fd, 512)
        except BlockingIOError:
            return b""

    def write(self, data: bytes) -> None:
        view = memoryview(data)
        while view:
            try:
                n = os.write(self.fd, view)
                view = view[n:]
            except BlockingIOError:
                time.sleep(0.002)

    def close(self) -> None:
        os.close(self.fd)


class _PySerialPort:
    def __init__(self, path: str, baud: int) -> None:
        import serial  # type: ignore
        self.s = serial.Serial(path, baud, timeout=0.05)
        self.s.reset_input_buffer()

    def read(self, timeout: float = 0.05) -> bytes:
        return self.s.read(self.s.in_waiting or 1)

    def write(self, data: bytes) -> None:
        self.s.write(data)

    def close(self) -> None:
        self.s.close()


class SerialLink:
    """Threaded serial reader/writer; repeated slider commands are coalesced."""

    def __init__(self) -> None:
        self.port = None
        self.path = ""
        self.rx: queue.Queue[str] = queue.Queue()
        self.lock = threading.Lock()
        self.pending: dict[str, str] = {}     # Key -> latest command (coalescing).
        self.order: list[str] = []
        self.wake = threading.Event()
        self.alive = False
        self.threads: list[threading.Thread] = []

    @property
    def connected(self) -> bool:
        return self.port is not None

    def open(self, path: str) -> None:
        self.close()
        try:
            port = _PySerialPort(path, BAUD)
        except ImportError:
            if os.name == "nt":
                raise RuntimeError("pyserial is required on Windows. Install it with: python -m pip install pyserial") from None
            port = _TermiosPort(path, BAUD)
        self.port, self.path, self.alive = port, path, True
        self.threads = [threading.Thread(target=self._reader, daemon=True),
                        threading.Thread(target=self._writer, daemon=True)]
        for t in self.threads:
            t.start()

    def close(self) -> None:
        self.alive = False
        self.wake.set()
        for t in self.threads:
            t.join(timeout=0.5)
        self.threads = []
        if self.port is not None:
            try:
                self.port.close()
            except Exception:
                pass
        self.port = None

    def send(self, cmd: str, key: str | None = None) -> None:
        """Commands with the same key are coalesced; only the latest command is sent."""
        if not self.connected:
            return
        k = key or f"#{time.monotonic_ns()}"
        with self.lock:
            if k not in self.pending:
                self.order.append(k)
            self.pending[k] = cmd
        self.wake.set()

    def _writer(self) -> None:
        while self.alive:
            self.wake.wait(0.2)
            self.wake.clear()
            while self.alive:
                with self.lock:
                    if not self.order:
                        break
                    k = self.order.pop(0)
                    cmd = self.pending.pop(k)
                try:
                    # Every outbound message uses a JSON envelope. The panel does
                    # not know anything about CAN frames or library methods.
                    # Fuel slider sends only its numeric percentage as data.
                    # Other UI actions use the same JSON transport envelope.
                    parts = cmd.strip().split()
                    if len(parts) == 2 and parts[0].lower() == "fuel":
                        packet_obj = {"fuel": max(0, min(100, int(float(parts[1]))))}
                    else:
                        packet_obj = {"type": "command", "name": parts[0].lower(),
                                      "args": parts[1:]}
                    packet = json.dumps(packet_obj, ensure_ascii=True, separators=(",", ":"))
                    self.port.write((packet + "\n").encode("ascii", "strict"))
                    self.rx.put(f">> {packet}")
                except Exception as exc:
                    self.rx.put(f"!! write: {exc}")
                    self.alive = False
                    return
                time.sleep(SEND_GAP_S)

    def _reader(self) -> None:
        buf = b""
        while self.alive:
            try:
                chunk = self.port.read(0.05)
            except Exception as exc:
                self.rx.put(f"!! read: {exc}")
                self.alive = False
                return
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                text = line.decode("utf-8", "replace").strip()
                if text:
                    self.rx.put(text)


def parse_st(line: str) -> dict[str, int | str]:
    out: dict[str, int | str] = {}
    for tok in line.split()[1:]:
        if "=" in tok:
            k, v = tok.split("=", 1)
            try:
                out[k] = int(v)
            except ValueError:
                out[k] = v
    return out


# ======================================================================================
#  USER INTERFACE — THEME
# ======================================================================================
APP_VERSION = "1.4.1"   # Must match the Serial Bridge firmware (HELLO line).

C = dict(
    bg="#0e1015", side="#12151b", panel="#151821", card="#1a1e26", card_hi="#222733", field="#262b36",
    line="#2d3340", fg="#eceff4", muted="#8d95a3", dim="#5d6471",
    accent="#1c69d4", accent_hi="#4a90f2", accent_soft="#15233a",
    red="#e5484d", amber="#f5a524", green="#30a46c", teal="#2bb3a3",
    m1="#81c4ff", m2="#16588e", m3="#e7222e",
)
F = "DejaVu Sans"
FM = "DejaVu Sans Mono"

GEAR_NAMES = {10: "P", 11: "R", 12: "N", 13: "D", **{i: f"M{i}" for i in range(1, 10)}}
MODE_NAMES = {1: "Traction", 2: "Comfort", 4: "Sport", 5: "Sport+", 6: "DSC OFF", 7: "Eco Pro"}
EDRIVE_NAMES = {0: "AUTO eDRIVE", 1: "MAX eDRIVE", 2: "SAVE BATTERY"}
LANG_CODE = {18: "pl", 1: "de", 2: "en"}
CC_TEXT = {code: text for _cat, items in CC_CATALOG for code, text in items}


def _mix(a: str, b: str, t: float) -> str:
    a_, b_ = [int(a[i:i + 2], 16) for i in (1, 3, 5)], [int(b[i:i + 2], 16) for i in (1, 3, 5)]
    return "#" + "".join(f"{int(x + (y - x) * t):02x}" for x, y in zip(a_, b_))


def _caps(text: str) -> str:
    return text.upper().replace("330E", "330e")


def _num(n) -> str:
    """3000 -> '3 000' (thin, readable grouping)."""
    try:
        return f"{int(n):,}".replace(",", " ")
    except (TypeError, ValueError):
        return "—"


# ======================================================================================
#  USER INTERFACE — WIDGETS
# ======================================================================================
class Toggle(tk.Canvas):
    """Animated toggle switch."""
    W, H = 46, 24

    def __init__(self, parent, value=False, command=None, color=None, bg=None):
        super().__init__(parent, width=self.W, height=self.H, bg=bg or C["card"],
                         highlightthickness=0, cursor="hand2")
        self.value = bool(value)
        self.command = command
        self.color = color or C["accent"]
        self.pos = 1.0 if self.value else 0.0
        self._job = None
        self.bind("<Button-1>", lambda _e: self.set(not self.value, notify=True))
        self._draw()

    def _pill(self, x0, y0, x1, y1, r, **kw):
        pts = [x0 + r, y0, x1 - r, y0, x1, y0, x1, y0 + r, x1, y1 - r, x1, y1,
               x1 - r, y1, x0 + r, y1, x0, y1, x0, y1 - r, x0, y0 + r, x0, y0]
        return self.create_polygon(pts, smooth=True, **kw)

    def _draw(self):
        self.delete("all")
        self._pill(1, 1, self.W - 1, self.H - 1, 11, fill=_mix(C["line"], self.color, self.pos), outline="")
        r, cy = 8, self.H / 2
        cx = 12 + self.pos * (self.W - 24)
        self.create_oval(cx - r, cy - r, cx + r, cy + r,
                         fill=_mix("#aeb4bf", "#ffffff", self.pos), outline="")

    def set(self, value, notify=False):
        value = bool(value)
        if value != self.value:
            self.value = value
            self._animate()
        if notify and self.command:
            self.command(value)

    def _animate(self):
        target = 1.0 if self.value else 0.0
        if self._job:
            self.after_cancel(self._job)

        def step():
            d = target - self.pos
            if abs(d) < 0.04:
                self.pos, self._job = target, None
                self._draw()
                return
            self.pos += d * 0.35
            self._draw()
            self._job = self.after(16, step)
        step()


class Segmented(tk.Frame):
    """Segmented selection control (one option active)."""

    def __init__(self, parent, options, value, command=None, cols=None, bg=None):
        super().__init__(parent, bg=bg or C["card"])
        self.command, self.value, self.items = command, value, {}
        cols = cols or len(options)
        for i, (label_text, val) in enumerate(options):
            w = tk.Label(self, text=label_text, font=(F, 9, "bold"), padx=12, pady=6, cursor="hand2")
            w.grid(row=i // cols, column=i % cols, padx=2, pady=2, sticky="ew")
            w.bind("<Button-1>", lambda _e, v=val: self.set(v, notify=True))
            w.bind("<Enter>", lambda _e, v=val: self._paint(v, hover=True))
            w.bind("<Leave>", lambda _e, v=val: self._paint(v))
            self.items[val] = w
        for c in range(cols):
            self.columnconfigure(c, weight=1)
        for v in self.items:
            self._paint(v)

    def _paint(self, v, hover=False):
        w = self.items[v]
        if v == self.value:
            w.configure(bg=C["accent"], fg="white")
        else:
            w.configure(bg=C["card_hi"] if hover else C["field"], fg=C["fg"] if hover else C["muted"])

    def set(self, value, notify=False):
        old, self.value = self.value, value
        for v in (old, value):
            if v in self.items:
                self._paint(v)
        if notify and self.command:
            self.command(value)


class FlatButton(tk.Label):
    def __init__(self, parent, text, command, kind="normal", **kw):
        colors = {"normal": (C["field"], C["card_hi"], C["fg"]),
                  "accent": (C["accent"], C["accent_hi"], "white"),
                  "danger": ("#3a1f24", "#5a252c", "#ffb4b6"),
                  "ghost": (parent["bg"], C["card_hi"], C["muted"])}
        self.c0, self.c1, fg = colors[kind]
        super().__init__(parent, text=text, bg=self.c0, fg=fg, font=(F, 9, "bold"),
                         padx=14, pady=7, cursor="hand2", **kw)
        self.bind("<Enter>", lambda _e: self.configure(bg=self.c1))
        self.bind("<Leave>", lambda _e: self.configure(bg=self.c0))
        self.bind("<Button-1>", lambda _e: (self.configure(bg=self.c0), command()))
        self.bind("<ButtonRelease-1>", lambda _e: self.configure(bg=self.c1))


class ScrollPage(tk.Frame):
    """Scrollable page; the mouse wheel works while the pointer is over the page."""

    def __init__(self, parent):
        super().__init__(parent, bg=C["bg"])
        self.canvas = tk.Canvas(self, bg=C["bg"], highlightthickness=0)
        sb = ttk.Scrollbar(self, orient="vertical", command=self.canvas.yview, style="Dark.Vertical.TScrollbar")
        self.body = tk.Frame(self.canvas, bg=C["bg"])
        win = self.canvas.create_window((0, 0), window=self.body, anchor="nw")
        self.body.bind("<Configure>", lambda _e: self.canvas.configure(scrollregion=self.canvas.bbox("all")))
        self.canvas.bind("<Configure>", lambda e: self.canvas.itemconfigure(win, width=e.width))
        self.canvas.configure(yscrollcommand=sb.set)
        self.canvas.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")

    def wheel(self, e):
        if self.body.winfo_height() <= self.canvas.winfo_height():
            return
        up = getattr(e, "num", 0) == 4 or getattr(e, "delta", 0) > 0
        self.canvas.yview_scroll(-2 if up else 2, "units")


class Dial(tk.Canvas):
    """Round live gauge (value arc + needle) fed by the Arduino telemetry."""

    def __init__(self, parent, title, unit, vmax, major, div=1, minor=None, red_from=None, size=250):
        super().__init__(parent, width=size, height=int(size * 0.96), bg=parent["bg"], highlightthickness=0)
        self.vmax, self.v, self.target = vmax, 0.0, 0.0
        cx, cy, r = size / 2, size / 2 + 4, size / 2 - 18
        self.cx, self.cy, self.r = cx, cy, r
        box = (cx - r, cy - r, cx + r, cy + r)
        self.create_arc(*box, start=-45, extent=270, style="arc", width=9, outline=C["field"])
        if red_from is not None:
            self.create_arc(*box, start=-45, extent=270 * (1 - red_from / vmax), style="arc", width=9,
                            outline="#5b1d22")
        self.arc = self.create_arc(*box, start=225, extent=-1, style="arc", width=9, outline=C["accent_hi"])
        for v in range(0, vmax + 1, minor or major):
            a = math.radians(225 - 270 * v / vmax)
            ca, sa = math.cos(a), -math.sin(a)
            is_major = v % major == 0
            hot = red_from is not None and v >= red_from
            r1 = r - (20 if is_major else 15)
            self.create_line(cx + r1 * ca, cy + r1 * sa, cx + (r - 9) * ca, cy + (r - 9) * sa,
                             width=2 if is_major else 1, fill=C["red"] if hot else (C["muted"] if is_major else C["dim"]))
            if is_major:
                r3 = r - 34
                self.create_text(cx + r3 * ca, cy + r3 * sa, text=str(v // div), font=(F, 9, "bold"),
                                 fill=C["red"] if hot else C["muted"])
        self.create_text(cx, cy + r * 0.36, text=title.upper(), font=(F, 8, "bold"), fill=C["dim"])
        self.needle = self.create_line(cx, cy, cx, cy, width=3, fill=C["m3"], capstyle="round")
        self.create_oval(cx - 8, cy - 8, cx + 8, cy + 8, fill=C["field"], outline=C["line"], width=2)
        self.text = self.create_text(cx, cy + r * 0.68, text="—", font=(F, 21, "bold"), fill=C["fg"])
        self.create_text(cx, cy + r * 0.68 + 23, text=unit, font=(F, 8, "bold"), fill=C["muted"])
        self._draw()
        self.after(40, self._tick)

    def set(self, value):
        try:
            self.target = max(0.0, min(float(self.vmax), float(value)))
        except (TypeError, ValueError):
            return
        self.itemconfigure(self.text, text=_num(value))

    def _draw(self):
        f = self.v / self.vmax
        a = math.radians(225 - 270 * f)
        L = self.r - 26
        self.coords(self.needle, self.cx, self.cy, self.cx + L * math.cos(a), self.cy - L * math.sin(a))
        if f < 0.003:
            self.itemconfigure(self.arc, state="hidden")
        else:
            self.itemconfigure(self.arc, state="normal", start=225 - 270 * f, extent=270 * f)

    def _tick(self):
        d = self.target - self.v
        if abs(d) > self.vmax * 0.0008:
            self.v += d * 0.2
            self._draw()
        try:
            self.after(33, self._tick)
        except tk.TclError:
            pass


def para(parent, text, size=9, color=None, padx=6, pady=2, bold=False):
    """Paragraph label that re-wraps itself to the available width."""
    w = tk.Label(parent, text=text, font=(F, size, "bold") if bold else (F, size),
                 fg=color or C["muted"], bg=parent["bg"], justify="left", anchor="w")
    w.pack(fill="x", padx=padx, pady=pady)
    w.bind("<Configure>", lambda e: w.configure(wraplength=max(140, e.width - 4)))
    return w


def card(parent, title=None, subtitle=None, desc=None, api=None, padx=20):
    """Card with a header, an optional plain-language description and the library call it uses."""
    outer = tk.Frame(parent, bg=C["card"], highlightthickness=1, highlightbackground=C["line"])
    if getattr(parent, "is_column", False):
        outer.pack(fill="both", expand=True, padx=padx, pady=(0, 14))
    else:
        outer.pack(fill="x", padx=padx, pady=(0, 14))
    if title:
        head = tk.Frame(outer, bg=C["card"])
        head.pack(fill="x", padx=16, pady=(14, 0))
        tk.Label(head, text=title.upper(), font=(F, 9, "bold"), fg=C["fg"], bg=C["card"]).pack(side="left")
        if subtitle:
            tk.Label(head, text=subtitle, font=(F, 8), fg=C["dim"], bg=C["card"]).pack(side="right")
    if desc:
        d = tk.Frame(outer, bg=C["card"])
        d.pack(fill="x", padx=10, pady=(4, 0))
        para(d, desc)
    if api:
        af = tk.Frame(outer, bg=C["card"])
        af.pack(side="bottom", fill="x", padx=16, pady=(0, 14))
        tk.Label(af, text="LIBRARY", font=(F, 7, "bold"), fg=C["dim"], bg=C["card"]).pack(side="left", padx=(0, 8))
        tk.Label(af, text=api, font=(FM, 8), fg=C["m1"], bg=C["accent_soft"], padx=8, pady=3,
                 anchor="w", justify="left").pack(side="left", fill="x", expand=True)
    inner = tk.Frame(outer, bg=C["card"])
    inner.pack(fill="x", padx=10, pady=(8, 12))
    return inner


def columns(parent, n=2):
    """Side-by-side columns; put cards into them with card(col, ..., padx=7)."""
    row = tk.Frame(parent, bg=parent["bg"])
    row.pack(fill="x", padx=13)
    cols = []
    for i in range(n):
        col = tk.Frame(row, bg=parent["bg"])
        col.grid(row=0, column=i, sticky="nsew")
        col.is_column = True
        row.columnconfigure(i, weight=1, uniform="cols")
        cols.append(col)
    return cols


def toggle_row(parent, text, value, command, color=None, bg=None, tag=None, hint=None):
    bg = bg or parent["bg"]
    row = tk.Frame(parent, bg=bg)
    row.pack(fill="x", pady=1)
    tg = Toggle(row, value, command, color, bg)
    tg.pack(side="right", padx=6)
    widgets = [row]
    if tag:
        t = tk.Label(row, text=tag, font=(F, 8), fg=C["dim"], bg=bg)
        t.pack(side="right", padx=4)
        widgets.append(t)
    txt = tk.Frame(row, bg=bg)
    txt.pack(side="left", fill="x", expand=True)
    widgets.append(txt)
    l1 = tk.Label(txt, text=text, font=(F, 10), fg=C["fg"], bg=bg, anchor="w", padx=6)
    l1.pack(fill="x", pady=(6, 0 if hint else 6))
    widgets.append(l1)
    if hint:
        l2 = tk.Label(txt, text=hint, font=(F, 8), fg=C["dim"], bg=bg, anchor="w", justify="left", padx=6)
        l2.pack(fill="x", pady=(0, 6))
        l2.bind("<Configure>", lambda e: l2.configure(wraplength=max(140, e.width - 8)))
        widgets.append(l2)

    def hover(on):
        c = C["card_hi"] if on else bg
        for w in widgets:
            w.configure(bg=c)
        tg.configure(bg=c)
    for w in widgets + [tg]:
        w.bind("<Enter>", lambda _e: hover(True), add="+")
        w.bind("<Leave>", lambda _e: hover(False), add="+")
    for w in widgets:
        w.bind("<Button-1>", lambda _e: tg.set(not tg.value, notify=True))
    return tg


def field_row(parent, text, hint=None):
    """Row with a label on the left; pack the control into the returned frame with side='right'."""
    row = tk.Frame(parent, bg=parent["bg"])
    row.pack(fill="x", pady=(3, 5))
    left = tk.Frame(row, bg=parent["bg"])
    left.pack(side="left", fill="x", expand=True)
    tk.Label(left, text=text, font=(F, 10), fg=C["fg"], bg=parent["bg"], anchor="w").pack(fill="x", padx=6)
    if hint:
        tk.Label(left, text=hint, font=(F, 8), fg=C["dim"], bg=parent["bg"], anchor="w").pack(fill="x", padx=6)
    return row


def slider_row(parent, text, lo, hi, value, on_change=None, on_commit=None, unit="", hint=None):
    row = tk.Frame(parent, bg=parent["bg"])
    row.pack(fill="x", pady=5)
    top = tk.Frame(row, bg=parent["bg"])
    top.pack(fill="x")
    tk.Label(top, text=text, font=(F, 10), fg=C["fg"], bg=parent["bg"]).pack(side="left", padx=6)
    shown = tk.StringVar(value=f"{_num(value)}{unit}")
    tk.Label(top, textvariable=shown, font=(F, 12, "bold"), fg=C["accent_hi"], bg=parent["bg"]).pack(side="right", padx=6)
    var = tk.DoubleVar(value=value)

    def changed(v):
        n = int(float(v))
        shown.set(f"{_num(n)}{unit}")
        if on_change:
            on_change(n)
    sc = ttk.Scale(row, from_=lo, to=hi, orient="horizontal", variable=var, command=changed,
                   style="Dark.Horizontal.TScale")
    sc.pack(fill="x", padx=6, pady=(4, 0))
    scale = tk.Frame(row, bg=parent["bg"])
    scale.pack(fill="x", padx=6)
    tk.Label(scale, text=f"{_num(lo)}{unit}", font=(F, 7), fg=C["dim"], bg=parent["bg"]).pack(side="left")
    tk.Label(scale, text=f"{_num(hi)}{unit}", font=(F, 7), fg=C["dim"], bg=parent["bg"]).pack(side="right")
    if hint:
        tk.Label(scale, text=hint, font=(F, 7), fg=C["dim"], bg=parent["bg"]).pack()
    if on_commit:
        sc.bind("<ButtonRelease-1>", lambda _e: on_commit(int(var.get())))

    def set_value(n):
        var.set(n)
        shown.set(f"{_num(n)}{unit}")
    sc.set_value = set_value
    return sc


def entry(parent, var, width=7):
    return tk.Entry(parent, textvariable=var, width=width, bg=C["field"], fg=C["fg"],
                    insertbackground=C["fg"], relief="flat", font=(F, 10), justify="center",
                    highlightthickness=1, highlightbackground=C["line"], highlightcolor=C["accent"])


def _cc_color(text: str) -> str:
    t = text.lower()
    if "red" in t:
        return C["red"]
    if "yellow" in t:
        return C["amber"]
    return C["accent"]


# ======================================================================================
#  VEHICLE TOP VIEW (clickable doors, lids, tyres and seat belts)
# ======================================================================================
# Check Control codes shown on the car (Arduino keeps the code <-> name mapping).
DOOR_CODES = {"fl": 15, "fr": 14, "rl": 16, "rr": 17, "hood": 18, "trunk": 19}
TIRE_CODES = {"fl": 139, "fr": 143, "rl": 141, "rr": 140}
DRIVER_BELT_CODE = 77


class CarView(tk.Canvas):
    """BMW-like saloon seen from above. Front of the car points up.

    Click a door, the bonnet or the boot to open/close it, a tyre to toggle its
    pressure-loss warning, the driver seat for the driver belt warning and a rear
    seat to fasten/unfasten that belt.
    """
    WIDTH, HEIGHT = 380, 600

    def __init__(self, parent, on_click):
        super().__init__(parent, width=self.WIDTH, height=self.HEIGHT, bg=C["card"],
                         highlightthickness=0, cursor="hand2")
        self.on_click = on_click
        self.state = {"cc": set(), "belts": (False, False, False), "hidden": False}
        self.hover = None
        self.bind("<Motion>", self._motion)
        self.bind("<Leave>", lambda _e: self._set_hover(None))
        self.bind("<Button-1>", self._click)
        self.draw()

    # ---- state
    def update_state(self, cc=None, belts=None, hidden=None):
        new = dict(self.state)
        if cc is not None:
            new["cc"] = set(cc)
        if belts is not None:
            new["belts"] = tuple(bool(b) for b in belts)
        if hidden is not None:
            new["hidden"] = bool(hidden)
        if new != self.state:
            self.state = new
            self.draw()

    def _set_hover(self, tag):
        if tag != self.hover:
            self.hover = tag
            self.draw()

    def _target(self, e):
        for item in reversed(self.find_overlapping(e.x - 1, e.y - 1, e.x + 1, e.y + 1)):
            for t in self.gettags(item):
                if t.startswith("hit:"):
                    return t[4:]
        return None

    def _motion(self, e):
        self._set_hover(self._target(e))

    def _click(self, e):
        t = self._target(e)
        if t:
            self.on_click(t)

    # ---- drawing helpers
    def _round(self, x0, y0, x1, y1, r, **kw):
        pts = [x0 + r, y0, x1 - r, y0, x1, y0, x1, y0 + r, x1, y1 - r, x1, y1,
               x1 - r, y1, x0 + r, y1, x0, y1, x0, y1 - r, x0, y0 + r, x0, y0]
        return self.create_polygon(pts, smooth=True, **kw)

    def _hot(self, tag):
        return self.hover == tag

    def _person(self, cx, cy, color):
        self.create_oval(cx - 6, cy - 16, cx + 6, cy - 4, fill=color, outline="")
        self.create_polygon(cx - 11, cy + 14, cx - 9, cy, cx + 9, cy, cx + 11, cy + 14,
                            fill=color, outline="", smooth=True)

    def draw(self):
        self.delete("all")
        cc = self.state["cc"]
        cx = self.WIDTH / 2
        body_l, body_r, top, bot = cx - 82, cx + 82, 46, 556
        line = C["line"]

        # Tyres (under the body).
        tires = {"fl": (body_l - 12, 118), "fr": (body_r + 12, 118),
                 "rl": (body_l - 12, 452), "rr": (body_r + 12, 452)}
        for key, (tx, ty) in tires.items():
            tag = "tire_" + key
            lost = TIRE_CODES[key] in cc
            fill = C["red"] if lost else ("#3b414d" if self._hot(tag) else "#2b3039")
            self._round(tx - 13, ty - 34, tx + 13, ty + 34, 8, fill=fill,
                        outline=C["accent_hi"] if self._hot(tag) else "#101216", width=2,
                        tags=("hit:" + tag,))
            if lost:
                self.create_text(tx, ty, text="!", font=(F, 14, "bold"), fill="white")

        # Body: saloon outline, narrower at the bumpers, wider at the wheel arches.
        def side(y_w):
            pts = []
            for y, w in y_w:
                pts.append((cx - w, y))
            for y, w in reversed(y_w):
                pts.append((cx + w, y))
            return [v for pt in pts for v in pt]
        outline = [(top + 6, 58), (top, 66), (top + 4, 74), (top + 22, 82), (118, 86), (160, 84),
                   (200, 82), (300, 83), (400, 84), (452, 87), (500, 84), (bot - 14, 78), (bot, 70),
                   (bot + 4, 60)]
        self.create_polygon(side(outline), smooth=True, fill="#2a3140", outline="#55607a", width=2)
        # Side mirrors.
        for sgn in (-1, 1):
            self.create_polygon(cx + sgn * 80, 190, cx + sgn * 100, 182, cx + sgn * 104, 194,
                                cx + sgn * 82, 202, smooth=True, fill="#3a4357", outline="#55607a")
        # Headlights, kidney grille and tail lights.
        for sgn in (-1, 1):
            self.create_polygon(cx + sgn * 40, top + 4, cx + sgn * 66, top + 4, cx + sgn * 76, top + 18,
                                cx + sgn * 46, top + 14, smooth=True, fill="#dfe8f5", outline="")
            self.create_polygon(cx + sgn * 44, bot - 4, cx + sgn * 70, bot - 8, cx + sgn * 78, bot - 22,
                                cx + sgn * 50, bot - 14, smooth=True, fill="#c2333a", outline="")
            self._round(cx + sgn * 4 - (10 if sgn > 0 else 0) - (0 if sgn > 0 else 0), top + 2,
                        cx + sgn * 4 + (10 if sgn > 0 else 0), top + 12, 4, fill="#11141a", outline="#8b93a1")

        # Bonnet.
        hood_open = DOOR_CODES["hood"] in cc
        hood_fill = C["red"] if hood_open else ("#384257" if self._hot("hood") else "#323a4c")
        self.create_polygon(cx - 70, top + 26, cx + 70, top + 26, cx + 78, 120, cx + 74, 174,
                            cx - 74, 174, cx - 78, 120, smooth=True, fill=hood_fill, outline=line,
                            tags=("hit:hood",))
        for dx in (-26, 26):
            self.create_line(cx + dx, top + 34, cx + dx * 1.2, 166, fill="#4a5366")
        self.create_text(cx, 112, text="OPEN" if hood_open else "BONNET",
                         font=(F, 9, "bold"), fill="white" if hood_open else C["muted"])

        # Windscreen, roof (with sunroof) and rear window.
        self.create_polygon(cx - 72, 204, cx + 72, 204, cx + 58, 178, cx - 58, 178,
                            smooth=False, fill="#5b7fa8", outline="")
        self._round(cx - 66, 206, cx + 66, 396, 20, fill="#232936", outline="#3a4253")
        self.create_polygon(cx - 66, 398, cx + 66, 398, cx + 54, 428, cx - 54, 428,
                            fill="#5b7fa8", outline="")

        # Boot lid.
        trunk_open = DOOR_CODES["trunk"] in cc
        trunk_fill = C["red"] if trunk_open else ("#384257" if self._hot("trunk") else "#323a4c")
        self.create_polygon(cx - 74, 434, cx + 74, 434, cx + 78, 490, cx + 66, bot - 20,
                            cx - 66, bot - 20, cx - 78, 490, smooth=True, fill=trunk_fill, outline=line,
                            tags=("hit:trunk",))
        self.create_text(cx, 488, text="OPEN" if trunk_open else "BOOT",
                         font=(F, 9, "bold"), fill="white" if trunk_open else C["muted"])

        # Seats: front (driver left, LHD) and rear bench (left / middle / right).
        drv_warn = DRIVER_BELT_CODE in cc
        seats = [("driver", cx - 36, 250, C["red"] if drv_warn else C["green"]),
                 ("passenger", cx + 36, 250, "#56607a")]
        belts, hidden = self.state["belts"], self.state["hidden"]
        for i, (key, sx) in enumerate((("rl", cx - 48), ("rm", cx), ("rr", cx + 48))):
            col = "#56607a" if hidden else (C["green"] if belts[i] else C["red"])
            seats.append(("belt_" + key, sx, 352, col))
        for key, sx, sy, col in seats:
            tag = key if key.startswith("belt_") else ("driver" if key == "driver" else None)
            w = 21 if key.startswith("belt_") else 26
            outline = C["accent_hi"] if tag and self._hot(tag) else "#151820"
            self._round(sx - w, sy - 30, sx + w, sy + 30, 10, fill="#1b1f28", outline=outline, width=2,
                        tags=(("hit:" + tag),) if tag else ())
            self._person(sx, sy + 2, col)
        self.create_text(cx, 300, text="driver belt warning" if drv_warn else "", font=(F, 8),
                         fill=C["red"])

        # Doors: a thick bar along the side; open = swung outwards from the front hinge.
        doors = {"fl": (body_l, 206, -1), "rl": (body_l, 306, -1),
                 "fr": (body_r, 206, 1), "rr": (body_r, 306, 1)}
        length = 92
        for key, (hx, hy, side_) in doors.items():
            tag = "door_" + key
            is_open = DOOR_CODES[key] in cc
            ang = math.radians(38 if is_open else 0)
            ex, ey = hx + side_ * length * math.sin(ang), hy + length * math.cos(ang)
            col = C["red"] if is_open else ("#6b7590" if self._hot(tag) else "#4a5366")
            self.create_line(hx, hy, ex, ey, width=12, fill=col, capstyle="round",
                             tags=("hit:" + tag,))
            # Wider invisible hit area so the closed door is easy to click.
            self.create_line(hx, hy, ex, ey, width=26, fill="", tags=("hit:" + tag,))
            if is_open:
                self.create_text(ex + side_ * 22, ey, text="OPEN", font=(F, 8, "bold"), fill=C["red"])

        # Hover hint.
        hints = {"hood": "Bonnet", "trunk": "Boot lid", "driver": "Driver seat belt warning",
                 "door_fl": "Front left door", "door_fr": "Front right door",
                 "door_rl": "Rear left door", "door_rr": "Rear right door",
                 "tire_fl": "Tyre front left", "tire_fr": "Tyre front right",
                 "tire_rl": "Tyre rear left", "tire_rr": "Tyre rear right",
                 "belt_rl": "Rear left belt", "belt_rm": "Rear middle belt", "belt_rr": "Rear right belt"}
        text = hints.get(self.hover, "Click a door, lid, tyre or seat")
        self.create_text(cx, 22, text=text, font=(F, 9, "bold"), fill=C["muted"])
        self.create_text(cx, 38, text="▲ front", font=(F, 8), fill=C["dim"])
        self.create_text(cx, self.HEIGHT - 16, text="rear of the car", font=(F, 8), fill=C["dim"])


# ======================================================================================
#  QUICK SCENES (several library calls at once)
# ======================================================================================
# Each scene is a list of ordinary bridge commands - exactly what the individual controls send.
SCENES = [
    ("P", "Park & idle", "P · 800 rpm · standing",
     ["chgscreen 0", "cruise 0", "limiter 0", "mode 2", "gear 10", "speed 0", "rpm 800"]),
    ("D", "City drive", "D · 50 km/h · 1 800 rpm",
     ["chgscreen 0", "cruise 0", "limiter 0", "mode 2", "gear 13", "speed 50", "rpm 1800"]),
    ("»", "Motorway cruise", "D · 120 km/h · cruise control 120",
     ["chgscreen 0", "limiter 0", "mode 2", "gear 13", "speed 120", "rpm 2400", "cruise 1 120"]),
    ("S", "Sport run", "SPORT · M3 · 5 500 rpm · 90 km/h",
     ["chgscreen 0", "cruise 0", "limiter 0", "mode 4", "gear 3", "speed 90", "rpm 5500"]),
    ("e", "Electric drive", "MAX eDRIVE · engine off · 40 km/h",
     ["chgscreen 0", "cruise 0", "limiter 0", "mode 2", "gear 13", "edrive 1", "speed 40", "rpm 0"]),
    ("⚡", "Plugged in", "P · engine off · charging screen",
     ["cruise 0", "limiter 0", "edrive 0", "gear 10", "speed 0", "rpm 0", "chgscreen 1"]),
]


# ======================================================================================
#  MAIN APPLICATION WINDOW
# ======================================================================================
def run_panel(link: SerialLink, initial_port: str | None) -> tk.Tk:
    root = tk.Tk()
    root.title(f"BMW F30 · 6WA — Bench App {APP_VERSION}")
    root.geometry("1220x860")
    root.minsize(980, 640)
    root.configure(bg=C["bg"])

    st_ = ttk.Style(root)
    st_.theme_use("clam")
    st_.configure("Dark.Horizontal.TScale", background=C["accent"], troughcolor=C["line"],
                  bordercolor=C["card"], lightcolor=C["accent_hi"], darkcolor=C["accent"])
    st_.map("Dark.Horizontal.TScale", background=[("active", C["accent_hi"])])
    st_.configure("Dark.Vertical.TScrollbar", background=C["field"], troughcolor=C["bg"],
                  bordercolor=C["bg"], arrowcolor=C["muted"], lightcolor=C["field"], darkcolor=C["field"])

    status = tk.StringVar(value="Arduino is not connected")
    state: dict = {"st": {}, "last_st": 0.0, "need_sync": True, "startup_ready": False, "cclist": set(),
                   "hello": ""}
    recon = {"on": True, "job": None, "manual_off": False}
    W: dict = {}                      # References to UI controls (synchronized with Arduino state).

    def send(cmd: str, key: str | None = None) -> None:
        if not link.connected:
            status.set("Not connected — command not sent")
            return
        if not state.get("startup_ready", False) and cmd.strip().lower() not in {"state", "ping", "help"}:
            status.set("Cluster is starting and calibrating — wait for READY")
            return
        link.send(cmd, key)

    def resync_soon(ms=700):
        """Let the panel follow the Arduino state again after several commands were sent at once."""
        root.after(ms, lambda: state.update(need_sync=True))

    # ---------------- Header ----------------
    head = tk.Canvas(root, height=64, bg=C["panel"], highlightthickness=0)
    head.pack(fill="x")
    for i, col in enumerate((C["m1"], C["m2"], C["m3"])):
        x = 22 + i * 9
        head.create_polygon(x + 6, 15, x + 12, 15, x + 6, 49, x, 49, fill=col, outline="")
    head.create_text(62, 25, text="BMW F30 · 6WA", anchor="w", font=(F, 15, "bold"), fill=C["fg"])
    head.create_text(62, 45, text=f"Instrument cluster bench · app {APP_VERSION} · Arduino Nano + MCP2515",
                     anchor="w", font=(F, 9), fill=C["muted"])
    dot = head.create_oval(0, 0, 0, 0, fill=C["red"], outline="")
    halo = head.create_oval(0, 0, 0, 0, outline=C["red"], width=2)
    live_txt = head.create_text(0, 32, text="", anchor="e", font=(F, 9, "bold"), fill=C["muted"])
    pulse = {"t": 0.0}

    def online() -> bool:
        return link.connected and time.monotonic() - state["last_st"] < ONLINE_TIMEOUT_S

    def animate_header():
        w = head.winfo_width() or 900
        pulse["t"] = (pulse["t"] + 0.06) % 1.0
        ok = online()
        col = C["green"] if ok else (C["amber"] if link.connected else C["red"])
        cx, cy = w - 28, 32
        head.coords(dot, cx - 6, cy - 6, cx + 6, cy + 6)
        r = 6 + 10 * pulse["t"] if ok else 6
        head.coords(halo, cx - r, cy - r, cx + r, cy + r)
        head.itemconfigure(dot, fill=col)
        head.itemconfigure(halo, outline=_mix(col, C["panel"], pulse["t"] if ok else 1.0))
        head.coords(live_txt, w - 46, cy)
        if ok:
            txt = "Connected · " + link.path
        elif link.connected:
            txt = "Waiting for Arduino…"
        else:
            txt = "Reconnecting…" if recon["job"] else "Disconnected"
        head.itemconfigure(live_txt, text=txt)
        root.after(50, animate_header)

    # ---------------- Footer ----------------
    foot = tk.Frame(root, bg=C["panel"])
    foot.pack(fill="x", side="bottom")
    tk.Label(foot, textvariable=status, font=(F, 9, "bold"), fg=C["fg"], bg=C["panel"],
             anchor="w", padx=16, pady=5).pack(fill="x")
    statline = tk.StringVar(value="")
    tk.Label(foot, textvariable=statline, font=(F, 8), fg=C["dim"], bg=C["panel"],
             anchor="w", padx=16).pack(fill="x", pady=(0, 5))

    # ---------------- Sidebar navigation and pages ----------------
    body = tk.Frame(root, bg=C["bg"])
    body.pack(fill="both", expand=True)
    nav_outer = tk.Frame(body, bg=C["side"], width=232)
    nav_outer.pack(side="left", fill="y")
    nav_outer.pack_propagate(False)
    nav = tk.Frame(nav_outer, bg=C["side"])
    nav.pack(fill="both", expand=True, pady=(2, 0))
    tk.Frame(body, bg=C["line"], width=1).pack(side="left", fill="y")
    content = tk.Frame(body, bg=C["bg"])
    content.pack(side="left", fill="both", expand=True)
    pages: dict[str, ScrollPage] = {}
    nav_items: dict[str, tuple] = {}
    current = {"name": None}

    def nav_paint(key, active=False, hover=False):
        row, bar, ico, lab = nav_items[key]
        bg = C["card"] if active else (C["panel"] if hover else C["side"])
        for w in (row, ico, lab):
            w.configure(bg=bg)
        bar.configure(bg=C["accent"] if active else bg)
        lab.configure(fg=C["fg"] if (active or hover) else C["muted"])
        ico.configure(fg=C["accent_hi"] if active else (C["fg"] if hover else C["dim"]))

    def show(name):
        if not state.get("startup_ready", False) and name != "dash":
            status.set("Controls unlock after the Arduino reports READY")
            return
        if current["name"] == name:
            return
        if current["name"]:
            pages[current["name"]].pack_forget()
            nav_paint(current["name"])
        pages[name].pack(fill="both", expand=True)
        pages[name].canvas.yview_moveto(0)
        current["name"] = name
        nav_paint(name, active=True)

    def nav_section(text):
        tk.Label(nav, text=_caps(text), font=(F, 7, "bold"), fg=C["dim"], bg=C["side"],
                 anchor="w", padx=22).pack(fill="x", pady=(9, 2))

    def page(key, crumb, nav_text, glyph, title, desc):
        pg = ScrollPage(content)
        pages[key] = pg
        hdr = tk.Frame(pg.body, bg=C["bg"])
        hdr.pack(fill="x", padx=20, pady=(20, 16))
        tk.Label(hdr, text=_caps(crumb), font=(F, 8, "bold"), fg=C["accent_hi"], bg=C["bg"],
                 anchor="w").pack(fill="x")
        tk.Label(hdr, text=title, font=(F, 19, "bold"), fg=C["fg"], bg=C["bg"], anchor="w").pack(fill="x", pady=(2, 4))
        para(hdr, desc, size=10, padx=0)
        row = tk.Frame(nav, bg=C["side"], cursor="hand2")
        row.pack(fill="x", padx=8, pady=1)
        bar = tk.Frame(row, bg=C["side"], width=3)
        bar.pack(side="left", fill="y")
        ico = tk.Label(row, text=glyph, font=(F, 11, "bold"), width=2, fg=C["dim"], bg=C["side"])
        ico.pack(side="left", padx=(10, 4), pady=5)
        lab = tk.Label(row, text=nav_text, font=(F, 10, "bold"), fg=C["muted"], bg=C["side"], anchor="w")
        lab.pack(side="left", fill="x", expand=True)
        nav_items[key] = (row, bar, ico, lab)
        for w in (row, ico, lab):
            w.bind("<Button-1>", lambda _e: show(key))
            w.bind("<Enter>", lambda _e: current["name"] != key and nav_paint(key, hover=True))
            w.bind("<Leave>", lambda _e: current["name"] != key and nav_paint(key))
        return pg.body

    # ---------------- Startup overlay (covers the pages until READY) ----------------
    busy = tk.Frame(content, bg=C["bg"])
    bbox_ = tk.Frame(busy, bg=C["card"], highlightthickness=1, highlightbackground=C["line"])
    bbox_.place(relx=0.5, rely=0.42, anchor="center")
    tk.Label(bbox_, text="Starting the instrument cluster", font=(F, 16, "bold"), fg=C["fg"],
             bg=C["card"]).pack(padx=44, pady=(30, 6))
    tk.Label(bbox_, text="The cluster boots and the needles calibrate.\n"
                         "Controls unlock as soon as the Arduino reports READY.",
             font=(F, 10), fg=C["muted"], bg=C["card"], justify="center").pack(padx=44)
    prog = tk.Canvas(bbox_, width=320, height=6, bg=C["field"], highlightthickness=0)
    prog.pack(pady=(20, 16))
    seg = prog.create_rectangle(0, 0, 90, 6, fill=C["accent_hi"], outline="")
    busy_state = {"on": False, "x": -90}

    def animate_busy():
        if not busy_state["on"]:
            return
        busy_state["x"] = busy_state["x"] + 6 if busy_state["x"] < 320 else -90
        prog.coords(seg, busy_state["x"], 0, busy_state["x"] + 90, 6)
        root.after(25, animate_busy)

    def set_busy_overlay(show_busy):
        if show_busy:
            busy.place(relx=0, rely=0, relwidth=1, relheight=1)
            busy.lift()
            if not busy_state["on"]:
                busy_state["on"] = True
                animate_busy()
        else:
            busy_state["on"] = False
            busy.place_forget()

    # ================= OVERVIEW: DASHBOARD =================
    nav_section("Overview")
    p_dash = page("dash", "Overview", "Dashboard", "◉", "Dashboard",
                  "Live state of the cluster as reported by the Arduino. Pick a quick scene to set "
                  "several things at once, or use the pages on the left for single functions.")

    # Connection bar.
    c = card(p_dash, "Arduino connection", "USB · 115200 baud")
    crow = tk.Frame(c, bg=C["card"])
    crow.pack(fill="x", pady=2)
    port_var = tk.StringVar(value=initial_port or (list_ports() or [""])[0])
    tk.Label(crow, text="Port", font=(F, 10), fg=C["fg"], bg=C["card"]).pack(side="left", padx=6)
    entry(crow, port_var, 18).pack(side="left", padx=4, ipady=4)
    conn_info = tk.StringVar(value="Plug in the Arduino and press Connect.")

    def do_connect(quiet=False):
        p = port_var.get().strip()
        if not p:
            ports = list_ports()
            if not ports:
                status.set("No USB serial port found — plug in the Arduino (retrying automatically)")
                schedule_reconnect()
                return
            p = ports[0]
            port_var.set(p)
        recon["manual_off"] = False
        try:
            link.open(p)
        except Exception as exc:
            status.set(f"Could not open {p}: {exc}" + (" — retrying…" if recon["on"] else ""))
            schedule_reconnect()
            return
        state.update(need_sync=True, last_st=0.0, startup_ready=False)
        status.set(f"Opened {p} — cluster startup and gauge calibration are in progress…")
        set_busy_overlay(True)
        root.after(1800, lambda: send("state"))

    def do_disconnect():
        recon["manual_off"] = True
        if recon["job"]:
            root.after_cancel(recon["job"])
            recon["job"] = None
        link.close()
        set_busy_overlay(False)
        status.set("Disconnected")

    def do_refresh():
        ports = list_ports()
        port_var.set(ports[0] if ports else "")
        status.set("Ports: " + (", ".join(ports) or "none"))

    def schedule_reconnect():
        if recon["on"] and not recon["manual_off"] and recon["job"] is None and not link.connected:
            recon["job"] = root.after(2000, try_reconnect)

    def try_reconnect():
        recon["job"] = None
        if link.connected or not recon["on"] or recon["manual_off"]:
            return
        p = port_var.get().strip()
        if not p or os.name == "nt" or os.path.exists(p):
            do_connect(quiet=True)
        else:
            status.set(f"Waiting for {p} — plug in the Arduino")
            schedule_reconnect()

    def lost_connection(reason):
        link.close()
        set_busy_overlay(False)
        state.update(startup_ready=False)
        show("dash")
        status.set(f"Connection lost ({reason})" + (" — reconnecting automatically…" if recon["on"] else ""))
        conn_info.set("Connection lost. The panel reconnects when the Arduino is back.")
        schedule_reconnect()

    FlatButton(crow, "Connect", do_connect, "accent").pack(side="left", padx=4)
    FlatButton(crow, "Disconnect", do_disconnect).pack(side="left", padx=4)
    FlatButton(crow, "Scan ports", do_refresh).pack(side="left", padx=4)
    tk.Label(c, textvariable=conn_info, font=(F, 9), fg=C["muted"], bg=C["card"],
             anchor="w", justify="left").pack(fill="x", padx=6, pady=(8, 0))
    FlatButton(bbox_, "Cancel and disconnect", do_disconnect, "ghost").pack(pady=(0, 22))

    # Live gauges and tiles.
    c = card(p_dash, "Live from the cluster", "updated twice per second")
    live = tk.Frame(c, bg=C["card"])
    live.pack(fill="x")
    dials = tk.Frame(live, bg=C["card"])
    dials.pack(side="left", padx=(0, 10))
    dial_rpm = Dial(dials, "Engine", "RPM", 7000, 1000, div=1000, minor=500, red_from=6000)
    dial_rpm.pack(side="left")
    dial_spd = Dial(dials, "Speed", "KM/H", 260, 20, minor=10)
    dial_spd.pack(side="left")
    tiles = tk.Frame(live, bg=C["card"])
    tiles.pack(side="left", fill="both", expand=True)
    tile_set = {}

    def make_tile(key, caption, r, col, color):
        t = tk.Frame(tiles, bg=C["field"])
        t.grid(row=r, column=col, padx=5, pady=5, sticky="nsew")
        tiles.columnconfigure(col, weight=1)
        tk.Frame(t, bg=color, width=3).pack(side="left", fill="y")
        inner = tk.Frame(t, bg=C["field"])
        inner.pack(side="left", fill="both", expand=True, padx=12, pady=8)
        tk.Label(inner, text=caption.upper(), font=(F, 7, "bold"), fg=C["muted"], bg=C["field"], anchor="w").pack(fill="x")
        v = tk.StringVar(value="—")
        tk.Label(inner, textvariable=v, font=(F, 16, "bold"), fg=C["fg"], bg=C["field"], anchor="w").pack(fill="x")
        s = tk.StringVar(value="")
        tk.Label(inner, textvariable=s, font=(F, 8), fg=C["dim"], bg=C["field"], anchor="w").pack(fill="x")
        bar = tk.Canvas(inner, height=4, bg=C["line"], highlightthickness=0)
        bar.pack(fill="x", pady=(4, 0))
        fill = bar.create_rectangle(0, 0, 0, 4, fill=color, outline="")

        def setter(value, sub="", frac=None):
            v.set(value)
            s.set(sub)
            if frac is None:
                bar.pack_forget()
            else:
                if not bar.winfo_ismapped():
                    bar.pack(fill="x", pady=(4, 0))
                bar.coords(fill, 0, 0, max(0.0, min(1.0, frac)) * (bar.winfo_width() or 100), 4)
        tile_set[key] = setter
    make_tile("gear", "Gear", 0, 0, C["accent_hi"])
    make_tile("mode", "Driving mode", 0, 1, C["teal"])
    make_tile("fuel", "Fuel", 1, 0, C["amber"])
    make_tile("bat", "HV battery", 1, 1, C["green"])
    make_tile("cool", "Coolant", 2, 0, C["m1"])
    make_tile("cc", "Warnings", 2, 1, C["red"])

    # Quick scenes.
    c = card(p_dash, "Quick scenes", "one click = several library calls",
             desc="Each scene sends a few ordinary commands, the same ones the individual pages use.",
             api="cluster.powertrain.setGear(...)  setSpeed(...)  setRpm(...)  setCruiseControl(...)")
    grid = tk.Frame(c, bg=C["card"])
    grid.pack(fill="x")

    def run_scene(title, cmds):
        if not state.get("startup_ready"):
            status.set("Wait for READY before running a scene")
            return
        for cmd in cmds:
            name = cmd.split()[0]
            send(cmd, name if name in ("rpm", "speed") else None)
        status.set(f"Scene: {title}")
        resync_soon()

    for i, (glyph, title, desc, cmds) in enumerate(SCENES):
        f = tk.Frame(grid, bg=C["field"], cursor="hand2", highlightthickness=1, highlightbackground=C["line"])
        f.grid(row=i // 3, column=i % 3, padx=5, pady=5, sticky="nsew")
        grid.columnconfigure(i % 3, weight=1, uniform="scene")
        g = tk.Label(f, text=glyph, font=(F, 15, "bold"), fg=C["accent_hi"], bg=C["field"], width=2)
        g.pack(side="left", padx=(12, 6), pady=12)
        txt = tk.Frame(f, bg=C["field"])
        txt.pack(side="left", fill="both", expand=True, pady=10)
        t1 = tk.Label(txt, text=title, font=(F, 10, "bold"), fg=C["fg"], bg=C["field"], anchor="w")
        t1.pack(fill="x")
        t2 = tk.Label(txt, text=desc, font=(F, 8), fg=C["dim"], bg=C["field"], anchor="w")
        t2.pack(fill="x")
        parts = (f, g, txt, t1, t2)

        def hov(on, parts=parts):
            for w in parts:
                w.configure(bg=C["card_hi"] if on else C["field"])
            parts[0].configure(highlightbackground=C["accent"] if on else C["line"])
        for w in parts:
            w.bind("<Enter>", lambda _e, h=hov: h(True))
            w.bind("<Leave>", lambda _e, h=hov: h(False))
            w.bind("<Button-1>", lambda _e, t=title, cm=cmds: run_scene(t, cm))

    # Active warnings and defaults.
    c = card(p_dash, "Active warnings", desc="Check Control messages currently sent to the cluster.")
    active_names = tk.StringVar(value="none")
    aw = tk.Label(c, textvariable=active_names, font=(F, 10), fg=C["amber"], bg=C["card"], anchor="w", justify="left")
    aw.pack(fill="x", padx=6, pady=(0, 6))
    aw.bind("<Configure>", lambda e: aw.configure(wraplength=max(140, e.width - 4)))
    brow = tk.Frame(c, bg=C["card"])
    brow.pack(fill="x", pady=(4, 0))
    FlatButton(brow, "Clear all warnings", lambda: send("ccoff"), "danger").pack(side="left", padx=6)
    FlatButton(brow, "Open the warning list", lambda: show("cc")).pack(side="left", padx=4)
    FlatButton(brow, "Restore startup defaults", lambda: (send("defaults"), resync_soon()), "ghost").pack(side="right", padx=6)

    # ================= DRIVING =================
    nav_section("Driving")
    p_eng = page("engine", "Driving", "Engine & gears", "⚙", "Engine, speed and gears",
                 "Move the needles and choose the gear shown on the cluster. Below 100 rpm the "
                 "engine counts as off, so the needle rests exactly at 0.")
    c = card(p_eng, "Engine and speed", api="cluster.powertrain.setRpm(rpm);  cluster.powertrain.setSpeed(kmh);")
    W["rpm"] = slider_row(c, "Engine speed", 0, 7000, 3000, lambda n: send(f"rpm {n}", "rpm"), unit=" rpm")
    W["spd"] = slider_row(c, "Road speed", 0, 260, 0, lambda n: send(f"speed {n}", "speed"), unit=" km/h")
    cols = columns(p_eng, 2)
    c = card(cols[0], "Gear", "automatic or manual mode", api="cluster.powertrain.setGear(BMWF30Bench::GEAR_D);", padx=7)
    para(c, "Automatic", size=8, color=C["dim"])
    W["gear_a"] = Segmented(c, [("P", 10), ("R", 11), ("N", 12), ("D", 13)], 13,
                            lambda v: (send(f"gear {v}"), W["gear_m"].set(None)))
    W["gear_a"].pack(fill="x", pady=(0, 8))
    para(c, "Manual (M1–M8)", size=8, color=C["dim"])
    W["gear_m"] = Segmented(c, [(f"M{i}", i) for i in range(1, 9)], 13,
                            lambda v: (send(f"gear {v}"), W["gear_a"].set(None)), cols=4)
    W["gear_m"].pack(fill="x")
    c = card(cols[1], "Driving mode", "Driving Experience Control",
             api="cluster.powertrain.setDriveMode(BMWF30Bench::DRIVE_SPORT);", padx=7)
    W["mode"] = Segmented(c, [("Traction", 1), ("Comfort", 2), ("Sport", 4), ("Sport+", 5),
                              ("DSC OFF", 6), ("Eco Pro", 7)], 2, lambda v: send(f"mode {v}"), cols=2)
    W["mode"].pack(fill="x")
    c = card(p_eng, "Ignition", desc="Switch the ignition off and on like with the start button. "
                                     "\"Cycle\" turns it off for 3 s and back on.",
             api="cluster.ignition.set(on);  cluster.ignition.cycle(3000);")
    W["ign"] = toggle_row(c, "Ignition on", True, lambda v: send(f"ign {int(v)}"), C["green"])
    irow = tk.Frame(c, bg=C["card"])
    irow.pack(fill="x", pady=(4, 0))
    FlatButton(irow, "Cycle ignition (3 s off)", lambda: send("cycle 3000")).pack(side="left", padx=6)

    p_cru = page("cruise", "Driving", "Cruise & limiter", "»", "Cruise control and speed limiter",
                 "Show the cruise control or the speed limiter with its set speed, the same way the car does.")
    c = card(p_cru, "Function", api="cluster.powertrain.setCruiseControl(true, 120);\n"
                                    "cluster.powertrain.setSpeedLimiter(true, 50, blink);")
    cruise = {"mode": 0, "kmh": 80, "blink": False}

    def send_cruise():
        m, k = cruise["mode"], cruise["kmh"]
        if m == 1:
            send(f"cruise 1 {k}", "cruise")
        elif m == 2:
            send(f"limiter 1 {k} {int(cruise['blink'])}", "cruise")
        else:
            send("cruise 0", "cruise")
            send("limiter 0", "limiter_off")
    W["crmode"] = Segmented(c, [("Off", 0), ("Cruise control", 1), ("Speed limiter", 2)], 0,
                            lambda v: (cruise.__setitem__("mode", v), send_cruise()))
    W["crmode"].pack(fill="x", pady=(0, 8))
    W["crk"] = slider_row(c, "Set speed", 30, 250, 80,
                          lambda n: (cruise.__setitem__("kmh", n), send_cruise()), unit=" km/h")
    c = card(p_cru, "Display options", api="cluster.powertrain.setSetSpeedDisplayTime(ms);")
    W["limb"] = toggle_row(c, "Flashing LIMIT", False,
                           lambda v: (cruise.__setitem__("blink", v), send_cruise()), C["amber"],
                           hint="Speed limiter only — like when the set speed is exceeded.")
    nrow = field_row(c, "Set-speed number on the display", "The mark on the speedometer is always shown.")
    W["setnum"] = Segmented(nrow, [("3 s after a change", 3000), ("Always", 65535)], 3000,
                            lambda v: (send(f"setnum {v}"), send_cruise()), bg=C["card"])
    W["setnum"].pack(side="right", padx=6)

    # ================= HYBRID =================
    nav_section("Hybrid · 330e")
    p_hyb = page("hybrid", "Hybrid · 330e", "eDrive & battery", "e", "eDrive and high-voltage battery",
                 "Hybrid indicators of the 330e cluster. A cluster from a non-hybrid car ignores them.")
    c = card(p_hyb, "eDrive mode", api="cluster.powertrain.setEDriveMode(BMWF30Bench::EDRIVE_MAX);")
    W["ed"] = Segmented(c, [("AUTO eDRIVE", 0), ("MAX eDRIVE", 1), ("SAVE BATTERY", 2)], 0,
                        lambda v: send(f"edrive {v}"))
    W["ed"].pack(fill="x")
    para(c, "MAX eDRIVE shows a message, SAVE BATTERY lights its indicator, AUTO shows nothing.", size=8, color=C["dim"])
    cols = columns(p_hyb, 2)
    c = card(cols[0], "Battery level", "on-board computer",
             api="cluster.powertrain.setBatteryLevel(percent);", padx=7)

    def battery_change(n, other):
        send(f"battery {n}", "battery")
        if other in W:
            W[other].set_value(n)
    W["bat"] = slider_row(c, "High-voltage battery", 0, 100, 80, lambda n: battery_change(n, "bat_c"), unit=" %")
    c = card(cols[1], "CHARGE bars", "power meter, charging side",
             api="cluster.powertrain.setChargeBars(0..3);\ncluster.powertrain.setChargeBarsRpmNudge(on);", padx=7)
    W["chb"] = Segmented(c, [("None", 0), ("1", 1), ("2", 2), ("3", 3)], 0, lambda v: send(f"chgbars {v}"))
    W["chb"].pack(fill="x", pady=(0, 4))
    W["chn"] = toggle_row(c, "Refresh with a 10 rpm nudge", True, lambda v: send(f"chgnudge {int(v)}"),
                          hint="The cluster redraws the bars only when the RPM changes. Turn off when a "
                               "simulator drives the RPM. Needs more than 100 rpm.")
    c = card(p_hyb, "Start-stop and messages",
             api="cluster.powertrain.setStartStopOff(on);  cluster.powertrain.setEPowerMessage(on);")
    W["aoff"] = toggle_row(c, "Auto start-stop OFF", False, lambda v: send(f"aoff {int(v)}"), C["amber"],
                           hint="Lights the \"A OFF\" lamp.")
    W["epw"] = toggle_row(c, "ePower message", False, lambda v: send(f"epower {int(v)}"))

    p_chg = page("charging", "Hybrid · 330e", "Charging", "⚡", "Charging screen",
                 "The screen the 330e shows while it is plugged in: date, time, plug icon and the charge gauge.")
    c = card(p_chg, "Charging screen", "frame 0x3B4",
             desc="The cluster keeps the screen on by itself. When you switch it off, the gauge stays "
                  "for a moment and then fades out — that is normal.",
             api="cluster.powertrain.setChargingScreen(true);")
    W["chs"] = toggle_row(c, "Show the charging screen", False, lambda v: send(f"chgscreen {int(v)}"), C["green"])
    c = card(p_chg, "Battery level", api="cluster.powertrain.setBatteryLevel(percent);")
    W["bat_c"] = slider_row(c, "High-voltage battery", 0, 100, 80, lambda n: battery_change(n, "bat"), unit=" %")
    srow = tk.Frame(c, bg=C["card"])
    srow.pack(fill="x", pady=(6, 0))
    FlatButton(srow, "Plug in (scene)", lambda: run_scene("Plugged in", SCENES[-1][3]), "accent").pack(side="left", padx=6)
    FlatButton(srow, "Unplug", lambda: send("chgscreen 0")).pack(side="left", padx=4)

    # ================= BODY =================
    nav_section("Body")
    p_car = page("car", "Body", "Doors & tyres", "▣", "Doors, lids and tyres",
                 "Click the car or use the switches. Open doors and lids and tyre pressure losses appear "
                 "on the cluster as Check Control messages.")
    c = card(p_car, "Vehicle", "click the car",
             api="cluster.warnings.doors.open(BMWF30Bench::DOOR_FRONT_LEFT, true);")
    vbox = tk.Frame(c, bg=C["card"])
    vbox.pack(fill="x")
    car_box = tk.Frame(vbox, bg=C["card"])
    car_box.pack(side="left", padx=(0, 12), anchor="n")
    sw_box = tk.Frame(vbox, bg=C["card"])
    sw_box.pack(side="left", fill="both", expand=True, anchor="n")
    belts = {"v": [False, False, False], "hidden": False}
    car_toggles: dict = {}

    def cc_set(code: int, on: bool):
        send(f"warning {CC_SERIAL_NAMES[code]} {int(on)}")
        cl = set(state["cclist"])
        (cl.add if on else cl.discard)(code)
        apply_cclist(cl)

    def belt_set(idx: int, on: bool):
        belts["v"][idx] = on
        belts["hidden"] = False
        send(f"belt {('rl', 'rm', 'rr')[idx]} {int(on)}")
        refresh_belts()

    def belts_hide(on: bool):
        belts["hidden"] = on
        send("belts hide" if on else "belts " + " ".join(str(int(b)) for b in belts["v"]))
        refresh_belts()

    def car_click(target: str):
        kind, _, key = target.partition("_")
        if target == "hood":
            cc_set(DOOR_CODES["hood"], DOOR_CODES["hood"] not in state["cclist"])
        elif target == "trunk":
            cc_set(DOOR_CODES["trunk"], DOOR_CODES["trunk"] not in state["cclist"])
        elif target == "driver":
            cc_set(DRIVER_BELT_CODE, DRIVER_BELT_CODE not in state["cclist"])
        elif kind == "door":
            cc_set(DOOR_CODES[key], DOOR_CODES[key] not in state["cclist"])
        elif kind == "tire":
            cc_set(TIRE_CODES[key], TIRE_CODES[key] not in state["cclist"])
        elif kind == "belt":
            i = ("rl", "rm", "rr").index(key)
            belt_set(i, not belts["v"][i] if not belts["hidden"] else True)

    car = CarView(car_box, car_click)
    car.pack()

    def sw_group(parent, title, rows):
        tk.Label(parent, text=title.upper(), font=(F, 8, "bold"), fg=C["muted"], bg=parent["bg"],
                 anchor="w").pack(fill="x", padx=6, pady=(10, 2))
        for text, code in rows:
            car_toggles[code] = toggle_row(parent, text, False, lambda v, c_=code: cc_set(c_, v),
                                           C["red"], tag=f"CC {code}")
    sw_group(sw_box, "Doors and lids", [("Front left door", 15), ("Front right door", 14), ("Rear left door", 16),
                                        ("Rear right door", 17), ("Bonnet", 18), ("Boot lid", 19),
                                        ("Fuel filler flap", 32)])
    sw_group(sw_box, "Tyres — pressure loss", [("Front left", 139), ("Front right", 143), ("Rear left", 141),
                                               ("Rear right", 140), ("All tyres", 147), ("TPMS fault", 149)])

    p_belt = page("belts", "Body", "Seat belts", "✓", "Seat belts",
                  "The driver belt warning and the rear seat belt status icons (green = fastened, red = not).")
    c = card(p_belt, "Driver", api="cluster.warnings.set(...)  // driver seat belt warning")
    sw_group(c, "Front", [("Driver seat belt warning", DRIVER_BELT_CODE)])
    c = card(p_belt, "Rear seats", "icons appear for a while after a change, like in the car",
             api="cluster.warnings.seatBelts.setRear(left, middle, right);\ncluster.warnings.seatBelts.hideRear();")
    W["brl"] = toggle_row(c, "Rear left fastened", False, lambda v: belt_set(0, v), C["green"])
    W["brm"] = toggle_row(c, "Rear middle fastened", False, lambda v: belt_set(1, v), C["green"])
    W["brr"] = toggle_row(c, "Rear right fastened", False, lambda v: belt_set(2, v), C["green"])
    W["brh"] = toggle_row(c, "Hide rear belt icons", False, belts_hide)

    def refresh_belts():
        for i, k in enumerate(("brl", "brm", "brr")):
            W[k].set(belts["v"][i])
        W["brh"].set(belts["hidden"])
        car.update_state(belts=belts["v"], hidden=belts["hidden"])

    # ================= LIGHTS =================
    nav_section("Lights")
    p_head = page("headlights", "Lights", "Headlights", "☀", "Headlights and fog lights",
                  "Indicator lamps for the exterior lights.")
    c = card(p_head, "Exterior lights", api="cluster.lights.setLowBeam(on);  setHighBeam(on);  setFrontFogLights(on);")
    for text, key, cmd, col in [("Low beams", "low", "lowBeam", C["green"]),
                                ("High beams", "high", "highBeam", C["accent"]),
                                ("Front fog lights", "ffog", "frontFog", C["green"]),
                                ("Rear fog light", "rfog", "rearFog", C["amber"])]:
        W[key] = toggle_row(c, text, key == "low", lambda v, c_=cmd: send(f"light {c_} {int(v)}"), col)
    c = card(p_head, "Assistance", api="cluster.lights.setHighBeamAssistant(on);")
    W["fla"] = toggle_row(c, "High beam assistant", False, lambda v: send(f"fla {int(v)}"), C["accent"],
                          hint="Shows the automatic high beam icon.")

    p_turn = page("turn", "Lights", "Turn signals", "⇄", "Turn signals and hazard lights",
                  "Blinking arrows with the ticking sound. Push buttons on D5 (left) and D6 (right) work too.")
    c = card(p_turn, "Indicators", api="cluster.lights.setTurnSignals(left, right);")

    def send_blink():
        lft, rgt = W["L"].value, W["R"].value
        # The hazard switch follows the combined state: turning one side off ends hazard mode.
        if "haz" in W:
            W["haz"].set(bool(lft and rgt))
        send("blink " + ("A" if lft and rgt else "L" if lft else "R" if rgt else "0"), "blink")
    W["L"] = toggle_row(c, "Left", False, lambda v: send_blink(), C["green"])
    W["R"] = toggle_row(c, "Right", False, lambda v: send_blink(), C["green"])

    def hazard(v):
        W["L"].set(v)
        W["R"].set(v)
        send_blink()
    W["haz"] = toggle_row(c, "Hazard lights", False, hazard, C["red"])

    # ================= INSTRUMENTS =================
    nav_section("Instruments")
    p_g = page("gauges", "Instruments", "Fuel & temperature", "◔", "Fuel and coolant",
               "The fuel level is sent when you release the slider. The cluster moves the fuel needle "
               "slowly, like in the car — use \"Refuel now\" to make it jump.")
    c = card(p_g, "Fuel", api="cluster.fuel.setPercent(pct);  cluster.fuel.quickUpdate();")

    def fuel_commit(pct):
        try:
            pct = max(0, min(100, int(float(pct))))
        except (TypeError, ValueError):
            return
        send(f"fuel {pct}", "fuel")
        status.set(f"Fuel → {pct}%")
    W["fuel"] = slider_row(c, "Fuel level", 0, 100, 100, on_change=None, on_commit=fuel_commit, unit=" %")
    frow = tk.Frame(c, bg=C["card"])
    frow.pack(fill="x", pady=(6, 2))
    FlatButton(frow, "Refuel now", lambda: send("fuelfast"), "accent").pack(side="left", padx=6)
    para(frow, "stops the car and cycles the ignition for 3 s", size=8, color=C["dim"])
    W["fauto"] = toggle_row(c, "Jump the needle after every change", False, lambda v: send(f"fuelauto {int(v)}"),
                            hint="Cycles the ignition automatically after each fuel change.")
    c = card(p_g, "Temperature", api="cluster.gauges.setCoolantTemperature(celsius);")
    W["cool"] = slider_row(c, "Coolant", 0, 170, 90, lambda n: send(f"coolant {n}", "coolant"), unit=" °C")

    p_clk = page("clock", "Instruments", "Clock & date", "◷", "Clock and date",
                 "Written into the cluster's own clock, so it keeps running after the ignition is off.")
    c = card(p_clk, "Cluster time", api="cluster.clock.setDateTime(2026, 12, 19, 18, 30, 0);")
    clock_now = tk.StringVar(value="—")
    tk.Label(c, textvariable=clock_now, font=(F, 22, "bold"), fg=C["fg"], bg=C["card"],
             anchor="w").pack(fill="x", padx=6, pady=(0, 8))

    def set_clock_pc():
        now = datetime.datetime.now()
        send(f"clock {now:%Y-%m-%d %H:%M:%S}")
        status.set(f"Setting cluster clock to {now:%d.%m.%Y %H:%M:%S}…")
    trow = tk.Frame(c, bg=C["card"])
    trow.pack(fill="x", pady=2)
    FlatButton(trow, "Set from this computer", set_clock_pc, "accent").pack(side="left", padx=6)
    date_var = tk.StringVar(value=datetime.date.today().strftime("%d.%m.%Y"))
    time_var = tk.StringVar(value=datetime.datetime.now().strftime("%H:%M"))
    tk.Label(trow, text="Date", font=(F, 10), fg=C["fg"], bg=C["card"]).pack(side="left", padx=(18, 4))
    entry(trow, date_var, 11).pack(side="left", ipady=4)
    tk.Label(trow, text="Time", font=(F, 10), fg=C["fg"], bg=C["card"]).pack(side="left", padx=(10, 4))
    entry(trow, time_var, 8).pack(side="left", ipady=4)

    def set_clock_manual():
        try:
            d = datetime.datetime.strptime(date_var.get().strip(), "%d.%m.%Y")
            t_txt = time_var.get().strip()
            t = datetime.datetime.strptime(t_txt, "%H:%M:%S" if t_txt.count(":") == 2 else "%H:%M")
        except ValueError:
            status.set("Date must be DD.MM.YYYY and time HH:MM[:SS]")
            return
        send(f"clock {d:%Y-%m-%d} {t:%H:%M:%S}")
        status.set(f"Setting cluster clock to {d:%d.%m.%Y} {t:%H:%M:%S}…")
    FlatButton(trow, "Set", set_clock_manual).pack(side="left", padx=6)
    c = card(p_clk, "Time format", api="cluster.clock.setTimeFormat(BMWF30Bench::TIME_FORMAT_24H);")
    W["tf"] = Segmented(c, [("24 h", 2), ("12 h AM/PM", 1)], 2,
                        lambda v: send(f"timefmt {({2: '24', 1: '12', 0: 'keep'})[v]}"))
    W["tf"].pack(fill="x")

    p_disp = page("display", "Instruments", "Display", "▤", "Display and language",
                  "Brightness of the cluster illumination and the language of its messages.")
    c = card(p_disp, "Illumination", api="cluster.lights.setBacklight(percent);")
    W["bl"] = slider_row(c, "Brightness", 0, 100, 80, lambda n: send(f"backlight {n}", "backlight"), unit=" %")
    c = card(p_disp, "Language", api="cluster.gauges.setLanguage(BMWF30Bench::LANGUAGE_ENGLISH);")
    W["lang"] = Segmented(c, [("Polski", 18), ("Deutsch", 1), ("English", 2)], 2,
                          lambda v: send(f"lang {LANG_CODE[v]}"))
    W["lang"].pack(fill="x")

    # ================= WARNINGS =================
    nav_section("Warnings")
    p_cc = page("cc", "Warnings", "Check Control", "⚠", "Check Control messages",
                "Every warning the cluster knows, grouped like in the car. Search by name or code, "
                "or show only the active ones.")
    topbar = tk.Frame(p_cc, bg=C["bg"])
    topbar.pack(fill="x", padx=20, pady=(0, 12))
    search_var = tk.StringVar()
    sbox = tk.Frame(topbar, bg=C["field"], highlightthickness=1, highlightbackground=C["line"])
    sbox.pack(side="left")
    tk.Label(sbox, text="SEARCH", font=(F, 7, "bold"), fg=C["dim"], bg=C["field"]).pack(side="left", padx=(10, 0))
    se = tk.Entry(sbox, textvariable=search_var, width=28, bg=C["field"], fg=C["fg"], insertbackground=C["fg"],
                  relief="flat", font=(F, 10), highlightthickness=0)
    se.pack(side="left", padx=6, ipady=5)
    filt = {"active": False}
    W["ccfilter"] = Segmented(topbar, [("All", False), ("Active only", True)], False,
                              lambda v: (filt.__setitem__("active", v), apply_filter()), bg=C["bg"])
    W["ccfilter"].pack(side="left", padx=12)
    FlatButton(topbar, "Clear all", lambda: send("ccoff"), "danger").pack(side="right")
    active_count = tk.StringVar(value="Active: —")
    tk.Label(topbar, textvariable=active_count, font=(F, 10, "bold"), fg=C["fg"], bg=C["bg"]).pack(side="right", padx=12)
    cat_toggles: dict[int, Toggle] = {}
    sections: list[dict] = []
    no_match = tk.Label(p_cc, text="No warning matches the search.", font=(F, 10), fg=C["muted"], bg=C["bg"])

    def update_counts():
        on = state["cclist"]
        active_count.set(f"Active: {len(on)}")
        for sec in sections:
            n = len(on & sec["codes"])
            sec["badge"].configure(text=f"{n}/{len(sec['codes'])}", bg=C["accent"] if n else C["field"],
                                   fg="white" if n else C["muted"])

    def make_section(cat, items):
        outer = tk.Frame(p_cc, bg=C["card"], highlightthickness=1, highlightbackground=C["line"])
        hdr = tk.Frame(outer, bg=C["card"], cursor="hand2")
        hdr.pack(fill="x")
        chev = tk.Label(hdr, text="▸", font=(F, 11), fg=C["muted"], bg=C["card"], padx=12)
        chev.pack(side="left")
        name = tk.Label(hdr, text=cat, font=(F, 11, "bold"), fg=C["fg"], bg=C["card"], pady=11, anchor="w")
        name.pack(side="left", fill="x", expand=True)
        badge = tk.Label(hdr, font=(F, 8, "bold"), padx=8, pady=2)
        badge.pack(side="right", padx=14)
        bodyf = tk.Frame(outer, bg=C["card"])
        sec = {"outer": outer, "body": bodyf, "open": False, "chev": chev, "badge": badge,
               "name": cat.lower(), "rows": [], "codes": {code for code, _ in items}}

        def set_open(v):
            sec["open"] = v
            chev.configure(text="▾" if v else "▸")
            if v:
                bodyf.pack(fill="x", padx=10, pady=(0, 10))
            else:
                bodyf.pack_forget()
        sec["set_open"] = set_open
        for w in (hdr, chev, name, badge):
            w.bind("<Button-1>", lambda _e: set_open(not sec["open"]))
            w.bind("<Enter>", lambda _e: [x.configure(bg=C["card_hi"]) for x in (hdr, chev, name)])
            w.bind("<Leave>", lambda _e: [x.configure(bg=C["card"]) for x in (hdr, chev, name)])
        for code, text in items:
            tg = toggle_row(bodyf, text, False,
                            lambda v, c_=code: send(f"warning {CC_SERIAL_NAMES[c_]} {int(v)}"),
                            _cc_color(text), tag=f"CC {code}")
            cat_toggles[code] = tg
            sec["rows"].append((code, text.lower(), tg.master))
        sections.append(sec)
    for cat, items in CC_CATALOG:
        make_section(cat, items)

    def apply_filter(*_):
        q = search_var.get().strip().lower()
        only = filt["active"]
        no_match.pack_forget()
        shown = 0
        for sec in sections:
            sec["outer"].pack_forget()
            for _code, _text, row in sec["rows"]:
                row.pack_forget()
            visible = 0
            for code, text, row in sec["rows"]:
                if (not q or q in text or q == str(code) or q in sec["name"]) and (not only or code in state["cclist"]):
                    row.pack(fill="x", pady=1)
                    visible += 1
            if visible:
                sec["outer"].pack(fill="x", padx=20, pady=(0, 8))
                shown += 1
                if q or only:
                    sec["set_open"](True)
        if not shown:
            no_match.configure(text="No active warnings." if only and not q else "No warning matches the search.")
            no_match.pack(fill="x", padx=20, pady=10)
    search_var.trace_add("write", apply_filter)
    apply_filter()
    update_counts()

    # ================= TOOLS =================
    nav_section("Tools")
    p_con = page("console", "Tools", "Console", "›_", "Arduino console",
                 "Everything the panel sends (blue) and what the Arduino answers. You can also type "
                 "bridge commands by hand — type help for the list.")
    c = card(p_con, "Log")
    show_st = {"on": False}
    toggle_row(c, "Show ST telemetry lines", False, lambda v: show_st.__setitem__("on", v),
               hint="The Arduino reports its full state twice per second.")
    log = tk.Text(c, height=20, bg=C["field"], fg=C["fg"], insertbackground=C["fg"], relief="flat",
                  font=(FM, 9), highlightthickness=0, wrap="none", padx=8, pady=6)
    log.pack(fill="x", padx=6, pady=6)
    log.tag_configure("tx", foreground=C["accent_hi"])
    log.tag_configure("err", foreground=C["red"])
    log.tag_configure("cc", foreground=C["amber"])
    log.tag_configure("dim", foreground=C["dim"])
    cmd_var = tk.StringVar()
    crow2 = tk.Frame(c, bg=C["card"])
    crow2.pack(fill="x", pady=(2, 0))
    ce = entry(crow2, cmd_var, 40)
    ce.configure(justify="left")
    ce.pack(side="left", fill="x", expand=True, padx=6, ipady=5)

    def send_raw(_e=None):
        t = cmd_var.get().strip()
        if t:
            send(t)
            cmd_var.set("")
    ce.bind("<Return>", send_raw)
    FlatButton(crow2, "Send", send_raw, "accent").pack(side="left", padx=4)
    FlatButton(crow2, "help", lambda: send("help")).pack(side="left", padx=4)
    FlatButton(crow2, "Clear log", lambda: log.delete("1.0", "end"), "ghost").pack(side="left", padx=4)

    def log_line(text, tag=None):
        log.insert("end", text + "\n", tag or ())
        if int(log.index("end-1c").split(".")[0]) > 600:
            log.delete("1.0", "150.0")
        log.see("end")

    p_adv = page("advanced", "Tools", "Advanced", "≡", "Advanced settings",
                 "Options for testing and troubleshooting. The defaults are fine for normal use.")
    c = card(p_adv, "Connection", desc="When the USB cable is pulled out or the Arduino resets, the panel "
                                       "reconnects by itself and takes over the Arduino's state.")
    toggle_row(c, "Reconnect automatically", True, lambda v: (recon.__setitem__("on", v), v and schedule_reconnect()),
               C["green"])
    arow = tk.Frame(c, bg=C["card"])
    arow.pack(fill="x", pady=(4, 0))
    FlatButton(arow, "Read state from Arduino", lambda: (send("state"), state.update(need_sync=True))).pack(side="left", padx=6)
    c = card(p_adv, "Cluster messages", api="cluster.warnings.setClearCode586(on);  cluster.service.monitorRx(on);")
    W["c586"] = toggle_row(c, "Clear CC 586/585 on each tick", True, lambda v: send(f"c586 {int(v)}"),
                           hint="Bench workaround for the \"Drivetrain\" message of a hybrid cluster.")
    W["rx"] = toggle_row(c, "Read cluster messages (RX)", True, lambda v: send(f"rx {int(v)}"),
                         hint="Shows Check Control messages reported by the cluster in the console.")
    c = card(p_adv, "Reset", api="cluster.restoreDefaults();")
    rrow = tk.Frame(c, bg=C["card"])
    rrow.pack(fill="x")
    FlatButton(rrow, "Restore startup defaults", lambda: (send("defaults"), resync_soon()), "danger").pack(side="left", padx=6)
    para(rrow, "Engine 3 000 rpm, gear D, all warnings off.", size=8, color=C["dim"])


    # ---------------- Synchronize the panel with Arduino state ----------------
    def sync_widgets(st):
        for key in ("rpm", "spd", "bl", "cool", "fuel", "crk", "bat"):
            widget = W.get(key)
            if key in st and widget is not None:
                widget.set_value(st[key])
        if "bat" in st:
            W["bat_c"].set_value(st["bat"])
        g = st.get("gear")
        if g is not None:
            W["gear_a"].set(g if g >= 10 else None)
            W["gear_m"].set(g if g < 10 else None)
        for key in ("mode", "lang", "ed", "tf", "chb"):
            if key in st and key in W:
                W[key].set(st[key])
        if "lim" in st and "cr" in st:
            W["crmode"].set(2 if st["lim"] else 1 if st["cr"] else 0)
        for key in ("aoff", "epw", "fla", "limb", "chn", "chs", "ign", "fauto",
                    "low", "high", "ffog", "rfog", "L", "R", "c586"):
            if key in st and key in W:
                W[key].set(bool(st[key]))
        W["haz"].set(bool(st.get("L")) and bool(st.get("R")))
        if "brl" in st:
            belts["v"] = [bool(st.get("brl")), bool(st.get("brm")), bool(st.get("brr"))]
            belts["hidden"] = bool(st.get("brh"))
            refresh_belts()
        cruise.update(mode=2 if st.get("lim") else 1 if st.get("cr") else 0,
                      kmh=int(st.get("crk", 80)), blink=bool(st.get("limb", 0)))

    def apply_cclist(codes: set):
        state["cclist"] = set(codes)
        for code, widget in cat_toggles.items():
            widget.set(code in state["cclist"], notify=False)
        for code, widget in car_toggles.items():
            widget.set(code in state["cclist"], notify=False)
        car.update_state(cc=state["cclist"])
        update_counts()
        names = [CC_TEXT.get(code, f"CC {code}") for code in sorted(state["cclist"])]
        active_names.set(" · ".join(names) if names else "none")
        tile_set["cc"](str(len(names)), "Check Control active" if names else "all clear")
        if filt["active"]:
            apply_filter()

    def update_live(st):
        dial_rpm.set(st.get("rpm", 0))
        dial_spd.set(st.get("spd", 0))
        gear = GEAR_NAMES.get(st.get("gear"), "—")
        tile_set["gear"](gear, "manual" if gear.startswith("M") else "automatic")
        tile_set["mode"](MODE_NAMES.get(st.get("mode"), "—"), EDRIVE_NAMES.get(st.get("ed"), ""))
        fuel = st.get("fuel")
        tile_set["fuel"](f"{fuel} %" if fuel is not None else "—", "", (fuel or 0) / 100)
        bat = st.get("bat")
        tile_set["bat"](f"{bat} %" if bat is not None else "—",
                        "charging screen on" if st.get("chs") else f"CHARGE bars: {st.get('chb', 0)}",
                        (bat or 0) / 100)
        cool = st.get("cool")
        tile_set["cool"](f"{cool} °C" if cool is not None else "—", "", (cool or 0) / 170)
        n = len(state["cclist"])
        tile_set["cc"](str(n), "Check Control active" if n else "all clear")
        clk = st.get("clk", "-")
        clock_now.set(f"{str(clk)[:5]}   {st.get('cdate', '')}" if clk not in ("-", None) else "not set yet")
        statline.set(f"Arduino {state['hello'] or '—'} · ignition {'on' if st.get('ignout') else 'off'} · "
                     f"CAN frames {st.get('tx')} · errors {st.get('err')} · uptime {st.get('up')} s")

    def handle_line(line: str):
        if line.startswith("ST "):
            st = parse_st(line)
            state["st"], state["last_st"] = st, time.monotonic()
            # The READY line can be missed when the app connects without resetting the Arduino
            # (startup already finished) - the "ready" field in the telemetry unlocks the panel too.
            if st.get("ready") == 1 and not state.get("startup_ready"):
                state["startup_ready"] = True
                set_busy_overlay(False)
                status.set("Cluster ready — settings can now be changed")
                state["need_sync"] = True
            if state["need_sync"]:
                state["need_sync"] = False
                sync_widgets(st)
            update_live(st)
            if show_st["on"]:
                log_line(line, "dim")
            return
        if line.startswith("CCLIST"):
            apply_cclist({int(x) for x in line.split()[1:] if x.isdigit()})
            log_line(line, "dim")
            return
        if line == "CLOCK OK":
            status.set("Cluster clock set")
            log_line(line, "cc")
            return
        if line.startswith("CLOCK FAIL"):
            code = line.split()[-1]
            status.set("Cluster did not answer the clock write" if code == "0"
                       else f"Cluster rejected the clock write (NRC 0x{int(code):02X})")
            log_line(line, "err")
            return
        if line == "BUSY STARTUP":
            state["startup_ready"] = False
            set_busy_overlay(True)
            show("dash")
            status.set("Cluster startup and gauge calibration in progress — controls locked")
            log_line(line, "dim")
            return
        if line == "READY":
            state["startup_ready"] = True
            set_busy_overlay(False)
            status.set("Cluster ready — settings can now be changed")
            log_line(line, "cc")
            send("state")
            return
        if line.startswith("HELLO"):
            state["startup_ready"] = False
            set_busy_overlay(True)
            state["hello"] = line[6:]
            state["need_sync"] = True
            show("dash")
            fw = line.split()[-1]
            if fw != APP_VERSION:
                conn_info.set(f"Arduino firmware {fw} ≠ app {APP_VERSION}. Upload the BMWF30_SerialBridge "
                              "example from the same library release, otherwise some controls do nothing.")
                status.set(f"Firmware {fw} does not match the app {APP_VERSION} — please re-upload the Serial Bridge")
            else:
                conn_info.set(f"Arduino: {line[6:]}  ·  port {link.path}")
            log_line(line, "cc")
            send("state")
            return
        if line.startswith("CC "):
            status.set(f"Cluster reported Check Control message {line[3:]}")
            log_line(line, "cc")
            return
        if line.startswith("ERR"):
            status.set(f"Arduino did not accept the command: {line[4:]}")
            log_line(line, "err")
            return
        if line.startswith(">> "):
            log_line(line, "tx")
            return
        if line.startswith("!!"):
            log_line(line, "err")
            lost_connection(line[3:])
            return
        if line.startswith("OK"):
            log_line(line, "dim")
            return
        log_line(line)

    def pump():
        # A malformed/stale status line must never stop the Tk event loop.
        try:
            for _ in range(200):
                try:
                    line = link.rx.get_nowait()
                except queue.Empty:
                    break
                try:
                    handle_line(line)
                except Exception as exc:
                    message = f"Error handling Arduino data: {type(exc).__name__}: {exc}"
                    try:
                        status.set(message)
                        log_line(message, "err")
                    except Exception:
                        pass
        finally:
            try:
                root.after(20, pump)
            except tk.TclError:
                pass        # The window is already closing.

    def on_wheel(e):
        if current["name"]:
            pages[current["name"]].wheel(e)
    for ev in ("<Button-4>", "<Button-5>", "<MouseWheel>"):
        root.bind_all(ev, on_wheel)

    show("dash")
    animate_header()
    pump()
    root.after(200, do_connect)
    root.show_page = show          # hook for automated UI tests
    return root


def main() -> None:
    port = sys.argv[1] if len(sys.argv) > 1 else None
    link = SerialLink()
    try:
        root = run_panel(link, port)
        root.mainloop()
    finally:
        link.close()


if __name__ == "__main__":
    main()
