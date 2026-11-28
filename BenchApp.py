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

import glob
import json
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
#  USER INTERFACE COMPONENTS
# ======================================================================================
C = dict(
    bg="#121419", panel="#181b21", card="#1f232b", card_hi="#262b34", field="#2a2f39",
    line="#343a46", fg="#e9ecf1", muted="#8b93a1", dim="#5f6673",
    accent="#1c69d4", accent_hi="#3d86f0",
    red="#e5484d", amber="#f5a524", green="#30a46c",
    m1="#81c4ff", m2="#16588e", m3="#e7222e",
)
F = "DejaVu Sans"


def _mix(a: str, b: str, t: float) -> str:
    a_, b_ = [int(a[i:i + 2], 16) for i in (1, 3, 5)], [int(b[i:i + 2], 16) for i in (1, 3, 5)]
    return "#" + "".join(f"{int(x + (y - x) * t):02x}" for x, y in zip(a_, b_))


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
    """Segmented selection control."""

    def __init__(self, parent, options, value, command=None, cols=None, bg=None):
        super().__init__(parent, bg=bg or C["card"])
        self.command, self.value, self.items = command, value, {}
        cols = cols or len(options)
        for i, (label, val) in enumerate(options):
            w = tk.Label(self, text=label, font=(F, 9, "bold"), padx=10, pady=5, cursor="hand2")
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
                  "danger": ("#3a1f24", "#5a252c", "#ffb4b6")}
        self.c0, self.c1, fg = colors[kind]
        super().__init__(parent, text=text, bg=self.c0, fg=fg, font=(F, 9, "bold"),
                         padx=12, pady=6, cursor="hand2", **kw)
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


def card(parent, title=None, subtitle=None):
    outer = tk.Frame(parent, bg=C["card"], highlightthickness=1, highlightbackground=C["line"])
    outer.pack(fill="x", padx=14, pady=(0, 12))
    if title:
        head = tk.Frame(outer, bg=C["card"])
        head.pack(fill="x", padx=14, pady=(12, 2))
        tk.Label(head, text=title.upper(), font=(F, 9, "bold"), fg=C["muted"], bg=C["card"]).pack(side="left")
        if subtitle:
            tk.Label(head, text=subtitle, font=(F, 8), fg=C["dim"], bg=C["card"]).pack(side="right")
    inner = tk.Frame(outer, bg=C["card"])
    inner.pack(fill="x", padx=14, pady=(4, 12))
    return inner


def toggle_row(parent, text, value, command, color=None, bg=None, tag=None):
    bg = bg or C["card"]
    row = tk.Frame(parent, bg=bg)
    row.pack(fill="x", pady=1)
    lbl = tk.Label(row, text=text, font=(F, 10), fg=C["fg"], bg=bg, anchor="w", padx=6, pady=5)
    lbl.pack(side="left", fill="x", expand=True)
    tg = Toggle(row, value, command, color, bg)
    tg.pack(side="right", padx=6)
    widgets = [row, lbl, tg]
    if tag:
        t = tk.Label(row, text=tag, font=(F, 8), fg=C["dim"], bg=bg)
        t.pack(side="right", padx=4)
        widgets.append(t)

    def hover(on):
        c = C["card_hi"] if on else bg
        for w in widgets:
            w.configure(bg=c)
    for w in widgets[:2] + widgets[3:]:
        w.bind("<Enter>", lambda _e: hover(True))
        w.bind("<Leave>", lambda _e: hover(False))
        w.bind("<Button-1>", lambda _e: tg.set(not tg.value, notify=True))
    return tg


def slider_row(parent, text, lo, hi, value, on_change=None, on_commit=None, unit=""):
    row = tk.Frame(parent, bg=C["card"])
    row.pack(fill="x", pady=4)
    top = tk.Frame(row, bg=C["card"])
    top.pack(fill="x")
    tk.Label(top, text=text, font=(F, 10), fg=C["fg"], bg=C["card"]).pack(side="left", padx=6)
    shown = tk.StringVar(value=f"{int(value)}{unit}")
    tk.Label(top, textvariable=shown, font=(F, 11, "bold"), fg=C["accent_hi"], bg=C["card"]).pack(side="right", padx=6)
    var = tk.DoubleVar(value=value)

    def changed(v):
        n = int(float(v))
        shown.set(f"{n}{unit}")
        if on_change:
            on_change(n)
    sc = ttk.Scale(row, from_=lo, to=hi, orient="horizontal", variable=var, command=changed,
                   style="Dark.Horizontal.TScale")
    sc.pack(fill="x", padx=6, pady=(2, 0))
    if on_commit:
        sc.bind("<ButtonRelease-1>", lambda _e: on_commit(int(var.get())))

    def set_value(n):
        var.set(n)
        shown.set(f"{int(n)}{unit}")
    sc.set_value = set_value
    return sc


def label(parent, text, muted=True, size=9, **kw):
    w = tk.Label(parent, text=text, font=(F, size), fg=C["muted"] if muted else C["fg"],
                 bg=parent["bg"], justify="left", anchor="w", wraplength=kw.pop("wrap", 560), **kw)
    w.pack(fill="x", padx=6, pady=2)
    return w


def entry(parent, var, width=7):
    return tk.Entry(parent, textvariable=var, width=width, bg=C["field"], fg=C["fg"],
                    insertbackground=C["fg"], relief="flat", font=(F, 10), justify="center",
                    highlightthickness=1, highlightbackground=C["line"], highlightcolor=C["accent"])


def _cc_color(text: str) -> str:
    t = text.lower()
    if "red" in t.lower():
        return C["red"]
    if "yellow" in t:
        return C["amber"]
    return C["accent"]



# ======================================================================================
#  MAIN APPLICATION WINDOW
# ======================================================================================
GEAR_NAMES = {10: "P", 11: "R", 12: "N", 13: "D", **{i: f"M{i}" for i in range(1, 10)}}
LANG_CODE = {18: "pl", 1: "de", 2: "en"}


def run_panel(link: SerialLink, initial_port: str | None) -> tk.Tk:
    root = tk.Tk()
    root.title("BMW F30 · 6WA — Bench App")
    root.geometry("920x740")
    root.minsize(780, 580)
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
    W: dict = {}                      # References to UI controls (synchronized with Arduino state).

    def send(cmd: str, key: str | None = None) -> None:
        if not link.connected:
            status.set("Not connected — command not sent")
            return
        if not state.get("startup_ready", False) and cmd.strip().lower() not in {"state", "ping", "help"}:
            status.set("Cluster is starting and calibrating — wait for READY")
            return
        link.send(cmd, key)

    # ---------------- Header ----------------
    head = tk.Canvas(root, height=62, bg=C["panel"], highlightthickness=0)
    head.pack(fill="x")
    for i, col in enumerate((C["m1"], C["m2"], C["m3"])):
        x = 20 + i * 9
        head.create_polygon(x + 6, 14, x + 12, 14, x + 6, 48, x, 48, fill=col, outline="")
    head.create_text(60, 24, text="BMW F30 · 6WA", anchor="w", font=(F, 15, "bold"), fill=C["fg"])
    sub = head.create_text(60, 44, text="panel · Arduino Nano + MCP2515", anchor="w",
                           font=(F, 9), fill=C["muted"])
    dot = head.create_oval(0, 0, 0, 0, fill=C["red"], outline="")
    halo = head.create_oval(0, 0, 0, 0, outline=C["red"], width=2)
    live_txt = head.create_text(0, 31, text="", anchor="e", font=(F, 9, "bold"), fill=C["muted"])
    pulse = {"t": 0.0}

    def online() -> bool:
        return link.connected and time.monotonic() - state["last_st"] < ONLINE_TIMEOUT_S

    def animate_header():
        w = head.winfo_width() or 900
        pulse["t"] = (pulse["t"] + 0.06) % 1.0
        ok = online()
        col = C["green"] if ok else (C["amber"] if link.connected else C["red"])
        cx, cy = w - 28, 31
        head.coords(dot, cx - 6, cy - 6, cx + 6, cy + 6)
        r = 6 + 10 * pulse["t"] if ok else 6
        head.coords(halo, cx - r, cy - r, cx + r, cy + r)
        head.itemconfigure(dot, fill=col)
        head.itemconfigure(halo, outline=_mix(col, C["panel"], pulse["t"] if ok else 1.0))
        head.coords(live_txt, w - 46, cy)
        txt = ("Arduino · " + link.path) if ok else ("Waiting for Arduino…" if link.connected else "Disconnected")
        head.itemconfigure(live_txt, text=txt)
        root.after(50, animate_header)

    # ---------------- Sidebar navigation and pages ----------------
    body = tk.Frame(root, bg=C["bg"])
    body.pack(fill="both", expand=True)
    nav = tk.Frame(body, bg=C["panel"], width=180)
    nav.pack(side="left", fill="y")
    nav.pack_propagate(False)
    content = tk.Frame(body, bg=C["bg"])
    content.pack(side="left", fill="both", expand=True)
    pages: dict[str, ScrollPage] = {}
    nav_items: dict[str, tuple] = {}
    current = {"name": None}
    busy_overlay = tk.Frame(body, bg="#171b22", highlightthickness=1, highlightbackground=C["accent"])
    tk.Label(busy_overlay, text="WAITING FOR ARDUINO READY\nStartup and gauge calibration in progress",
             font=(F, 16, "bold"), fg=C["fg"], bg="#171b22", justify="center").pack(expand=True, padx=24, pady=24)
    def set_busy_overlay(show_busy):
        if show_busy:
            busy_overlay.place(relx=0, rely=0, relwidth=1, relheight=1)
            busy_overlay.lift()
        else:
            busy_overlay.place_forget()

    def show(name):
        if not state.get("startup_ready", False) and name != "Dashboard":
            status.set("Controls unlock after Arduino reports READY")
            return
        if current["name"] == name:
            return
        if current["name"]:
            pages[current["name"]].pack_forget()
            bar, lab = nav_items[current["name"]]
            bar.configure(bg=C["panel"]); lab.configure(fg=C["muted"], bg=C["panel"])
        pages[name].pack(fill="both", expand=True)
        bar, lab = nav_items[name]
        bar.configure(bg=C["accent"]); lab.configure(fg=C["fg"], bg=C["card"])
        current["name"] = name

    def page(name, title):
        pg = ScrollPage(content)
        pages[name] = pg
        tk.Label(pg.body, text=title, font=(F, 17, "bold"), fg=C["fg"], bg=C["bg"],
                 anchor="w").pack(fill="x", padx=16, pady=(16, 12))
        row = tk.Frame(nav, bg=C["panel"])
        row.pack(fill="x", pady=1)
        bar = tk.Frame(row, bg=C["panel"], width=4)
        bar.pack(side="left", fill="y")
        lab = tk.Label(row, text=name, font=(F, 11, "bold"), fg=C["muted"], bg=C["panel"],
                       anchor="w", padx=16, pady=11, cursor="hand2")
        lab.pack(side="left", fill="x", expand=True)
        lab.bind("<Button-1>", lambda _e: show(name))
        lab.bind("<Enter>", lambda _e: current["name"] != name and lab.configure(fg=C["fg"]))
        lab.bind("<Leave>", lambda _e: current["name"] != name and lab.configure(fg=C["muted"]))
        nav_items[name] = (bar, lab)
        return pg.body

    tk.Frame(nav, bg=C["panel"], height=10).pack()

    # ================= START =================
    p_start = page("Dashboard", "Dashboard")
    c = card(p_start, "Arduino connection")
    crow = tk.Frame(c, bg=C["card"]); crow.pack(fill="x", pady=2)
    port_var = tk.StringVar(value=initial_port or (list_ports() or [""])[0])
    tk.Label(crow, text="Port", font=(F, 10), fg=C["fg"], bg=C["card"]).pack(side="left", padx=6)
    entry(crow, port_var, 18).pack(side="left", padx=4, ipady=3)

    def do_connect():
        p = port_var.get().strip()
        if not p:
            ports = list_ports()
            if not ports:
                status.set("No USB serial port found — connect the Arduino"); return
            p = ports[0]; port_var.set(p)
        try:
            link.open(p)
        except Exception as exc:
            status.set(f"Could not open {p}: {exc}")
            return
        state.update(need_sync=True, last_st=0.0, startup_ready=False)
        status.set(f"Opened {p} — cluster startup and gauge calibration are in progress…")
        set_busy_overlay(True)
        root.after(1800, lambda: send("state"))

    def do_disconnect():
        link.close()
        set_busy_overlay(False)
        status.set("Disconnected")

    def do_refresh():
        ports = list_ports()
        port_var.set(ports[0] if ports else "")
        status.set("Ports: " + (", ".join(ports) or "none"))
    FlatButton(crow, "Connect", do_connect, "accent").pack(side="left", padx=4)
    FlatButton(crow, "Disconnect", do_disconnect).pack(side="left", padx=4)
    FlatButton(crow, "Scan ports", do_refresh).pack(side="left", padx=4)
    conn_info = tk.StringVar(value="")
    tk.Label(c, textvariable=conn_info, font=(F, 9), fg=C["muted"], bg=C["card"],
             anchor="w", justify="left").pack(fill="x", padx=6, pady=(6, 0))

    c = card(p_start, "On-board computer")
    label(c, "The BC button is connected to Arduino pin D7.", muted=True, size=10)

    c = card(p_start, "Live (from Arduino)")
    tiles = tk.Frame(c, bg=C["card"]); tiles.pack(fill="x")
    tile_vars = {}
    for i, (key, name) in enumerate([("rpm", "RPM"), ("spd", "Speed"), ("gear", "Gear"), ("fuel", "Fuel")]):
        t = tk.Frame(tiles, bg=C["field"])
        t.grid(row=0, column=i, padx=4, pady=4, sticky="nsew")
        tiles.columnconfigure(i, weight=1)
        v = tk.StringVar(value="—")
        tk.Label(t, textvariable=v, font=(F, 20, "bold"), fg=C["fg"], bg=C["field"]).pack(pady=(12, 0))
        tk.Label(t, text=name.upper(), font=(F, 8, "bold"), fg=C["muted"], bg=C["field"]).pack(pady=(0, 12))
        tile_vars[key] = v
    live_info = tk.StringVar(value="")
    tk.Label(c, textvariable=live_info, font=(F, 9), fg=C["muted"], bg=C["card"], anchor="w",
             justify="left").pack(fill="x", padx=6, pady=(6, 0))
    bar_ = tk.Frame(c, bg=C["card"]); bar_.pack(fill="x", pady=(8, 0))
    FlatButton(bar_, "Restore startup defaults", lambda: (send("defaults"), state.update(need_sync=True)),
               "danger").pack(side="left", padx=6)

    # ================= DRIVING =================
    p_drive = page("Driving", "Driving")
    c = card(p_drive, "Engine and speed")
    W["rpm"] = slider_row(c, "RPM", 0, 7000, 3000, lambda n: send(f"rpm {n}", "rpm"), unit=" rpm")
    W["spd"] = slider_row(c, "Speed", 0, 260, 0, lambda n: send(f"speed {n}", "speed"), unit=" km/h")
    c = card(p_drive, "Gear")
    W["gear_a"] = Segmented(c, [("P", 10), ("R", 11), ("N", 12), ("D", 13)], 13,
                            lambda v: (send(f"gear {v}"), W["gear_m"].set(None)))
    W["gear_a"].pack(fill="x", pady=(0, 4))
    W["gear_m"] = Segmented(c, [(f"M{i}", i) for i in range(1, 9)], 13,
                            lambda v: (send(f"gear {v}"), W["gear_a"].set(None)))
    W["gear_m"].pack(fill="x")
    c = card(p_drive, "Driving mode")
    W["mode"] = Segmented(c, [("Traction", 1), ("Comfort", 2), ("Sport", 4), ("Sport+", 5),
                              ("DSC OFF", 6), ("Eco Pro", 7)], 2, lambda v: send(f"mode {v}"), cols=3)
    W["mode"].pack(fill="x")
    c = card(p_drive, "Cruise control")
    cruise = {"on": False, "kmh": 80}

    def send_cruise():
        send(f"cruise {int(cruise['on'])} {cruise['kmh']}", "cruise")
    W["cr"] = toggle_row(c, "Cruise control active", False, lambda v: (cruise.__setitem__("on", v), send_cruise()))
    W["crk"] = slider_row(c, "Cruise speed", 30, 210, 80,
                          lambda n: (cruise.__setitem__("kmh", n), send_cruise()), unit=" km/h")

    # ================= LIGHTS =================
    p_lights = page("Lights", "Lights")
    c = card(p_lights, "Lighting")
    for text, key, cmd, col in [("Low beams", "low", "lowBeam", C["green"]),
                                ("High beams", "high", "highBeam", C["accent"]),
                                ("Front fog lights", "ffog", "frontFog", C["green"]),
                                ("Rear fog lights", "rfog", "rearFog", C["amber"])]:
        W[key] = toggle_row(c, text, key == "low", lambda v, c_=cmd: send(f"light {c_} {int(v)}"), col)
    c = card(p_lights, "Turn signals")

    def send_blink():
        l, r = W["L"].value, W["R"].value
        # Hazard switch reflects the actual combined state. If either side is
        # switched off manually, hazard mode turns off while the remaining side stays on.
        if "haz" in W:
            W["haz"].set(bool(l and r))
        send("blink " + ("A" if l and r else "L" if l else "R" if r else "0"), "blink")
    W["L"] = toggle_row(c, "Left", False, lambda v: send_blink(), C["green"])
    W["R"] = toggle_row(c, "Right", False, lambda v: send_blink(), C["green"])

    def hazard(v):
        W["L"].set(v); W["R"].set(v); send_blink()
    W["haz"] = toggle_row(c, "Hazard lights", False, hazard, C["red"])
    c = card(p_lights, "Cluster illumination")
    W["bl"] = slider_row(c, "Brightness", 0, 100, 80, lambda n: send(f"backlight {n}", "backlight"), unit=" %")

    # ================= GAUGES =================
    p_g = page("Gauges", "Gauges")
    c = card(p_g, "Temperature")
    W["cool"] = slider_row(c, "Coolant", 0, 170, 90, lambda n: send(f"coolant {n}", "coolant"), unit=" °C")

    c = card(p_g, "Fuel")
    # One control only: Python sends the raw percentage (0..100).
    # All fuel mapping/scaling and CAN encoding are handled by Arduino.
    def fuel_commit(pct):
        try:
            pct = max(0, min(100, int(float(pct))))
        except (TypeError, ValueError):
            return
        send(f"fuel {pct}", "fuel")
        status.set(f"Fuel → {pct}%")

    W["fuel"] = slider_row(c, "Fuel", 0, 100, 100,
                           on_change=None, on_commit=fuel_commit, unit=" %")

    # ================= WARNINGS =================
    p_cc = page("Warnings", "Warnings and messages")
    # The separate ABS/EPS module-fault subcategory is intentionally omitted.
    # All Check Control warning categories and message toggles are retained.
    topbar = tk.Frame(p_cc, bg=C["bg"]); topbar.pack(fill="x", padx=14, pady=(0, 8))
    active_count = tk.StringVar(value="Active warnings: —")
    tk.Label(topbar, textvariable=active_count, font=(F, 10, "bold"), fg=C["fg"], bg=C["bg"]).pack(side="left")
    cat_toggles: dict[int, Toggle] = {}
    cat_badges = []

    current_language = {"value": "en"}

    def update_counts():
        on = state["cclist"]
        active_count.set(f"Active warnings: {len(on)}")
        for badge, codes in cat_badges:
            n = len(on & codes)
            badge.configure(text=f"{n}/{len(codes)}", bg=C["accent"] if n else C["field"],
                            fg="white" if n else C["muted"])

    FlatButton(topbar, "Clear all", lambda: send("ccoff"), "danger").pack(side="right")

    def section(cat, items):
        outer = tk.Frame(p_cc, bg=C["card"], highlightthickness=1, highlightbackground=C["line"])
        outer.pack(fill="x", padx=14, pady=(0, 8))
        hdr = tk.Frame(outer, bg=C["card"], cursor="hand2"); hdr.pack(fill="x")
        chev = tk.Label(hdr, text="▸", font=(F, 11), fg=C["muted"], bg=C["card"], padx=10); chev.pack(side="left")
        name = tk.Label(hdr, text=cat, font=(F, 11, "bold"), fg=C["fg"], bg=C["card"], pady=10, anchor="w")
        name.pack(side="left", fill="x", expand=True)
        badge = tk.Label(hdr, font=(F, 8, "bold"), padx=8, pady=2); badge.pack(side="right", padx=12)
        cat_badges.append((badge, {code for code, _ in items}))
        bodyf = tk.Frame(outer, bg=C["card"])
        opened = {"v": False}

        def flip(_e=None):
            opened["v"] = not opened["v"]
            chev.configure(text="▾" if opened["v"] else "▸")
            if opened["v"]:
                bodyf.pack(fill="x", padx=10, pady=(0, 10))
            else:
                bodyf.pack_forget()
        for w in (hdr, chev, name, badge):
            w.bind("<Button-1>", flip)
            w.bind("<Enter>", lambda _e: [x.configure(bg=C["card_hi"]) for x in (hdr, chev, name)])
            w.bind("<Leave>", lambda _e: [x.configure(bg=C["card"]) for x in (hdr, chev, name)])
        for code, text in items:
            cat_toggles[code] = toggle_row(bodyf, text, False,
                                           lambda v, c_=code: send(f"warning {CC_SERIAL_NAMES[c_]} {int(v)}"),
                                           _cc_color(text), tag=f"CC {code}")
    for cat, items in CC_CATALOG:
        section(cat, items)
    update_counts()

    # ================= SERVICE =================
    p_srv = page("Service", "Service and diagnostics")
    def apply_app_language(_language="en"):
        root.title("BMW F30 · 6WA — Bench App")

    c = card(p_srv, "Cluster settings")
    lrow = tk.Frame(c, bg=C["card"]); lrow.pack(fill="x", pady=2)
    tk.Label(lrow, text="Instrument language", font=(F, 10), fg=C["fg"], bg=C["card"]).pack(side="left", padx=6)
    def change_language(v):
        send(f"lang {LANG_CODE[v]}")
        apply_app_language("en")

    W["lang"] = Segmented(lrow, [("Polish", 18), ("German", 1), ("English", 2)], 2,
                          change_language)
    W["lang"].pack(side="right")
    W["c586"] = toggle_row(c, "Clear CC 586/585 on each tick", True, lambda v: send(f"c586 {int(v)}"))
    W["rx"] = toggle_row(c, "Read cluster messages (RX)", True, lambda v: send(f"rx {int(v)}"))

    c = card(p_srv, "Arduino console")
    show_st = {"on": False}
    toggle_row(c, "Show ST telemetry", False, lambda v: show_st.__setitem__("on", v))
    log = tk.Text(c, height=12, bg=C["field"], fg=C["fg"], insertbackground=C["fg"], relief="flat",
                  font=("DejaVu Sans Mono", 9), highlightthickness=0, wrap="none")
    log.pack(fill="x", padx=6, pady=4)
    log.tag_configure("tx", foreground=C["accent_hi"])
    log.tag_configure("err", foreground=C["red"])
    log.tag_configure("cc", foreground=C["amber"])
    log.tag_configure("dim", foreground=C["dim"])
    cmd_var = tk.StringVar()
    crow2 = tk.Frame(c, bg=C["card"]); crow2.pack(fill="x", pady=(2, 0))
    ce = entry(crow2, cmd_var, 40); ce.configure(justify="left")
    ce.pack(side="left", fill="x", expand=True, padx=6, ipady=4)

    def send_raw(_e=None):
        t = cmd_var.get().strip()
        if t:
            send(t); cmd_var.set("")
    ce.bind("<Return>", send_raw)
    FlatButton(crow2, "Send", send_raw, "accent").pack(side="left", padx=4)
    FlatButton(crow2, "help", lambda: send("help")).pack(side="left", padx=4)

    def log_line(text, tag=None):
        log.insert("end", text + "\n", tag or ())
        if int(log.index("end-1c").split(".")[0]) > 400:
            log.delete("1.0", "100.0")
        log.see("end")

    # ---------------- Footer ----------------
    foot = tk.Frame(root, bg=C["panel"]); foot.pack(fill="x", side="bottom")
    tk.Label(foot, textvariable=status, font=(F, 9, "bold"), fg=C["fg"], bg=C["panel"],
             anchor="w", padx=14, pady=4).pack(fill="x")
    statline = tk.StringVar(value="")
    tk.Label(foot, textvariable=statline, font=(F, 8), fg=C["dim"], bg=C["panel"],
             anchor="w", padx=14, pady=4).pack(fill="x")

    # ---------------- Synchronize the panel with Arduino state ----------------
    def sync_widgets(st):
        # Synchronize only controls that still exist in the current UI.
        # Some controls (for example ABS/EPS module-fault toggles) were
        # intentionally removed from the interface.
        for key in ("rpm", "spd", "bl", "cool", "fuel", "crk"):
            widget = W.get(key)
            if key in st and widget is not None:
                setter = getattr(widget, "set_value", None)
                if callable(setter):
                    setter(st[key])

        g = st.get("gear")
        if g is not None:
            if "gear_a" in W:
                W["gear_a"].set(g if g >= 10 else None)
            if "gear_m" in W:
                W["gear_m"].set(g if g < 10 else None)

        for key in ("mode", "lang"):
            if key in st and key in W:
                W[key].set(st[key])

        if "lang" in st:
            apply_app_language("en")

        # Ignore state fields for controls removed from the UI.
        for key in ("low", "high", "ffog", "rfog", "L", "R", "c586", "cr"):
            widget = W.get(key)
            if key in st and widget is not None:
                widget.set(bool(st[key]))

        if "haz" in W:
            W["haz"].set(bool(st.get("L")) and bool(st.get("R")))
        cruise.update(on=bool(st.get("cr", 0)), kmh=int(st.get("crk", 80)))

    def handle_line(line: str):
        if line.startswith("ST "):
            st = parse_st(line)
            state["st"], state["last_st"] = st, time.monotonic()
            if state["need_sync"]:
                state["need_sync"] = False
                sync_widgets(st)
                status.set("Panel synchronized — " + ("cluster ready" if state.get("startup_ready") else "cluster startup in progress"))
            tile_vars["rpm"].set(str(st.get("rpm", "—")))
            tile_vars["spd"].set(str(st.get("spd", "—")))
            tile_vars["gear"].set(GEAR_NAMES.get(st.get("gear"), "—"))
            tile_vars["fuel"].set(f"{st.get('fuel', '—')}%")
            live_info.set(f"Ignition {'ON' if st.get('ignout') else 'OFF'} · active CC: "
                          + (", ".join(str(x) for x in sorted(state["cclist"])) or "none"))
            statline.set(f"Arduino: TX {st.get('tx')} frames · errors {st.get('err')} · "
                         f"uptime {st.get('up')} s · {state['hello']}")
            if show_st["on"]:
                log_line(line, "dim")
            return
        if line.startswith("CCLIST"):
            state["cclist"] = {int(x) for x in line.split()[1:] if x.isdigit()}
            for code, widget in cat_toggles.items():
                widget.set(code in state["cclist"], notify=False)
            update_counts()
            log_line(line, "dim")
            return
        if line == "BUSY STARTUP":
            state["startup_ready"] = False
            set_busy_overlay(True)
            show("Dashboard")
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
            show("Dashboard")
            conn_info.set(f"Arduino: {line[6:]}  ·  port {link.path}")
            log_line(line, "cc")
            send("state")
            return
        if line.startswith("CC "):
            status.set(f"Cluster reported Check Control message {line[3:]}")
            log_line(line, "cc"); return
        if line.startswith("ERR"):
            status.set(f"Arduino did not recognize command: {line[4:]}")
            log_line(line, "err"); return
        if line.startswith(">> "):
            log_line(line, "tx"); return
        if line.startswith("!!"):
            status.set("Port error: " + line[3:])
            log_line(line, "err"); return
        if line.startswith("OK"):
            log_line(line, "dim"); return
        log_line(line)

    def pump():
        # A malformed/stale status line must never stop the Tk event loop.
        # Keep draining the queue and always schedule the next pump cycle.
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
                # The window is already closing.
                pass

    def on_wheel(e):
        if current["name"]:
            pages[current["name"]].wheel(e)
    for ev in ("<Button-4>", "<Button-5>", "<MouseWheel>"):
        root.bind_all(ev, on_wheel)

    apply_app_language("en")
    show("Dashboard")
    animate_header()
    pump()
    root.bind("<Escape>", lambda _e: root.destroy())
    root.after(200, do_connect)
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
