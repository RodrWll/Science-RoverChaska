#!/usr/bin/env python3
"""
CHASKA ROVER SCIENCE - GUI Control Interface
ESP32-S3 Serial Command Interface
Python 3.12+ | CustomTkinter + Matplotlib
"""

import re
import time
import threading
import serial
import serial.tools.list_ports
import customtkinter as ctk
from tkinter import messagebox
import matplotlib
matplotlib.use("TkAgg")
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import matplotlib.ticker as ticker


# ═══════════════════════════════════════════════════════════════
#  CONSTANTS
# ═══════════════════════════════════════════════════════════════

BAUD_RATE = 115200
RESPONSE_TIMEOUT_S = 5.0
RECONNECT_DELAY_S = 3.0
SENSOR_POLL_INTERVAL_MS = 1500

# Limits from firmware
MAX_DEPTH_MM = 160.0
MAX_PLATFORM_MM = 260.0
MIN_SPEED_MM = 1.0
MAX_SPEED_MM = 100.0
DEFAULT_SPEED_MM = 40.0
MIN_ACCEL_MM = 1.0
MAX_ACCEL_MM = 500.0
DEFAULT_ACCEL_MM = 200.0

# Spectro wavelengths (18 channels)
SPECTRO_WAVELENGTHS = [
    410, 435, 460, 485, 510, 535,
    560, 585, 610, 645, 680, 705,
    730, 760, 810, 860, 900, 940
]

# Color palette
COLOR_BG = "#1a1a2e"
COLOR_PANEL = "#16213e"
COLOR_ACCENT = "#0f3460"
COLOR_GREEN = "#00c853"
COLOR_RED = "#ff1744"
COLOR_YELLOW = "#ffd600"
COLOR_BLUE = "#2979ff"
COLOR_ORANGE = "#ff6d00"
COLOR_WHITE = "#e0e0e0"
COLOR_DIMMED = "#607d8b"


# ═══════════════════════════════════════════════════════════════
#  SERIAL MANAGER
# ═══════════════════════════════════════════════════════════════

class SerialManager:
    """Thread-safe serial communication with auto-reconnect."""

    def __init__(self, on_event_callback=None, on_response_callback=None,
                 on_connect_callback=None, on_disconnect_callback=None):
        self.ser: serial.Serial | None = None
        self.port = ""
        self.connected = False
        self._lock = threading.Lock()
        self._reader_thread: threading.Thread | None = None
        self._running = False
        self._reconnecting = False

        # Callbacks
        self.on_event = on_event_callback
        self.on_response = on_response_callback
        self.on_connect = on_connect_callback
        self.on_disconnect = on_disconnect_callback

        # Response waiting
        self._response_event = threading.Event()
        self._last_response = ""

    @staticmethod
    def list_ports() -> list[str]:
        return [p.device for p in serial.tools.list_ports.comports()]

    def connect(self, port: str) -> bool:
        with self._lock:
            try:
                self.ser = serial.Serial(
                    port=port,
                    baudrate=BAUD_RATE,
                    timeout=0.1,
                    write_timeout=2.0
                )
                self.port = port
                self.connected = True
                self._running = True
                self._reader_thread = threading.Thread(
                    target=self._reader_loop, daemon=True
                )
                self._reader_thread.start()
                if self.on_connect:
                    self.on_connect(port)
                return True
            except serial.SerialException as e:
                self.connected = False
                if self.on_disconnect:
                    self.on_disconnect(str(e))
                return False

    def disconnect(self):
        self._running = False
        self.connected = False
        with self._lock:
            if self.ser and self.ser.is_open:
                try:
                    self.ser.close()
                except Exception:
                    pass
            self.ser = None
        if self.on_disconnect:
            self.on_disconnect("Disconnected by user")

    def send_command(self, cmd: str) -> str | None:
        """Send command and wait for response. Returns response or None on timeout."""
        if not self.connected:
            return None

        full_cmd = cmd if cmd.startswith("CMD:") else f"CMD:{cmd}"

        self._response_event.clear()
        self._last_response = ""

        with self._lock:
            try:
                if self.ser and self.ser.is_open:
                    self.ser.write(f"{full_cmd}\r\n".encode("utf-8"))
                else:
                    return None
            except serial.SerialException:
                self._handle_disconnect("Write error")
                return None

        # Wait for response
        if self._response_event.wait(timeout=RESPONSE_TIMEOUT_S):
            return self._last_response
        return None

    def send_command_async(self, cmd: str, callback=None):
        """Send command without blocking. Optionally call callback with response."""
        def _worker():
            resp = self.send_command(cmd)
            if callback:
                callback(resp)
        threading.Thread(target=_worker, daemon=True).start()

    def _reader_loop(self):
        """Background thread: read serial lines and dispatch."""
        while self._running:
            try:
                with self._lock:
                    if not self.ser or not self.ser.is_open:
                        break
                    if self.ser.in_waiting == 0:
                        pass
                    line_bytes = self.ser.readline()

                if not line_bytes:
                    time.sleep(0.01)
                    continue

                line = line_bytes.decode("utf-8", errors="replace").strip()
                if not line:
                    continue

                if line.startswith("RSP:"):
                    self._last_response = line
                    self._response_event.set()
                    if self.on_response:
                        self.on_response(line)
                elif line.startswith("EVT:"):
                    if self.on_event:
                        self.on_event(line)
                else:
                    if self.on_event:
                        self.on_event(f"[INFO] {line}")

            except serial.SerialException:
                self._handle_disconnect("Connection lost")
                break
            except Exception:
                time.sleep(0.01)

    def _handle_disconnect(self, reason: str):
        self.connected = False
        if self.on_disconnect:
            self.on_disconnect(reason)
        if not self._reconnecting:
            self._reconnecting = True
            threading.Thread(target=self._auto_reconnect, daemon=True).start()

    def _auto_reconnect(self):
        """Try to reconnect automatically."""
        while not self.connected and self._running:
            time.sleep(RECONNECT_DELAY_S)
            if self.on_event:
                self.on_event(f"[RECONNECT] Trying {self.port}...")
            with self._lock:
                try:
                    self.ser = serial.Serial(
                        port=self.port,
                        baudrate=BAUD_RATE,
                        timeout=0.1,
                        write_timeout=2.0
                    )
                    self.connected = True
                    self._running = True
                    self._reader_thread = threading.Thread(
                        target=self._reader_loop, daemon=True
                    )
                    self._reader_thread.start()
                    if self.on_connect:
                        self.on_connect(self.port)
                    self._reconnecting = False
                    return
                except serial.SerialException:
                    continue
        self._reconnecting = False


# ═══════════════════════════════════════════════════════════════
#  MAIN APPLICATION
# ═══════════════════════════════════════════════════════════════

class ChaskaApp(ctk.CTk):
    def __init__(self):
        super().__init__()

        # ── Window setup ──
        self.title("CHASKA Rover Science - Control Panel")
        self.geometry("1920x1080")
        self.minsize(1400, 800)
        ctk.set_appearance_mode("dark")
        ctk.set_default_color_theme("blue")

        # ── State tracking ──
        self._depth_homed = False
        self._platform_homed = False
        self._drill_is_on = False
        self._drill_dir = "OFF"
        self._sensor_polling = False
        self._sensor_poll_job = None

        # NPK data
        self._npk_data = {"N": 0, "P": 0, "K": 0}
        # Spectro data (18 channels)
        self._spectro_data = {wl: 0.0 for wl in SPECTRO_WAVELENGTHS}

        # Drill speed variable (shared across UI)
        self._drill_speed_var = ctk.IntVar(value=50)

        # ── Serial manager ──
        self.serial = SerialManager(
            on_event_callback=self._on_serial_event,
            on_response_callback=self._on_serial_response,
            on_connect_callback=self._on_connected,
            on_disconnect_callback=self._on_disconnected
        )

        # ── Build UI ──
        self._build_ui()

        # ── Periodic port refresh ──
        self._refresh_ports()

        # Handle close
        self.protocol("WM_DELETE_WINDOW", self._on_close)

    # ───────────────────────────────────────────────
    #  UI CONSTRUCTION
    # ���──────────────────────────────────────────────

    def _build_ui(self):
        self.grid_rowconfigure(1, weight=1)
        self.grid_columnconfigure(0, weight=1)

        self._build_top_bar()
        self._build_content()
        self._build_event_log()

    # ── TOP BAR ──
    def _build_top_bar(self):
        top = ctk.CTkFrame(self, height=60, corner_radius=0)
        top.grid(row=0, column=0, sticky="ew", padx=0, pady=0)
        top.grid_columnconfigure(6, weight=1)

        ctk.CTkLabel(
            top, text="🛰️ CHASKA ROVER SCIENCE",
            font=ctk.CTkFont(size=20, weight="bold")
        ).grid(row=0, column=0, padx=15, pady=10)

        ctk.CTkLabel(top, text="Port:").grid(row=0, column=1, padx=(20, 5))
        self.port_combo = ctk.CTkComboBox(top, width=140, values=["Scanning..."])
        self.port_combo.grid(row=0, column=2, padx=5)

        self.btn_refresh = ctk.CTkButton(
            top, text="⟳", width=35, command=self._refresh_ports
        )
        self.btn_refresh.grid(row=0, column=3, padx=5)

        self.btn_connect = ctk.CTkButton(
            top, text="Connect", width=100,
            fg_color=COLOR_GREEN, hover_color="#00a844",
            text_color="black", command=self._toggle_connection
        )
        self.btn_connect.grid(row=0, column=4, padx=10)

        self.lbl_conn_status = ctk.CTkLabel(
            top, text="● Disconnected",
            text_color=COLOR_RED, font=ctk.CTkFont(size=13)
        )
        self.lbl_conn_status.grid(row=0, column=5, padx=10, sticky="w")

        # Spacer
        ctk.CTkLabel(top, text="").grid(row=0, column=6, sticky="ew")

        # EMERGENCY STOP
        self.btn_estop = ctk.CTkButton(
            top, text="⛔ EMERGENCY STOP", width=200, height=40,
            fg_color=COLOR_RED, hover_color="#c62828",
            text_color="white",
            font=ctk.CTkFont(size=16, weight="bold"),
            command=self._emergency_stop
        )
        self.btn_estop.grid(row=0, column=7, padx=20, pady=5)

    # ── CONTENT AREA ──
    def _build_content(self):
        content = ctk.CTkFrame(self, corner_radius=0)
        content.grid(row=1, column=0, sticky="nsew", padx=5, pady=5)
        content.grid_columnconfigure(0, weight=1)
        content.grid_columnconfigure(1, weight=1)
        content.grid_columnconfigure(2, weight=2)
        content.grid_rowconfigure(0, weight=1)
        content.grid_rowconfigure(1, weight=1)

        # Left column: Drill + System
        left = ctk.CTkFrame(content)
        left.grid(row=0, column=0, rowspan=2, sticky="nsew", padx=3, pady=3)
        left.grid_rowconfigure(1, weight=1)
        self._build_drill_panel(left)
        self._build_system_panel(left)

        # Center column: Depth + Platform
        center = ctk.CTkFrame(content)
        center.grid(row=0, column=1, rowspan=2, sticky="nsew", padx=3, pady=3)
        center.grid_rowconfigure(0, weight=1)
        center.grid_rowconfigure(1, weight=1)
        self._build_depth_panel(center)
        self._build_platform_panel(center)

        # Right column: Sensors
        right = ctk.CTkFrame(content)
        right.grid(row=0, column=2, rowspan=2, sticky="nsew", padx=3, pady=3)
        right.grid_rowconfigure(1, weight=1)
        self._build_sensor_panel(right)

    # ── DRILL PANEL ──
    def _build_drill_panel(self, parent):
        frame = ctk.CTkFrame(parent)
        frame.pack(fill="x", padx=5, pady=5)

        header = ctk.CTkFrame(frame, fg_color=COLOR_ACCENT)
        header.pack(fill="x", padx=5, pady=5)
        ctk.CTkLabel(
            header, text="🔧 DRILL (DC Motor)",
            font=ctk.CTkFont(size=15, weight="bold")
        ).pack(padx=10, pady=5)

        # Status indicator
        status_frame = ctk.CTkFrame(frame)
        status_frame.pack(fill="x", padx=10, pady=5)
        ctk.CTkLabel(status_frame, text="Status:").pack(side="left", padx=5)
        self.lbl_drill_status = ctk.CTkLabel(
            status_frame, text="OFF",
            text_color=COLOR_RED,
            font=ctk.CTkFont(size=14, weight="bold")
        )
        self.lbl_drill_status.pack(side="left", padx=5)

        self.lbl_drill_dir = ctk.CTkLabel(
            status_frame, text="",
            text_color=COLOR_DIMMED, font=ctk.CTkFont(size=12)
        )
        self.lbl_drill_dir.pack(side="left", padx=10)

        # Speed preset buttons
        speed_frame = ctk.CTkFrame(frame)
        speed_frame.pack(fill="x", padx=10, pady=5)
        ctk.CTkLabel(speed_frame, text="Speed:").pack(side="left", padx=5)

        self._drill_speed_btns = {}
        for pct in [25, 50, 75, 100]:
            btn = ctk.CTkButton(
                speed_frame, text=f"{pct}%", width=50,
                fg_color=COLOR_ACCENT,
                command=lambda p=pct: self._set_drill_speed_preset(p)
            )
            btn.pack(side="left", padx=3)
            self._drill_speed_btns[pct] = btn

        # Highlight default
        self._drill_speed_btns[50].configure(fg_color=COLOR_BLUE)

        self.lbl_drill_speed = ctk.CTkLabel(
            speed_frame, text="50%",
            font=ctk.CTkFont(size=13, weight="bold"),
            text_color=COLOR_YELLOW
        )
        self.lbl_drill_speed.pack(side="left", padx=10)

        # Control buttons
        ctrl_frame = ctk.CTkFrame(frame)
        ctrl_frame.pack(fill="x", padx=10, pady=5)

        self.btn_drill_on = ctk.CTkButton(
            ctrl_frame, text="▶ ON (Drill)", width=120,
            fg_color=COLOR_GREEN, hover_color="#00a844",
            text_color="black",
            command=self._drill_on
        )
        self.btn_drill_on.pack(side="left", padx=5)

        self.btn_drill_rev = ctk.CTkButton(
            ctrl_frame, text="◀ REV (Extract)", width=120,
            fg_color=COLOR_ORANGE, hover_color="#e65100",
            text_color="black",
            command=self._drill_reverse
        )
        self.btn_drill_rev.pack(side="left", padx=5)

        self.btn_drill_off = ctk.CTkButton(
            ctrl_frame, text="⏹ OFF", width=80,
            fg_color=COLOR_RED, hover_color="#c62828",
            command=self._drill_off
        )
        self.btn_drill_off.pack(side="left", padx=5)

    # ── SYSTEM PANEL ──
    def _build_system_panel(self, parent):
        frame = ctk.CTkFrame(parent)
        frame.pack(fill="both", expand=True, padx=5, pady=5)

        header = ctk.CTkFrame(frame, fg_color=COLOR_ACCENT)
        header.pack(fill="x", padx=5, pady=5)
        ctk.CTkLabel(
            header, text="⚙️ System",
            font=ctk.CTkFont(size=15, weight="bold")
        ).pack(padx=10, pady=5)

        btn_frame = ctk.CTkFrame(frame)
        btn_frame.pack(fill="x", padx=10, pady=5)

        ctk.CTkButton(
            btn_frame, text="PING", width=80,
            command=lambda: self._send_async("CMD:PING")
        ).pack(side="left", padx=5)

        ctk.CTkButton(
            btn_frame, text="STATUS", width=80,
            command=self._request_status
        ).pack(side="left", padx=5)

        ctk.CTkButton(
            btn_frame, text="RESET", width=80,
            fg_color=COLOR_ORANGE, hover_color="#e65100",
            command=self._system_reset
        ).pack(side="left", padx=5)

        # Status indicators
        indicators = ctk.CTkFrame(frame)
        indicators.pack(fill="x", padx=10, pady=10)

        r1 = ctk.CTkFrame(indicators)
        r1.pack(fill="x", pady=2)
        ctk.CTkLabel(r1, text="Depth Homed:").pack(side="left", padx=5)
        self.lbl_depth_homed = ctk.CTkLabel(
            r1, text="NO", text_color=COLOR_RED,
            font=ctk.CTkFont(weight="bold")
        )
        self.lbl_depth_homed.pack(side="left", padx=5)

        r2 = ctk.CTkFrame(indicators)
        r2.pack(fill="x", pady=2)
        ctk.CTkLabel(r2, text="Platform Homed:").pack(side="left", padx=5)
        self.lbl_platform_homed = ctk.CTkLabel(
            r2, text="NO", text_color=COLOR_RED,
            font=ctk.CTkFont(weight="bold")
        )
        self.lbl_platform_homed.pack(side="left", padx=5)

        r3 = ctk.CTkFrame(indicators)
        r3.pack(fill="x", pady=2)
        ctk.CTkLabel(r3, text="Depth Limit:").pack(side="left", padx=5)
        self.lbl_depth_limit = ctk.CTkLabel(
            r3, text="OFF", text_color=COLOR_DIMMED,
            font=ctk.CTkFont(weight="bold")
        )
        self.lbl_depth_limit.pack(side="left", padx=5)

        r4 = ctk.CTkFrame(indicators)
        r4.pack(fill="x", pady=2)
        ctk.CTkLabel(r4, text="Platform Limit:").pack(side="left", padx=5)
        self.lbl_platform_limit = ctk.CTkLabel(
            r4, text="OFF", text_color=COLOR_DIMMED,
            font=ctk.CTkFont(weight="bold")
        )
        self.lbl_platform_limit.pack(side="left", padx=5)

        r5 = ctk.CTkFrame(indicators)
        r5.pack(fill="x", pady=2)
        ctk.CTkLabel(r5, text="Spectrometer:").pack(side="left", padx=5)
        self.lbl_spectro_avail = ctk.CTkLabel(
            r5, text="UNKNOWN", text_color=COLOR_DIMMED,
            font=ctk.CTkFont(weight="bold")
        )
        self.lbl_spectro_avail.pack(side="left", padx=5)

        # Current speeds display
        r6 = ctk.CTkFrame(indicators)
        r6.pack(fill="x", pady=2)
        ctk.CTkLabel(r6, text="Drill DC Speed:").pack(side="left", padx=5)
        self.lbl_drill_current_speed = ctk.CTkLabel(
            r6, text="0%", text_color=COLOR_DIMMED,
            font=ctk.CTkFont(weight="bold")
        )
        self.lbl_drill_current_speed.pack(side="left", padx=5)

    # ── STEPPER PANEL (reusable) ──
    def _build_stepper_panel(self, parent, title, icon, max_travel,
                             on_home, on_move_abs, on_move_rel,
                             on_jog_pos, on_jog_neg, on_jog_stop,
                             on_speed_change, on_zero,
                             jog_pos_label="▼ Jog +", jog_neg_label="▲ Jog −"):
        """
        Build a stepper control panel.
        
        DIRECTION CONVENTION (from firmware):
        - Positive steps = DIR pin HIGH = physical "down" for both motors
        - jog_pos = jog in positive direction (DOWN in firmware)
        - jog_neg = jog in negative direction (UP in firmware)
        
        DEPTH:  positive → drills deeper, limit switch at positive end
        PLATFORM: positive → extends platform, limit switch at negative end
        """
        frame = ctk.CTkFrame(parent)
        frame.pack(fill="both", expand=True, padx=5, pady=5)

        # Header
        header = ctk.CTkFrame(frame, fg_color=COLOR_ACCENT)
        header.pack(fill="x", padx=5, pady=5)
        ctk.CTkLabel(
            header, text=f"{icon} {title}",
            font=ctk.CTkFont(size=15, weight="bold")
        ).pack(padx=10, pady=5)

        # Position display
        pos_frame = ctk.CTkFrame(frame)
        pos_frame.pack(fill="x", padx=10, pady=5)
        ctk.CTkLabel(pos_frame, text="Position:").pack(side="left", padx=5)
        pos_var = ctk.StringVar(value="0.00")
        ctk.CTkLabel(
            pos_frame, textvariable=pos_var,
            font=ctk.CTkFont(size=22, weight="bold"),
            text_color=COLOR_YELLOW
        ).pack(side="left", padx=5)
        ctk.CTkLabel(pos_frame, text="mm").pack(side="left")

        # Speed display (current from firmware)
        speed_display_var = ctk.StringVar(value=f"{DEFAULT_SPEED_MM:.0f} mm/s")
        ctk.CTkLabel(
            pos_frame, textvariable=speed_display_var,
            font=ctk.CTkFont(size=11),
            text_color=COLOR_DIMMED
        ).pack(side="right", padx=10)
        ctk.CTkLabel(pos_frame, text="Speed:", 
                      font=ctk.CTkFont(size=11)).pack(side="right", padx=2)

        # Homing + Zero buttons
        home_frame = ctk.CTkFrame(frame)
        home_frame.pack(fill="x", padx=10, pady=3)
        ctk.CTkButton(
            home_frame, text="🏠 HOME", width=100,
            fg_color=COLOR_BLUE, hover_color="#1565c0",
            command=on_home
        ).pack(side="left", padx=5)
        ctk.CTkButton(
            home_frame, text="Set Zero", width=80,
            fg_color=COLOR_DIMMED,
            command=on_zero
        ).pack(side="left", padx=5)

        # Target position input
        target_frame = ctk.CTkFrame(frame)
        target_frame.pack(fill="x", padx=10, pady=5)
        ctk.CTkLabel(target_frame, text="Target (mm):").pack(side="left", padx=5)
        target_entry = ctk.CTkEntry(target_frame, width=80, placeholder_text="0.00")
        target_entry.pack(side="left", padx=5)
        ctk.CTkButton(
            target_frame, text="GO ABS", width=70,
            fg_color=COLOR_GREEN, hover_color="#00a844",
            text_color="black",
            command=lambda: on_move_abs(target_entry.get())
        ).pack(side="left", padx=3)
        ctk.CTkButton(
            target_frame, text="GO REL", width=70,
            fg_color=COLOR_BLUE, hover_color="#1565c0",
            command=lambda: on_move_rel(target_entry.get())
        ).pack(side="left", padx=3)

        # Quick move buttons (relative)
        quick_frame = ctk.CTkFrame(frame)
        quick_frame.pack(fill="x", padx=10, pady=3)
        ctk.CTkLabel(quick_frame, text="Quick:").pack(side="left", padx=5)
        for delta in [-10, -5, -1, 1, 5, 10]:
            sign = "+" if delta > 0 else ""
            ctk.CTkButton(
                quick_frame, text=f"{sign}{delta}", width=45,
                fg_color=COLOR_ACCENT,
                command=lambda d=delta: on_move_rel(str(d))
            ).pack(side="left", padx=2)

        # JOG buttons
        # Firmware: JOG:DOWN = positive direction, JOG:UP = negative direction
        jog_frame = ctk.CTkFrame(frame)
        jog_frame.pack(fill="x", padx=10, pady=5)
        ctk.CTkLabel(jog_frame, text="JOG:").pack(side="left", padx=5)
        ctk.CTkButton(
            jog_frame, text=jog_neg_label, width=90,
            fg_color=COLOR_BLUE, hover_color="#1565c0",
            command=on_jog_neg
        ).pack(side="left", padx=3)
        ctk.CTkButton(
            jog_frame, text="⏹ Stop", width=70,
            fg_color=COLOR_RED, hover_color="#c62828",
            command=on_jog_stop
        ).pack(side="left", padx=3)
        ctk.CTkButton(
            jog_frame, text=jog_pos_label, width=90,
            fg_color=COLOR_BLUE, hover_color="#1565c0",
            command=on_jog_pos
        ).pack(side="left", padx=3)

        # Speed slider
        speed_frame = ctk.CTkFrame(frame)
        speed_frame.pack(fill="x", padx=10, pady=5)
        ctk.CTkLabel(speed_frame, text="Set Speed:").pack(side="left", padx=5)
        speed_var = ctk.DoubleVar(value=DEFAULT_SPEED_MM)
        speed_lbl = ctk.CTkLabel(
            speed_frame, text=f"{DEFAULT_SPEED_MM:.0f} mm/s",
            font=ctk.CTkFont(size=12), width=80
        )
        speed_lbl.pack(side="right", padx=5)

        def _on_slider(val):
            speed_lbl.configure(text=f"{val:.0f} mm/s")

        # Only send on release (avoid flooding)
        def _on_slider_release(event):
            on_speed_change(speed_var.get())

        speed_slider = ctk.CTkSlider(
            speed_frame, from_=MIN_SPEED_MM, to=MAX_SPEED_MM,
            variable=speed_var, command=_on_slider, width=200
        )
        speed_slider.pack(side="left", fill="x", expand=True, padx=5)
        speed_slider.bind("<ButtonRelease-1>", _on_slider_release)

        return {
            "frame": frame,
            "pos_var": pos_var,
            "target_entry": target_entry,
            "speed_var": speed_var,
            "speed_slider": speed_slider,
            "speed_display_var": speed_display_var,
        }

    def _build_depth_panel(self, parent):
        """
        DEPTH stepper:
        - Positive direction = drill goes DEEPER (DOWN)
        - JOG:DOWN = CMD:DEPTH:JOG:DOWN = positive direction = deeper
        - JOG:UP   = CMD:DEPTH:JOG:UP   = negative direction = shallower
        - Limit switch at the POSITIVE end (deepest point)
        - Homing seeks in POSITIVE direction
        """
        self._depth_ui = self._build_stepper_panel(
            parent, "DEPTH (Drill Stepper)", "⬍",
            MAX_DEPTH_MM,
            on_home=self._depth_home,
            on_move_abs=self._depth_move_abs,
            on_move_rel=self._depth_move_rel,
            on_jog_pos=self._depth_jog_down,    # Positive = DOWN = deeper
            on_jog_neg=self._depth_jog_up,      # Negative = UP = shallower
            on_jog_stop=self._depth_jog_stop,
            on_speed_change=self._depth_set_speed,
            on_zero=self._depth_zero,
            jog_pos_label="▼ Down (+)",
            jog_neg_label="▲ Up (−)"
        )

    def _build_platform_panel(self, parent):
        """
        PLATFORM stepper:
        - Positive direction = platform extends (DOWN)
        - JOG:DOWN = CMD:PLATFORM:JOG:DOWN = positive direction = extend
        - JOG:UP   = CMD:PLATFORM:JOG:UP   = negative direction = retract
        - Limit switch at the NEGATIVE end (retracted)
        - Homing seeks in NEGATIVE direction
        """
        self._platform_ui = self._build_stepper_panel(
            parent, "PLATFORM (Stepper)", "⬌",
            MAX_PLATFORM_MM,
            on_home=self._platform_home,
            on_move_abs=self._platform_move_abs,
            on_move_rel=self._platform_move_rel,
            on_jog_pos=self._platform_jog_down,   # Positive = extend
            on_jog_neg=self._platform_jog_up,      # Negative = retract
            on_jog_stop=self._platform_jog_stop,
            on_speed_change=self._platform_set_speed,
            on_zero=self._platform_zero,
            jog_pos_label="▶ Extend (+)",
            jog_neg_label="◀ Retract (−)"
        )

    # ── SENSOR PANEL ──
    def _build_sensor_panel(self, parent):
        frame = ctk.CTkFrame(parent)
        frame.pack(fill="both", expand=True, padx=5, pady=5)

        header = ctk.CTkFrame(frame, fg_color=COLOR_ACCENT)
        header.pack(fill="x", padx=5, pady=5)
        ctk.CTkLabel(
            header, text="📊 Sensors",
            font=ctk.CTkFont(size=15, weight="bold")
        ).pack(padx=10, pady=5)

        ctrl = ctk.CTkFrame(frame)
        ctrl.pack(fill="x", padx=10, pady=5)

        ctk.CTkLabel(ctrl, text="Sensor:").pack(side="left", padx=5)
        self.sensor_selector = ctk.CTkComboBox(
            ctrl,
            values=["NPK", "Spectrometer (NDVI)",
                    "Spectrometer (RAW)", "Spectrometer (DIAG)"],
            width=200, command=self._on_sensor_change
        )
        self.sensor_selector.set("NPK")
        self.sensor_selector.pack(side="left", padx=5)

        self.btn_sample = ctk.CTkButton(
            ctrl, text="▶ Start Sampling", width=130,
            fg_color=COLOR_GREEN, hover_color="#00a844",
            text_color="black", command=self._start_sampling
        )
        self.btn_sample.pack(side="left", padx=10)

        self.btn_sample_stop = ctk.CTkButton(
            ctrl, text="⏹ Stop", width=80,
            fg_color=COLOR_RED, hover_color="#c62828",
            command=self._stop_sampling, state="disabled"
        )
        self.btn_sample_stop.pack(side="left", padx=5)

        self.btn_single_read = ctk.CTkButton(
            ctrl, text="📖 Single Read", width=110,
            fg_color=COLOR_BLUE, hover_color="#1565c0",
            command=self._single_sensor_read
        )
        self.btn_single_read.pack(side="left", padx=5)

        # Values display
        val_frame = ctk.CTkFrame(frame)
        val_frame.pack(fill="x", padx=10, pady=5)
        self.lbl_sensor_values = ctk.CTkLabel(
            val_frame, text="No data",
            font=ctk.CTkFont(size=13), text_color=COLOR_DIMMED
        )
        self.lbl_sensor_values.pack(padx=10, pady=5)

        # Chart area
        chart_frame = ctk.CTkFrame(frame)
        chart_frame.pack(fill="both", expand=True, padx=10, pady=5)

        self._sensor_fig = Figure(figsize=(8, 4), dpi=100, facecolor="#2b2b2b")
        self._sensor_ax = self._sensor_fig.add_subplot(111)
        self._style_axis()

        self._sensor_canvas = FigureCanvasTkAgg(self._sensor_fig, chart_frame)
        self._sensor_canvas.get_tk_widget().pack(fill="both", expand=True)

        self._draw_npk_chart()

    # ── EVENT LOG ──
    def _build_event_log(self):
        log_frame = ctk.CTkFrame(self, height=150, corner_radius=0)
        log_frame.grid(row=2, column=0, sticky="ew", padx=5, pady=(0, 5))

        header = ctk.CTkFrame(log_frame, fg_color=COLOR_ACCENT)
        header.pack(fill="x", padx=5, pady=(5, 0))

        ctk.CTkLabel(
            header, text="📋 Event Log",
            font=ctk.CTkFont(size=13, weight="bold")
        ).pack(side="left", padx=10, pady=3)

        ctk.CTkButton(
            header, text="Clear", width=50, fg_color=COLOR_DIMMED,
            command=lambda: self.event_log.delete("0.0", "end")
        ).pack(side="right", padx=10, pady=3)

        self.event_log = ctk.CTkTextbox(
            log_frame, height=120,
            font=ctk.CTkFont(family="Consolas", size=12),
            state="normal"
        )
        self.event_log.pack(fill="both", expand=True, padx=5, pady=5)

    # ───────────────────────────────────────────────
    #  SERIAL CALLBACKS (from background threads → schedule to main thread)
    # ───────────────────────────────────────────────

    def _on_serial_event(self, line: str):
        self.after(0, self._log_event, line)

        if "EVT:DEPTH:HOME:DONE" in line:
            self.after(0, self._set_depth_homed, True)
        elif "EVT:DEPTH:HOME:ERROR" in line:
            self.after(0, self._set_depth_homed, False)
        elif "EVT:PLATFORM:HOME:DONE" in line:
            self.after(0, self._set_platform_homed, True)
        elif "EVT:PLATFORM:HOME:ERROR" in line:
            self.after(0, self._set_platform_homed, False)
        elif "EVT:DEPTH:DONE:" in line:
            m = re.search(r"POS=([\d.]+)", line)
            if m:
                self.after(0, self._update_depth_pos, m.group(1))
        elif "EVT:PLATFORM:DONE:" in line:
            m = re.search(r"POS=([\d.]+)", line)
            if m:
                self.after(0, self._update_platform_pos, m.group(1))
        elif "EVT:DEPTH:LIMIT:TRIGGERED" in line:
            self.after(0, lambda: self.lbl_depth_limit.configure(
                text="TRIGGERED", text_color=COLOR_RED))
        elif "EVT:PLATFORM:LIMIT:TRIGGERED" in line:
            self.after(0, lambda: self.lbl_platform_limit.configure(
                text="TRIGGERED", text_color=COLOR_RED))
        elif "EVT:SYSTEM:READY" in line:
            self.after(0, self._request_status)

    def _on_serial_response(self, line: str):
        self.after(0, self._log_event, f"  ← {line}")

    def _on_connected(self, port: str):
        self.after(0, self._update_connection_ui, True, port)

    def _on_disconnected(self, reason: str):
        self.after(0, self._update_connection_ui, False, reason)

    # ───────────────────────────────────────────────
    #  CONNECTION
    # ───────────────────────────────────────────────

    def _refresh_ports(self):
        ports = SerialManager.list_ports()
        if ports:
            self.port_combo.configure(values=ports)
            self.port_combo.set(ports[0])
        else:
            self.port_combo.configure(values=["No ports found"])
            self.port_combo.set("No ports found")

    def _toggle_connection(self):
        if self.serial.connected:
            self.serial.disconnect()
        else:
            port = self.port_combo.get()
            if not port or port in ("No ports found", "Scanning..."):
                messagebox.showwarning("Connection",
                                       "Please select a valid COM port.")
                return
            self._log_event(f"[CONNECT] Connecting to {port}...")
            if not self.serial.connect(port):
                messagebox.showerror("Connection",
                                     f"Failed to connect to {port}")

    def _update_connection_ui(self, connected: bool, info: str):
        if connected:
            self.lbl_conn_status.configure(
                text=f"● Connected ({info})", text_color=COLOR_GREEN
            )
            self.btn_connect.configure(
                text="Disconnect", fg_color=COLOR_RED, hover_color="#c62828"
            )
            self._log_event(f"[CONNECTED] {info}")
        else:
            self.lbl_conn_status.configure(
                text="● Disconnected", text_color=COLOR_RED
            )
            self.btn_connect.configure(
                text="Connect", fg_color=COLOR_GREEN, hover_color="#00a844"
            )
            self._log_event(f"[DISCONNECTED] {info}")

    # ───────────────────────────────────────────────
    #  HELPERS
    # ───────────────────────────────────────────────

    def _send_async(self, cmd: str, callback=None):
        if not self.serial.connected:
            self._log_event("[ERROR] Not connected")
            return
        self._log_event(f"  → {cmd}")
        self.serial.send_command_async(cmd, callback=callback)

    def _log_event(self, text: str):
        timestamp = time.strftime("%H:%M:%S")
        self.event_log.insert("end", f"[{timestamp}] {text}\n")
        self.event_log.see("end")

    # ───────────────────────────────────────────────
    #  DRILL COMMANDS (fixed: proper callback handling)
    # ───────────────────────────────────────────────

    def _set_drill_speed_preset(self, pct: int):
        self._drill_speed_var.set(pct)
        self.lbl_drill_speed.configure(text=f"{pct}%")
        # Highlight selected button
        for p, btn in self._drill_speed_btns.items():
            btn.configure(fg_color=COLOR_BLUE if p == pct else COLOR_ACCENT)
        # If drill is currently running, update speed live
        if self._drill_is_on:
            self._send_async(f"CMD:DRILL:SPEED:{pct}")

    def _drill_on(self):
        pct = self._drill_speed_var.get()
        cmd = f"CMD:DRILL:ON:{pct}"

        def _on_response(resp):
            if resp and "OK" in resp:
                self.after(0, self._update_drill_status, "ON", "FWD", pct)
            else:
                self.after(0, self._log_event,
                           f"[ERROR] Drill ON failed: {resp}")

        self._send_async(cmd, callback=_on_response)

    def _drill_reverse(self):
        pct = self._drill_speed_var.get()
        cmd = f"CMD:DRILL:REV:{pct}"

        def _on_response(resp):
            if resp and "OK" in resp:
                self.after(0, self._update_drill_status, "ON", "REV", pct)
            else:
                self.after(0, self._log_event,
                           f"[ERROR] Drill REV failed: {resp}")

        self._send_async(cmd, callback=_on_response)

    def _drill_off(self):
        def _on_response(resp):
            if resp and "OK" in resp:
                self.after(0, self._update_drill_status, "OFF", "OFF", 0)
            else:
                self.after(0, self._log_event,
                           f"[ERROR] Drill OFF failed: {resp}")

        self._send_async("CMD:DRILL:OFF", callback=_on_response)

    def _update_drill_status(self, state_str: str, direction: str, speed: int):
        self._drill_is_on = (state_str == "ON")
        self._drill_dir = direction
        if self._drill_is_on:
            self.lbl_drill_status.configure(text="ON", text_color=COLOR_GREEN)
            dir_color = COLOR_ORANGE if direction == "REV" else COLOR_GREEN
            self.lbl_drill_dir.configure(
                text=f"({direction} @ {speed}%)", text_color=dir_color
            )
            self.lbl_drill_current_speed.configure(
                text=f"{speed}%", text_color=COLOR_YELLOW
            )
        else:
            self.lbl_drill_status.configure(text="OFF", text_color=COLOR_RED)
            self.lbl_drill_dir.configure(text="")
            self.lbl_drill_current_speed.configure(
                text="0%", text_color=COLOR_DIMMED
            )

    # ───────────────────────────────────────────────
    #  DEPTH COMMANDS
    #  Positive = DOWN (deeper), Negative = UP (shallower)
    #  Limit switch at positive end
    # ───────────────────────────────────────────────

    def _depth_home(self):
        self._send_async("CMD:DEPTH:HOME")

    def _depth_move_abs(self, val_str: str):
        try:
            mm = float(val_str)
        except ValueError:
            self._log_event("[ERROR] Invalid position value")
            return
        if mm < 0 or mm > MAX_DEPTH_MM:
            self._log_event(
                f"[ERROR] Depth out of range (0 - {MAX_DEPTH_MM} mm)")
            return
        self._send_async(f"CMD:DEPTH:ABS:{mm:.2f}")

    def _depth_move_rel(self, val_str: str):
        try:
            mm = float(val_str)
        except ValueError:
            self._log_event("[ERROR] Invalid delta value")
            return
        self._send_async(f"CMD:DEPTH:REL:{mm:.2f}")

    def _depth_jog_down(self):
        """JOG DOWN = positive direction = drill goes deeper"""
        self._send_async("CMD:DEPTH:JOG:DOWN")

    def _depth_jog_up(self):
        """JOG UP = negative direction = drill retracts"""
        self._send_async("CMD:DEPTH:JOG:UP")

    def _depth_jog_stop(self):
        self._send_async("CMD:DEPTH:JOG:STOP")

    def _depth_set_speed(self, val: float):
        val = max(MIN_SPEED_MM, min(MAX_SPEED_MM, val))
        def _on_response(resp):
            if resp and "OK" in resp:
                self.after(0, lambda: self._depth_ui["speed_display_var"].set(
                    f"{val:.0f} mm/s"))
        self._send_async(f"CMD:DEPTH:SPEED:{val:.1f}", callback=_on_response)

    def _depth_zero(self):
        self._send_async("CMD:DEPTH:ZERO")
        self._depth_ui["pos_var"].set("0.00")

    def _update_depth_pos(self, pos_str: str):
        self._depth_ui["pos_var"].set(pos_str)

    def _set_depth_homed(self, homed: bool):
        self._depth_homed = homed
        self.lbl_depth_homed.configure(
            text="YES" if homed else "NO",
            text_color=COLOR_GREEN if homed else COLOR_RED
        )

    # ───────────────────────────────────────────────
    #  PLATFORM COMMANDS
    #  Positive = extend (DOWN), Negative = retract (UP)
    #  Limit switch at negative end
    # ───────────────────────────────────────────────

    def _platform_home(self):
        self._send_async("CMD:PLATFORM:HOME")

    def _platform_move_abs(self, val_str: str):
        try:
            mm = float(val_str)
        except ValueError:
            self._log_event("[ERROR] Invalid position value")
            return
        if mm < 0 or mm > MAX_PLATFORM_MM:
            self._log_event(
                f"[ERROR] Platform out of range (0 - {MAX_PLATFORM_MM} mm)")
            return
        self._send_async(f"CMD:PLATFORM:ABS:{mm:.2f}")

    def _platform_move_rel(self, val_str: str):
        try:
            mm = float(val_str)
        except ValueError:
            self._log_event("[ERROR] Invalid delta value")
            return
        self._send_async(f"CMD:PLATFORM:REL:{mm:.2f}")

    def _platform_jog_down(self):
        """JOG DOWN = positive direction = platform extends"""
        self._send_async("CMD:PLATFORM:JOG:DOWN")

    def _platform_jog_up(self):
        """JOG UP = negative direction = platform retracts"""
        self._send_async("CMD:PLATFORM:JOG:UP")

    def _platform_jog_stop(self):
        self._send_async("CMD:PLATFORM:JOG:STOP")

    def _platform_set_speed(self, val: float):
        val = max(MIN_SPEED_MM, min(MAX_SPEED_MM, val))
        def _on_response(resp):
            if resp and "OK" in resp:
                self.after(0, lambda: self._platform_ui["speed_display_var"].set(
                    f"{val:.0f} mm/s"))
        self._send_async(f"CMD:PLATFORM:SPEED:{val:.1f}", callback=_on_response)

    def _platform_zero(self):
        self._send_async("CMD:PLATFORM:ZERO")
        self._platform_ui["pos_var"].set("0.00")

    def _update_platform_pos(self, pos_str: str):
        self._platform_ui["pos_var"].set(pos_str)

    def _set_platform_homed(self, homed: bool):
        self._platform_homed = homed
        self.lbl_platform_homed.configure(
            text="YES" if homed else "NO",
            text_color=COLOR_GREEN if homed else COLOR_RED
        )

    # ───────────────────────────────────────────────
    #  SYSTEM COMMANDS
    # ───────────────────────────────────────────────

    def _emergency_stop(self):
        # Send immediately, don't wait for response
        self._send_async("CMD:STOP")
        self._update_drill_status("OFF", "OFF", 0)
        self._stop_sampling()
        self._log_event("⛔ EMERGENCY STOP ACTIVATED")

    def _system_reset(self):
        self._send_async("CMD:RESET")
        self._set_depth_homed(False)
        self._set_platform_homed(False)
        self._update_drill_status("OFF", "OFF", 0)

    def _request_status(self):
        def _parse_status(resp):
            if not resp or "OK" not in resp:
                return
            data = resp.split("OK:")[-1] if "OK:" in resp else ""

            # ── Homed states ──
            if "DEPTH_HOMED=YES" in data:
                self.after(0, self._set_depth_homed, True)
            elif "DEPTH_HOMED=NO" in data:
                self.after(0, self._set_depth_homed, False)

            if "PLAT_HOMED=YES" in data:
                self.after(0, self._set_platform_homed, True)
            elif "PLAT_HOMED=NO" in data:
                self.after(0, self._set_platform_homed, False)

            # ── Positions ──
            m = re.search(r"DEPTH_POS=([\d.]+)", data)
            if m:
                self.after(0, self._update_depth_pos, m.group(1))
            m = re.search(r"PLAT_POS=([\d.]+)", data)
            if m:
                self.after(0, self._update_platform_pos, m.group(1))

            # ── Limit switches ──
            if "LIMIT_DEPTH=ON" in data:
                self.after(0, lambda: self.lbl_depth_limit.configure(
                    text="ON", text_color=COLOR_RED))
            else:
                self.after(0, lambda: self.lbl_depth_limit.configure(
                    text="OFF", text_color=COLOR_DIMMED))

            if "LIMIT_PLAT=ON" in data:
                self.after(0, lambda: self.lbl_platform_limit.configure(
                    text="ON", text_color=COLOR_RED))
            else:
                self.after(0, lambda: self.lbl_platform_limit.configure(
                    text="OFF", text_color=COLOR_DIMMED))

            # ── Drill DC status from STATUS response ──
            # Format: DRILL_DC={STATE=ON,SPEED=75,DIR=FWD}
            drill_match = re.search(
                r"DRILL_DC=\{STATE=(\w+),SPEED=(\d+),DIR=(\w+)\}", data
            )
            if drill_match:
                d_state = drill_match.group(1)
                d_speed = int(drill_match.group(2))
                d_dir = drill_match.group(3)
                self.after(0, self._update_drill_status,
                           d_state, d_dir, d_speed)
                # Sync speed preset selector
                if d_speed in (25, 50, 75, 100):
                    self.after(0, self._set_drill_speed_preset, d_speed)

            # ── Spectro available ──
            if "SPECTRO=VALID" in data or "SPECTRO=NONE" in data:
                self.after(0, lambda: self.lbl_spectro_avail.configure(
                    text="READY", text_color=COLOR_GREEN))

        self._send_async("CMD:STATUS", callback=_parse_status)

    # ───────────────────────────────────────────────
    #  SENSOR COMMANDS
    # ───────────────────────────────────────────────

    def _on_sensor_change(self, choice: str):
        self._stop_sampling()
        self.lbl_sensor_values.configure(text="No data", text_color=COLOR_DIMMED)
        if "NPK" in choice:
            self._draw_npk_chart()
        else:
            self._draw_spectro_chart()

    def _get_sensor_command(self) -> str:
        sel = self.sensor_selector.get()
        if sel == "NPK":
            return "CMD:READ:NPK"
        elif "RAW" in sel:
            return "CMD:READ:SPECTRO:RAW"
        elif "DIAG" in sel:
            return "CMD:READ:SPECTRO:DIAG"
        else:
            return "CMD:READ:SPECTRO"

    def _single_sensor_read(self):
        cmd = self._get_sensor_command()
        self._send_async(cmd, callback=self._handle_sensor_response)

    def _start_sampling(self):
        if self._sensor_polling:
            return
        self._sensor_polling = True
        self.btn_sample.configure(state="disabled")
        self.btn_sample_stop.configure(state="normal")
        self._log_event("[SENSOR] Continuous sampling started")
        self._poll_sensor()

    def _stop_sampling(self):
        self._sensor_polling = False
        self.btn_sample.configure(state="normal")
        self.btn_sample_stop.configure(state="disabled")
        if self._sensor_poll_job:
            self.after_cancel(self._sensor_poll_job)
            self._sensor_poll_job = None

    def _poll_sensor(self):
        if not self._sensor_polling:
            return
        cmd = self._get_sensor_command()
        self._send_async(cmd, callback=self._handle_sensor_response)
        self._sensor_poll_job = self.after(
            SENSOR_POLL_INTERVAL_MS, self._poll_sensor
        )

    def _handle_sensor_response(self, resp: str | None):
        if not resp:
            self.after(0, lambda: self.lbl_sensor_values.configure(
                text="Timeout - no response", text_color=COLOR_RED
            ))
            return

        sel = self.sensor_selector.get()
        if sel == "NPK":
            self._parse_npk_response(resp)
        elif "RAW" in sel:
            self._parse_spectro_raw_response(resp)
        elif "DIAG" in sel:
            self._parse_spectro_diag_response(resp)
        else:
            self._parse_spectro_ndvi_response(resp)

    def _parse_npk_response(self, resp: str):
        m_n = re.search(r"N=(\d+)", resp)
        m_p = re.search(r"P=(\d+)", resp)
        m_k = re.search(r"K=(\d+)", resp)

        if m_n:
            self._npk_data["N"] = int(m_n.group(1))
        if m_p:
            self._npk_data["P"] = int(m_p.group(1))
        if m_k:
            self._npk_data["K"] = int(m_k.group(1))

        text = (f"N = {self._npk_data['N']} mg/kg   |   "
                f"P = {self._npk_data['P']} mg/kg   |   "
                f"K = {self._npk_data['K']} mg/kg")
        color = COLOR_GREEN if "OK" in resp else COLOR_YELLOW

        self.after(0, lambda: self.lbl_sensor_values.configure(
            text=text, text_color=color))
        self.after(0, self._draw_npk_chart)

    def _parse_spectro_ndvi_response(self, resp: str):
        m_ndvi = re.search(r"NDVI=([-\d.]+)", resp)
        m_re = re.search(r"RE_NDVI=([-\d.]+)", resp)
        m_chl = re.search(r"CHL=([-\d.]+)", resp)

        ndvi = float(m_ndvi.group(1)) if m_ndvi else 0.0
        re_ndvi = float(m_re.group(1)) if m_re else 0.0
        chl = float(m_chl.group(1)) if m_chl else 0.0

        text = (f"NDVI = {ndvi:.3f}   |   "
                f"RE-NDVI = {re_ndvi:.3f}   |   "
                f"CHL Index = {chl:.3f}")
        self.after(0, lambda: self.lbl_sensor_values.configure(
            text=text, text_color=COLOR_GREEN))

        def _draw():
            self._sensor_ax.clear()
            self._style_axis()
            names = ["NDVI", "RE-NDVI", "CHL"]
            vals = [ndvi, re_ndvi, chl]
            colors = [COLOR_GREEN, COLOR_BLUE, COLOR_YELLOW]
            bars = self._sensor_ax.bar(names, vals, color=colors, width=0.5,
                                       edgecolor="white", linewidth=0.5)
            for bar, v in zip(bars, vals):
                self._sensor_ax.text(
                    bar.get_x() + bar.get_width() / 2,
                    bar.get_height() + 0.02,
                    f"{v:.3f}", ha="center", va="bottom",
                    color="white", fontsize=11
                )
            self._sensor_ax.set_ylabel("Index Value", color="white")
            self._sensor_ax.set_title("Vegetation Indices", color="white",
                                      fontsize=14)
            min_val = min(vals) if vals else 0
            max_val = max(vals) if vals else 1
            self._sensor_ax.set_ylim(min(0, min_val - 0.1), max_val + 0.2)
            self._sensor_fig.tight_layout()
            self._sensor_canvas.draw()

        self.after(0, _draw)

    def _parse_spectro_raw_response(self, resp: str):
        values = []
        for wl in SPECTRO_WAVELENGTHS:
            m = re.search(rf"{wl}=([\d.]+)", resp)
            val = float(m.group(1)) if m else 0.0
            self._spectro_data[wl] = val
            values.append(val)

        text = "  |  ".join(
            f"{wl}nm: {v:.1f}" for wl, v in zip(SPECTRO_WAVELENGTHS, values)
        )
        display = text[:200] + "..." if len(text) > 200 else text
        self.after(0, lambda: self.lbl_sensor_values.configure(
            text=display, text_color=COLOR_GREEN))
        self.after(0, self._draw_spectro_chart)

    def _parse_spectro_diag_response(self, resp: str):
        diag_match = re.search(r"DIAG=(\w+)", resp)
        diag = diag_match.group(1) if diag_match else "UNKNOWN"

        m_red = re.search(r"RED=([\d.]+)", resp)
        m_nir = re.search(r"NIR=([\d.]+)", resp)
        m_grn = re.search(r"GRN=([\d.]+)", resp)
        m_ratio = re.search(r"NIR_RED=([\d.]+)", resp)

        red = float(m_red.group(1)) if m_red else 0
        nir = float(m_nir.group(1)) if m_nir else 0
        grn = float(m_grn.group(1)) if m_grn else 0
        ratio = float(m_ratio.group(1)) if m_ratio else 0

        diag_colors = {
            "VEGETATION": COLOR_GREEN,
            "INORGANIC": COLOR_ORANGE,
            "LOW_SIGNAL": COLOR_DIMMED,
            "SATURATED": COLOR_RED,
            "AMBIGUOUS": COLOR_YELLOW
        }
        d_color = diag_colors.get(diag, COLOR_WHITE)

        text = (f"Diagnosis: {diag}   |   RED={red:.1f}  NIR={nir:.1f}  "
                f"GRN={grn:.1f}  NIR/RED={ratio:.2f}")
        self.after(0, lambda: self.lbl_sensor_values.configure(
            text=text, text_color=d_color))

        def _draw():
            self._sensor_ax.clear()
            self._style_axis()
            names = ["RED\n645nm", "NIR\n860nm", "GREEN\n535nm"]
            vals = [red, nir, grn]
            colors = [COLOR_RED, "#8B0000", COLOR_GREEN]
            bars = self._sensor_ax.bar(names, vals, color=colors, width=0.5,
                                       edgecolor="white", linewidth=0.5)
            for bar, v in zip(bars, vals):
                self._sensor_ax.text(
                    bar.get_x() + bar.get_width() / 2, bar.get_height(),
                    f"{v:.1f}", ha="center", va="bottom",
                    color="white", fontsize=11
                )
            self._sensor_ax.set_ylabel("Calibrated Value", color="white")
            self._sensor_ax.set_title(
                f"Diagnostic: {diag}", color=d_color,
                fontsize=14, fontweight="bold"
            )
            self._sensor_fig.tight_layout()
            self._sensor_canvas.draw()

        self.after(0, _draw)

    # ───────────────────────────────────────────────
    #  CHART DRAWING
    # ───────────────────────────────────────────────

    def _style_axis(self):
        self._sensor_ax.set_facecolor("#1e1e1e")
        self._sensor_ax.tick_params(colors="white", labelsize=9)
        for spine in self._sensor_ax.spines.values():
            spine.set_color("#555555")

    def _draw_npk_chart(self):
        self._sensor_ax.clear()
        self._style_axis()

        names = ["Nitrogen (N)", "Phosphorus (P)", "Potassium (K)"]
        vals = [self._npk_data["N"], self._npk_data["P"], self._npk_data["K"]]
        colors = ["#4CAF50", "#FF9800", "#9C27B0"]

        bars = self._sensor_ax.bar(names, vals, color=colors, width=0.5,
                                   edgecolor="white", linewidth=0.5)

        for bar, v in zip(bars, vals):
            self._sensor_ax.text(
                bar.get_x() + bar.get_width() / 2, bar.get_height() + 0.5,
                f"{v} mg/kg", ha="center", va="bottom",
                color="white", fontsize=12, fontweight="bold"
            )

        self._sensor_ax.set_ylabel("Concentration (mg/kg)", color="white",
                                   fontsize=11)
        self._sensor_ax.set_title("NPK Soil Analysis", color="white",
                                  fontsize=14, fontweight="bold")

        max_val = max(vals) if max(vals) > 0 else 10
        self._sensor_ax.set_ylim(0, max_val * 1.3)
        self._sensor_ax.yaxis.set_major_locator(ticker.MaxNLocator(integer=True))

        self._sensor_fig.tight_layout()
        self._sensor_canvas.draw()

    def _draw_spectro_chart(self):
        self._sensor_ax.clear()
        self._style_axis()

        wavelengths = SPECTRO_WAVELENGTHS
        values = [self._spectro_data[wl] for wl in wavelengths]

        # Color mapping: approximate visible spectrum + NIR
        bar_colors = []
        for wl in wavelengths:
            if wl <= 430:
                bar_colors.append("#7B2FBE")    # Violet
            elif wl <= 470:
                bar_colors.append("#2962FF")    # Blue
            elif wl <= 500:
                bar_colors.append("#00B0FF")    # Cyan
            elif wl <= 550:
                bar_colors.append("#00C853")    # Green
            elif wl <= 590:
                bar_colors.append("#FFD600")    # Yellow
            elif wl <= 630:
                bar_colors.append("#FF6D00")    # Orange
            elif wl <= 700:
                bar_colors.append("#FF1744")    # Red
            elif wl <= 750:
                bar_colors.append("#D50000")    # Deep Red
            else:
                bar_colors.append("#880E4F")    # NIR (dark magenta)

        wl_labels = [str(wl) for wl in wavelengths]

        bars = self._sensor_ax.bar(
            wl_labels, values, color=bar_colors,
            width=0.8, edgecolor="white", linewidth=0.3
        )

        # Value labels on top (only if significant)
        max_val = max(values) if values and max(values) > 0 else 1
        for bar, v in zip(bars, values):
            if v > max_val * 0.05:
                self._sensor_ax.text(
                    bar.get_x() + bar.get_width() / 2, bar.get_height(),
                    f"{v:.0f}", ha="center", va="bottom",
                    color="white", fontsize=7, rotation=45
                )

        self._sensor_ax.set_xlabel("Wavelength (nm)", color="white",
                                   fontsize=11)
        self._sensor_ax.set_ylabel("Calibrated Value", color="white",
                                   fontsize=11)
        self._sensor_ax.set_title(
            "AS7265X Spectral Response (18 Channels)",
            color="white", fontsize=14, fontweight="bold"
        )
        self._sensor_ax.tick_params(axis="x", rotation=45, labelsize=8)
        self._sensor_ax.set_ylim(0, max_val * 1.2 if max_val > 0 else 10)

        # Region shading
        self._sensor_ax.axvspan(-0.5, 5.5, alpha=0.05, color="blue")
        self._sensor_ax.axvspan(5.5, 11.5, alpha=0.05, color="green")
        self._sensor_ax.axvspan(11.5, 17.5, alpha=0.05, color="red")

        # Region labels
        y_top = max_val * 1.12 if max_val > 0 else 9
        self._sensor_ax.text(2.5, y_top, "UV-VIS", ha="center",
                             color="#90CAF9", fontsize=9, fontstyle="italic")
        self._sensor_ax.text(8.5, y_top, "VIS-NIR", ha="center",
                             color="#A5D6A7", fontsize=9, fontstyle="italic")
        self._sensor_ax.text(14.5, y_top, "NIR", ha="center",
                             color="#EF9A9A", fontsize=9, fontstyle="italic")

        self._sensor_fig.tight_layout()
        self._sensor_canvas.draw()

    # ───────────────────────────────────────────────
    #  CLEANUP
    # ───────────────────────────────────────────────

    def _on_close(self):
        self._stop_sampling()
        self.serial._running = False
        self.serial.disconnect()
        self.destroy()


# ═══════════════════════════════════════════════════════════════
#  ENTRY POINT
# ═══════════════════════════════════════════════════════════════

if __name__ == "__main__":
    app = ChaskaApp()
    app.mainloop()