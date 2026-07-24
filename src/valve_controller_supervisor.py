# -*- coding: utf-8 -*-
"""
Two-Valve Temperature and Flow Controller
=========================================

This application controls a cooling / fluid system with two mutually exclusive valves:

1. SMALL valve
   - Controlled by Tinkerforge Industrial Analog Out v2
   - Output signal: 4–20 mA
   - Used for fine control at low and medium cooling demand

2. BIG valve
   - Controlled by Tinkerforge Performance DC / DC v2 Bricklet
   - Used for high cooling demand and all safety actions

Main control concept
--------------------
The PID controller calculates a total command value between 0% and 100%.
This value is internally called "total_cmd".

AUTO mode:
    - For total_cmd <= THRESH_SMALL_TO_BIG:
        SMALL valve is active, BIG valve is closed.

    - For total_cmd > THRESH_SMALL_TO_BIG:
        SMALL valve is closed, BIG valve is active.

Hysteresis:
    - Switch from SMALL to BIG at THRESH_SMALL_TO_BIG.
    - Switch back from BIG to SMALL only when total_cmd <= THRESH_BIG_TO_SMALL.
    - This avoids fast switching around the 90% boundary.

Manual mode:
    - Only one valve can be active at a time.
    - Control SMALL automatically closes BIG.
    - Control BIG automatically closes SMALL.

Flow calibration:
    - The Hall sensor / counter calibration factor K depends on the active valve.
    - Default K for SMALL valve: K_PULSES_PER_L_SMALL = 1650 pulses/L
    - Default K for BIG valve:   K_PULSES_PER_L_BIG   = 2050 pulses/L
    - The GUI contains only one editable K field.
    - When the active valve changes, the displayed K value changes automatically.
    - If the user edits the K field, the edited value is stored for the currently active valve.

Safety:
    - If a thermocouple is invalid/disconnected or a safety temperature limit is exceeded:
        SMALL valve = 0%
        BIG valve   = 100%

The software also provides:
    - live plotting of inlet, surface and outlet temperatures,
    - live plotting of small and big valve percentages,
    - volumetric and mass flow estimation,
    - CSV logging with active K value,
    - safe shutdown of both outputs on exit.
"""


import time
from collections import deque
import csv
import tkinter as tk
from tkinter import ttk, messagebox, filedialog

from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.lines import Line2D

# ---- Tinkerforge imports ----
from tinkerforge.ip_connection import IPConnection
from tinkerforge.bricklet_thermocouple_v2 import BrickletThermocoupleV2
from tinkerforge.bricklet_industrial_analog_out_v2 import BrickletIndustrialAnalogOutV2

# BIG valve (prefer Performance DC, then DC v2)
DCClass = None
PERF_DC = False
try:
    from tinkerforge.bricklet_performance_dc import BrickletPerformanceDC as DCClass
    PERF_DC = True
except Exception:
    try:
        from tinkerforge.bricklet_dc_v2 import BrickletDCV2 as DCClass
        PERF_DC = False
    except Exception:
        DCClass = None

# Industrial Counter (optional)
ICClass = None
IC_IS_V2 = False
try:
    from tinkerforge.bricklet_industrial_counter_v2 import BrickletIndustrialCounterV2 as ICClass
    IC_IS_V2 = True
except Exception:
    try:
        from tinkerforge.bricklet_industrial_counter import BrickletIndustrialCounter as ICClass
        IC_IS_V2 = False
    except Exception:
        ICClass = None


# ===================== CONFIG =====================
HOST = "localhost"
PORT = 4223

# ---- UIDs ----
UID_TC_INLET   = "2eGk"
UID_TC_SURFACE = "2eZX"
UID_TC_OUTLET  = "2eGm"

UID_BIG_DC     = "Z3G"     # BIG valve
UID_SMALL_AO   = "2dDe"    # SMALL valve (Analog Out 4–20 mA)
UID_COUNTER    = "VvR"

COUNTER_CHANNEL = 0

# ---- Target & Safety ----
TARGET_C_DEFAULT   = 60.0
TARGET_TOL_DEFAULT = 2.0
SAFE_MIN_C = 10.0
SAFE_MAX_DEFAULT_C = 90.0

# ---- Plot / loop ----
SANE_MIN_C = -20.0
SANE_MAX_C = 200.0
PLOT_SECONDS  = 300
POLL_PERIOD_S = 0.5
LEFT_PAD_S, RIGHT_PAD_S = 3.0, 3.0

# ---- BIG valve (DC) ----
PWM_FREQ_HZ    = 450
DRIVE_MODE     = "DRIVE_BRAKE"   # "DRIVE_BRAKE" or "DRIVE_COAST"
ACCEL          = 8000
DECEL          = 8000
BIG_VALVE_POLARITY = +1
SIMULATE_BIG_IF_MISSING = True

# BIG valve dead-zone mapping
BIG_DEAD_OPEN_START_DEVICE_PERCENT = 38.0
BIG_DEVICE_MAX_PERCENT = 100.0
BIG_EFF_BREAK = 60.0
BIG_DEV_SHARE_FIRST = 0.40

# ---- SMALL valve (AO 4–20mA) ----
ANALOG_MIN_MA = 4.0
ANALOG_MAX_MA = 20.0
SMALL_REVERSE_ACTING = False
AO_KEEPALIVE_S = 3.0

# SMALL valve dead-zone mapping
SMALL_DEAD_OPEN_START_DEVICE_PERCENT = 60.0
SMALL_DEVICE_MAX_PERCENT = 100.0
SMALL_EFF_BREAK = 60.0
SMALL_DEV_SHARE_FIRST = 0.40

# ---- AUTO staging / hysteresis ----
# These values can be adjusted before running the program.
# رفتن از شیر کوچک به شیر بزرگ
THRESH_SMALL_TO_BIG = 90.0

# برگشت از شیر بزرگ به شیر کوچک
# این عدد روی total_cmd خروجی PID اعمال می‌شود، نه روی بازشدگی فیزیکی شیر بزرگ/کوچک.
THRESH_BIG_TO_SMALL = 10.0

# وقتی BIG فعال می‌شود، از این درصد شروع کند.
AUTO_BIG_START_PERCENT = 30.0

# برای سیستم فعلی بهتر است False باشد؛ چون هر دو شیر همزمان نباید باز باشند.
ALLOW_BOTH_VALVES_OPEN = False

# ---- UI / control ----
STEP_PERCENT = 1
UPPER_LIMIT_COLOR = 'orange'
LOWER_LIMIT_COLOR = 'green'

# ---- PID defaults ----
PID_KP_DEFAULT = 4.0
PID_KI_DEFAULT = 0.2
PID_KD_DEFAULT = 6.0
PID_D_TAU_S    = 1.0
PID_OUT_MIN    = 0.0
PID_OUT_MAX    = 100.0

# ---- Flow ----
# Default Hall sensor calibration factors. The active value is selected automatically
# depending on which valve is currently active. The user can still edit the value
# through the single K field in the GUI.
K_PULSES_PER_L_DEFAULT = 2520
K_PULSES_PER_L_SMALL = 1650
K_PULSES_PER_L_BIG = 2050
LOWFLOW_MIN_PULSES = 2
LOWFLOW_WINDOW_MAX_S = 3.0

CSV_HEADER = [
    "date",
    "time",
    "inlet_c",
    "surface_c",
    "outlet_c",
    "delta_s_in",
    "delta_s_out",
    "target_c",
    "tolerance_c",
    "upper_limit_c",
    "lower_limit_c",
    "total_command_percent",
    "small_valve_percent",
    "big_valve_percent",
    "mode",
    "active_k_pulses_per_l",
    "volumetric_flow_lpm",
    "mass_flow_kg_s"
]


class PIDController:
    def __init__(self, kp, ki, kd, tau, out_min=0.0, out_max=100.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.tau = max(1e-6, tau)
        self.out_min = out_min
        self.out_max = out_max

        self.int_e = 0.0
        self.d_meas_filt = 0.0
        self.prev_meas = None
        self.prev_out = 0.0

    def reset(self):
        self.int_e = 0.0
        self.d_meas_filt = 0.0
        self.prev_meas = None
        self.prev_out = 0.0

    def update(self, surface_c, target_c, dt):
        if dt <= 0:
            return self.prev_out

        e = (surface_c - target_c) if (surface_c == surface_c and target_c == target_c) else 0.0

        if self.prev_meas is None or not (surface_c == surface_c):
            d_meas = 0.0
        else:
            d_meas = (surface_c - self.prev_meas) / dt

        alpha = dt / (self.tau + dt)
        self.d_meas_filt = (1 - alpha) * self.d_meas_filt + alpha * d_meas

        p = self.kp * e
        int_candidate = self.int_e + self.ki * e * dt
        d = - self.kd * self.d_meas_filt

        u_unsat = p + int_candidate + d
        u_sat = max(self.out_min, min(self.out_max, u_unsat))

        if self.ki > 0:
            if u_unsat != u_sat:
                if (u_unsat > u_sat and e < 0) or (u_unsat < u_sat and e > 0):
                    self.int_e = int_candidate
            else:
                self.int_e = int_candidate

        self.prev_meas = surface_c if (surface_c == surface_c) else self.prev_meas
        self.prev_out = u_sat
        return u_sat

    def match_output(self, surface_c, target_c, current_output):
        e = (surface_c - target_c) if (surface_c == surface_c and target_c == target_c) else 0.0
        p = self.kp * e
        d = - self.kd * self.d_meas_filt
        if self.ki > 0:
            self.int_e = max(self.out_min, min(self.out_max, current_output - p - d))
        else:
            self.int_e = 0.0
        self.prev_out = current_output
        self.prev_meas = surface_c


class ValveControllerApp:
    def __init__(self, root):
        self.root = root
        root.title("Valve Controller — BIG + SMALL hysteresis")

        # ---- Connect ----
        self.ipcon = IPConnection()
        try:
            self.ipcon.connect(HOST, PORT)
        except Exception as e:
            print("IPConnection connect failed:", e)
        time.sleep(0.2)

        # ---- Thermocouples ----
        self.tc_in = BrickletThermocoupleV2(UID_TC_INLET, self.ipcon)
        self.tc_surface = BrickletThermocoupleV2(UID_TC_SURFACE, self.ipcon)
        self.tc_out = BrickletThermocoupleV2(UID_TC_OUTLET, self.ipcon)

        # ---- BIG valve (DC) ----
        self.big_dc_ok = False
        self.big_dc = None
        self.last_big_keepalive = 0.0
        if DCClass is not None:
            try:
                self.big_dc = DCClass(UID_BIG_DC, self.ipcon)
                try:
                    if hasattr(self.big_dc, 'set_pwm_frequency'):
                        self.big_dc.set_pwm_frequency(PWM_FREQ_HZ)
                except Exception:
                    pass
                try:
                    if PERF_DC and hasattr(self.big_dc, 'set_drive_mode'):
                        dm = getattr(self.big_dc, f"DRIVE_MODE_{DRIVE_MODE}", None)
                        if dm is None:
                            dm = getattr(type(self.big_dc), f"DRIVE_MODE_{DRIVE_MODE}", 0)
                        self.big_dc.set_drive_mode(dm)
                except Exception:
                    pass
                try:
                    if PERF_DC and hasattr(self.big_dc, 'set_motion'):
                        self.big_dc.set_motion(4096, 4096)
                    else:
                        if hasattr(self.big_dc, 'set_acceleration'):
                            self.big_dc.set_acceleration(ACCEL)
                        if hasattr(self.big_dc, 'set_deceleration'):
                            self.big_dc.set_deceleration(DECEL)
                except Exception:
                    pass
                self._big_enable_safe()
                self.big_dc_ok = True
                print("[INFO] BIG valve DC detected")
            except Exception as e:
                print("[WARN] BIG valve init failed:", e)

        self.big_simulating = (not self.big_dc_ok) and SIMULATE_BIG_IF_MISSING

        # ---- SMALL valve (AO) ----
        self.small_ao_ok = False
        self.small_ao = None
        self.last_small_keepalive = 0.0
        try:
            self.small_ao = BrickletIndustrialAnalogOutV2(UID_SMALL_AO, self.ipcon)
            try:
                self.small_ao.set_configuration(
                    BrickletIndustrialAnalogOutV2.VOLTAGE_RANGE_0_TO_10V,
                    BrickletIndustrialAnalogOutV2.CURRENT_RANGE_4_TO_20MA
                )
            except Exception:
                pass

            try:
                self.small_ao.set_current(int(round(ANALOG_MIN_MA * 1000.0)))
            except Exception:
                pass
            try:
                self.small_ao.set_enabled(False)
            except Exception:
                pass

            self.small_ao_ok = True
            print("[INFO] SMALL valve AO detected")
        except Exception as e:
            print("[WARN] SMALL valve init failed:", e)

        # ---- Counter ----
        self.ic_ok = False
        self.ic = None
        self.counter_channel = COUNTER_CHANNEL
        if ICClass is not None and UID_COUNTER:
            try:
                self.ic = ICClass(UID_COUNTER, self.ipcon)
                try:
                    if IC_IS_V2:
                        if hasattr(self.ic, "set_counter_active"):
                            self.ic.set_counter_active(self.counter_channel, True)
                    else:
                        ch = getattr(self.ic, f"CHANNEL_{self.counter_channel}", getattr(self.ic, "CHANNEL_0", 0))
                        cm = getattr(self.ic, "COUNT_EDGE_RISING", 0)
                        cd = getattr(self.ic, "COUNT_DIRECTION_UP", 0)
                        ps = getattr(self.ic, "DUTY_CYCLE_PRESCALER_512", 0)
                        it = (getattr(self.ic, "FREQUENCY_INTEGRATION_TIME_32768_MS", None)
                              or getattr(self.ic, "FREQUENCY_INTEGRATION_TIME_8192_MS", 0))
                        if hasattr(self.ic, "set_counter_configuration"):
                            self.ic.set_counter_configuration(ch, cm, cd, ps, it)
                        if hasattr(self.ic, "set_counter_active"):
                            self.ic.set_counter_active(self.counter_channel, True)
                except Exception:
                    pass
                self.ic_ok = True
                print("[INFO] Industrial Counter detected")
            except Exception as e:
                print("[WARN] Counter init failed:", e)
        else:
            print("[WARN] Industrial Counter missing")

        # ---- State ----
        self.auto_mode = tk.BooleanVar(value=True)
        self.auto_stage = "SMALL"

        # total command from PID / AUTO staging
        self.current_total_percent = 0

        # actual per-valve effective percentages
        self.current_small_percent = 0
        self.current_big_percent = 0

        # actual per-valve device percentages
        self.current_small_device_percent = 0
        self.current_big_device_percent = 0

        self.running = True

        # ---- ACTIVE control values ----
        self.active_target_c = float(TARGET_C_DEFAULT)
        self.active_tol_c = float(TARGET_TOL_DEFAULT)
        self.active_safe_max_c = float(SAFE_MAX_DEFAULT_C)

        # ---- UI variables ----
        self.target_entry_str = tk.StringVar(value=f"{TARGET_C_DEFAULT:g}")
        self.tol_entry_str    = tk.StringVar(value=f"{TARGET_TOL_DEFAULT:g}")
        self.safe_entry_str   = tk.StringVar(value=f"{SAFE_MAX_DEFAULT_C:g}")

        self.manual_small_entry_str = tk.StringVar(value="0")
        self.manual_big_entry_str   = tk.StringVar(value="0")

        self.kp_entry_str = tk.StringVar(value=str(PID_KP_DEFAULT))
        self.ki_entry_str = tk.StringVar(value=str(PID_KI_DEFAULT))
        self.kd_entry_str = tk.StringVar(value=str(PID_KD_DEFAULT))

        self.pid = PIDController(
            PID_KP_DEFAULT,
            PID_KI_DEFAULT,
            PID_KD_DEFAULT,
            PID_D_TAU_S,
            PID_OUT_MIN,
            PID_OUT_MAX
        )

        # ---- Flow ----
# Default Hall sensor calibration factors. The active value is selected automatically
# depending on which valve is currently active. The user can still edit the value
# through the single K field in the GUI.
        self.prev_count = None
        self.prev_count_time = None
        self.last_mdot_kg_s = float('nan')
        self.last_q_lpm = float('nan')
        self.last_f_hz = float('nan')
        self.acc_pulses = 0
        self.acc_start_time = None
        self.k_pulses_per_l = tk.DoubleVar(value=K_PULSES_PER_L_SMALL)
        self.k_small_current = float(K_PULSES_PER_L_SMALL)
        self.k_big_current = float(K_PULSES_PER_L_BIG)
        self.k_display_valve = "SMALL"

        # ---- CSV ----
        self.csv_log_path = None
        self.csv_log_enabled = False
        self.csv_log_interval_s = 5.0
        self.csv_log_next_time = None

        # ---- UI ----
        self._build_ui()
        self._update_csv_status()

        # ---- Plot buffers ----
        n = int(PLOT_SECONDS / POLL_PERIOD_S) + 5
        self.ts_buf = deque(maxlen=n)
        self.t_in_buf = deque(maxlen=n)
        self.t_surf_buf = deque(maxlen=n)
        self.t_out_buf = deque(maxlen=n)

        # total command still exists for CSV/logging, but not plotted
        self.total_cmd_buf = deque(maxlen=n)
        self.small_buf = deque(maxlen=n)
        self.big_buf = deque(maxlen=n)
        self.t_wall_buf = deque(maxlen=n)

        self.band_segments = []
        self.current_band = None

        self.last_t0 = time.time()
        self._init_first_band()

        self._loop()

    # =========================================================
    # UI
    # =========================================================
    def _build_ui(self):
        top = ttk.Frame(self.root, padding=10)
        top.pack(fill="both", expand=True)

        left = ttk.Frame(top)
        left.pack(side="left", fill="y")

        # ---------------- Manual block ----------------
        manual_box = ttk.LabelFrame(left, text="MANUAL VALVE CONTROL")
        manual_box.pack(fill="x", pady=(0, 10))

        info_lbl = ttk.Label(
            manual_box,
            text="Only one valve can be active at a time.",
            foreground="#555"
        )
        info_lbl.grid(row=0, column=0, columnspan=3, sticky="w", pady=(0, 8))

        ttk.Label(manual_box, text="Small valve (%)").grid(row=1, column=0, sticky="w", pady=2)
        ttk.Entry(manual_box, width=7, textvariable=self.manual_small_entry_str).grid(row=1, column=1, padx=(6, 4))
        tk.Button(
            manual_box, text="Control SMALL", command=self._btn_control_small_manual,
            bg="#dfefff", fg="black", activebackground="#c8defa"
        ).grid(row=1, column=2, padx=(0, 8), sticky="ew")

        ttk.Label(manual_box, text="Big valve (%)").grid(row=2, column=0, sticky="w", pady=2)
        ttk.Entry(manual_box, width=7, textvariable=self.manual_big_entry_str).grid(row=2, column=1, padx=(6, 4))
        tk.Button(
            manual_box, text="Control BIG", command=self._btn_control_big_manual,
            bg="#ffe8d6", fg="black", activebackground="#ffd3ad"
        ).grid(row=2, column=2, padx=(0, 8), sticky="ew")

        # visual separator so nobody confuses sections
        ttk.Separator(left, orient="horizontal").pack(fill="x", pady=(6, 10))

        # ---------------- Settings block ----------------
        settings = ttk.Frame(left)
        settings.pack(fill="x", pady=(0, 8))

        ttk.Label(settings, text="Target (°C)").grid(row=0, column=0, sticky="w")
        self.entry_target = ttk.Entry(settings, width=7, textvariable=self.target_entry_str)
        self.entry_target.grid(row=0, column=1, padx=(6, 12))

        ttk.Label(settings, text="Tolerance ±°C").grid(row=0, column=2, sticky="w")
        self.entry_tol = ttk.Entry(settings, width=7, textvariable=self.tol_entry_str)
        self.entry_tol.grid(row=0, column=3, padx=(6, 12))

        ttk.Label(settings, text="Safe max (°C)").grid(row=0, column=4, sticky="w")
        self.entry_safe = ttk.Entry(settings, width=7, textvariable=self.safe_entry_str)
        self.entry_safe.grid(row=0, column=5, padx=(6, 12))

        # ---------------- PID block ----------------
        pidf = ttk.LabelFrame(left, text="Control")
        pidf.pack(fill="x", pady=(6, 8))

        ttk.Label(pidf, text="Kp").grid(row=0, column=0, sticky="w")
        self.entry_kp = ttk.Entry(pidf, width=7, textvariable=self.kp_entry_str)
        self.entry_kp.grid(row=0, column=1, padx=(6, 12))

        ttk.Label(pidf, text="Ki").grid(row=0, column=2, sticky="w")
        self.entry_ki = ttk.Entry(pidf, width=7, textvariable=self.ki_entry_str)
        self.entry_ki.grid(row=0, column=3, padx=(6, 12))

        ttk.Label(pidf, text="Kd").grid(row=0, column=4, sticky="w")
        self.entry_kd = ttk.Entry(pidf, width=7, textvariable=self.kd_entry_str)
        self.entry_kd.grid(row=0, column=5, padx=(6, 12))

        # ---------------- Flow block ----------------
        flowf = ttk.LabelFrame(left, text="Flow / Mass (Industrial Counter)")
        flowf.pack(fill="x", pady=(6, 8))

        tk.Button(
            flowf, text="Reset Flow", command=self._btn_flow_reset,
            bg="#eee", fg="black", activebackground="#ddd"
        ).grid(row=0, column=0, padx=(0, 8))

        ttk.Label(flowf, text="K active (pulses/L)").grid(row=0, column=1, sticky="w")
        self.entry_k = ttk.Entry(flowf, width=8, textvariable=self.k_pulses_per_l)
        self.entry_k.grid(row=0, column=2, padx=(6, 8))

        self.lbl_mflow = ttk.Label(flowf, text="Mass flow: -- kg/s")
        self.lbl_qflow = ttk.Label(flowf, text="Volumetric flow: -- L/min")
        self.lbl_freq = ttk.Label(flowf, text="Pulse freq: -- Hz")
        self.lbl_k_active = ttk.Label(flowf, text="K: SMALL = 1650 pulses/L")
        self.lbl_mflow.grid(row=1, column=0, columnspan=3, sticky="w", pady=(6, 0))
        self.lbl_qflow.grid(row=2, column=0, columnspan=3, sticky="w")
        self.lbl_freq.grid(row=3, column=0, columnspan=3, sticky="w")
        self.lbl_k_active.grid(row=4, column=0, columnspan=3, sticky="w")

        ttk.Button(left, text="Apply (Target / PID / Safe)", command=self._apply_all).pack(fill="x", pady=(6, 8))

        # ---------------- Open/Close buttons ----------------
        btns1 = ttk.Frame(left)
        btns1.pack(fill="x", pady=4)
        tk.Button(
            btns1, text="Open BIG (100%)", command=self._btn_open_big,
            bg="green", fg="black", activebackground="#0c0"
        ).pack(side="left", expand=True, fill="x", padx=(0, 4))
        tk.Button(
            btns1, text="Close BOTH", command=self._btn_close_both,
            bg="red", fg="black", activebackground="#c00"
        ).pack(side="left", expand=True, fill="x", padx=(4, 0))

        # ---------------- AUTO/MANUAL ----------------
        btns2 = ttk.Frame(left)
        btns2.pack(fill="x", pady=4)
        tk.Button(
            btns2, text="Switch to AUTO", command=self._btn_auto,
            bg="lightblue", fg="black", activebackground="#39f"
        ).pack(side="left", expand=True, fill="x", padx=(0, 4))
        tk.Button(
            btns2, text="Switch to MANUAL", command=self._btn_manual,
            bg="#eee", fg="black", activebackground="#ddd"
        ).pack(side="left", expand=True, fill="x", padx=(4, 0))

        # ---------------- Save / Exit ----------------
        tk.Button(left, text="Save chart…", command=self._save_chart).pack(fill="x", pady=(6, 0))
        tk.Button(
            left, text="Save CSV & start log", command=self._save_csv,
            bg="#eef", fg="black", activebackground="#dde"
        ).pack(fill="x", pady=(6, 0))
        tk.Button(
            left, text="Pause / Resume CSV Log", command=self._btn_toggle_csv_log,
            bg="#eee", fg="black", activebackground="#ddd"
        ).pack(fill="x", pady=(6, 0))
        tk.Button(
            left, text="Exit", command=self._on_exit,
            bg="brown", fg="black", activebackground="#8b4513"
        ).pack(fill="x", pady=(12, 0))

        # ---------------- Labels ----------------
        self.lbl_t_surf = ttk.Label(left, text="Surface: --.- °C")
        self.lbl_t_in   = ttk.Label(left, text="Inlet:   --.- °C")
        self.lbl_t_out  = ttk.Label(left, text="Outlet:  --.- °C")
        self.lbl_dt_in  = ttk.Label(left, text="ΔT(S-In): --.- °C")
        self.lbl_dt_out = ttk.Label(left, text="ΔT(S-Out): --.- °C")
        self.lbl_total  = ttk.Label(left, text="Total command: 0 %")
        self.lbl_small  = ttk.Label(left, text="Small valve: 0 %")
        self.lbl_big    = ttk.Label(left, text="Big valve: 0 %")
        self.lbl_mode   = ttk.Label(left, text="Mode: AUTO")

        for w in (
            self.lbl_t_surf, self.lbl_t_in, self.lbl_t_out,
            self.lbl_dt_in, self.lbl_dt_out,
            self.lbl_total, self.lbl_small, self.lbl_big, self.lbl_mode
        ):
            w.pack(anchor="w", pady=2)

        self.status_label = tk.Label(left, text="Status: OK", anchor="w", bg="#e8ffe8", fg="darkgreen")
        self.status_label.pack(fill="x", pady=(8, 0))

        self.csv_status_label = tk.Label(left, text="CSV Log: STOPPED (no file)", anchor="w", bg="#f0f0f0", fg="black")
        self.csv_status_label.pack(fill="x", pady=(2, 0))

        # ---------------- Plot ----------------
        right = ttk.Frame(top)
        right.pack(side="left", fill="both", expand=True)

        fig = Figure(figsize=(8, 4.8), dpi=100)
        self.fig = fig
        self.ax = fig.add_subplot(111)
        self.ax.set_xlabel("Time (s)")
        self.ax.set_ylabel("Temperature (°C)")
        self.ax.grid(True, which="both", alpha=0.3)

        self.ax2 = self.ax.twinx()
        self.ax2.set_ylabel("Valve (%)")

        self.line_surf, = self.ax.plot([], [], label="Surface", lw=1.8, color="red")
        self.line_in,   = self.ax.plot([], [], label="Inlet",   lw=1.8, color="blue")
        self.line_out,  = self.ax.plot([], [], label="Outlet",  lw=1.8, color="green")

        # Total command is not drawn on the chart anymore.
        self.line_small, = self.ax2.plot([], [], label="Small valve %", lw=1.4, linestyle=":")
        self.line_big,   = self.ax2.plot([], [], label="Big valve %", lw=1.6, linestyle="-.")

        safe_max = float(self.active_safe_max_c)
        self.safe_line, = self.ax.plot(
            [0, 0], [safe_max, safe_max],
            linestyle="--", linewidth=1.5, color="red", alpha=0.9, label="Safe Max"
        )

        proxy_hi = Line2D([0], [0], linestyle="--", color=UPPER_LIMIT_COLOR, label="Upper limit (Target+Tol)")
        proxy_lo = Line2D([0], [0], linestyle="--", color=LOWER_LIMIT_COLOR, label="Lower limit (Target−Tol)")

        handles = [
            self.line_surf, self.line_in, self.line_out,
            self.line_small, self.line_big,
            proxy_hi, proxy_lo, self.safe_line
        ]
        labels = [h.get_label() for h in handles]
        self.legend = self.ax.legend(handles, labels, loc="upper left")

        self.valve_status = self.ax2.text(
            0.98, 0.95, "Small valve: 0% | Big valve: 0%",
            transform=self.ax2.transAxes, ha="right", va="top",
            fontsize=10, color="black",
            bbox=dict(boxstyle="round", alpha=0.15, pad=0.3)
        )

        self.mode_badge = self.ax2.text(
            0.98, 0.88, "MODE: AUTO",
            transform=self.ax2.transAxes, ha="right", va="top",
            fontsize=10, color="blue",
            bbox=dict(boxstyle="round", alpha=0.15, pad=0.3)
        )

        self.chart_warn = self.ax.text(
            0.5, 0.5, "",
            transform=self.ax.transAxes, ha="center", va="center",
            fontsize=16, color="red",
            bbox=dict(boxstyle="round", alpha=0.2, pad=0.4)
        )
        self.chart_warn.set_visible(False)

        self.canvas = FigureCanvasTkAgg(fig, master=right)
        self.canvas.get_tk_widget().pack(fill="both", expand=True)
        try:
            self.canvas.draw_idle()
        except Exception:
            pass

        self._update_mode_badge()
        self._set_auto_controls_enabled(self.auto_mode.get())

    # =========================================================
    # helpers
    # =========================================================
    def _update_csv_status(self):
        if self.csv_log_path and self.csv_log_enabled:
            txt = f"CSV Log: RUNNING → {self.csv_log_path}"
            bg = "#e8f0ff"
            fg = "navy"
        elif self.csv_log_path and not self.csv_log_enabled:
            txt = f"CSV Log: PAUSED → {self.csv_log_path}"
            bg = "#fff5e6"
            fg = "#a36200"
        else:
            txt = "CSV Log: STOPPED (no file)"
            bg = "#f0f0f0"
            fg = "black"
        try:
            self.csv_status_label.config(text=txt, bg=bg, fg=fg)
        except Exception:
            pass

    def _set_auto_controls_enabled(self, enabled: bool):
        targets = [self.entry_target, self.entry_tol, self.entry_kp, self.entry_ki, self.entry_kd]
        for w in targets:
            try:
                if enabled:
                    w.state(["!disabled"])
                else:
                    w.state(["disabled"])
            except Exception:
                w.configure(state="normal" if enabled else "disabled")

    def _set_status(self, msg: str, level: str = "ok"):
        t, tol = self._get_target(clamp=False)
        mode_str = "AUTO" if self.auto_mode.get() else "MANUAL"
        extra = f" | Mode {mode_str} | Target {t:.1f}±{tol:.1f}°C"
        prefix = "Status" if level == "ok" else "Warning" if level == "warn" else "ALARM"
        text = f"{prefix}: {msg}{extra}"
        if level == "ok":
            self.status_label.config(text=text, bg="#e8ffe8", fg="darkgreen")
        elif level == "warn":
            self.status_label.config(text=text, bg="#fff5e6", fg="#a36200")
        else:
            self.status_label.config(text=text, bg="#ffe8e8", fg="#a00000")

    def _sanitize_temp(self, t):
        if t != t:
            return float('nan')
        if t < SANE_MIN_C:
            return SANE_MIN_C
        if t > SANE_MAX_C:
            return SANE_MAX_C
        return t

    def _water_density_kgm3(self, T_c):
        try:
            T = float(T_c)
        except Exception:
            return 998.2
        return 1000.0 * (
            1 - ((T + 288.9414) / (508929.2 * (T + 68.12963))) * (T - 3.9863) ** 2
        )

    def _get_target(self, clamp: bool = False, warn: bool = False):
        t = float(self.active_target_c)
        tol = float(self.active_tol_c)
        safe_max = float(self.active_safe_max_c)

        if clamp:
            low, high = 25.0, max(25.0, safe_max)
            old_t = t
            t = min(max(t, low), high)
            if (old_t != t) and warn:
                self._set_status(f"Active target outside allowed range (25..{high:.0f}°C) — clamped.", "warn")
            self.active_target_c = t

        return t, tol

    def _enforce_step(self, p_eff: float) -> int:
        if p_eff < 1.0:
            return 0
        return int(round(max(p_eff, STEP_PERCENT)))

    def _parse_percent(self, s, fallback=0):
        try:
            v = float(str(s).strip().replace(",", "."))
            if v != v:
                return fallback
            v = max(0.0, min(100.0, v))
            return self._enforce_step(v)
        except Exception:
            return fallback

    def _apply_mutual_exclusion(self, small_eff: int, big_eff: int):
        """
        Safety logic for this hardware:
        both valves must not be open at the same time.
        Priority:
            if BIG > 0 -> SMALL = 0
            elif SMALL > 0 -> BIG = 0
        """
        small_eff = max(0, min(100, int(small_eff)))
        big_eff = max(0, min(100, int(big_eff)))

        if not ALLOW_BOTH_VALVES_OPEN:
            if big_eff > 0:
                small_eff = 0
            elif small_eff > 0:
                big_eff = 0

        return small_eff, big_eff

    # =========================================================
    # target bands
    # =========================================================
    def _init_first_band(self):
        t, tol = self._get_target(clamp=False)
        y_hi, y_lo = t + tol, t - tol
        hi, = self.ax.plot([0, 0], [y_hi, y_hi], linestyle="--", linewidth=1.4, alpha=0.8, color=UPPER_LIMIT_COLOR)
        lo, = self.ax.plot([0, 0], [y_lo, y_lo], linestyle="--", linewidth=1.4, alpha=0.8, color=LOWER_LIMIT_COLOR)
        self.current_band = {'hi': hi, 'lo': lo, 'start_x': 0.0, 't': t, 'tol': tol}
        self.band_segments.append((hi, lo, 0.0))

    def _current_x(self):
        return time.time() - self.last_t0

    def _close_current_band_at(self, x_end: float):
        if not self.current_band:
            return
        x0 = self.current_band['start_x']
        t = self.current_band['t']
        tol = self.current_band['tol']
        self.current_band['hi'].set_data([x0, x_end], [t + tol, t + tol])
        self.current_band['lo'].set_data([x0, x_end], [t - tol, t - tol])

    def _start_new_band(self, t: float, tol: float, x_start: float):
        y_hi, y_lo = t + tol, t - tol
        hi, = self.ax.plot([x_start, x_start], [y_hi, y_hi], linestyle="--", linewidth=1.4, alpha=0.8, color=UPPER_LIMIT_COLOR)
        lo, = self.ax.plot([x_start, x_start], [y_lo, y_lo], linestyle="--", linewidth=1.4, alpha=0.8, color=LOWER_LIMIT_COLOR)
        self.current_band = {'hi': hi, 'lo': lo, 'start_x': x_start, 't': t, 'tol': tol}
        self.band_segments.append((hi, lo, x_start))

    def _extend_current_band_to_now(self):
        if not self.current_band:
            return
        now_x = self._current_x()
        x0 = self.current_band['start_x']
        t = self.current_band['t']
        tol = self.current_band['tol']
        self.current_band['hi'].set_data([x0, now_x], [t + tol, t + tol])
        self.current_band['lo'].set_data([x0, now_x], [t - tol, t - tol])

    # =========================================================
    # mode labels
    # =========================================================
    def _mode_str(self):
        return "AUTO" if self.auto_mode.get() else "MANUAL"

    def _refresh_labels(self):
        try:
            self.lbl_total.config(text=f"Total command: {self.current_total_percent} %")
            self.lbl_small.config(text=f"Small valve: {self.current_small_percent} %")
            self.lbl_big.config(text=f"Big valve: {self.current_big_percent} %")
            self.lbl_mode.config(text=f"Mode: {self._mode_str()}")
        except Exception:
            pass

    def _update_mode_badge(self):
        mode = self._mode_str()
        color = "blue" if self.auto_mode.get() else "black"
        try:
            self.mode_badge.set_text(f"MODE: {mode}")
            self.mode_badge.set_color(color)
            self.root.title(f"Valve Controller — BIG + SMALL hysteresis  |  Mode: {mode}")
            self._refresh_labels()
            self.canvas.draw_idle()
        except Exception:
            pass
        self._set_auto_controls_enabled(self.auto_mode.get())

    # =========================================================
    # BIG valve helpers
    # =========================================================
    def _big_enable_safe(self):
        if not (self.big_dc_ok and self.big_dc and not self.big_simulating):
            return
        try:
            if hasattr(self.big_dc, 'set_enabled'):
                self.big_dc.set_enabled(True)
            elif hasattr(self.big_dc, 'enable'):
                self.big_dc.enable()
            self.last_big_keepalive = time.time()
        except Exception as e:
            print("BIG DC enable failed:", e)

    def _map_big_effective_to_device(self, p_eff: int) -> int:
        eff = max(0.0, min(100.0, float(p_eff)))
        if eff <= 0.0:
            return 0

        dev0 = float(BIG_DEAD_OPEN_START_DEVICE_PERCENT)
        dev1 = float(BIG_DEVICE_MAX_PERCENT)
        span = max(0.0, dev1 - dev0)

        dev_at_break = dev0 + BIG_DEV_SHARE_FIRST * span

        if eff <= BIG_EFF_BREAK:
            dev = dev0 + (eff / BIG_EFF_BREAK) * (dev_at_break - dev0)
        else:
            dev = dev_at_break + ((eff - BIG_EFF_BREAK) / (100.0 - BIG_EFF_BREAK)) * (dev1 - dev_at_break)

        dev = max(0.0, min(dev1, dev))
        return int(round(dev))

    def _apply_big_valve(self, p_eff: int):
        p_eff = max(0, min(100, int(p_eff)))
        self.current_big_percent = p_eff
        p_dev = self._map_big_effective_to_device(p_eff)
        self.current_big_device_percent = p_dev

        if self.big_dc_ok and self.big_dc is not None and not self.big_simulating:
            self._big_enable_safe()
            try:
                vel = int(round((p_dev / 100.0) * 32767)) * (1 if BIG_VALVE_POLARITY > 0 else -1)
                if hasattr(self.big_dc, 'set_velocity'):
                    self.big_dc.set_velocity(vel)
                elif hasattr(self.big_dc, 'set_speed'):
                    self.big_dc.set_speed(vel)
            except Exception as e:
                print("BIG DC command failed:", e)

    # =========================================================
    # SMALL valve helpers
    # =========================================================
    def _small_enable_safe(self):
        if not (self.small_ao_ok and self.small_ao):
            return
        try:
            self.small_ao.set_enabled(True)
            self.last_small_keepalive = time.time()
        except Exception:
            pass

    def _map_small_effective_to_device(self, p_eff: int) -> int:
        eff = max(0.0, min(100.0, float(p_eff)))
        if eff <= 0.0:
            return 0

        dev0 = float(SMALL_DEAD_OPEN_START_DEVICE_PERCENT)
        dev1 = float(SMALL_DEVICE_MAX_PERCENT)
        span = max(0.0, dev1 - dev0)

        dev_at_break = dev0 + SMALL_DEV_SHARE_FIRST * span

        if eff <= SMALL_EFF_BREAK:
            dev = dev0 + (eff / SMALL_EFF_BREAK) * (dev_at_break - dev0)
        else:
            dev = dev_at_break + ((eff - SMALL_EFF_BREAK) / (100.0 - SMALL_EFF_BREAK)) * (dev1 - dev_at_break)

        dev = max(0.0, min(dev1, dev))
        return int(round(dev))

    def _small_device_percent_to_uA(self, p_dev: int) -> int:
        dev = max(0.0, min(100.0, float(p_dev)))
        if SMALL_REVERSE_ACTING:
            dev = 100.0 - dev
        mA = ANALOG_MIN_MA + (ANALOG_MAX_MA - ANALOG_MIN_MA) * (dev / 100.0)
        return int(round(mA * 1000.0))

    def _apply_small_valve(self, p_eff: int):
        p_eff = max(0, min(100, int(p_eff)))
        self.current_small_percent = p_eff
        p_dev = self._map_small_effective_to_device(p_eff)
        self.current_small_device_percent = p_dev

        if self.small_ao_ok and self.small_ao is not None:
            if p_eff > 0:
                self._small_enable_safe()
            try:
                if p_eff <= 0:
                    self.small_ao.set_current(int(round(ANALOG_MIN_MA * 1000.0)))
                    try:
                        self.small_ao.set_enabled(False)
                    except Exception:
                        pass
                else:
                    uA = self._small_device_percent_to_uA(p_dev)
                    self.small_ao.set_current(uA)
            except Exception as e:
                print("SMALL AO command failed:", e)

    # =========================================================
    # combined apply
    # =========================================================
    def _apply_both_valves(self, small_eff: int, big_eff: int, total_cmd: int = None):
        small_eff = max(0, min(100, int(small_eff)))
        big_eff = max(0, min(100, int(big_eff)))

        small_eff, big_eff = self._apply_mutual_exclusion(small_eff, big_eff)

        if total_cmd is None:
            total_cmd = max(small_eff, big_eff)

        self.current_total_percent = max(0, min(100, int(total_cmd)))

        self._apply_small_valve(small_eff)
        self._apply_big_valve(big_eff)

        self._refresh_labels()

        if big_eff > 0:
            txt = f"Small valve: 0% | Big valve: {big_eff}%"
            self.valve_status.set_color("red")
        elif small_eff > 0:
            txt = f"Small valve: {small_eff}% | Big valve: 0%"
            self.valve_status.set_color("blue")
        else:
            txt = "Small valve: 0% | Big valve: 0%"
            self.valve_status.set_color("black")

        self.valve_status.set_text(txt)

        try:
            self.canvas.draw_idle()
        except Exception:
            pass

    def _distribute_auto_command(self, total_cmd: int):
        """
        AUTO staging with hysteresis on total_cmd:

        SMALL stage:
            total_cmd <= THRESH_SMALL_TO_BIG -> small = total_cmd, big = 0
            total_cmd >  THRESH_SMALL_TO_BIG -> switch to BIG

        BIG stage:
            small = 0
            big controls the system
            switch back to SMALL only when total_cmd <= THRESH_BIG_TO_SMALL

        Important:
            THRESH_BIG_TO_SMALL is based on total_cmd / PID output,
            not on physical small-valve or big-valve opening.
        """
        total_cmd = max(0, min(100, int(total_cmd)))

        if not hasattr(self, "auto_stage"):
            self.auto_stage = "SMALL"

        if total_cmd <= 0:
            self.auto_stage = "SMALL"
            return 0, 0

        # ---------------- SMALL STAGE ----------------
        if self.auto_stage == "SMALL":
            if total_cmd <= THRESH_SMALL_TO_BIG:
                return total_cmd, 0
            else:
                self.auto_stage = "BIG"

        # ---------------- BIG STAGE ----------------
        if self.auto_stage == "BIG":
            if total_cmd <= THRESH_BIG_TO_SMALL:
                self.auto_stage = "SMALL"
                return total_cmd, 0

            # If total_cmd is above the switch-up threshold, map BIG from start..100.
            if total_cmd >= THRESH_SMALL_TO_BIG:
                frac = (total_cmd - THRESH_SMALL_TO_BIG) / max(1e-6, (100.0 - THRESH_SMALL_TO_BIG))
                big = AUTO_BIG_START_PERCENT + frac * (100.0 - AUTO_BIG_START_PERCENT)
            else:
                # While coming back down, stay on BIG instead of switching near 90%.
                # This keeps BIG open at least AUTO_BIG_START_PERCENT until total_cmd falls to return threshold.
                big = AUTO_BIG_START_PERCENT

            big = self._enforce_step(big)
            return 0, big

        self.auto_stage = "SMALL"
        return total_cmd, 0

    # =========================================================
    # Buttons
    # =========================================================
    def _btn_control_small_manual(self):
        self.auto_mode.set(False)
        small = self._parse_percent(self.manual_small_entry_str.get(), self.current_small_percent)
        self.manual_small_entry_str.set(str(small))
        self.manual_big_entry_str.set("0")
        self.auto_stage = "SMALL"
        self._apply_both_valves(small, 0, total_cmd=small)
        self._update_mode_badge()
        self._set_status(f"MANUAL: Small valve {small}%, Big valve 0%.", "ok")

    def _btn_control_big_manual(self):
        self.auto_mode.set(False)
        big = self._parse_percent(self.manual_big_entry_str.get(), self.current_big_percent)
        self.manual_big_entry_str.set(str(big))
        self.manual_small_entry_str.set("0")
        self.auto_stage = "BIG" if big > 0 else "SMALL"
        self._apply_both_valves(0, big, total_cmd=big)
        self._update_mode_badge()
        self._set_status(f"MANUAL: Big valve {big}%, Small valve 0%.", "ok")

    # Old names kept as aliases in case any old callback or external call uses them.
    def _btn_apply_small_manual(self):
        self._btn_control_small_manual()

    def _btn_apply_big_manual(self):
        self._btn_control_big_manual()

    def _btn_apply_both_manual(self):
        self._set_status("Set Both is disabled: only one valve can be active at a time.", "warn")

    def _apply_all(self):
        was_auto = self.auto_mode.get()

        def _parse_float(s, fallback):
            try:
                v = float(str(s).strip().replace(",", "."))
                if v != v:
                    return fallback
                return v
            except Exception:
                return fallback

        new_safe = _parse_float(self.safe_entry_str.get(), self.active_safe_max_c)
        new_tol  = max(0.0, _parse_float(self.tol_entry_str.get(), self.active_tol_c))
        new_t    = _parse_float(self.target_entry_str.get(), self.active_target_c)

        self.active_safe_max_c = float(new_safe)
        self.active_tol_c      = float(new_tol)
        self.active_target_c   = float(new_t)

        self.safe_entry_str.set(f"{self.active_safe_max_c:g}")
        self.tol_entry_str.set(f"{self.active_tol_c:g}")
        self.target_entry_str.set(f"{self.active_target_c:g}")

        safe_max = self.active_safe_max_c
        t, tol = self._get_target(clamp=True, warn=True)

        prev_t = self.current_band['t'] if self.current_band else t
        prev_tol = self.current_band['tol'] if self.current_band else tol
        if abs(t - prev_t) > 1e-9 or abs(tol - prev_tol) > 1e-9:
            now_x = self._current_x()
            self._close_current_band_at(now_x)
            self._start_new_band(t, tol, now_x)

        self._read_pid_gains()

        if was_auto:
            try:
                self.pid.match_output(
                    surface_c=self.t_surf_buf[-1] if self.t_surf_buf else t,
                    target_c=t,
                    current_output=self.current_total_percent
                )
            except Exception:
                self.pid.reset()

        try:
            xmin, xmax = self.ax.get_xlim()
            self.safe_line.set_data([xmin, xmax], [safe_max, safe_max])
            self.canvas.draw_idle()
        except Exception:
            pass

        self._update_mode_badge()
        self._set_status("Applied Target / PID / Safe settings.", "ok")

    def _btn_open_big(self):
        self.auto_mode.set(False)
        self.manual_small_entry_str.set("0")
        self.manual_big_entry_str.set("100")
        self.auto_stage = "BIG"
        self._apply_both_valves(0, 100, total_cmd=100)
        self._update_mode_badge()
        self._set_status("MANUAL: Big valve 100%, Small valve 0%.", "ok")

    def _btn_close_both(self):
        self.auto_mode.set(False)
        self.manual_small_entry_str.set("0")
        self.manual_big_entry_str.set("0")
        self.auto_stage = "SMALL"
        self._apply_both_valves(0, 0, total_cmd=0)
        self._update_mode_badge()
        self._set_status("MANUAL: both valves closed.", "ok")

    def _btn_auto(self):
        self._read_pid_gains()
        t_target, _ = self._get_target(clamp=False)
        try:
            self.pid.match_output(
                surface_c=self.t_surf_buf[-1] if self.t_surf_buf else t_target,
                target_c=t_target,
                current_output=self.current_total_percent
            )
        except Exception:
            self.pid.reset()

        # Choose a sane stage when entering AUTO
        if self.current_big_percent > 0:
            self.auto_stage = "BIG"
        else:
            self.auto_stage = "SMALL"

        self.auto_mode.set(True)
        self._update_mode_badge()
        self._set_status("Switched to AUTO.", "ok")

    def _btn_manual(self):
        self.manual_small_entry_str.set(str(self.current_small_percent))
        self.manual_big_entry_str.set(str(self.current_big_percent))
        self.auto_mode.set(False)
        self._update_mode_badge()
        self._set_status("Switched to MANUAL (current valve position frozen).", "ok")

    def _btn_flow_reset(self):
        self.prev_count = None
        self.prev_count_time = None
        self.acc_pulses = 0
        self.acc_start_time = None
        self.last_mdot_kg_s = float('nan')
        self.last_q_lpm = float('nan')
        self.last_f_hz = float('nan')
        self.lbl_mflow.config(text="Mass flow: -- kg/s")
        self.lbl_qflow.config(text="Volumetric flow: -- L/min")
        self.lbl_freq.config(text="Pulse freq: -- Hz")
        self._set_status("Flow counters reset.", "ok")

    def _read_pid_gains(self):
        def _parse(s, fallback):
            try:
                v = float(str(s).strip())
                if v != v:
                    return fallback
                return v
            except Exception:
                return fallback

        kp = max(0.0, _parse(self.kp_entry_str.get(), self.pid.kp))
        ki = max(0.0, _parse(self.ki_entry_str.get(), self.pid.ki))
        kd = max(0.0, _parse(self.kd_entry_str.get(), self.pid.kd))

        self.pid.kp = kp
        self.pid.ki = ki
        self.pid.kd = kd

        self.kp_entry_str.set(f"{kp:g}")
        self.ki_entry_str.set(f"{ki:g}")
        self.kd_entry_str.set(f"{kd:g}")

    # =========================================================
    # CSV
    # =========================================================
    def _latest_snapshot_row(self, t_in, t_surf, t_out):
        if not self.ts_buf:
            return None

        ts = self.t_wall_buf[-1] if self.t_wall_buf else time.time()
        date_str = time.strftime("%Y-%m-%d", time.localtime(ts))
        time_str = time.strftime("%H:%M:%S", time.localtime(ts))
        t_target, t_tol = self._get_target(clamp=False)
        upper, lower = t_target + t_tol, t_target - t_tol
        dt_in  = (t_surf - t_in)  if (t_surf == t_surf and t_in == t_in)   else float('nan')
        dt_out = (t_surf - t_out) if (t_surf == t_surf and t_out == t_out) else float('nan')
        mode = "AUTO" if self.auto_mode.get() else "MANUAL"

        def _txt(x, nd=2):
            try:
                if not (x == x):
                    return ""
                return f"{float(x):.{nd}f}".replace(".", ",")
            except Exception:
                return ""

        return [
            date_str,
            time_str,
            _txt(t_in),
            _txt(t_surf),
            _txt(t_out),
            _txt(dt_in),
            _txt(dt_out),
            _txt(t_target),
            _txt(t_tol),
            _txt(upper),
            _txt(lower),
            int(self.current_total_percent),
            int(self.current_small_percent),
            int(self.current_big_percent),
            mode,
            _txt(self._get_active_k_pulses_per_l(), 0),
            _txt(self.last_q_lpm, 3),
            _txt(self.last_mdot_kg_s, 3)
        ]

    def _save_csv(self):
        t_in   = self.t_in_buf[-1]   if self.t_in_buf   else float('nan')
        t_surf = self.t_surf_buf[-1] if self.t_surf_buf else float('nan')
        t_out  = self.t_out_buf[-1]  if self.t_out_buf  else float('nan')
        snap = self._latest_snapshot_row(t_in, t_surf, t_out)
        if snap is None:
            self._set_status("No data to save yet.", "warn")
            return

        filename = time.strftime("log_%Y%m%d_%H%M%S.csv")
        self.csv_log_path = filename

        try:
            with open(self.csv_log_path, "w", newline="", encoding="utf-8-sig") as f:
                f.write("sep=;\n")
                writer = csv.writer(f, delimiter=';', lineterminator='\n')
                writer.writerow(CSV_HEADER)
                writer.writerow(snap)
            self._set_status(f"NEW CSV created: {self.csv_log_path} — auto logging started.", "ok")
        except Exception as e:
            self._set_status(f"CSV write failed: {e}", "warn")
            return

        self.csv_log_enabled = True
        self.csv_log_next_time = time.time() + self.csv_log_interval_s
        self._update_csv_status()

    def _auto_csv_log(self, now, t_in, t_surf, t_out):
        if not (self.csv_log_enabled and self.csv_log_path):
            return
        if now < (self.csv_log_next_time or 0):
            return

        row = self._latest_snapshot_row(t_in, t_surf, t_out)
        if row is None:
            return

        try:
            with open(self.csv_log_path, "a", newline="", encoding="utf-8-sig") as f:
                writer = csv.writer(f, delimiter=';', lineterminator='\n')
                writer.writerow(row)
            self.csv_log_next_time = now + self.csv_log_interval_s
        except Exception as e:
            self._set_status(f"Auto log error: {e}", "warn")
            self.csv_log_enabled = False
            self._update_csv_status()

    def _btn_toggle_csv_log(self):
        if not self.csv_log_path:
            self._set_status("No CSV created yet — press 'Save CSV & start log' first.", "warn")
            return
        self.csv_log_enabled = not self.csv_log_enabled
        if self.csv_log_enabled:
            self.csv_log_next_time = time.time() + self.csv_log_interval_s
            self._set_status("CSV logging resumed.", "ok")
        else:
            self._set_status("CSV logging paused.", "warn")
        self._update_csv_status()

    # =========================================================
    # counter / flow
    # =========================================================
    def _save_visible_k_for_current_valve(self):
        """
        There is only one K entry in the GUI.
        This function stores the visible K value into the currently displayed valve memory.
        """
        try:
            k = float(self.k_pulses_per_l.get())
            if not (k > 0 and k == k):
                return
        except Exception:
            return

        if getattr(self, "k_display_valve", "SMALL") == "BIG":
            self.k_big_current = k
        else:
            self.k_small_current = k

    def _select_k_for_valve(self, valve_name: str):
        """
        Change the one visible K entry according to the active valve.
        If valve_name == SMALL -> show stored K for small valve.
        If valve_name == BIG   -> show stored K for big valve.
        """
        valve_name = "BIG" if valve_name == "BIG" else "SMALL"

        if getattr(self, "k_display_valve", None) != valve_name:
            self._save_visible_k_for_current_valve()
            self.k_display_valve = valve_name

            if valve_name == "BIG":
                self.k_pulses_per_l.set(float(self.k_big_current))
            else:
                self.k_pulses_per_l.set(float(self.k_small_current))

        try:
            k_now = float(self.k_pulses_per_l.get())
        except Exception:
            k_now = self.k_big_current if valve_name == "BIG" else self.k_small_current

        try:
            self.lbl_k_active.config(text=f"K: {valve_name} = {k_now:.0f} pulses/L")
        except Exception:
            pass

    def _get_active_k_pulses_per_l(self):
        """
        Use only one editable K entry.
        The entry automatically shows the K of the currently active valve:
            SMALL -> default 1650, editable
            BIG   -> default 2050, editable
        The changed value is saved separately for each valve.
        """
        active_valve = "BIG" if self.current_big_percent > 0 else "SMALL"
        self._select_k_for_valve(active_valve)

        try:
            k = float(self.k_pulses_per_l.get())
            if k > 0 and k == k:
                if active_valve == "BIG":
                    self.k_big_current = k
                else:
                    self.k_small_current = k
                return k
        except Exception:
            pass

        return float(self.k_big_current if active_valve == "BIG" else self.k_small_current)

    def _read_counter_value(self):
        if not (self.ic_ok and self.ic):
            return None
        try:
            if IC_IS_V2:
                return self.ic.get_counter(self.counter_channel)
            ch = getattr(self.ic, f"CHANNEL_{self.counter_channel}", getattr(self.ic, "CHANNEL_0", 0))
            try:
                return self.ic.get_counter(ch)
            except Exception:
                return self.ic.get_counter(self.counter_channel)
        except Exception:
            return None

    def _update_mass_flow(self, now, inlet_temp_c):
        if not self.ic_ok or self.ic is None:
            self.last_mdot_kg_s = float('nan')
            self.last_q_lpm = float('nan')
            self.last_f_hz = float('nan')
            self.lbl_mflow.config(text="Mass flow: -- kg/s")
            self.lbl_qflow.config(text="Volumetric flow: -- L/min")
            self.lbl_freq.config(text="Pulse freq: -- Hz")
            try:
                self.lbl_k_active.config(text="Active K: -- pulses/L")
            except Exception:
                pass
            return

        try:
            cnt = self._read_counter_value()
            if cnt is None:
                self.last_mdot_kg_s = float('nan')
                self.last_q_lpm = float('nan')
                self.last_f_hz = float('nan')
                self.lbl_mflow.config(text="Mass flow: -- kg/s")
                self.lbl_qflow.config(text="Volumetric flow: -- L/min")
                self.lbl_freq.config(text="Pulse freq: -- Hz")
                return

            if self.prev_count is None:
                self.prev_count = cnt
                self.prev_count_time = now
                self.acc_pulses = 0
                self.acc_start_time = now
                self.last_mdot_kg_s = 0.0
                self.last_q_lpm = 0.0
                self.last_f_hz = 0.0
                self.lbl_mflow.config(text="Mass flow: 0.000 kg/s")
                self.lbl_qflow.config(text="Volumetric flow: 0.000 L/min")
                self.lbl_freq.config(text="Pulse freq: 0.0 Hz")
                return

            delta_pulses = cnt - self.prev_count
            if delta_pulses < 0:
                delta_pulses = 0
            self.prev_count = cnt

            if self.acc_start_time is None:
                self.acc_start_time = now
            self.acc_pulses += int(delta_pulses)
            window_dt = max(1e-6, now - self.acc_start_time)

            f_hz = self.acc_pulses / window_dt
            self.last_f_hz = f_hz

            should_compute = (self.acc_pulses >= LOWFLOW_MIN_PULSES) or (window_dt >= LOWFLOW_WINDOW_MAX_S)
            if should_compute:
                k = self._get_active_k_pulses_per_l()
                try:
                    self.lbl_k_active.config(text=f"Active K: {k:.0f} pulses/L")
                except Exception:
                    pass

                q_lpm = (f_hz * 60.0) / max(1e-6, k)
                q_m3s = q_lpm * 1e-3 / 60.0
                rho = self._water_density_kgm3(inlet_temp_c if inlet_temp_c == inlet_temp_c else 20.0)
                m_dot = rho * q_m3s

                self.last_q_lpm = q_lpm
                self.last_mdot_kg_s = m_dot
                self.acc_pulses = 0
                self.acc_start_time = now

            try:
                k_now = self._get_active_k_pulses_per_l()
                self.lbl_k_active.config(text=f"Active K: {k_now:.0f} pulses/L")
            except Exception:
                pass

            qtxt = f"{self.last_q_lpm:.3f}" if self.last_q_lpm == self.last_q_lpm else "--"
            mtxt = f"{self.last_mdot_kg_s:.3f}" if self.last_mdot_kg_s == self.last_mdot_kg_s else "--"
            ftxt = f"{self.last_f_hz:.1f}"      if self.last_f_hz      == self.last_f_hz      else "--"

            self.lbl_qflow.config(text=f"Volumetric flow: {qtxt} L/min")
            self.lbl_mflow.config(text=f"Mass flow: {mtxt} kg/s")
            self.lbl_freq.config(text=f"Pulse freq: {ftxt} Hz")

        except Exception:
            self.last_mdot_kg_s = float('nan')
            self.last_q_lpm = float('nan')
            self.last_f_hz = float('nan')
            self.lbl_mflow.config(text="Mass flow: -- kg/s")
            self.lbl_qflow.config(text="Volumetric flow: -- L/min")
            self.lbl_freq.config(text="Pulse freq: -- Hz")

    # =========================================================
    # warnings
    # =========================================================
    def _show_chart_warning(self, text: str):
        try:
            self.chart_warn.set_text(text)
            self.chart_warn.set_visible(True)
            self.canvas.draw_idle()
        except Exception:
            pass

    def _hide_chart_warning(self):
        try:
            if self.chart_warn.get_visible():
                self.chart_warn.set_visible(False)
                self.canvas.draw_idle()
        except Exception:
            pass

    # =========================================================
    # main loop
    # =========================================================
    def _loop(self):
        if not self.running:
            return

        now = time.time()
        t_elapsed = now - self.last_t0
        self.t_wall_buf.append(now)

        def read_tc(dev):
            try:
                return dev.get_temperature() / 100.0
            except Exception:
                return float("nan")

        t_in   = self._sanitize_temp(read_tc(self.tc_in))
        t_surf = self._sanitize_temp(read_tc(self.tc_surface))
        t_out  = self._sanitize_temp(read_tc(self.tc_out))

        # UI temp labels
        try:
            self.lbl_t_surf.config(text=f"Surface: {t_surf:.1f} °C" if t_surf == t_surf else "Surface: --.- °C")
            self.lbl_t_in.config(text=f"Inlet:   {t_in:.1f} °C" if t_in == t_in else "Inlet:   --.- °C")
            self.lbl_t_out.config(text=f"Outlet:  {t_out:.1f} °C" if t_out == t_out else "Outlet:  --.- °C")

            if t_surf == t_surf and t_in == t_in:
                self.lbl_dt_in.config(text=f"ΔT(S-In): {t_surf - t_in:+.1f} °C")
            else:
                self.lbl_dt_in.config(text="ΔT(S-In): --.- °C")

            if t_surf == t_surf and t_out == t_out:
                self.lbl_dt_out.config(text=f"ΔT(S-Out): {t_surf - t_out:+.1f} °C")
            else:
                self.lbl_dt_out.config(text="ΔT(S-Out): --.- °C")
        except Exception:
            pass

        self._update_mass_flow(now, t_in)

        safe_max = self.active_safe_max_c

        invalid = [
            (name, val)
            for name, val in (("Inlet", t_in), ("Surface", t_surf), ("Outlet", t_out))
            if not (val == val)
        ]

        if invalid:
            # SAFETY ONLY BIG
            msg = " | ".join([f"{name} TC DISCONNECTED/INVALID" for name, _ in invalid])
            self._set_status(msg + " — forcing Big valve 100%, Small valve 0%.", "hot")
            self.auto_stage = "BIG"
            self._apply_both_valves(0, 100, total_cmd=100)
            self._show_chart_warning(msg)

        else:
            self._hide_chart_warning()
            too_hot = (t_in > safe_max) or (t_surf > safe_max) or (t_out > safe_max)
            too_cold = (t_in < SAFE_MIN_C) or (t_surf < SAFE_MIN_C) or (t_out < SAFE_MIN_C)

            if too_hot or too_cold:
                reasons = []
                if (t_in == t_in) and (t_in < SAFE_MIN_C or t_in > safe_max):
                    reasons.append(f"Inlet {t_in:.1f}°C")
                if (t_surf == t_surf) and (t_surf < SAFE_MIN_C or t_surf > safe_max):
                    reasons.append(f"Surface {t_surf:.1f}°C")
                if (t_out == t_out) and (t_out < SAFE_MIN_C or t_out > safe_max):
                    reasons.append(f"Outlet {t_out:.1f}°C")

                # SAFETY ONLY BIG
                self._set_status(
                    "Safety limit breached: " + ", ".join(reasons) +
                    " — forcing Big valve 100%, Small valve 0%.",
                    "hot"
                )
                self.auto_stage = "BIG"
                self._apply_both_valves(0, 100, total_cmd=100)

            else:
                self._set_status("OK", "ok")
                t_target, _ = self._get_target(clamp=False)

                if self.auto_mode.get():
                    pid_out = self.pid.update(surface_c=t_surf, target_c=t_target, dt=POLL_PERIOD_S)
                    total_cmd = self._enforce_step(pid_out)
                    small_eff, big_eff = self._distribute_auto_command(total_cmd)
                    self._apply_both_valves(small_eff, big_eff, total_cmd=total_cmd)
                else:
                    # manual: keep currently applied values
                    self._apply_both_valves(
                        self.current_small_percent,
                        self.current_big_percent,
                        total_cmd=max(self.current_small_percent, self.current_big_percent)
                    )

                self._auto_csv_log(now, t_in, t_surf, t_out)

        # buffers
        self.ts_buf.append(t_elapsed)
        self.t_in_buf.append(t_in)
        self.t_surf_buf.append(t_surf)
        self.t_out_buf.append(t_out)
        self.total_cmd_buf.append(self.current_total_percent)
        self.small_buf.append(self.current_small_percent)
        self.big_buf.append(self.current_big_percent)

        while self.ts_buf and (t_elapsed - self.ts_buf[0]) > PLOT_SECONDS:
            self.ts_buf.popleft()
            self.t_in_buf.popleft()
            self.t_surf_buf.popleft()
            self.t_out_buf.popleft()
            self.total_cmd_buf.popleft()
            self.small_buf.popleft()
            self.big_buf.popleft()
            self.t_wall_buf.popleft()

        # update plot
        x = list(self.ts_buf)
        self.line_in.set_data(x, list(self.t_in_buf))
        self.line_surf.set_data(x, list(self.t_surf_buf))
        self.line_out.set_data(x, list(self.t_out_buf))

        # total_cmd is not shown on chart anymore
        self.line_small.set_data(x, list(self.small_buf))
        self.line_big.set_data(x, list(self.big_buf))

        self._extend_current_band_to_now()

        if x:
            x0, x1 = x[0], x[-1]
            xmin = max(0.0, x0 - LEFT_PAD_S)
            xmax = max(xmin + 5.0, x1 + RIGHT_PAD_S)
            self.ax.set_xlim(xmin, xmax)

            y_min = 10.0
            temps_window = []
            for buf in (self.t_in_buf, self.t_surf_buf, self.t_out_buf):
                for v in buf:
                    if v == v:
                        temps_window.append(float(v))

            if temps_window:
                y_max = max(temps_window) + 5.0
            else:
                y_max = y_min + 20.0

            y_max = min(SANE_MAX_C, y_max)
            if y_max <= y_min + 5.0:
                y_max = y_min + 20.0

            self.ax.set_ylim(y_min, y_max)
            self.safe_line.set_data([xmin, xmax], [safe_max, safe_max])

        self.ax2.set_ylim(0, 100)
        self.canvas.draw_idle()

        # keepalive BIG
        if self.big_dc_ok and self.big_dc and not self.big_simulating:
            if (now - self.last_big_keepalive) > 3.0:
                self._big_enable_safe()

        # keepalive SMALL
        if self.small_ao_ok and self.small_ao is not None:
            if self.current_small_percent > 0 and (now - self.last_small_keepalive) > AO_KEEPALIVE_S:
                self._small_enable_safe()

        self.root.after(int(POLL_PERIOD_S * 1000), self._loop)

    # =========================================================
    # save / exit
    # =========================================================
    def _save_chart(self):
        default = time.strftime("chart_%Y%m%d_%H%M%S.png")
        try:
            path = filedialog.asksaveasfilename(
                title="Save chart",
                defaultextension=".png",
                initialfile=default,
                filetypes=[("PNG", "*.png"), ("SVG", "*.svg"), ("PDF", "*.pdf")]
            )
        except Exception as e:
            self._set_status(f"Save dialog failed: {e}", "warn")
            return
        if not path:
            return
        try:
            self.fig.savefig(path, dpi=150, bbox_inches='tight')
            self._set_status(f"Chart saved to {path}", "ok")
        except Exception as e:
            self._set_status(f"Save failed: {e}", "warn")

    def _on_exit(self):
        if messagebox.askokcancel("Exit", "Close application and disable valves?"):
            self.running = False

            try:
                if self.big_dc_ok and self.big_dc is not None:
                    if hasattr(self.big_dc, 'set_velocity'):
                        self.big_dc.set_velocity(0)
                    elif hasattr(self.big_dc, 'set_speed'):
                        self.big_dc.set_speed(0)

                    if hasattr(self.big_dc, 'set_enabled'):
                        self.big_dc.set_enabled(False)
                    elif hasattr(self.big_dc, 'disable'):
                        self.big_dc.disable()
            except Exception:
                pass

            try:
                if self.small_ao_ok and self.small_ao is not None:
                    try:
                        self.small_ao.set_current(int(round(ANALOG_MIN_MA * 1000.0)))
                    except Exception:
                        pass
                    try:
                        self.small_ao.set_enabled(False)
                    except Exception:
                        pass
            except Exception:
                pass

            try:
                self.ipcon.disconnect()
            except Exception:
                pass

            self.root.destroy()


def main():
    root = tk.Tk()
    style = ttk.Style()
    try:
        style.theme_use("clam")
    except Exception:
        pass
    app = ValveControllerApp(root)
    root.protocol("WM_DELETE_WINDOW", app._on_exit)
    root.mainloop()


if __name__ == "__main__":
    main()
