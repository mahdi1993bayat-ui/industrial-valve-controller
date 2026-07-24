# Industrial Valve Controller — Flame-Exposure Materials Test Bench

Supervisory controller for a **materials fire-resistance test bench**. A metal specimen plate is exposed to a controlled flame while the plate temperature is held constant by modulating a cooling-fluid loop. The controller drives two mutually exclusive valves — a fine **4–20 mA proportional valve** and a large **PWM-driven DC valve** — under a single PID command, with hysteresis-based staging between the two so the plate temperature stays inside its operating window regardless of flame intensity.

Written in Python with a Tkinter HMI, a discrete PID core, live Matplotlib plotting, timestamped CSV logging, and Tinkerforge I/O.

---

## Why this exists

The bench evaluates how different materials behave under sustained flame exposure. Three constraints have to be met simultaneously during a run:

1. **Protect the specimen from over-conditioning** — the plate temperature must stay within the defined test window. Runaway heat invalidates the material result.
2. **Protect the cameras and instruments** — high-resolution cameras and thermal imagers sit close to the flame and cannot tolerate uncontrolled heat soak.
3. **Deliver stable imaging conditions** — a plate whose temperature drifts changes emissivity, convection plume, and shadowing, degrading the recorded footage.

The two-valve cooling architecture is what makes this possible: the small proportional valve provides fine trim near the setpoint, and the big valve provides the bulk cooling capacity plus the guaranteed safety response when a thermocouple fails or the plate exceeds its upper limit.

---

## Overview

The plant has two mutually exclusive cooling valves that together cover the full demand range:

| Valve | Actuator | Interface | Role |
|-------|----------|-----------|------|
| SMALL | Tinkerforge Industrial Analog Out v2 | 4–20 mA loop | Fine trim at low/medium cooling demand — normal operating region |
| BIG   | Tinkerforge Performance DC / DC v2 Bricklet | PWM (450 Hz) | High demand under intense flame and all safety actions |

A single PID loop produces `total_cmd ∈ [0, 100]` from the plate-temperature error. A supervisor layer decides which physical valve receives that command, remaps the effective percentage through a per-valve dead-zone / linearization curve, and forces the safety state (SMALL closed, BIG fully open) whenever a thermocouple is invalid or a temperature limit is exceeded — guaranteeing maximum cooling to the plate and the camera line-of-sight.

---

## Core Features

- **Discrete PID controller** with configurable `Kp`, `Ki`, `Kd`, derivative low-pass filter (`τ = 1 s`), and integral windup clamping to `[PID_OUT_MIN, PID_OUT_MAX]`.
- **Hysteresis-based valve staging** — switches from SMALL → BIG at `total_cmd ≥ 90 %` and only returns to SMALL when `total_cmd ≤ 10 %`, eliminating chatter around the transition boundary.
- **Per-valve dead-zone linearization** — the raw command is remapped through a two-segment piecewise curve (`DEAD_OPEN_START_DEVICE_PERCENT`, `EFF_BREAK`, `DEV_SHARE_FIRST`) so that 0–100 % on the operator side maps to the real usable range of each actuator.
- **Safety interlock** — invalid thermocouple, out-of-range temperature (`SANE_MIN_C … SANE_MAX_C`), or breach of the user-configurable upper limit forces `SMALL = 0 %`, `BIG = 100 %`.
- **Manual / Auto mode** with mutual exclusion enforced in software: driving one valve automatically closes the other. `ALLOW_BOTH_VALVES_OPEN = False` by hardware policy.
- **Analog-out keepalive** — periodic 4–20 mA refresh (`AO_KEEPALIVE_S`) so the current loop cannot latch at a stale value if the process thread stalls.
- **Hall-sensor flow measurement** with two calibration constants (`K_PULSES_PER_L_SMALL = 1650`, `K_PULSES_PER_L_BIG = 2050`). The active `K` swaps automatically with the active valve; operator edits are persisted per valve.
- **Low-flow gating** (`LOWFLOW_MIN_PULSES`, `LOWFLOW_WINDOW_MAX_S`) to reject counter noise at near-zero flow.
- **Live plots** for inlet / surface / outlet temperatures and both valve percentages over a rolling 300 s window (`PLOT_SECONDS`), rendered with Matplotlib inside Tk via `FigureCanvasTkAgg`.
- **CSV logging** — 18-column journal (temperatures, deltas, target, tolerance, limits, commands, valve percentages, mode, active K, volumetric flow L/min, mass flow kg/s). Log can be paused, resumed, and rotated to a new file at runtime.
- **Graceful hardware degradation** — DC and Industrial Counter bricklets are loaded via `try/except` at import time; the app runs with `SIMULATE_BIG_IF_MISSING = True` if the BIG-valve bricklet is not present, letting the operator exercise the HMI and logic without full hardware.
- **Safe shutdown** — both outputs are forced to their safe state on window close, PID stop, and unhandled exception paths.

---

## Hardware Requirements

- **Materials test bench** with a specimen plate exposed to a controlled flame source, high-resolution cameras / thermal imagers observing the plate, and a pressurized cooling-fluid supply feeding both valves.
- Tinkerforge Master Brick reachable over `brickd` at `localhost:4223` (host/port configurable in `CONFIG`).
- **3 × Thermocouple Bricklet v2** — inlet / plate-surface / outlet — UIDs `2eGk`, `2eZX`, `2eGm`. The surface TC is the PID input; inlet/outlet close the energy balance and drive mass-flow reporting.
- **1 × Industrial Analog Out Bricklet v2** (SMALL valve, 4–20 mA) — UID `2dDe`.
- **1 × Performance DC Bricklet** (preferred) or DC Bricklet v2 (BIG valve, PWM) — UID `Z3G`.
- **1 × Industrial Counter Bricklet v2** (preferred) or v1 (Hall flow sensor, `COUNTER_CHANNEL = 0`) — UID `VvR`.
- Proportional 4–20 mA valve for the SMALL cooling line.
- PWM/DC-driven valve for the BIG cooling line; polarity set by `BIG_VALVE_POLARITY`.
- Hall-effect flow meter installed downstream of the active valve.

UIDs and channel assignments live at the top of `src/valve_controller_supervisor.py` in the `CONFIG` block — edit them to match your installation.

---

## Installation

Requires Python 3.9+ and a running Tinkerforge `brickd` daemon.

```bash
git clone https://github.com/mahdi1993bayat-ui/industrial-valve-controller.git
cd industrial-valve-controller

python -m venv .venv
# Windows
.venv\Scripts\activate
# Linux / macOS
source .venv/bin/activate

pip install -r requirements.txt
```

Install and start `brickd` from the Tinkerforge downloads page so the controller can talk to the Master Brick on `localhost:4223`.

---

## Usage

```bash
python src/valve_controller_supervisor.py
```

Operator workflow inside the HMI:

1. Set **Target temperature** and **Tolerance** (defaults: 60 °C, ±2 °C).
2. Set the **Upper safety limit** (default 90 °C). Breaching it forces the safety state.
3. Choose **AUTO** for PID-driven closed-loop control, or **MANUAL** to drive one valve directly.
4. Tune `Kp / Ki / Kd` from the PID panel; changes take effect on the next loop tick.
5. Press **Save CSV & start log** to open a log file; the header is written automatically and logging begins.
6. Use **Pause / Resume CSV Log** to pause without closing the file.
7. Closing the window drives both valves to the safe state and disconnects cleanly from `brickd`.

CSV column list is defined in `CSV_HEADER` inside the source file.

---

## Configuration Reference

Frequently touched knobs at the top of `src/valve_controller_supervisor.py`:

| Constant | Default | Meaning |
|----------|---------|---------|
| `TARGET_C_DEFAULT` | 60.0 | Initial setpoint |
| `SAFE_MAX_DEFAULT_C` | 90.0 | Default upper safety limit |
| `THRESH_SMALL_TO_BIG` | 90.0 | Hysteresis: SMALL → BIG at this `total_cmd` |
| `THRESH_BIG_TO_SMALL` | 10.0 | Hysteresis: BIG → SMALL only below this `total_cmd` |
| `AUTO_BIG_START_PERCENT` | 30.0 | Starting device % when BIG engages |
| `PID_KP/KI/KD_DEFAULT` | 4.0 / 0.2 / 6.0 | PID gains |
| `POLL_PERIOD_S` | 0.5 | Control-loop period |
| `PLOT_SECONDS` | 300 | Rolling plot window |
| `PWM_FREQ_HZ` | 450 | BIG-valve PWM frequency |
| `SIMULATE_BIG_IF_MISSING` | True | HIL-style bench mode when the DC bricklet is absent |

---

## Repository Layout

```
industrial-valve-controller/
├── src/
│   └── valve_controller_supervisor.py
├── docs/
├── README.md
├── requirements.txt
└── .gitignore
```

---

## License

Released under the MIT License. See `LICENSE` if present, otherwise treat this project as MIT unless the author states otherwise.
