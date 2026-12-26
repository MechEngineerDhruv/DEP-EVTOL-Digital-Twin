# 🚁 Digital Twin Framework for Real-Time Rotor Thrust, Power & 3D Thermal Monitoring in DEP Systems

![Python](https://img.shields.io/badge/Python-3.10%2B-3776AB?logo=python&logoColor=white)
![NiceGUI](https://img.shields.io/badge/UI-NiceGUI%20%2F%20WebView2-10b981)
![ISO 23247](https://img.shields.io/badge/Standard-ISO%2023247%20HIL-009688)
![ESP32](https://img.shields.io/badge/Edge-ESP32%20%2B%20HX711%20%2F%20INA219-E7352C?logo=espressif&logoColor=white)
![Plotly 3D](https://img.shields.io/badge/3D%20Twin-Plotly%20WebGL%20%2F%20Ansys%20Turbo-3F4F75?logo=plotly&logoColor=white)
![LPTN Thermal](https://img.shields.io/badge/Physics-2--Node%20LPTN%20%2B%20Auto--Protect-F7931E)
![Ansys MQTT](https://img.shields.io/badge/Co--Sim-MQTT%20%2B%20Ansys%20Twin%20Builder-660066)

![Complete Physical DEP Hardware Test Bench](Real_Project_Hardware.jpg)

A real-time, bidirectional **Hardware-in-the-Loop (HIL) Cyber-Physical Digital Twin** designed to characterize and protect Distributed Electric Propulsion (DEP) units for Electric Vertical Takeoff and Landing (eVTOL) aircraft. Architected around the **ISO 23247 Digital Twin Reference Framework**, this system links a 100% 3D-printed PLA horizontal cantilever thrust stand and ESP32 edge controller to a standalone Python/NiceGUI desktop analytics engine, a live 2-node Lumped-Parameter Thermal Network (LPTN) mapped onto exact 3D CAD geometry, closed-loop hardware safety watchdogs, and Ansys Twin Builder Reduced-Order Models (ROMs) over MQTT.

---

## 📑 Table of Contents

1. [System Architecture (ISO 23247 Mapping)](#-system-architecture-iso-23247-mapping)
2. [Key Engineering Highlights](#-key-engineering-highlights)
3. [Physics, Thermal & Analytical Models](#-physics-thermal--analytical-models)
4. [Multi-Motor Profile Database (`MOTOR_PRESETS`)](#-multi-motor-profile-database-motor_presets)
5. [Closed-Loop Safety & Watchdog Matrix](#-closed-loop-safety--watchdog-matrix)
6. [Communication Protocols & Data Schemas](#-communication-protocols--data-schemas)
7. [Desktop Dashboard Guide (8 Tabs & Split Workspace)](#-desktop-dashboard-guide-8-tabs--split-workspace)
8. [Repository Structure](#-repository-structure)
9. [Hardware Architecture & Bill of Materials](#-hardware-architecture--bill-of-materials)
10. [Complete Build, Wiring & Execution Guide](#%EF%B8%8F-complete-build-wiring--execution-guide)
11. [Troubleshooting & Bench FAQ](#-troubleshooting--bench-faq)
12. [Version Evolution](#-version-evolution)
13. [Author & Affiliation](#-author--affiliation)

---

## 🏗️ System Architecture (ISO 23247 Mapping)

The platform separates real-time hardware acquisition, physics solving, and browser/WebView rendering into isolated layers so high-frequency logging and safety trips never stall on UI interactions:

```text
┌──────────────────────────────────────────────────────────────────────────────────────────┐
│  1. OBSERVABLE PHYSICAL ELEMENT (Test Bench)                                             │
│  [12V 25A SMPS] ──► [20A Toggle Switch] ──► [32A R010 INA219] ──► [30A ESC] ──► [BLDC]   │
│                                                                                   │      │
│  [3D-Printed PLA Cantilever Mount] ◄── Thrust Force ── [1045 Prop]                │      │
│           │                                                                       │      │
│  [5 kg Load Cell + HX711 24-bit ADC]                                              ▼      │
└───────────┼───────────────────────────────────────────────────────────────────────┼──────┘
            │ DT/SCK (GPIO 4/5) + I2C (GPIO 21/22)             50 Hz PWM (GPIO 18)  │
            ▼                                                                       │
┌───────────────────────────────────────────────────────────────────────────────────┴──────┐
│  2. DATA COLLECTION & DEVICE CONTROL ENTITY (ESP32-WROOM-32 Edge Node)                   │
│  • Samples HX711 thrust & R010-scaled INA219 voltage/current/power at 50 Hz              │
│  • Receives change-only JSON commands {pwm, cal, tare} and drives 16-bit LEDC PWM        │
└───────────┬───────────────────────────────────────────────────────────▲──────────────────┘
            │ USB-UART JSON @ 115200–921600 baud (50+ Hz)               │ Change-only Uplink
            ▼                                                           │
┌───────────────────────────────────────────────────────────────────────┴──────────────────┐
│  3. DIGITAL TWIN CORE ENTITY (Python TelemetryEngine — Dedicated 50 Hz OS Thread)        │
│  • Sources: Physical ESP32 Serial  |  50 Hz Synthetic BLDC Sim  |  1x/2x/5x CSV Replay   │
│  • 2-Node LPTN Thermal ODE Solver (Stator / Bell / PLA Mount Interface)                  │
│  • Auto-Protect Watchdogs (52 °C Derate, 55 °C E-Stop, Over-Current, Brownout, Heartbeat)│
│  • Dual-Buffer Store (150-sample live deque + unbounded full_log) + rig_config.json      │
│  • Bidirectional MQTT Bridge ◄──────────► [Ansys Twin Builder 3D ROM (Mosquitto :1883)]  │
└───────────┬──────────────────────────────────────────────────────────────────────────────┘
            │ Single Coordinated asyncio UI Timer (1–5 FPS 2D | 1–3 s 3D Restyle)
            ▼
┌──────────────────────────────────────────────────────────────────────────────────────────┐
│  4. USER ENTITY (Standalone Windows Desktop App — NiceGUI + pywebview Edge WebView2)     │
│  • Pinned Safety Header (E-STOP, Start/Stop, Active Motor & Auto-Protect Pills)          │
│  • Left Pane: 10 Live KPIs, 8-Rotor eVTOL Banner, 2x2 Dark Plotly Charts, Seaborn Stats  │
│  • Right Pane: Exact-CAD 3D Mesh3d Thermal Viewer (15-Stop Turbo) + Safety Event Console │
└──────────────────────────────────────────────────────────────────────────────────────────┘
```

---

## ⚡ Key Engineering Highlights

- **Standalone Zero-Flicker Desktop App (`Python_Code/Main_Code_21.py` — Latest):** Wraps an event-driven **NiceGUI** (FastAPI + Vue/Quasar WebSocket) dashboard inside a native Windows `pywebview` (Edge WebView2) **1600×950** window (`min_size: 1200×720`) with native file downloads enabled. Eliminates full-script reruns and opacity dimming by updating KPIs in-place and driving all four 2D charts and the 3D CAD viewer strictly via `Plotly.restyle()` / `Plotly.relayout()` deltas (3D CAD sends STL/OBJ triangles **once** on load and streams **only** per-vertex temperature arrays live).
- **Thread-Safe 50 Hz Multi-Source Engine:** Isolates blocking USB-Serial I/O, MQTT networking, LPTN integration, and safety watchdogs on a dedicated daemon thread (`DEP_50Hz_Engine`) protected by separate `_data_lock` and `_serial_lock` mutexes, preventing UI reads from blocking hardware writes or E-STOP flushes. Includes an automatic OS serial input-buffer flush (`in_waiting > 2048` bytes) to maintain zero lag up to `921600` baud.
- **Full Auto-Persistence Across Restarts (`rig_config.json` + `saved_cad/`):** Automatically caches uploaded Motor and PLA Mount `.stl`/`.obj` CAD files into `saved_cad/saved_motor.<ext>` and `saved_cad/saved_mount.<ext>` using atomic temp-file replacement, and auto-saves your HX711 calibration factor, COM/baud/MQTT settings, active motor profile, custom motor parameters, safety watchdog thresholds, signal filter settings, and all 12 CAD 6-DOF offsets to `rig_config.json` on change and on window close.
- **Selectable Multi-Motor Profile Engine (`MOTOR_PRESETS` + Custom Mode):** Switch live between 5 datasheet-backed BLDC motor profiles or define a **Custom Motor**. Changing the motor dynamically updates all 2-node LPTN ODE constants, 50 Hz simulator curves, recommended current/voltage cutouts, fallback 3D bell dimensions, CSV `motor_type` tags, and HTML test report headers.
- **Closed-Loop Cyber-Physical Safety & Watchdogs (`Auto-Protect`):** Runs directly inside the 50 Hz engine thread to perform proportional thermal PWM derating at **52 °C** and hardware ESC disarm (`1000 µs`) on **55 °C** PLA mount over-temperature, over-current, 12V bus brownout, or USB serial heartbeat loss—recording every trigger in the live **Safety Event Console**.
- **Hardware-Free Offline Demo & Replay Mode:** Switch to the built-in **50 Hz Synthetic BLDC Physics Simulator** (modeling first-order ESC inertia, quadratic thrust/current curves, bus voltage sag, throttle-scaled vibration, and live LPTN heating) or load any prior CSV into the **50 Hz CSV Playback Engine** (`1×`, `2×`, `5×` + loop) for lab-free evaluations.
- **Exact-CAD 3D Thermal Digital Twin (`Mesh3d` + Explicit 15-Stop Turbo):** Maps live LPTN temperatures onto uploaded or auto-detected `.stl`/`.obj` meshes using an explicit 15-stop Ansys/Google **Turbo** hex colorscale (`#30123b` → `#7a0402`) with locked bounds (`cauto=False`, `cmin=T_amb`, `cmax=120.0 °C`), NumPy voxel-clustering mesh decimation ($\le 3,500$ triangles/part), and independent 6-DOF motor/mount Euler rotation and offset controls.
- **Deeper Propulsion Analytics & One-Click Reporting:**
  - **Physical vs. Virtual Residual Monitor:** Computes real-time thrust error (`g` and `%`) against live Ansys ROM predictions (or the real-time quadratic polynomial fit) and flags **`🔴 Drift Detected`** above a configurable threshold (default `5%`).
  - **Custom Automated Step-Sweep Builder & A/B Baseline Overlay:** Run repeatable PWM step sweeps alongside the 22-second Hover Cycle, and overlay any saved baseline CSV as a dashed amber reference curve on the Thrust and Efficiency charts.
  - **Live Thrust Filtering & Vibration KPI:** Toggle **Raw**, **Moving Average**, or **Savitzky-Golay** smoothing while tracking detrended mechanical vibration (**$\pm 1\sigma$ g**).
  - **Guided Load Cell Calibration & HTML/PDF Engineering Report:** Automatically compute polarity-corrected HX711 factors from a known reference weight, and export a self-contained HTML report (printable to PDF via `Ctrl+P`) containing executive KPIs, 8-rotor lift projections, quadratic model equations, 200-DPI Matplotlib/Seaborn figures, and the safety event log.
- **Custom 32A Hardware Modification (`R100` → `R010`):** Replaces the stock $0.1\,\Omega$ INA219 shunt with a **$0.01\,\Omega$ 3W SMD2512 sense resistor**, cutting shunt heat dissipation by $10\times$ ($22.5\,\text{W} \rightarrow 2.25\,\text{W}$ at $15\,\text{A}$) and raising the measurable current ceiling from `3.2 A` to `32 A`.

---

## 🔬 Physics, Thermal & Analytical Models

### 1. Real-Time 2-Node Lumped-Parameter Thermal Network (LPTN)

On every 50 Hz packet (guarded against timestamp jumps $\Delta t \le 0$ or $\Delta t > 1.0\,\text{s}$), `BLDCThermalModel.step()` integrates the coupled stator-winding and rotor-bell thermal capacitance ODEs:

- **Temperature-Dependent Copper Resistance:**
  $$R_{\text{eff}}(T_s) = R_{25}\left[1 + \alpha_{\text{Cu}}(T_s - 25)\right], \quad \alpha_{\text{Cu}} = 0.00393\text{ }^\circ\text{C}^{-1}$$
- **Internal Motor Heat Generation (Joule + 5% Magnetic Core/Switching Loss):**
  $$P_{\text{loss}} = I^2 R_{\text{eff}}(T_s) + 0.05\,P_{\text{elec}}$$
- **Propwash Forced Convection Coefficient:**
  $$h_{\text{conv}} = 12.0 + 4.5\sqrt{\max(F_T,\, 0)} \quad \left[\text{W/(m}^2\cdot\text{K)}\right]$$
- **Coupled Forward-Euler Thermal ODEs & PLA Mount Interface Coupling:**
  $$C_{\text{stator}}\frac{dT_s}{dt} = P_{\text{loss}} - \frac{T_s - T_b}{R_{\text{gap}}} - \frac{T_s - T_{\text{amb}}}{R_{\text{mount}}}$$
  $$C_{\text{bell}}\frac{dT_b}{dt} = \frac{T_s - T_b}{R_{\text{gap}}} - h_{\text{conv}} A_{\text{bell}}(T_b - T_{\text{amb}})$$
  $$T_{\text{mount}} = T_{\text{amb}} + 0.45\,(T_s - T_{\text{amb}})$$

### 2. Spatial 3D CAD Thermal Field Mapping & Mesh Decimation

When `.stl` or `.obj` CAD files are loaded, `precompute_cad_thermal_fields()` computes dimensionless vertex weights **once** so live 3D thermal updates require only $O(N)$ NumPy vector operations:

- **Motor Mesh Temperature Field:** Uses normalized axial position $u \in [0, 1]$ (from motor-to-mount contact plane to shaft tip) and normalized radius $r_{\text{norm}} \in [0, 1]$:
  $$w_{\text{core}} = (1 - 0.55\,r_{\text{norm}})\exp\!\left(-\left(\frac{u - 0.42}{0.28}\right)^2\right), \quad w_{\text{flange}} = 0.65\exp\!\left(-\left(\frac{u}{0.14}\right)^2\right)$$
  $$T_{\text{motor}}(v) = \operatorname{clip}\!\left(T_b + (T_s - T_b)\,w_{\text{core}} - (T_b - T_{\text{mount}})\,w_{\text{flange}} - (T_b - T_{\text{amb}})\,w_{\text{shaft}}, \; T_{\text{amb}}, \; T_s\right)$$
- **PLA Cantilever Mount Conduction Decay:** Computes shortest Euclidean distance $d_{\text{eff}}$ (mm) from each mount vertex to the motor flange contact zone and applies a 1D fin-conduction exponential profile ($\lambda = 22.0\,\text{mm}$):
  $$T_{\text{PLA}}(v) = T_{\text{amb}} + (T_{\text{mount}} - T_{\text{amb}})\exp\!\left(-\frac{d_{\text{eff}}}{22.0}\right)$$
- **WebGL Mesh Protection:** Meshes exceeding `3,500` triangles per part are automatically simplified using a 10-iteration binary-search voxel-clustering algorithm (`_simplify_mesh_numpy()`) unless **Auto-Optimize Mesh** is unchecked.

### 3. Propulsion Metrics, Vibration, Twin Residual & Guided Calibration

- **Propulsive Efficiency:** $\eta = F_T / P_{\text{elec}}$ (g/W), zero-clamped when $P_{\text{elec}} \le 0.5\,\text{W}$ to suppress idle noise.
- **Real-Time Aerodynamic Fit:** Fits $F_T(\text{PWM}) = a\cdot\text{PWM}^2 + b\cdot\text{PWM} + c$ once $>3$ distinct throttle steps are logged, alongside an 8-rotor eVTOL extrapolation ($\text{Lift}_{\text{kg}} = 8 F_T / 1000$, $\text{Power}_{\text{kW}} = 8 P_{\text{elec}} / 1000$).
- **Detrended Mechanical Vibration ($\pm 1\sigma$):** Fits and removes a local linear slope over the last 25 raw thrust samples (`compute_vibration_std_g()`) so throttle ramps do not inflate the structural vibration standard deviation.
- **Physical vs. Virtual Residual:** $\Delta F = F_{\text{phys}} - F_{\text{virt}}$ and $\%\text{Error} = 100 \cdot \Delta F / \max(\vert{}F_{\text{virt}}\vert{}, 25.0)$, using live Ansys ROM thrust when connected or the quadratic polynomial model otherwise.
- **Guided Load Cell Calibration:** Given a known reference weight $m_{\text{known}}$ reading as $F_{\text{measured}}$ under factor $k_{\text{curr}}$, the exact polarity-corrected HX711 scalar is:
  $$k_{\text{new}} = k_{\text{curr}} \cdot \frac{F_{\text{measured}}}{m_{\text{known}}}$$

---

## ⚙️ Multi-Motor Profile Database (`MOTOR_PRESETS`)

Selecting a motor in **✈️ Flight & Sweep** re-parameterizes the LPTN thermal solver, 50 Hz simulator curves, 3D fallback bell geometry, and optional safety cutouts live:

| Preset Key | Motor & Recommended Prop | KV | $R_{25}$ ($\Omega$) | $C_{\text{stator}}$ / $C_{\text{bell}}$ (J/K) | $R_{\text{gap}}$ / $R_{\text{mount}}$ (K/W) | Bell Area | Sim Peak Thrust / Current | Rec. Max Current / Min Bus V |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `A2212_1000KV` *(Default)* | A2212 1000KV (1045 Prop, 3S/12V) | 1000 | 0.120 | 14.0 / 10.5 | 1.8 / 8.5 | 23.0 cm² | 860 g / 15.8 A | 18 A / 10.5 V |
| `A2212_1400KV` | A2212 1400KV (8045 Prop, 3S/12V) | 1400 | 0.085 | 13.5 / 10.5 | 1.8 / 8.5 | 23.0 cm² | 920 g / 17.5 A | 20 A / 10.5 V |
| `EMAX_2207_2400KV` | 2207 2400KV Outrunner (5045 Prop, 3S–4S) | 2400 | 0.055 | 12.0 / 9.0 | 1.6 / 7.5 | 20.0 cm² | 1150 g / 24.0 A | 28 A / 12.0 V |
| `X2216_880KV` | 2216 880KV Medium-Lift (1147 Prop, 3S–4S) | 880 | 0.095 | 18.5 / 13.5 | 1.6 / 7.8 | 29.0 cm² | 1280 g / 20.5 A | 24 A / 12.2 V |
| `MN5010_360KV` | 5010 360KV eVTOL Pancake (1555 Prop, 4S–6S) | 360 | 0.075 | 32.0 / 26.0 | 1.3 / 6.5 | 52.0 cm² | 1640 g / 14.5 A | 22 A / 13.2 V |
| `CUSTOM` | User-Defined Motor (Editable in Tab 1) | Editable | Editable | Editable | 1.8 / Editable | Editable | Editable | User Watchdog Limits |

---

## 🛡️ Closed-Loop Safety & Watchdog Matrix

All automated watchdogs execute inside the 50 Hz `TelemetryEngine` thread when **Enable Closed-Loop Auto-Protect** is active (independent of UI frame rate):

| Protection Layer | Trigger Condition | Automated Action |
| :--- | :--- | :--- |
| **Stage 1: PLA Thermal Caution** | $T_{\text{mount}} \ge 48.0\,^\circ\text{C}$ | Displays amber warning banner approaching derate threshold. |
| **Stage 2: Proportional Thermal Derating** | $52.0\,^\circ\text{C} \le T_{\text{mount}} < 55.0\,^\circ\text{C}$ | Smoothly caps ESC PWM from `1600 µs` down to `1200 µs`: $\text{PWM}_{\max} = 1600 - 400 \cdot \frac{T_{\text{mount}} - 52}{3}$. |
| **Stage 3: PLA Critical Auto-E-Stop** | $T_{\text{mount}} \ge 55.0\,^\circ\text{C}$ ($T_g \approx 60\,^\circ\text{C}$) | Immediately flushes `{"pwm": 1000}` disarm packet, halts engine, and latches red alert banner. |
| **Over-Current Cutout** | $I > I_{\max}$ (default `18.0 A`) | Immediately disarms ESC (`1000 µs`) to protect motor windings, 30A ESC, and R010 shunt. |
| **12V Bus Brownout Cutout** | $\text{PWM} > 1050\,\mu\text{s}$ and $1.0\,\text{V} < V < V_{\min}$ (default `10.5 V`) | Immediately disarms ESC on SMPS sag or rotor stall under load. |
| **USB Heartbeat Watchdog** | No valid ESP32 packet for $> 1.5\,\text{s}$ (Hardware mode) | Trips safe disarm and stops the session if the USB link disconnects or firmware hangs. |
| **Tare Safety Interlock** | Attempting HX711 tare while $\text{PWM} > 1000\,\mu\text{s}$ or mission active | Blocks tare command with a negative UI notification to prevent zeroing under thrust. |
| **Hardware & Software Manual E-STOP** | Physical **20A Toggle Switch OFF** or pinned red **🚨 EMERGENCY STOP** | Cuts DC rail physically or flushes `1000 µs` immediately over UART before closing port. |

---

## 📡 Communication Protocols & Data Schemas

### 1. ESP32 ↔ Python USB-UART JSON Protocol (`115200`–`921600` baud, newline-delimited)

**Downlink (ESP32 → Python @ 50 Hz):**
```json
{"time": 12450, "thrust_g": 412.6, "voltage": 11.98, "current_A": 7.84, "power_W": 93.92, "pwm": 1500}
```

**Uplink (Python → ESP32, transmitted on setpoint change or tare request only):**
```json
{"pwm": 1500, "cal": -412.5, "tare": 0}
```
*(DTR and RTS are explicitly deasserted before opening the COM port so connecting/probing never triggers an ESP32 auto-reset or ESC arming glitch.)*

### 2. Ansys Twin Builder MQTT Co-Simulation Topics (Default `127.0.0.1:1883`)

| Direction | MQTT Topic | Payload Format |
| :--- | :--- | :--- |
| **Publish (Physical → Virtual)** | `evtol/rotor1/telemetry` | Raw 50 Hz ESP32 JSON packet forwarded verbatim |
| **Subscribe (Virtual → Physical)** | `evtol/rotor1/predictions` | `{"rom_temp_c": 64.2, "rom_thrust_g": 418.5}` |

### 3. Lossless Telemetry CSV Export Schema (`dep_full_telemetry_<timestamp>.csv`)

Every 50 Hz sample is archived losslessly in `full_log` with 11 columns:
`time_s`, `thrust_g`, `voltage`, `current_A`, `power_W`, `pwm`, `efficiency_g_W`, `stator_temp_c`, `bell_temp_c`, `mount_temp_c`, `motor_type`.

### 4. Auto-Persisted Local Rig State (`rig_config.json` & `saved_cad/`)

Stored automatically beside `Main_Code_21.py` (recommended to keep in `.gitignore` so machine-specific COM ports and cached meshes are not committed):
- `rig_config.json`: Stores `serial_port`, `baud_rate`, `mqtt_ip`, `mqtt_port`, `cal_factor`, `ambient_temp_c`, `cad_units`, `optimize_mesh`, `motor_rot`, `motor_off`, `mount_rot`, `mount_off`, `auto_protect`, `max_current_A`, `min_voltage_V`, `heartbeat_timeout_s`, `anomaly_threshold_pct`, `filter_mode`, `filter_window`, `motor_key`, `custom_motor`, and cached CAD paths.
- `saved_cad/`: Caches uploaded `saved_motor.<stl|obj>` and `saved_mount.<stl|obj>` files (auto-cleared via **🗑️ Clear Saved CAD**).

---

## 🖥️ Desktop Dashboard Guide (8 Tabs & Split Workspace)

- **Pinned Top Header:** Displays connection/source mode (`HW`/`SIM`/`CSV`), live sample rate (`Hz`), active PWM (`µs`), logged sample count, active **⚡ Motor** badge, **🛡️ Auto-Protect** pill, **🚨 EMERGENCY STOP**, **▶️ Start Link**, and **⏹️ Stop Link**.
- **Draggable Split Workspace (`58%` / `42%`):**
  - **Left Pane:** 6 Hardware Telemetry KPI cards (Thrust, Vibration `±1σ`, Power, Voltage, Current, Efficiency), 4 Thermal & Residual KPI cards (Stator, Bell, PLA Mount + margin to 55 °C, Twin Residual), 8-Rotor eVTOL Extrapolation & Quadratic Equation banner, 2×2 dark Plotly grid (Transient Response, Electrical Health, Thrust Curve + Baseline, Efficiency Curve + Baseline), and on-demand/auto-on-pause Seaborn Correlation Heatmap & 95% CI Regression plots.
  - **Right Pane:** White-background 3D CAD Thermal Viewer (15-stop Ansys Turbo) + live **🛡️ Safety, Watchdog & System Event Log** console.

| Tab | Controls & Capabilities |
| :--- | :--- |
| **✈️ Flight & Sweep** | Select **⚡ Motor Under Test** (5 presets + Custom Motor parameter editor), manual PWM slider (`1000`–`2000 µs`), **22s Autonomous Hover Cycle** (`1200 → 1800 → 1500 → 1200 → 1000 µs`), and **Custom PWM Step-Sweep Builder** (Start, End, Step size, Hold duration). |
| **⚙️ ESP32 & Demo** | Switch source mode (**Physical ESP32**, **Synthetic 50 Hz Simulator**, **Offline CSV Replay**), set COM port & baud (`9600`–`921600`), verify serial link, and upload/configure CSV playback (`1×`/`2×`/`5×`, loop). |
| **🌐 MQTT Broker** | Configure Mosquitto Broker IP/Port and verify connectivity for Ansys Twin Builder ROM co-simulation. |
| **🔮 Twin Diagnostics** | Monitor Ansys Co-Sim status, ROM temperature, Virtual Reference Thrust, real-time thrust residual (`g` & `%`), and configure the **Anomaly Drift Threshold (%)** (default `5.0%`). |
| **⚖️ Load Cell Cal** | View/edit HX711 calibration factor (auto-saved), trigger motor-interlocked **Zero / Tare Scale**, and run the **Guided Reference-Mass Calibration Calculator**. |
| **🧩 CAD & Presets** | Upload Motor & PLA Mount `.stl`/`.obj` files (auto-cached to `saved_cad/`), set CAD export units (`mm`/`cm`/`m`), toggle mesh decimation (`≤3.5k` tris/part), tune all 12 independent 6-DOF rotation/offset fields, and **Save / Reload / Clear** presets. |
| **🔥 Thermal & Safety** | Set ambient room temperature, tune **2D Restyle Rate** (`1–5 FPS`) and **3D Thermal Restyle Rate** (`1–3 s` or Pause Only), choose **Thrust Signal Filter** (`Raw`, `Moving Average`, `Savitzky-Golay` + window), reset thermal nodes, and configure **Auto-Protect** cutouts. |
| **💾 Data & Report** | Monitor live vs. full-log sample counts, clear buffers, export full 50 Hz CSV, generate **📄 One-Click Engineering Test Report (HTML/PDF)**, and upload/clear a **Baseline CSV** for A/B propeller overlay. |

---

## 📁 Repository Structure

```text
dep-evtol-digital-twin/
├── 3D_Model/                                    # Fusion 360 (.f3d/.f3z), STEP, SolidWorks & STL CAD files
│   ├── Full Assembly.f3z / Full Assembly.step
│   ├── BLDC Motor A2212.f3d / .step
│   ├── Motor Mount.f3d / Motor Mount.stl        # Horizontal PLA motor mount (auto-detected by 3D thermal twin)
│   └── Bottom Stand.f3z / Bottom Stand.stl
├── Arduino_Code/
│   ├── DTI_Main_Code_ESP32_New/                 # Latest ESP32 Core v3.x.x edge firmware (50 Hz JSON + R010 10x scaling)
│   ├── Load_Cell_Calibration/                   # Standalone HX711 calibration utility sketch
│   └── ...                                      # Legacy ESP32 / ESP8266 reference sketches
├── Drawings/                                    # Engineering drawings (PDF/PNG) & load cell mechanical diagrams
├── Python_Code/
│   ├── Main_Code_21.py                          # Latest: Full Cyber-Physical Desktop Suite (v20.2 / v21)
│   └── Older Versions/                          # Archived Streamlit & NiceGUI iterations (v1–v20)
├── Schematics/                                  # Main Schematic DTI (PDF/PNG), ESP32 pinouts & load cell wiring
├── Full-Assembly-Rendering.jpg
├── Main_Schematic.jpg
├── Real_Project_Hardware.jpg
├── test-stand.jpg
├── .gitignore                                   # Excludes venv/, rig_config.json, saved_cad/, CSVs & HTML reports
├── requirements.txt                             # Python dependencies (NiceGUI, pywebview, NumPy, SciPy, Trimesh, etc.)
└── README.md
```

---

## 🛠️ Hardware Architecture & Bill of Materials

| Subsystem | Component / Specification | Purpose / Notes |
| :--- | :--- | :--- |
| **Microcontroller** | ESP32-WROOM-32 38-Pin Dual-Core DevKit | 50 Hz sensor polling, JSON UART bridge, 16-bit 50 Hz ESC PWM |
| **Propulsion** | A2212 1000KV BLDC Outrunner + 30A SimonK ESC + 1045 Prop | Baseline DEP test unit *(swappable via `MOTOR_PRESETS`)* |
| **Power Supply** | 12V 25A (300W) Industrial SMPS + 12AWG Silicone Leads | AC Earth grounded for safety & PWM switching EMI suppression |
| **Hardware Safety** | 20A 12V Heavy-Duty Illuminated Toggle Switch (guarded cover) | Instant physical DC bus cut-off |
| **Thrust Sensing** | 5 kg Straight-Bar Aluminum Load Cell (`80×12.7×12.7 mm`) + HX711 | 24-bit differential thrust measurement (10 SPS stock / 80 SPS mod) |
| **Power Sensing** | CJMCU-219 (INA219) I2C Sensor (`0.01Ω` 3W SMD2512 R010 Mod) | Bus voltage (`V`), high-current (`0–32 A`), and electrical power (`W`) |
| **Structure** | FDM 3D-Printed PLA Bottom Stand (`60×60 mm`) & Cantilever Mount | ≥50% infill; monitored continuously against PLA $T_g \approx 60\,^\circ\text{C}$ |

### Pinout & Wiring Configuration

![Main Electrical Schematic](Main_Schematic.jpg)

```text
[AC Mains Wall Power]
   ├── Live (L), Neutral (N), & Earth (E) ──► [12V 25A SMPS Input] (Earth required for safety & EMI filtering)

[12V 25A SMPS Output]
   ├── V+ (12AWG) ──► [20A Toggle Switch Pin 1] ──► [Switch Pin 2] ──► [INA219 VIN+] ──► [INA219 VIN-] ──► [30A ESC V+]
   └── V- (12AWG) ────────────────┬────────────────────────────────────────────────────────────────────────► [30A ESC V-]
                                  └──► [20A Toggle Switch Pin 3] (LED Ground)                                   │
[ESP32-WROOM-32 (38-Pin)]                                                                                       ├─► BLDC 1, 2, 3
   ├── 3V3 (Pin 1)  ────► [HX711 VCC] & [INA219 VCC]                                                            │
   ├── GND (Pin 14) ────► [HX711 GND] & [INA219 GND] & [30A ESC -ve (Pin 6)] ◄──────────────────────────────────┘
   ├── G18 (Pin 28) ────► [30A ESC SIGNAL (Pin 4)]  (Note: ESC +ve 5V BEC is DISCONNECTED)
   ├── G4  (Pin 32) ────► [HX711 DT  (Pin 2)]
   ├── G5  (Pin 29) ────► [HX711 SCK (Pin 3)]
   ├── G21 (Pin 25) ────► [INA219 SDA (Pin 3)]
   └── G22 (Pin 22) ────► [INA219 SCL (Pin 4)]
```

---

# 🛠️ Complete Build, Wiring & Execution Guide

## Phase 1: Current Sensor Hardware Modification (`R100` → `R010`)

Before wiring the power rail, modify the stock **INA219** module to handle the 12A–15A+ peak current of the A2212 BLDC motor without thermal burnout:

1. **Locate the Factory Shunt:** Identify the surface-mount `R100` ($0.1\,\Omega$) shunt resistor across `VIN+` and `VIN-` on the CJMCU-219 board.
2. **Desolder `R100`:** Apply flux and remove the factory shunt using a hot-air station or wide chisel-tip soldering iron, then clean the pads with solder wick.
3. **Solder `R010`:** Install a **$0.01\,\Omega$ (`R010`) 3W SMD2512 sense resistor** with solid thermal fillets. This reduces shunt power dissipation by $10\times$ ($P = I^2 R$) and expands the measurable current ceiling to **32A** (compensated by a $10\times$ software multiplier in the ESP32 firmware).
4. **Verify Continuity:** Check across `VIN+` and `VIN-` with a multimeter and confirm no adjacent I2C pins (`SDA`, `SCL`, `VCC`, `GND`) are bridged.

---

## Phase 2: 3D-Printed Mechanical Cantilever Assembly

<p align="center">
  <img src="Full-Assembly-Rendering.jpg" width="320" alt="DEP Digital Twin CAD Rendering">
  <img src="test-stand.jpg" width="320" alt="3D-Printed Cantilever Thrust Stand">
</p>

All structural parts are 3D-printed in **PLA** (50%+ infill recommended) to damp motor vibration and apply axial thrust perpendicular to the 5 kg straight-bar load cell. STL, STEP, and Fusion 360 source files are located in `3D_Model/`.

1. **Anchor the Bottom Stand:** Clamp `3D_Model/Bottom Stand.stl` securely to the edge of a sturdy workbench using heavy-duty C-clamps.
2. **Mount the Load Cell (Fixed End):** Insert the lower end of the `80 mm` load cell vertically into the Bottom Stand pocket and fasten with two **M4×25 bolts** and **M4 hex nuts**.
3. **Attach the Horizontal Motor Mount (Floating End):** Slip `3D_Model/Motor Mount.stl` over the floating upper end of the load cell and fasten with two **M5×30 bolts** and **M5 hex nuts**.
4. **Mount the BLDC Motor:** Bolt the **A2212 1000KV motor** horizontally onto the circular face of the PLA Motor Mount using the Ø3 mm mounting holes.

> [!IMPORTANT]
> **Do NOT attach the 1045 propeller yet.** Complete all electrical wiring, EMI verification, and ESC arming checks with an unloaded shaft first.

---

## Phase 3: High-Current, Safety Switch & EMI-Resistant Logic Wiring

1. **AC Mains Power (SMPS Input):** Connect Live (L), Neutral (N), and **Earth (E)** to the 12V 25A SMPS. Earth grounding is required for electrical safety and PWM switching-noise suppression.
2. **High-Current Power Path (12AWG) & Safety Switch:**
   - Route SMPS `V+` through the **20A Illuminated Toggle Switch** (`Pin 1` → `Pin 2`), then to `INA219 VIN+` → `INA219 VIN-` → `30A ESC V+`.
   - Connect the switch's third offset LED ground pin (`Pin 3`) to SMPS `V-`.
   - Route SMPS `V-` directly to `30A ESC V-`.
3. **3.3V Logic Power & Common Ground:**
   - Power `HX711 VCC` and `INA219 VCC` strictly from the ESP32 `3V3` rail.
   - Tie `ESP32 GND`, `HX711 GND`, `INA219 GND`, and `ESC -ve` to a single common ground reference.

> [!CAUTION]
> **Isolate the ESC 5V BEC (`+ve`):** Leave the `+5V` BEC wire on the 30A ESC completely disconnected. The ESP32 uses **3.3V logic**; feeding 5V into the sensors or GPIO pins will permanently damage the board.

> [!TIP]
> **EMI Isolation for the Load Cell:** Keep the four analog load cell wires (`E+`, `E-`, `A+`, `A-`) at least **5–10 cm away** from the 12V power leads and ESC motor phase wires. Mount the HX711 close to the load cell, twist the `A+/A-` and `E+/E-` wire pairs tightly, and cross power cables at 90° if a crossover is unavoidable.

---

## Phase 4: Flashing the ESP32 Edge Firmware

1. **Clone the Repository:**
   ```bash
   git clone [https://github.com/MechEngineerDhruv/dep-evtol-digital-twin.git](https://github.com/MechEngineerDhruv/dep-evtol-digital-twin.git)
   cd dep-evtol-digital-twin
   ```
2. **Open Latest Firmware:** Open `Arduino_Code/DTI_Main_Code_ESP32_New/DTI_Main_Code_ESP32_New.ino` in the Arduino IDE.
3. **Select Board & Core:** Install **esp32** by Espressif Systems (**v3.x.x**, required for the `ledcAttach(ESC_PIN, 50, 16)` API) and select **ESP32 Dev Module**.
4. **Install Required Arduino Libraries:** `Adafruit INA219`, `HX711_ADC`, and `ArduinoJson` (v6.x).
5. **Upload & Free Port:** Flash the ESP32 (hold **BOOT** if `Connecting...` stalls), then close the Arduino Serial Monitor completely so the `COM` port is free for Python.

---

## Phase 5: Python Digital Twin Setup (NiceGUI Desktop, Simulator, 3D CAD & MQTT)

1. **Create & Activate a Virtual Environment (Recommended):**
   ```bash
   python -m venv venv
   # Windows PowerShell:
   venv\Scripts\activate
   # macOS / Linux:
   source venv/bin/activate
   ```
2. **Install Dependencies:**
   ```bash
   pip install --upgrade -r requirements.txt
   ```
   *(Optional libraries `trimesh` for `.obj` CAD files and `scipy` for Savitzky-Golay filtering are included in `requirements.txt`, with pure-NumPy fallbacks built into `Main_Code_21.py` if absent.)*
3. **Optional — Start MQTT Broker for Ansys Co-Simulation:** Start **Eclipse Mosquitto** locally on port `1883`. For multi-PC Ansys Twin Builder co-simulation over LAN/Tailscale, configure `mosquitto.conf` with `listener 1883 0.0.0.0` and `allow_anonymous true`. If Mosquitto is offline, the app automatically continues using the local Python 3D LPTN thermal twin.
4. **Launch the Desktop Application:**
   ```bash
   python Python_Code/Main_Code_21.py
   ```
   *(On Windows without activating `venv`, run `venv\Scripts\python.exe Python_Code\Main_Code_21.py`.)*
5. **Hardware-Free Evaluator Demo (No ESP32 Required):**
   - Open **⚙️ ESP32 & Demo**, switch **Telemetry Source Mode** to **🧪 Synthetic 50 Hz Simulator** (or upload a saved CSV for **📼 Offline CSV Replay**), and click **▶️ Start Link**.
   - Open **✈️ Flight & Sweep** to test motor switching, throttle sliders, the 22s Hover Cycle, or a Custom Step Sweep, then stop the link and export a **📄 Engineering Test Report (HTML/PDF)** from **💾 Data & Report**.

---

## Phase 6: Calibration, CAD Alignment & Live Testing Protocol

### Step 1: Dry Run & EMI Check (No Propeller)
1. Confirm the 1045 propeller is **removed**, plug in the ESP32 USB, and power the 12V SMPS.
2. Flip the **20A Toggle Switch ON** and wait 3 seconds for the ESC 3-beep initialization chime (`1000 µs` arming signal).
3. Open **✈️ Flight & Sweep** and select your **⚡ Motor Under Test** (default: `A2212 1000KV`).
4. Open **⚙️ ESP32 & Demo**, enter your `COM` port (`115200` baud), and click **🔌 Verify ESP32**.
5. Click **▶️ Start Link** in the pinned top bar and verify the status badge climbs to **`🟢 ~50 Hz`** with steady `~12.0 V` and `0.00 A`.
6. Slowly raise **Throttle Override (PWM)** up to `1800 µs` with no propeller attached—verify smooth rotation and confirm thrust stays within **±1–2 g** of zero (verifying EMI isolation), then return to `1000 µs`.

### Step 2: Guided Load Cell Calibration & Exact CAD Setup
1. With the motor stopped (`1000 µs`), open **⚖️ Load Cell Cal**, click **⚖️ Zero / Tare Scale**, hang a known reference weight (e.g., `500 g`), enter its mass, and click **🧮 Compute & Apply New Cal Factor**. The corrected factor is automatically saved to `rig_config.json`.
2. Open **🧩 CAD & Presets** and upload your motor `.stl`/`.obj` and `3D_Model/Motor Mount.stl`. Confirm the **CAD Export Units** (`mm`, `cm`, or `m`) match the 3D axis scale (an A2212 bell spans ~`27.5 mm`). Uploaded files are cached automatically in `saved_cad/`, and all 12 **Rot X/Y/Z** and **Off X/Y/Z** values auto-save to `rig_config.json`.

### Step 3: Propeller Installation (Tractor Configuration)
1. Flip the **20A Toggle Switch OFF** and click **⏹️ Stop Link**.
2. Mount the **1045 propeller** with printed markings facing **outward** (away from the vertical stand) so propwash blows backward across the motor bell and PLA mount. *(Swap any two motor phase leads if airflow reverses.)*

### Step 4: Live Sweeps, Watchdogs & One-Click Engineering Reports
> [!WARNING]
> Confirm the `60×60 mm` PLA base is C-clamped tightly to the workbench and stand clear of the propeller rotational plane before energizing the SMPS.

1. Flip the 20A switch ON and click **▶️ Start Link**.
2. **Manual Sweeps / Hover Cycle / Custom Step Sweep:** Step the PWM slider, click **🤖 Run 22s Hover Cycle** (5 s spool-up `1200 µs` → 3 s climb `1800 µs` → 10 s hover `1500 µs` → 4 s descent `1200 µs` → disarm `1000 µs`), or run a repeatable **📊 Custom Step Sweep** in **✈️ Flight & Sweep**.
3. **Closed-Loop Thermal & Electrical Protection:** Keep **🛡️ Auto-Protect ON** in **🔥 Thermal & Safety** for automatic `52 °C` PWM derating and `55 °C` / over-current / brownout auto-disarm. If excessive vibration occurs, slap the physical **20A Toggle Switch OFF** or click the pinned red **🚨 EMERGENCY STOP** button.
4. **Full-Run Analysis, CSV & Engineering Report Export:** Click **⏹️ Stop Link** to render the complete recorded dataset in the Seaborn correlation heatmap & 95% CI regression plots, then open **💾 Data & Report** to download the lossless 50 Hz CSV log or export a **📄 One-Click Engineering Test Report (HTML/PDF)**.

---

## 🔧 Troubleshooting & Bench FAQ

| Issue | Likely Cause | Fix |
| :--- | :--- | :--- |
| **`Serial Connection Failed: Access Denied`** | Arduino IDE Serial Monitor or another Python instance holds the COM port. | Close Serial Monitor / old processes and re-click **🔌 Verify ESP32**. |
| **Thrust drifts wildly when motor spins (no prop)** | EMI from 12V / ESC phase wires coupling into unshielded HX711 analog leads. | Twist `E+/E-` and `A+/A-` pairs, separate ≥5–10 cm from 12AWG wires, and confirm SMPS AC Earth is connected. |
| **3D PLA mount looks completely cold away from flange** | **CAD Export Units** set to `cm` or `m` on an STL/OBJ exported in `mm` (scales distances by 10×/1000× against `22 mm` decay constant). | Check the 3D axis numbers (`A2212` ≈ `27.5 mm` across) and switch **CAD Export Units** back to `mm`. |
| **3D viewport lags when rotating high-poly `.OBJ` files** | Unchecking **Auto-Optimize Mesh** renders >40,000 raw triangles per WebGL frame. | Re-check **Auto-Optimize Mesh (`≤3.5k` tris/part)** or set **3D Thermal Restyle** to `Every 2.0s`. |
| **MQTT Broker Offline warning on Start Link** | Mosquitto service is not running locally on port `1883`. | Safe to ignore for standalone testing—the local Python LPTN 3D thermal twin continues normally. |
| **Need to reset cached CAD or calibration** | Stale `rig_config.json` or wrong uploaded mesh in `saved_cad/`. | Click **🗑️ Clear Saved CAD** in **🧩 CAD & Presets**, or delete `rig_config.json` and relaunch. |

---

## 📈 Version Evolution

| Milestone | Key Upgrades |
| :--- | :--- |
| **`v1` – `v17` (Streamlit)** | Initial ESP32 50 Hz UART link, HX711 calibration, 2nd-degree aerodynamic fits, MQTT Ansys co-simulation, 2-node LPTN thermal solver, and exact-CAD `Mesh3d` mapping. |
| **`v18` (NiceGUI Migration)** | Re-architected from Streamlit to event-driven NiceGUI with delta-only `Plotly.restyle()`, draggable split workspace, voxel mesh decimation, and zero opacity flashing. |
| **`v19` (Standalone Desktop)** | Native Windows `pywebview` (Edge WebView2) 1600×950 desktop window and explicit 15-stop Ansys/Google `TURBO_COLORSCALE` with locked `cmax=120.0 °C`. |
| **`v20` – `v21` (Current Suite)** | Closed-loop **Auto-Protect** (52 °C derating, 55 °C Auto-E-Stop, over-current, brownout, heartbeat), **Multi-Motor Profile Engine** (5 presets + Custom), **50 Hz Simulator & CSV Replay**, **Physical vs. Virtual Residual Monitor**, **Custom Step-Sweep Builder**, **A/B Baseline Overlay**, **Signal Filtering + Vibration KPI**, **Guided Calibration**, **One-Click HTML/PDF Report**, and **Auto-Persistence (`rig_config.json` + `saved_cad/`)**. |

---

## 👤 Author & Affiliation

**Dhruv UP**  
Department of Mechanical Engineering  
Atria Institute of Technology, Bengaluru, Karnataka, India  
GitHub: [@MechEngineerDhruv](https://github.com/MechEngineerDhruv)