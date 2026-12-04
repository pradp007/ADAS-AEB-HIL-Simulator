# 🚗 Closed-Loop ADAS Autonomous Emergency Braking (AEB) HIL Simulator

**Tech Stack:** `Unity 6 (C#)` • `Dual ESP32 (C++)` • `ISO 11898 CAN Bus @ 500 kbps (MCP2515)` • `ISO 22839 AEB / FCW`

A real-time **Hardware-in-the-Loop (HIL) test bench** for validating an **ISO 22839 Autonomous Emergency Braking (AEB)** and **Forward Collision Warning (FCW)** controller.

A **1,400 kg (1.4-ton)** rigid-body vehicle with a **12-beam path-corridor 77 GHz radar model** running at **50 Hz** in **Unity 6** communicates over a USB-to-CAN gateway with two physical **ESP32** microcontrollers networked via **MCP2515 CAN controllers** at **500 kbps**. Braking commands computed on the standalone Brake ECU feed back into the virtual vehicle in real time to close the control loop.

> 🎬 **Hardware & Simulation Demo:** Check the [Media/](ADAS_HIL_AEB/Media/) folder in this repository for the split-screen HIL test video showing the Unity 6 simulator running alongside the physical Dual-ESP32 CAN bus breadboard.

---

## 📊 Closed-Loop HIL Validation Telemetry (`50 Hz`)

![Closed-Loop HIL AEB Validation](ADAS_HIL_AEB/Telemetry/aeb_hil_telemetry_plot.png)

* **Event Trigger (`Sample 25`):** Pedestrian enters the `±1.05 m` ego lane corridor at `14.5 m` ahead while cruising at `45 km/h`.
* **ECU Response:** Brake ECU (`ESP32 #2`) computes critical `TTC < 1.35 s` and broadcasts `100%` brake torque over CAN (`ID 0x201`).
* **Kinematic Stop (`Samples 25–98`):** The `1,400 kg` plant decelerates linearly at `8.0 m/s²` (`11,200 N`) down to a **`0.0 km/h` standstill** with **`~4.9 m` safe clearance**, holding brakes latched until the pedestrian clears the lane (`Sample 101`).

---

## ✨ Key Engineering Highlights

* **1.4-Ton Rigid-Body Vehicle Plant (`1,400 kg`):** Simulates longitudinal inertia, lateral tire grip, Drive (`D`) / Reverse (`R`) gear states, and `8.0 m/s²` (`11,200 N`) peak braking deceleration.
* **12-Beam Path-Corridor Radar Filtering:** Sweeps across the `1.8 m` front bumper (`±12°` FOV) using dot-product lateral lane filtering (`±1.05 m` corridor) to suppress out-of-path false positives (**Yellow** adjacent-lane monitoring vs. **Red** in-path collision targets).
* **Dynamic Pedestrian Cut-In & Stationary Obstacle Scenarios:** Validates sudden lateral pedestrian crossings as well as stationary rear-end collision avoidance.
* **ISO 22839 Two-Stage State Machine with Standstill Hold:**
  * **Stage 1 (`FCW`):** Pre-warning with a `1.8 kHz` pulsed buzzer tone, flashing brake LEDs, and OLED `WARNING!` alert.
  * **Stage 2 (`AEB`):** `100%` emergency braking latched down to **`0.0 km/h` standstill**, automatically releasing once the obstacle clears the lane or the driver initiates evasive steering / reverse maneuvering.
* **Dual-Mode V-Model Validation:** Supports instant switching between **Software-in-the-Loop (`SIL`)** preview and **Hardware-in-the-Loop (`HIL`)** physical ECU execution, with automated **50 Hz `.csv` telemetry logging**.

---

## 🧠 ISO 22839 Control Logic & State Machine (`AEB_ECU.ino`)

At every `20 ms` (`50 Hz`) cycle, the standalone Brake ECU (`ESP32 #2`) computes **Time-to-Collision** ($\text{TTC} = \frac{d}{v_{\text{rel}}}$) and **Kinematic Stopping Distance** ($d_{\text{stop}} = \frac{v^2}{2a}$, where $a = 8.0\text{ m/s}^2$) to execute a 3-state intervention ladder:

| State ID | Stage | Activation Threshold | Brake Torque (`BrakeCmd`) | HMI & Actuator Response |
| :---: | :--- | :--- | :---: | :--- |
| **`0`** | **SAFE** (Monitoring) | $\text{TTC} \ge 2.4\text{ s}$ and $d > d_{\text{stop}} + 10\text{ m}$ (or Reverse / Crawl $\le 10\text{ km/h}$) | `0%` (`0.0`) | OLED displays `[D]/[R]` gear, speed, distance & `ADAS OK`; LEDs & buzzer OFF |
| **`1`** | **FCW** (Warning + Pre-Brake) | $\text{TTC} < 2.4\text{ s}$ or $d \le d_{\text{stop}} + 10\text{ m}$ | `25%` (`0.25`) | Haptic brake pre-fill (`2,800 N`), OLED `WARNING!`, flashing LEDs, `1.8 kHz` pulsed tone |
| **`2`** | **AEB** (Emergency Braking) | $\text{TTC} < 1.35\text{ s}$ or $d \le d_{\text{stop}} + 4\text{ m}$ | `100%` (`1.00`) | Full braking (`11,200 N`) latched to **`0.0 km/h` standstill**, inverted OLED alert, solid LEDs, `2.8 kHz` alarm |

* **Direct-to-AEB Cut-In Escalation:** During a sudden lateral pedestrian cut-in where the target enters the `±1.05 m` lane corridor already inside the critical $\text{TTC} < 1.35\text{ s}$ envelope, the controller bypasses Stage 1 (`FCW`) and fires `100%` AEB on the very first frame.
* **Standstill Latch & Auto-Release:** Once `State 2` triggers, braking remains latched even as `TTC` rises near `0 km/h`, releasing automatically only after the vehicle reaches a standstill or the obstacle clears the path corridor.


## 🏗️ System Architecture (50 Hz Closed Loop)

```text
┌─────────────────────────────────────┐         ┌──────────────────────────────────────┐
│      UNITY 6 PLANT SIMULATOR        │         │     ESP32 #1 — GATEWAY ECU           │
│                                     │  USB    │                                      │
│ • 1,400 kg Rigid-Body Physics       │ 115200  │ • Non-Blocking Ring-Buffer Parser    │
│ • 12-Beam Path-Corridor Radar       ├────────►│ • 16-Bit Signal Scaling & Packing    │
│ • Pedestrian Cut-In & Target Car    │         │ • MCP2515 SPI Master (500 kbps)      │
│ • Background Serial Reader Thread   │◄────────┤ • Bidirectional CAN ↔ USB Bridge     │
└─────────────────────────────────────┘         └──────────────────┬───────────────────┘
                                                                   │
                                                      ISO 11898 CAN Bus (500 kbps)
                                                       Twisted Pair (CAN_H / CAN_L)
                                                         120 Ω Terminated (J1 ON)
                                                                   │
                                                ┌──────────────────▼───────────────────┐
                                                │   ESP32 #2 — STANDALONE BRAKE ECU    │
                                                │                                      │
                                                │ • Unpacks 0x101 Speed, Dist, RelVel  │
                                                │ • Computes TTC & d_stop = v² / 2a    │
                                                │ • ISO 22839 Latched AEB State Logic  │
                                                │ • Drives OLED, Brake LEDs & Buzzer   │
                                                │ • Broadcasts Brake Torque (0x201)    │
                                                └──────────────────────────────────────┘
```

---

## 📡 CAN Bus Message Matrix (`500 kbps`, Standard 11-Bit IDs)

| CAN ID | Direction | DLC | Cycle | Byte Layout & Scaling | Description |
| :--- | :--- | :---: | :---: | :--- | :--- |
| **`0x101`** | Gateway (`Node 1`) ➔ Brake ECU (`Node 2`) | `6` | `20 ms` (50 Hz) | **Bytes 0–1:** `int16` Signed Speed (`cm/s`, scale `0.01`)<br>**Bytes 2–3:** `uint16` Radar Distance (`cm`, scale `0.01`)<br>**Bytes 4–5:** `int16` Closing Velocity (`cm/s`, scale `0.01`) | Live vehicle & radar telemetry from Unity plant |
| **`0x201`** | Brake ECU (`Node 2`) ➔ Gateway (`Node 1`) | `2` | `20 ms` (50 Hz) | **Byte 0:** `uint8` Brake Command (`0–100%`)<br>**Byte 1:** `uint8` ADAS State (`0=SAFE`, `1=FCW`, `2=AEB`) | Real-time braking torque & state feedback |

---

## 🔌 Hardware Wiring & Pinout

### 1. ESP32 to MCP2515 CAN Module (Identical on Node 1 & Node 2)

| ESP32 Pin | MCP2515 Pin | Function |
| :--- | :--- | :--- |
| **`VIN` (5V)** | `VCC` | 5V supply required by TJA1050 CAN transceiver |
| **`GND`** | `GND` | Common ground reference |
| **`GPIO 5`** | `CS` | SPI Chip Select |
| **`GPIO 23`** | `SI` (MOSI) | SPI Master Out Slave In |
| **`GPIO 19`** | `SO` (MISO) | SPI Master In Slave Out |
| **`GPIO 18`** | `SCK` | SPI Serial Clock |

### 2. CAN Bus Interconnection (`Node 1` ↔ `Node 2`)
* **`CAN_H` (MCP2515 #1)** ⟷ **`CAN_H` (MCP2515 #2)** *(Twisted pair)*
* **`CAN_L` (MCP2515 #1)** ⟷ **`CAN_L` (MCP2515 #2)** *(Twisted pair)*
* **`GND` (ESP32 #1)** ⟷ **`GND` (ESP32 #2)** *(Common ground)*
* **`J1` Termination Jumpers:** Installed (`ON`) on **both** MCP2515 boards (`120 Ω` at each bus end).

### 3. Brake ECU Actuators & HMI (`ESP32 #2` Only)

| Peripheral | ESP32 #2 Pin | Role |
| :--- | :--- | :--- |
| **0.96" SSD1306 OLED (I2C)** | `SDA → GPIO 21`, `SCL → GPIO 22`, `VCC → 3.3V` | Displays `[D]/[R]` gear, live speed, distance, `WARNING!`, and `EMERGENCY BRAKE APPLIED!` |
| **Brake Tail-Light LED** | `GPIO 12` (via `220 Ω`) + Onboard `GPIO 2` | Flashes during FCW; solid `HIGH` during AEB |
| **Passive Piezo Buzzer** | `GPIO 14` | `1.8 kHz` pulsed FCW chime; `2.8 kHz` continuous AEB alarm |

---

## 📂 Repository Structure

```text
├── Unity_Scripts/
│   ├── CarHILBridge.cs            # 1.4T vehicle dynamics, 12-beam radar, USB serial thread, CSV logger
│   └── PedestrianCutIn.cs         # Proximity-triggered lateral pedestrian crossing scenario
├── Firmware/
│   ├── Gateway_ECU.ino            # ESP32 #1 non-blocking USB-to-CAN (0x101 / 0x201) bridge
│   └── AEB_ECU.ino              # ESP32 #2 standalone AEB/FCW controller + SSD1306 OLED HMI
├── Telemetry/
│   ├── ADAS_Test_Log.csv          # Sample 50 Hz closed-loop test run log
│   └── aeb_hil_telemetry_plot.png # Speed, radar distance, and brake command validation chart
├── Media/
│   └── ADAS_HIL_Demo.mp4         # Split-screen hardware & simulation validation recording
└── README.md
```

---

## 🚀 How to Run

### 1. Flash the ESP32 Firmware (Arduino IDE)
1. Install **`autowp-mcp2515`**, **`Adafruit SSD1306`**, and **`Adafruit GFX Library`** via Arduino Library Manager.
2. Match the crystal frequency on your MCP2515 modules (`MCP_8MHZ` for `8.000 MHz` or `MCP_16MHZ` for `16.000 MHz`).
3. Flash `Firmware/Gateway_ECU.ino` to **ESP32 #1** and `Firmware/Brake_ECU.ino` to **ESP32 #2**, then close Arduino Serial Monitor.

### 2. Launch the Unity 6 HIL Plant
1. Attach `CarHILBridge.cs` to `EgoCar` and `PedestrianCutIn.cs` to `Pedestrian` in Unity 6.
2. In the **`CarHILBridge`** Inspector component:
   * Set **`Port Name`** to ESP32 #1's COM port (e.g., `COM4`).
   * Check **`Use Hardware ECU`** (`✓`) and uncheck **`Simulate ECU In Software`** (`☐`).
3. Press **Play (`▶`)**: **`W`** (Gas), **`S`** (Brake/Reverse), **`A`/`D`** (Steer), **`R`** (Reset).

---

## 🛡️ Engineering Trade-Offs & Future Roadmap (ISO 26262)
* **End-to-End (E2E) Frame Protection:** Adding a 4-bit rolling Alive Counter and CRC-8 checksum into bytes `6–7` of CAN ID `0x101`.
* **CAN Watchdog Timeout:** Entering a fail-safe degraded state on Node 2 if `0x101` frames stall for `>100 ms`.
* **Adaptive Surface Friction (`μ`):** Hardware toggle for **Dry (`8.0 m/s²`)** vs. **Wet (`4.0 m/s²`)** stopping distance profiles.
