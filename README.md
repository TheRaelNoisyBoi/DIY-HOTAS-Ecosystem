# DIY Flight Control Ecosystem - Firmware Architecture

<p align="center">

<img height="720" alt="Hangar_v3" src="https://github.com/user-attachments/assets/4b4ac51c-df2a-4548-ae19-4cc29e991bdc" />
  
</p>

This repository holds the firmware, technical documentation, configuration app releases and Bill of Materials (BOM) for a family of DIY flight simulation controllers: an HFB (haptic feedback) joystick with interchangeable grips, a twin-engine throttle, a helicopter collective, rudder pedals and a force feedback (FFB) joystick base.

**About the Project:**
This ecosystem is a personal project that is still actively developed and keeps evolving. It was born purely out of a lifelong passion for aviation. Being based in Chile, South America, importing high-end commercial flight simulation hardware is notoriously difficult and prohibitively expensive due to extreme shipping costs and import taxes. What started as a personal quest to bring the aircraft cockpit to my desk using accessible, off-the-shelf electronics has naturally grown into the ecosystem you see today.

**Note:** This repository covers only the software and the electronics documentation. The mechanical 3D files (STLs) and the assembly instructions are distributed via Cults3D.

[Get the 3D Assets on Cults3D](https://cults3d.com/en/users/NoisyBoeh/3d-models)

---

## What's New

* **FFB Joystick Base 1.1.5: first release.** A force feedback base that Windows sees as a standard DirectInput force feedback controller, validated in DCS World. See [Force Feedback (FFB) Joystick Base](#5-force-feedback-ffb-joystick-base).
* **Tactical MFD Control Hub v2.0:** new HFB page with real-time haptics for **DCS World** and **MSFS 2020 / 2024** (SimConnect), FFB base configuration and guided setup, and per-aircraft profiles.
* **HFB Joystick and Throttle firmware v2.1:** new **One Euro** adaptive filter (smooth at rest, minimal lag when moving), 1 kHz HID reports and lower latency. The first boot of v2.1 resets the settings to the defaults. The HFB Joystick keeps its calibration; the Throttle must be calibrated again.
* **BOM:** the joystick BOMs now mark each part as **Grip**, **Base** or **Grip + Base**, and the FFB base has its own BOM.

---

## Quick Start

1. **Build** the device using the assembly instructions included with the Cults3D files.
2. **Read the guide** for your device in [`DOCS/`](./DOCS): wiring, I2C addresses, firmware upload and configuration.
3. **Flash the firmware** from [`FIRMWARE/`](./FIRMWARE) with the Arduino IDE (board: *Arduino Leonardo*).
   The FFB base uses two sketches, `05_FFB_Setup` and then `06_FFB_Joystick`, and a different Joystick library (see [Dependencies](#dependencies--libraries)).
4. **Download the configuration app** from [Releases](../../releases) to calibrate the device and tune its settings.

---

## Repository Contents

| Folder | Contents |
|---|---|
| [`FIRMWARE/`](./FIRMWARE) | Arduino sketches for each device, plus the `I2C_Scanner` diagnostic sketch |
| [`DOCS/`](./DOCS) | Electronics, Firmware & Configuration Guide for each device, and the Cockpit Setup & Accessories Guide (PDF) |
| [`BOM/`](./BOM) | Bill of Materials for each device and grip model (CSV) |
| [`DCS/`](./DCS) | DCS World telemetry export script for the real-time haptics |
| [Releases](../../releases) | Tactical MFD Control Hub configuration app for Windows (`.exe`) and firmware release notes |

---

## Core Architecture

The whole ecosystem is built around the affordable Arduino Pro Micro (ATmega32U4) microcontroller. Every device appears in Windows as a standard USB HID game controller, so it works with any flight simulator without drivers:
* The joystick, throttle, collective and rudder pedals use the `Joystick` library by Matthew Heironimus.
* The FFB base uses the `JoystickWithFFB` library by YukMingLaw, which adds the USB HID PID (Physical Interface Device) force feedback reports. Through them, DirectInput simulators such as DCS World send their force effects to the base.

To overcome the limited I/O of the microcontroller, the architecture relies on the I2C bus. Through modular I2C expansions, the system can manage:
* High-density button matrices via I/O expanders (PCF8575).
* High-precision 16-bit analog-to-digital conversions for the flight axes (ADS1115 with SS49E hall sensors).
* Magnetic angle encoders for the FFB gimbal (AS5600 behind a TCA9548A multiplexer).
* Haptic feedback controllers for physical immersion (DRV2605L).

Every device stores its calibration and settings in EEPROM and is configured over USB serial, either with the **Tactical MFD Control Hub** app or with plain serial commands.

---

## Hardware Modules

| Device | Firmware | Axes | Buttons | I2C devices | Guide |
|---|---|---|---|---|---|
| HFB Joystick | `01_HFB_Joystick.ino` | 6 (X, Y, Z, Rx, Ry, Rz) | 28 + 1 hat | 0x20, 0x21, 0x48, 0x49, 0x50, 0x5A | [PDF](./DOCS/HFB_Joystick_Electronics_Firmware_Configuration_Guide.pdf) |
| Twin Engine Throttle | `02_Throttle.ino` | 6 (X, Y, Z, Rx, Ry, Rz) | 31 + 1 hat | 0x20, 0x21, 0x4A | [PDF](./DOCS/Throttle_Electronics_Firmware_Configuration_Guide.pdf) |
| Black Shark Collective | `03_Collective.ino` | 2 (Rx, Ry) | 32 | 0x20, 0x21 | [PDF](./DOCS/Collective_Electronics_Firmware_Configuration_Guide.pdf) |
| Rudder Pedals | `04_Rudder_Pedals.ino` | 3 (Rudder, Rx, Ry) | — | — | [PDF](./DOCS/Rudder_Pedals_Electronics_Firmware_Configuration_Guide.pdf) |
| FFB Joystick Base | `05_FFB_Setup.ino`, `06_FFB_Joystick.ino` | 5 (X, Y, Rx, Ry, Rz) | 28 + 1 hat | 0x70 (2× 0x36 behind it), 0x20, 0x21, 0x48, 0x50, 0x5A | [PDF](./DOCS/FFB_Base_Setup_Firmware_Configuration_Guide.pdf) |

### 1. HFB Joystick Base & Grips
Gimbal-based flight joystick with a modular grip interface, comparable to high-end commercial systems.
* **I/O Capacity:** Two ADS1115 16-bit ADCs (gimbal in the base, grip axes in the grip) and two PCF8575 expanders for up to 28 buttons. Each grip stores its own calibration in an AT24C32 EEPROM.
* **Mechanical Design:** Interchangeable quick-release grips connected through a 4-pin 360° pogo connector, so grips can be swapped without rewiring or recalibrating.
* **Haptics:** DRV2605L driver and ERM motor. Local mode (stick deflection + button effects) or real-time mode driven by DCS World or MSFS telemetry through the configuration app.
* **Grip Variants:** Grip models based on the geometry of the **Su-57 Felon**, **Su-27 Flanker**, **F-22 Raptor** and **F/A-18 Hornet**. The same grips also fit the FFB base.

<p align="center">
<img height="720" alt="Sticks" src="https://github.com/user-attachments/assets/862238b3-da74-4452-a03e-fe7b341a8c90" />
</p>

### 2. Twin Engine Throttle
Multi-axis control for engine and avionics management.
* **I/O Capacity:** Up to 31 programmable digital inputs and 6 analog axes. Hybrid input system: two hall-sensor throttle levers, rotary and flaps on an ADS1115 (0x4A), mini stick directly on the Arduino analog pins.
* **Throttle Variants:** Dual-throttle configurations based on the **Su-57 Felon** and **F-22 Raptor**.

<p align="center">
<img height="720" alt="Throttles" src="https://github.com/user-attachments/assets/dacdda7d-5a87-41d1-826e-7dd4c5c71089" />
</p>

### 3. Black Shark Helicopter Collective
Rotary-wing collective pitch lever with twist throttle.
* **I/O Capacity:** 2 analog axes (collective pitch and twist throttle, both hall-sensor based) and up to 32 digital inputs through two PCF8575 expanders in the grip.
* **Mechanical Design:** Swappable grip connected through a 4-pin 360° pogo connector.

<p align="center">
 <img height="720" alt="collective grip V2" src="https://github.com/user-attachments/assets/8dc8e75e-06f4-4db2-a991-6f350031d4f6" />
</p>


### 4. Rudder Pedals
Pedal assembly for the yaw axis and independent toe brakes.
* **I/O Capacity:** 3 independent hall-sensor analog axes mapped to Main Yaw (Rudder Axis), Left Toe Brake (Rx) and Right Toe Brake (Ry).

<p align="center">
  <img height="720" alt="Rudder Pedals v36" src="https://github.com/user-attachments/assets/047e73e6-7729-4134-9959-6f85a6beef7e" />
</p>

### 5. Force Feedback (FFB) Joystick Base
Active force feedback joystick base built with affordable, easy-to-find electronics. It works with simulators that use DirectInput (DirectX) force feedback, such as **DCS World**.
* **Drive:** Two RS-775 24 V motors with IBT-2 (BTS7960) drivers at a silent 20 kHz PWM, and a GT2 belt reduction of 12T / 190T (1:15.83).
* **Position:** Two AS5600 magnetic encoders on the gimbal, behind a TCA9548A I2C multiplexer.
* **Firmware:**
  * `FFB_Setup` guides the build in 4 steps: electronics, calibration, motors and dead-time measurement, then a travel test.
  * `FFB_Joystick` runs the force loop at 500 Hz. It applies spring gain curves per axis and side (following the trim centre sent by the sim), velocity damping, a slew limit, IBT-2 dead-time compensation and a hard speed cap.
* **Safety:**
  * The motors are always OFF after power-up and must be enabled with `START`.
  * An automatic **SAFETY STOP** triggers if a spring pushes the stick away from its centre.
  * A safety switch sits on the 24 V line.
* **Grips:** Works with every Noisy Boi grip (buttons, hat, Rx / Ry / Rz and grip vibration). The grip twist axis (Z) is not read by the FFB base.

<p align="center">
  <img height="720" alt="FFB Joystick Base FINAL" src="https://github.com/user-attachments/assets/81861a97-d668-4743-9024-d6c802ef2795" />
</p>

---

## Tactical MFD Control Hub (Configuration App)

A Windows desktop app styled as a fighter-jet multifunction display. It detects which device is connected and is organised in five pages:

| Page | What it does |
|---|---|
| **LINK** | Connection to the device and simulator source (AUTO, DCS or MSFS) |
| **CTRL** | Calibration wizard, axis inversion, filters (One Euro or EMA, depending on the device), jitter threshold, ATB modes |
| **HFB** | Real-time haptics: master switch, 8 effects with their own intensity (10–150 %), thresholds |
| **FFB** | FFB base: START / STOP, gains, spring gain curves, drive settings, profiles, guided setup |
| **MON** | Live instruments (SIM), axes / hats / buttons (INPUT) and device summary (STAT) |

<table>
  <tr>
    <td align="center" width="50%"><img src="./DOCS/images/gui_hfb.png" alt="HFB page"><br><sub><b>HFB</b>: real-time haptic effects for DCS and MSFS</sub></td>
    <td align="center" width="50%"><img src="./DOCS/images/gui_ffb_force.png" alt="FFB force page"><br><sub><b>FFB › FORCE</b>: motor START / STOP and force feedback gains</sub></td>
  </tr>
  <tr>
    <td align="center"><img src="./DOCS/images/gui_ffb_curve.png" alt="FFB spring gain curve"><br><sub><b>FFB › CURVE</b>: spring gain curve per axis and side</sub></td>
    <td align="center"><img src="./DOCS/images/gui_ffb_setup.png" alt="FFB setup"><br><sub><b>FFB setup</b>: guided 4-step setup of a new base</sub></td>
  </tr>
  <tr>
    <td align="center"><img src="./DOCS/images/gui_ctrl_filters.png" alt="Filter settings"><br><sub><b>CTRL › FILT</b>: One Euro filter and jitter threshold</sub></td>
    <td align="center"><img src="./DOCS/images/gui_profiles.png" alt="Profiles"><br><sub><b>Profiles</b>: FFB curves and HFB effects per aircraft</sub></td>
  </tr>
</table>

Profiles store the FFB spring gain curves and the HFB effects, so you can keep one per aircraft. They are `.json` files in `%APPDATA%\NoisyBoi_MFD_Hub\profiles` and can be shared with other pilots.

**Download:** get the latest `Tactical MFD Control Hub.exe` from the [Releases](../../releases) page (Windows 10/11, 64-bit, no installation required). The app is free to use and is distributed as a compiled executable; it is not covered by this repository's source license.

> Windows SmartScreen may show "Windows protected your PC" the first time, because the executable is not code-signed. Click **More info → Run anyway**. Each release lists the file's SHA-256 checksum so you can verify your download.

All settings are stored on the devices themselves, so the app is only needed for configuration, for the real-time haptics and for applying FFB profiles.

---

## Real-Time Haptics (DCS World and MSFS)

The HFB Joystick, and any grip with a DRV2605L on the FFB base, can vibrate in response to gun fire, stores release, touchdown, G-load, AoA buffet, stall / departure, taxiing and ground roll. The configuration app must be running during the flight.

* **DCS World:** install the telemetry export script in [`DCS/`](./DCS) as described in [`DCS/README.md`](./DCS/README.md). The script chains with other exporters (SRS, Tacview, DCS-BIOS).
* **MSFS 2020 / 2024:** the app connects directly through SimConnect. Nothing has to be installed in the simulator. Gun fire and stores release are not available in MSFS.

---

## Bill of Materials (BOM)
Each device and grip model has its own CSV with all the electrical components and hardware, quantities and purchase links. This allows for efficient parts sourcing and project budgeting.

* **Joystick BOMs** (`Felon`, `Flanker`, `Hornet`, `Raptor`) have a `Part` column:
  * `Grip`: parts that go in the grip;
  * `Base`: parts of the spring gimbal base;
  * `Grip + Base`: screws used in both.
* **Grip on the FFB base:** buy the `Grip` and `Grip + Base` rows of your grip's BOM, plus everything in `FFB Joystick Base.csv`. Skip the `Base` rows.
* **Extra grip for a base you already have:** the `Grip` rows are enough.
* In the `Quantity` column, `Yes` means "buy an assortment / a pack".

[Access the BOM folder](./BOM)

---

## Firmware Setup

* **Board:** Tools → Board → *Arduino Leonardo* (the Pro Micro uses the same bootloader).
* **USB identity:** give each device its own name and PID with a `boards.local.txt` file next to the AVR core's `boards.txt`, so Windows and games don't mix them up. Suggested values (VID `0x2342`):

| Device | PID | USB product name |
|---|---|---|
| HFB Joystick | `0x8038` | `HFB Joystick` |
| Twin Engine Throttle | `0x8039` | `Twin Engine Throttle` |
| Black Shark Collective | `0x803A` | `Black Shark Collective` |
| Rudder Pedals | `0x803B` | `Rudder Pedals` |
| FFB Joystick Base | `0x803C` | `FFB Joystick Base` |

* **Wiring check:** upload [`FIRMWARE/I2C_Scanner.ino`](./FIRMWARE/I2C_Scanner.ino) and open the Serial Monitor at 115200 baud. The expected addresses for each device are listed in the sketch header and in the table above. On the FFB base, `FFB_Setup` step 1 (`CHECK`) also tests the encoders behind the multiplexer.
* **Version:**
  * The Collective, the Rudder Pedals and the FFB base print the installed firmware version with `STATUS` (`Firmware: …`).
  * The HFB Joystick and Throttle version (v2.1) is shown in the sketch header.
* **FFB base upload:** both FFB sketches use about 99 % of the Pro Micro's program memory. If an upload does not start, press the reset button once when the IDE starts uploading to force the bootloader.

Step-by-step instructions are in each device's guide in [`DOCS/`](./DOCS).

---

## Command Line Interface (CLI)
Every device implements a serial command interface, accessible from any serial terminal (e.g., the Arduino IDE Serial Monitor). This is what the configuration app uses behind the scenes. All parameters are written to the internal EEPROM, so they persist across power cycles without recompiling.

**Serial Connection Parameters:**
* **Baud Rate:** 115200
* **Line Ending:** Newline (`\n`) or Both NL & CR
* Commands are not case-sensitive.

### HFB Joystick and Throttle (firmware v2.1)

| Command | Description |
|---|---|
| `STATUS` | Prints the filter settings, jitter threshold, ATB modes and axis inversion states. The Joystick also prints the haptic mode; the Throttle prints its calibration ranges. |
| `CAL` | Starts the interactive calibration. Move each requested axis to both ends, then press Enter (empty line) to save it. |
| `FIL1 <0.05–20>` | One Euro minimum cutoff (Hz) of the primary axes (Joystick: gimbal X, Y; Throttle: analog X, Y). Lower = smoother at rest. Example: `FIL1 1.5` |
| `FIL2 <0.05–20>` | One Euro minimum cutoff (Hz) of the ADS1115 axes (Joystick: grip Z, Rx, Ry, Rz; Throttle: Z, Rx, Ry, Rz). |
| `BETA1 <0–50>` | One Euro speed coefficient of the primary axes. Higher = less lag when the axis moves. Example: `BETA1 3.0` |
| `BETA2 <0–50>` | One Euro speed coefficient of the ADS1115 axes. |
| `JITTER <n>` | Output hysteresis in HID units (range ±16384). Example: `JITTER 4` |
| `VCC` | Prints the measured USB supply voltage (mV), used by the supply compensation of the ADS1115 axes. |

### Collective and Rudder Pedals

| Command | Description |
|---|---|
| `STATUS` | Prints the firmware version, filter coefficients, jitter threshold, axis inversion states and calibration ranges. |
| `CAL` | Interactive calibration of all axes in order (collective Rx → Ry, pedals Rudder → Rx → Ry). |
| `FIL1 <0.01–1.00>` | Alpha coefficient of the primary Exponential Moving Average filter. Lower = heavier smoothing, `1.00` = raw. Example: `FIL1 0.35` |
| `FIL2 <0.01–1.00>` | Alpha coefficient of the secondary axes filter. |
| `JITTER <0–500>` | Hysteresis window (dynamic deadband) in output units (range ±16384). Example: `JITTER 15` |

### Device-Specific Commands

| Device | Axis inversion | Other |
|---|---|---|
| HFB Joystick | `INV_X`, `INV_Y`, `INV_Z`, `INV_RX`, `INV_RY`, `INV_RZ` | `ATB1` (mini stick → hat), `ATB2` (brake lever → button 28), `HAPTIC_RTP_ON`, `HAPTIC_RTP_OFF`, `RTP <0–127>` |
| Twin Engine Throttle | `INV_X`, `INV_Y`, `INV_Z`, `INV_RX`, `INV_RY`, `INV_RZ` | `ATB1` (mini stick → hat) |
| Black Shark Collective | `INV_RX` (collective), `INV_RY` (twist throttle) | — |
| Rudder Pedals | `INV_RUDDER`, `INV_RX` (left toe brake), `INV_RY` (right toe brake) | — |

**HFB Joystick calibration:** `CAL` opens a menu: `1` = base (X, Y), `2` = grip (Z, Rx, Ry, Rz). For an axis the grip doesn't have, send `d` to disable it instead of saving.

**Haptics:** `HAPTIC_RTP_ON` / `HAPTIC_RTP_OFF` / `RTP <value>` control the haptic motor in real time; the app uses them for the DCS and MSFS haptics.

### FFB Joystick Base

The full reference, with ranges and reference values, is in the [FFB Base guide](./DOCS/FFB_Base_Setup_Firmware_Configuration_Guide.pdf).

| Sketch | Main commands |
|---|---|
| `05_FFB_Setup` | `SETUP` (runs the steps that are not done yet), `CHECK`, `CAL`, `MOTORS`, `MEASURE`, `TRAVEL`, `GRIP`, `MON`, `STATUS`, `RESET`. `C` + Enter cancels any running command. |
| `06_FFB_Joystick` | `START` / `STOP` (motors), `STATUS`, `DEFAULTS`; gains `TG`, `SG`, `PG`, `CG`, `PF`; spring gain curves `CURVE <XP\|XN\|YP\|YN> v0 … v8`; drive `DCAP` (speed cap, 1–50 %), `VD`, `SLEW`, `FFBMS`, `MINE`, `DTX`, `DTY`; grip filter `GFIL`, `GBETA`, `GJIT`; `INV_AX`, `INV_AY`, `ATB1`, `ATB2` |

`DG` and `IG` have no effect with this library (use `VD` for damping), and `FG` should stay at 0.

---

## Dependencies & Libraries
To compile the firmware, the following libraries are required:

| Library | Author | Used by | Install |
|---|---|---|---|
| [Joystick](https://github.com/MHeironimus/ArduinoJoystickLibrary) | Matthew Heironimus | Joystick, Throttle, Collective, Rudder Pedals | Download the ZIP from GitHub → Sketch → Include Library → Add .ZIP Library |
| [JoystickWithFFB](https://github.com/YukMingLaw/ArduinoJoystickWithFFBLibrary) | YukMingLaw | FFB base (`06_FFB_Joystick`) | Download the ZIP from GitHub → Add .ZIP Library |
| [PCF8575](https://github.com/RobTillaart/PCF8575) | Rob Tillaart | Joystick, Throttle, Collective | Library Manager (several libraries share this name: install Rob Tillaart's) |
| [ADS1X15](https://github.com/RobTillaart/ADS1X15) | Rob Tillaart | Joystick, Throttle | Library Manager |
| [Adafruit_DRV2605](https://github.com/adafruit/Adafruit_DRV2605_Library) | Adafruit | Joystick | Library Manager |

> **Important:** both Joystick libraries use the same header name (`Joystick.h`), so only one of them can be installed at a time. Remove (or move out of `Documents\Arduino\libraries`) the traditional Joystick library before compiling `06_FFB_Joystick`, and swap them back to flash the other devices. `05_FFB_Setup` does not use any Joystick library, and the FFB sketches drive the grip chips directly, without the PCF8575, ADS1X15 or DRV2605 libraries.

`Wire` and `EEPROM` are built into the Arduino AVR core.

---

## License
The firmware and documentation in this repository are released under the [GNU GPL v3](./LICENSE). The JoystickWithFFB library is used unmodified under its own license (LGPL-3.0). The Tactical MFD Control Hub executable published in Releases is freeware and is not covered by this license.

---

A sincere thank you to everyone in the flight simulation and DIY community on Cults3D who has downloaded the designs, shared feedback, and supported this project. Your continuous engagement directly drives the active development and refinement of these hardware modules.

Thank you for trusting my work and helping bring these projects to life!

---

*Designed and engineered by NoisyBoeh.*

