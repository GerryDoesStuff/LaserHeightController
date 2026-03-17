# Laser Focus / Z-Axis Controller (Arduino Firmware + Python GUI)

This project has two parts that work together:

- **Arduino Mega firmware**: reads a Phoskey PDL-400 laser distance sensor over RS-485 and controls a Z-axis stepper motor (DRV8825) using closed-loop control.
- **Python GUI (PyQt + pyserial)**: connects to the Arduino via USB serial (COM port) and provides basic motion control plus a persistent table of saved positions.

---

## 1) Arduino Mega Firmware

### Purpose
- Communicate with **Phoskey PDL-400** via **half-duplex RS-485** (MAX485).
- Control a stepper motor along a Z-axis via **DRV8825**.
- Provide motion commands over USB serial:
  - `SET <mm>`: move to target and **maintain** position (feedback loop keeps holding).
  - `GO <mm>`: move to target **once** and stop maintaining.
  - `STOP`: stop motion and exit active modes.
  - `MOTOR_ON` / `MOTOR_OFF`: enable/disable the stepper driver.
- Provide position telemetry:
  - `STATUS`: prints current measured position and mode.

### Hardware wiring (as implemented)
**Arduino Mega ↔ DRV8825**
- `DIR` → D32  
- `STEP` → D34  
- `SLP` → D36 (kept HIGH by firmware)
- `EN`  → D46 (**active-low**; LOW=enabled, HIGH=disabled)
- `RST` → tied to 5V (hardware)

Microstepping is set by DRV8825 MS pins (hardware). Update `STEPS_PER_MM` accordingly.

**Arduino Mega ↔ MAX485**
- Mega **TX1 (D18)** → MAX485 `DI`
- Mega **RX1 (D19)** ← MAX485 `RO`
- D2 → MAX485 `DE`
- D3 → MAX485 `RE`  
Firmware drives DE/RE together for half-duplex direction control.

**MAX485 ↔ PDL-400**
- MAX485 `A` ↔ PDL-400 RS485-A
- MAX485 `B` ↔ PDL-400 RS485-B

**Optional buttons**
- D50: jog “−”
- D51: jog “+”
- Config: `INPUT_PULLUP` (buttons short to GND when pressed)

**Analog**
- A1: optional sensor I/O output (readable via `A1READ`).

### Firmware library dependency
- `AccelStepper`

PlatformIO example (`platformio.ini`):

```ini
[env:megaatmega2560]
platform = atmelavr
board = megaatmega2560
framework = arduino

lib_deps =
  waspinator/AccelStepper@^1.64
```

### Distance conversion (critical detail)
The PDL-400 distance register is decoded as a **signed 32-bit** quantity (two’s complement), interpreted as:

- **16.16 fixed-point**
- in **0.01 mm** units
- conversion used:
  - `mm = raw / (65536 * 100) = raw / 6553600`

This is required to correctly represent the full **+200 mm to −200 mm** range. If the register is treated as unsigned, negative distances appear as large positive values.

### USB serial protocol
Transport:
- Arduino USB serial (`Serial`) at **115200** by default.

Format:
- Host sends a command line terminated by `\n`.
- Firmware may print informational lines.
- Firmware ends each command with exactly one terminal line:
  - `ok`
  - or `err <reason>`

### Firmware commands (user-facing)
Core motion:
- `SET <mm>`: move to target and maintain.
- `GO <mm>`: move to target once and stop maintaining.
- `STOP`: stop motion and exit SET/GO/ATUNE.
- `MOTOR_ON`: enable DRV8825 (`EN=LOW`).
- `MOTOR_OFF`: disable DRV8825 (`EN=HIGH`).

Telemetry / utility:
- `STATUS`: prints `meas_mm=... set_mm=... mode=... motor=... ...`
- `GET`: reads distance once and prints `DIST_MM ...`
- `A1READ`: prints raw ADC + volts from A1 (assumes 5V reference)

Configuration:
- `CAL <steps_per_mm>`: set steps/mm scaling.
- `PID <kp> <ki> <kd>`: set control gains.
- `ATUNE <amp_mm_s> <cycles> <noise_mm>`: auto-tune PID (relay method).
- `ATUNE_STOP`: abort autotune.

Sensor and limits:
- `ZERO` / `UNZERO`: toggle sensor coil for “zero adjust” (device-specific).
- `SETMIN` / `SETMAX`: capture soft limits (distance + step position).
- `LIMITS`: print soft limit configuration.

Fault handling:
- `CLRFAULT`: clear fault (does not force motor enable).

### Motor enable behavior
- If the motor is disabled and a motion operation is requested, the firmware auto-enables the motor before moving.
- `MOTOR_OFF` immediately disables the driver and stops requested speed.

---

## 2) Python GUI (PyQt + pyserial)

### Purpose
A minimal desktop controller for the firmware, via USB serial:

- Select COM port + baud (default **115200**) and connect/disconnect.
- Enter target position and send:
  - `SET <mm>` when **Maintain** is checked.
  - `GO <mm>` when **Maintain** is unchecked.
- `STOP` button.
- `MOTOR ON` / `MOTOR OFF` buttons.
- Step up/down buttons using a step size in mm.
- Display current position and mode via periodic `STATUS`.
- Maintain a persistent table of named positions:
  - **Name**, **Value (mm)**, **Comment**
- Export/import the table as **CSV**.
- Log panel hidden by default (opened via **Open log** button).
- Remembers window size/position and log-open state.

### Python dependencies
Install:

```bat
python -m pip install pyserial pyqt5
```

Optional (packaging into .exe):

```bat
python -m pip install pyinstaller
```

### Running the GUI
```bat
python z_controller_gui.py
```

### GUI validation rules
- Target position range: **−200.0 to +200.0 mm** (blocked if outside).
- Step size range: **0.1 to 10.0 mm** (enforced by numeric widget).
- Step moves require a valid current position received from the device (`STATUS`).

### Saved positions persistence
- Stored locally as JSON in the OS AppData location used by Qt.
- Each entry has: `name`, `mm`, `comment`.

### CSV export/import
Export:
- Writes a CSV with header:
  - `name,mm,comment`

Import:
- Reads CSV with at least `name` and `mm` columns; `comment` optional.
- Offers:
  - **Merge** (overwrite by name)
  - **Replace** (replace entire table)

---

## Packaging the Python GUI into a Windows .exe

1) Install PyInstaller:
```bat
python -m pip install pyinstaller
```

2) Build a single-file GUI executable:
```bat
python -m PyInstaller --noconfirm --onefile --windowed --name LaserFocusGUI z_controller_gui.py
```

3) Output:
- `dist\LaserFocusGUI.exe`

If Qt plugin bundling issues occur (rare), rebuild with:
```bat
python -m PyInstaller --noconfirm --onefile --windowed --name LaserFocusGUI --collect-all PyQt5 z_controller_gui.py
```

---

## Typical workflow

1) Flash the Arduino firmware to the Mega.
2) Connect Mega to the PC via USB.
3) Run the Python GUI.
4) Select COM port, baud=115200, connect.
5) Optionally press **MOTOR ON** (firmware also auto-enables on motion).
6) Enter a target and choose Maintain:
   - Maintain checked → `SET <mm>`
   - Maintain unchecked → `GO <mm>`
7) Use Step Up/Down for incremental moves.
8) Save frequently-used positions (with comments); export to CSV as needed.

---

## Notes / troubleshooting

- If motion direction is reversed, invert motor wiring or invert direction in firmware (software change).
- If RS-485 communication is unreliable, check:
  - A/B polarity
  - common ground between sensor and controller
  - wiring length/topology and whether termination/biasing is required
- The device protocol expects each command to terminate with `ok` or `err ...`. The GUI assumes this for command completion.
