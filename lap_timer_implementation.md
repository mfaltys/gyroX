# Lap Timer Base Station - Implementation Specification

**Project:** gyroX (ESP-IDF)
**Hardware:** 2× Seeed XIAO ESP32-S3 Sense
**Target:** Dual-chip lap timing base station at stop/start line

---

## 1. Architecture Overview

The base station uses **two independent ESP32-S3 chips** communicating over I2C:

| Chip | Role | BLE | USB Flash |
|------|------|-----|-----------|
| **ESP32 #1** | Lap Detector | **Scans** for car BLE advertisements (reads RSSI + device name) | Individual USB |
| **ESP32 #2** | Base Station / Phone Handler | GATT server (phone connects for lap times) | Individual USB |

**Why two chips:** A single ESP32 cannot simultaneously scan for car advertisements AND accept a GATT phone connection. Two chips solve this cleanly.

**Important:** The **car** (gyroX device) advertises its presence. ESP32 #1 **scans** (listens) for those advertisements, measures RSSI, and reads the car's device name from the scan response.

**Data flow:**
```
Car passes stop/start line
    ↓
ESP32 #1 detects via BLE RSSI (car advertising)
    ↓
ESP32 #1 sends lap event over I2C
    ↓
ESP32 #2 receives I2C event, stores lap time
    ↓
Phone connects to ESP32 #2 via BLE GATT
    ↓
Phone reads lap times, optionally speaks via TTS
```

## 2. Hardware Pin Assignments

### ESP32 #1 (Lap Detector) - Seeed XIAO ESP32-S3 Sense

| Silkscreen | GPIO | Function |
|------------|------|----------|
| D0 | GPIO 1 | I2C SDA → ESP32 #2 |
| D1 | GPIO 2 | I2C SCL → ESP32 #2 |
| D3 | GPIO 4 | LED indicator (car detected) |
| GND | - | Common GND |
| 3V3 / 5V | - | Power |

> Note: the XIAO ESP32-S3 pin map differs from the C3 (D0=GPIO1, D1=GPIO2, D2=GPIO3).
> D2 on the S3 is GPIO3, a strapping pin (JTAG select), so the LED uses D3 (GPIO 4) instead.
> The boot button on the S3 is GPIO0 (back of board), not on the D0-D10 header.

### ESP32 #2 (Base Station / Phone Handler) - Seeed XIAO ESP32-S3 Sense

| Silkscreen | GPIO | Function |
|------------|------|----------|
| D0 | GPIO 1 | I2C SDA ← ESP32 #1 |
| D1 | GPIO 2 | I2C SCL ← ESP32 #1 |
| D3 | GPIO 4 | LED indicator (phone connected) |
| GND | - | Common GND |
| 3V3 / 5V | - | Power |

> Same S3 pin-map note as above.

### I2C Wiring Between Chips

```
ESP32 #1 (Detector)        ESP32 #2 (Base Station)
────────────────           ─────────────────────
D0 (GPIO 1/SDA)  ────────► D0 (GPIO 1/SDA)
D1 (GPIO 2/SCL)  ────────► D1 (GPIO 2/SCL)
GND              ────────► GND
```

**I2C is a shared bus - wire it STRAIGHT THROUGH (name-to-name), NOT crossed.**
Unlike UART (which crosses TX→RX), both chips tap the same SDA line and the same
SCL line.

**I2C roles:**
- ESP32 #1 = **I2C Master** (initiates communication)
- ESP32 #2 = **I2C Slave** (address `0x08`, responds to detector)

**Recommended:** Add 4.7kΩ pull-up resistors on SDA and SCL if not already present on the boards.


## 3. Firmware Directory Structure

Since these are **ESP32-S3** (not ESP32-C3 like existing gyroX), create separate build directories:

```
gyroX/
├── CMakeLists.txt                    # Existing (ESP32-C3) - unchanged
├── sdkconfig.defaults                # Existing (ESP32-C3) - unchanged
├── partitions.csv                    # Existing (ESP32-C3) - unchanged
├── main/                             # Existing gyroX firmware (ESP32-C3) - unchanged
├── apps/
│   ├── lap_detector/                 # NEW - ESP32 #1 (Lap Detector)
│   │   ├── CMakeLists.txt            # Build target: lap_detector
│   │   ├── sdkconfig.defaults        # ESP32-S3 specific
│   │   ├── partitions.csv            # OTA slots for lap_detector
│   │   ├── main/
│   │   │   ├── app_main.c            # Entry point: BLE scan + RSSI + I2C master
│   │   │   ├── ble_detect.c          # BLE scanning for car detection
│   │   │   ├── ble_detect.h
│   │   │   ├── i2c_master.c          # I2C master to ESP32 #2
│   │   │   ├── i2c_master.h
│   │   │   └── lap_detection.c       # RSSI lap event detection algorithm
│   │   │   └── lap_detection.h
│   │   └── components/               # Optional shared components
│   └── lap_base/                     # NEW - ESP32 #2 (Base Station / Phone Handler)
│       ├── CMakeLists.txt            # Build target: lap_base
│       ├── sdkconfig.defaults        # ESP32-S3 specific
│       ├── partitions.csv            # OTA slots for lap_base
│       ├── main/
│   │   │   ├── app_main.c            # Entry point: I2C slave + BLE GATT server
│   │   │   ├── ble_lap.c             # BLE GATT server for phone connections
│   │   │   ├── ble_lap.h
│   │   │   ├── i2c_slave.c           # I2C slave from ESP32 #1
│   │   │   ├── i2c_slave.h
│   │   │   ├── lap_store.c           # Rolling 10-lap storage
│   │   │   └── lap_store.h
│       └── components/
├── docs/
│   ├── index.html                    # Existing gyroX app page
│   ├── app.js                        # Existing gyroX app JS - will add Lap Timer tab
│   ├── style.css                     # Existing styles
│   ├── lap_timer.html                # NEW - optional standalone lap timer page
│   └── lap_timer.js                  # NEW - lap timer app logic
└── lap_timer_implementation.md       # This document
```

### Build Command Usage

Each app is a **self-contained ESP-IDF project** with its own `sdkconfig` and `build/`
directory, so targets never collide with the C3 gyroX root project. Use the wrapper
scripts at the repo root (they set up the IDF environment and cd into the right dir):

```bat
:: GyroX car firmware (ESP32-C3) - existing build.bat, run at repo root
build.bat build
build.bat flash -p COM3

:: Lap detector (ESP32-S3, ESP32 #1)
build_detector.bat set-target esp32s3      :: ONE TIME - generates its own sdkconfig
build_detector.bat build
build_detector.bat flash -p COM24

:: Lap base station (ESP32-S3, ESP32 #2)
build_base.bat set-target esp32s3          :: ONE TIME - generates its own sdkconfig
build_base.bat build
build_base.bat flash -p COM25

:: Serial monitors
build_detector.bat monitor
build_base.bat monitor
```

Equivalent raw idf.py usage (if your IDF env is already active in the shell):

```bash
idf.py -C apps/lap_detector -p COM24 flash monitor   # -C points at the app project
idf.py -C apps/lap_base -p COM25 flash monitor
```

**Important:** never run `idf.py set-target` at the repo root with anything but
`esp32c3` - the root project is the gyroX car firmware. Each app dir owns its own
target permanently (set once, remembered in its `sdkconfig`).


## 4. BLE Service UUIDs (New for Lap Timer)

**Do NOT reuse gyroX's `0000A100-...` service.** Use a dedicated service UUID so cars and base stations are visually distinct in the phone picker.

### ESP32 #1 (Lap Detector) - BLE Scanner Only

This chip **scans for car BLE advertisements**; it does not accept GATT connections. The gyroX car advertises its presence (service UUID `0000A100-...`), and ESP32 #1 passively listens, measures RSSI, and reads the car's device name from the scan response.

ESP32 #1 does **not** advertise a lap timer service. Its only BLE role is scanning/observing cars.

**Scan configuration:**
- Scan interval: 20ms (50 Hz sampling)
- Scan window: 20ms (continuous scanning)
- Scans for gyroX service UUID `0000A100-0000-1000-8000-00805f9b34fb`
- Reads scan response for car device name (e.g., "Losi Micro B")
- No GATT server, no connections accepted

### ESP32 #2 (Base Station / Phone Handler) - GATT Server

This chip accepts phone connections and serves lap time data.

| Characteristic | UUID | Properties | Purpose |
|---------------|------|------------|---------|
| Device Info | `00001002-0000-1000-8000-00805f9b34fb` | READ | Version, lap count, last lap time |
| Lap Data | `00001003-0000-1000-8000-00805f9b34fb` | NOTIFY | Push lap events to phone |
| Lap Control | `00001004-0000-1000-8000-00805f9b34fb` | WRITE | Reset laps, clear storage |

**Advertising data:**
- Service UUID: `00001001-0000-1000-8000-00805f9b34fb`
- Device name: `LapBase-<chipid>` (e.g., `LapBase-C3D4`)
- Interval: 200ms (phone discovery friendly)
- Connectable: Yes


## 5. I2C Communication Protocol

ESP32 #1 (Master) → ESP32 #2 (Slave, address `0x08`)

### Command Format (variable length, written by master)

| Byte(s) | Field | Value | Description |
|---------|-------|-------|-------------|
| 0 | Command | `0x01` | LAP_DETECTED - car passed stop/start line |
| 1-6 | Car MAC | 6 bytes | Car's BLE MAC address |
| 7-27 | Car Name | 21 bytes | Null-padded gyroX device name (e.g. "Losi Micro B") |
| 28-31 | Lap Time | uint32_t | Milliseconds since previous lap for this car |

| Byte(s) | Field | Value | Description |
|---------|-------|-------|-------------|
| 0 | Command | `0x02` | LAP_CLEAR - reset all lap data for all cars |
| 1 | (none) | - | No additional bytes |

| Byte(s) | Field | Value | Description |
|---------|-------|-------|-------------|
| 0 | Command | `0x03` | HEARTBEAT - detector is alive |
| 1 | (none) | - | No additional bytes |

| Byte(s) | Field | Value | Description |
|---------|-------|-------|-------------|
| 0 | Command | `0xFF` | ERROR - detection fault |
| 1 | (none) | - | No additional bytes |

### Slave Response (1 byte read by master, optional)

| Byte Value | Meaning |
|------------|---------|
| `0x00` | ACK - command received |
| `0x01` | BUSY - slave processing, retry later |
| `0xFF` | NACK - invalid command |

### Implementation Notes

- ESP32 #1 writes the full LAP_DETECTED message immediately when a lap is detected
- ESP32 #2 timestamps the receipt (system uptime in ms) and stores the lap per-car
- No flow control needed: lap events are infrequent (~seconds apart)
- ESP32 #2 should buffer if phone is not connected (store locally)
- Car name comes from the gyroX car's BLE scan response (device_name in NVS)


## 6. Firmware 1: ESP32 #1 - Lap Detector

### `apps/lap_detector/main/app_main.c`

**Responsibilities:**
1. Initialize BLE scanning (continuous, non-connectable observer)
2. Initialize I2C master
3. Scan for gyroX car advertisements at 50 Hz
4. Read car RSSI + device name from scan results
5. Detect lap events (RSSI pattern: approach → peak → depart)
6. Send I2C command `0x01` + car name + timestamp to ESP32 #2 on lap detection
7. Heartbeat every 5 seconds

### `apps/lap_detector/main/ble_detect.c`

**BLE Configuration:**
- Role: BLE Observer/Scanner (no advertising, no connections)
- Scan interval: 20ms (continuous 50 Hz)
- Scan filter: gyroX service UUID `0000A100-0000-1000-8000-00805f9b34fb`
- Reads scan response for car device name (up to 20 chars, e.g. "Losi Micro B")
- Continuous scanning (never stops)

### `apps/lap_detector/main/lap_detection.c`

**RSSI Lap Detection Algorithm (multi-car capable):**

```
State machine per detected car (tracked by BLE MAC address),
running on an EWMA-filtered RSSI (alpha = 1/4 at 50 Hz):

STATE IDLE:
  - filtered RSSI <= LAP_RSSI_ENTER (-65 dBm)
  - Waiting for car to approach; car name cached from scan response

STATE APPROACHING:
  - filtered RSSI rises above LAP_RSSI_ENTER (-65 dBm)
  - Timing window opens; peak RSSI + peak timestamp tracked

STATE AT_LINE:
  - Peak of the approach - closest point to the line; peak_ms is the
    best estimate of the actual line crossing

STATE (depart, implicit):
  - filtered RSSI falls below LAP_RSSI_EXIT (-78 dBm)
  - LAP COMPLETE! lap_time = peak_ms - previous pass's peak_ms
    (crossing-to-crossing; first pass for a car reports 0 ms)
  - Send I2C 0x01 + car_mac + car_name + lap_time_ms to ESP32 #2
  - Return to IDLE

Hysteresis matters: a single hard threshold + RSSI noise (+/-3-5 dB)
causes boundary chatter (flapping passes every ~2 s). The wide
ENTER/EXIT gap plus the EWMA filter eliminates it.

Multi-car tracking:
  - Maintain map of MAC address -> state machine
  - Cars expire from map after 5 seconds of no RSSI
  - Each car gets independent lap timing with its own name
```

**I2C message format on lap detection (ESP32 #1 → ESP32 #2):**

| Byte(s) | Field | Description |
|---------|-------|-------------|
| 0 | Command | `0x01` = LAP_DETECTED |
| 1-6 | Car MAC | 6 bytes, MAC address |
| 7-27 | Car Name | 21 bytes, null-padded gyroX device name (e.g. "Losi Micro B") |
| 28-31 | Lap Time | uint32_t, milliseconds since previous lap for this car |

**Configuration:**
- RSSI sample rate: 50 Hz (20ms intervals)
- EWMA filter: alpha 1/4 (`filt += (rssi - filt) >> 2`), ~100ms settle
- LAP_RSSI_ENTER: -65 dBm (pass STARTS - hysteresis upper edge)
- LAP_RSSI_EXIT: -78 dBm (pass ENDS - hysteresis lower edge)
- Minimum lap time: 2 seconds (ignore double-triggers)
- Lap time resolution: 10ms


## 7. Firmware 2: ESP32 #2 - Base Station / Phone Handler

### `apps/lap_base/main/app_main.c`

**Responsibilities:**
1. Initialize I2C slave (address `0x08`)
2. Initialize BLE GATT server (connectable)
3. Listen for I2C commands from ESP32 #1
4. On `0x01` (LAP_DETECTED): parse car MAC + car name + lap time from I2C message, store per-car in lap store, notify connected phone
5. On `0x02` (LAP_CLEAR): clear all lap data for all cars
6. Serve GATT characteristics to connected phone (car names + lap times)

### `apps/lap_base/main/lap_store.c`

**Rolling 10 Laps Per Car Storage:**

Each tracked car gets its own rolling buffer of 10 laps. When an 11th lap is recorded for a car, the oldest lap for that car is dropped.

```c
#define LAP_STORE_MAX_CARS   8     // Max cars tracked simultaneously
#define LAP_STORE_MAX_LAPS   10    // Rolling laps per car

typedef struct {
    uint32_t lap_number;      // Sequential lap counter for this car
    uint32_t timestamp_ms;    // System uptime when detected
    uint32_t lap_time_ms;     // Time since previous lap for this car (0 for first)
} lap_entry_t;

typedef struct {
    char car_mac[18];         // "AA:BB:CC:DD:EE:FF"
    char car_name[21];        // gyroX device name, e.g. "Losi Micro B"
    lap_entry_t laps[LAP_STORE_MAX_LAPS];
    uint8_t write_index;      // Next slot to write (circular, 0-9)
    uint8_t count;            // Total laps stored for this car (capped at 10)
    uint32_t total_laps;      // Lifetime lap counter for this car
    uint32_t last_lap_timestamp_ms; // For calculating lap time
    bool active;              // Slot is in use
} car_lap_store_t;

typedef struct {
    car_lap_store_t cars[LAP_STORE_MAX_CARS];
    uint8_t car_count;        // Number of cars currently tracked
} lap_store_t;
```

**API:**
- `lap_store_add(car_mac, car_name, timestamp_ms, lap_time_ms)` - Add new lap event for a car. Creates car entry if new, appends to rolling buffer (drops oldest if >10).
- `lap_store_get_car_laps(car_mac)` - Return all stored laps for a specific car (newest first)
- `lap_store_get_all_cars()` - Return all cars with their laps
- `lap_store_get_latest(car_mac)` - Return most recent lap for a car
- `lap_store_clear()` - Reset all data for all cars
- `lap_store_clear_car(car_mac)` - Reset data for one car
- `lap_store_get_car_count()` - Return number of tracked cars


## 8. Phone App: "Lap Timer" Tab (docs/app.js)

### Current State

The existing `docs/app.js` connects to gyroX using service UUID `0000a100-...`. All tabs are greyed out until connected. The tab system (Drive, LEDs, Advanced) already exists.

### Required Changes

Add a **Lap Timer** tab that:

1. Is **not greyed out** initially (users can navigate to it without connecting)
2. Has its own **Connect** button that targets the lap timer service UUID (`0000lap2-...`)
3. Shows lap times from ESP32 #2 (Base Station)
4. Optionally triggers TTS (Text-to-Speech) for lap times

### Implementation Approach

**Modify existing `app.js`** (recommended - keeps everything in one page)

Add separate BLE connection state for lap timer:

```javascript
// New constants for lap timer
const LAP_SVC_UUID = '00001001-0000-1000-8000-00805f9b34fb';
const LAP_CHR_INFO = '00001002-0000-1000-8000-00805f9b34fb';  // READ device info
const LAP_CHR_DATA = '00001003-0000-1000-8000-00805f9b34fb';  // NOTIFY lap events
const LAP_CHR_CTRL = '00001004-0000-1000-8000-00805f9b34fb';  // WRITE control

// Separate connection state for lap timer
let lapDevice = null, lapServer = null;
let lapConnected = false;
let lapChrData = null;

// Lap Timer tab connect function
async function connectLapTimer() {
  if (!navigator.bluetooth) { log('Web Bluetooth not available - use Chrome/Edge on Android', 'err'); return; }
  if (lapConnected) { disconnectLapTimer(); return; }
  try {
    log('Requesting base station…');
    lapDevice = await navigator.bluetooth.requestDevice({ filters: [{ services: [LAP_SVC_UUID] }] });
    lapDevice.addEventListener('gattserverdisconnected', onLapDisconnected);
    await openLapConnection();
  } catch (e) {
    log('Connection failed: ' + e.message, 'err');
    if (lapDevice) try { lapDevice.gatt.disconnect(); } catch (_) {}
    lapDevice = null; lapServer = null;
    setLapConnectedUI(false);
  }
}
```

### HTML Changes (docs/index.html)

Add Lap Timer tab button and panel:

```html
<!-- In nav -->
<button class="tab" data-tab="laptimer" role="tab" aria-selected="false">Lap Timer</button>

<!-- New tab panel -->
<section class="tabpanel" id="tab-laptimer" role="tabpanel">
  <div class="row">
    <button id="btnLapConn" class="btn-conn">Connect to Base Station</button>
  </div>
  <div id="lapStatus" class="msg">Not connected - tap Connect and pick LapBase.</div>
  <div id="lapList" class="lap-list">
    <!-- Lap entries injected here -->
  </div>
  <div class="row act">
    <button id="btnLapClear" class="btn-full">Clear All Laps</button>
    <button id="btnLapTTS" class="btn-full">🔊 Speak Latest Lap</button>
  </div>
  <div id="lapMsg" class="msg"></div>
</section>
```

### TTS Implementation (browser-native)

```javascript
function speakLapTime(lapNumber, lapTimeMs) {
  if (!('speechSynthesis' in window)) return;
  const minutes = Math.floor(lapTimeMs / 60000);
  const seconds = ((lapTimeMs % 60000) / 1000).toFixed(1);
  const utterance = new SpeechSynthesisUtterance(
    `Lap ${lapNumber}, ${minutes} minutes ${seconds} seconds`
  );
  utterance.lang = 'en-US';
  utterance.rate = 1.0;
  window.speechSynthesis.speak(utterance);
}
```

**Note:** TTS requires user gesture (button click) on most browsers. Add a "Enable TTS" button that the user taps once to grant permission.

### Lap Data Display Format

When ESP32 #2 sends a lap notification via GATT, the phone app should:

1. Parse the notification (JSON with car_mac, car_name, lap_number, lap_time_ms)
2. Group laps by car (each car has its own rolling 10-lap buffer)
3. Display laps organized by car name (e.g., "Losi Micro B", "Traxxas Slash")
4. Show per-car: Lap #, time, most recent lap at top
5. Cap each car's display at 10 laps (oldest drops off per car)
6. Auto-scroll to latest entry

**Example display:**

```
┌─────────────────────────────────────┐
│  Lap Timer                          │
│  [Connect to Base Station]          │
│                                     │
│  Status: Connected to LapBase       │
│                                     │
│  ┌─ Losi Micro B ────────────────┐   │
│  │ Lap  #3   0:44.89            │   │
│  │ Lap  #2   0:45.23            │   │
│  │ Lap  #1   0:46.10            │   │
│  └──────────────────────────────┘   │
│                                     │
│  ┌─ Traxxas Slash ────────────────┐   │
│  │ Lap  #2   0:52.15            │   │
│  │ Lap  #1   0:53.40            │   │
│  └──────────────────────────────┘   │
│                                     │
│  [Clear All]  [TTS: ▶ Speak]        │
└─────────────────────────────────────┘
```

**TTS announcement:** When speaking, include the car name: "Losi Micro B, lap 3, 44.89 seconds"

### Connection State Independence

The Lap Timer tab has **independent connection state** from the Drive tab:
- User can be connected to a gyroX car on Drive tab AND a base station on Lap Timer tab simultaneously
- Each has its own Connect/Disconnect button
- Each has its own status indicator


## 9. Build Configuration

### `apps/lap_detector/CMakeLists.txt`

```cmake
cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)

project(lap_detector)
```

### `apps/lap_detector/main/CMakeLists.txt`

```cmake
idf_component_register(SRCS "app_main.c" "ble_detect.c" "i2c_master.c" "lap_detection.c"
                    INCLUDE_DIRS "."
                    REQUIRES driver esp_driver_gpio esp_driver_i2c esp_timer nvs_flash bt)
```

> Note: NimBLE is not its own component - it lives inside `bt` (enabled via
> `CONFIG_BT_NIMBLE_ENABLED=y`). The `bt` component exposes the nimble headers.

### `apps/lap_detector/sdkconfig.defaults`

```ini
# Target
CONFIG_IDF_TARGET="esp32s3"

# BLE
CONFIG_BT_ENABLED=y
CONFIG_BT_NIMBLE_ENABLED=y
CONFIG_BT_NIMBLE_ROLE_BROADCASTER=n
CONFIG_BT_NIMBLE_ROLE_OBSERVER=y
CONFIG_BT_NIMBLE_ROLE_PERIPHERAL=n
CONFIG_BT_NIMBLE_ROLE_CENTRAL=n
CONFIG_BT_NIMBLE_GATT_CLIENT=n
CONFIG_BT_NIMBLE_GATT_SERVER=n

# I2C
CONFIG_ESP_I2C_ENABLED=y

# Power
CONFIG_ESP_PM_ENABLED=n

# Logging
CONFIG_LOG_DEFAULT_LEVEL_INFO=y
```

### `apps/lap_base/CMakeLists.txt`

```cmake
cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)

project(lap_base)
```

### `apps/lap_base/main/CMakeLists.txt`

```cmake
idf_component_register(SRCS "app_main.c" "ble_lap.c" "i2c_slave.c" "lap_store.c" "cJSON.c"
                    INCLUDE_DIRS "."
                    REQUIRES driver esp_driver_gpio esp_driver_i2c esp_timer nvs_flash bt esp_app_format)
```

> cJSON is vendored into `main/` (copied from gyroX `main/`, MIT) rather than
> pulled as a component - keeps the sub-project self-contained.
> `esp_app_format` provides `esp_app_desc.h` (firmware version readout for
> the Device Info characteristic). In IDF 6.x `driver/gpio.h` comes from
> `esp_driver_gpio`, not the legacy `driver` component - always list it.

> cJSON is vendored into `main/` (copied from gyroX `main/`, MIT) rather than
> pulled as a component - keeps the sub-project self-contained.

### `apps/lap_base/sdkconfig.defaults`

```ini
# Target
CONFIG_IDF_TARGET="esp32s3"

# BLE
CONFIG_BT_ENABLED=y
CONFIG_BT_NIMBLE_ENABLED=y
CONFIG_BT_NIMBLE_ROLE_PERIPHERAL=y
CONFIG_BT_NIMBLE_GATT_SERVER=y
CONFIG_BT_NIMBLE_GATT_CLIENT=n

# I2C
CONFIG_ESP_I2C_ENABLED=y

# Logging
CONFIG_LOG_DEFAULT_LEVEL_INFO=y
```

### Partition Tables

Use the same dual-OTA layout as existing gyroX for both `apps/lap_detector/partitions.csv` and `apps/lap_base/partitions.csv` for OTA update support via USB initially (BLE OTA can be added later).



## 10. Testing & Calibration Procedures

### 10.1 Hardware Testing

1. **I2C connectivity:** Flash both chips, verify ESP32 #2 receives heartbeat `0x03` from ESP32 #1 every 5 seconds
2. **BLE advertising:** Use a BLE scanner app (nRF Connect) to verify both chips advertise with correct names/UUIDs
3. **RSSI detection:** Place ESP32 #1 at stop/start line, drive car past, verify LED blinks on detection

### 10.2 Lap Timing Calibration

1. **RSSI threshold tuning:** Drive car at various speeds, adjust `THRESHOLD_CLOSE` (-70 dBm) so detection triggers consistently at the line
2. **Minimum lap time:** Set to 2 seconds to prevent double-triggers from bouncing RSSI
3. **Multi-car test:** Have two cars pass within seconds of each other, verify each gets independent lap time

### 10.3 End-to-End Test

1. Flash both chips
2. Power base station (18650 battery)
3. Open phone app, navigate to Lap Timer tab
4. Tap "Connect to Base Station", select `LapBase-<chipid>`
5. Drive car past stop/start line
6. Verify lap appears in list within 1 second
7. Tap "Speak" to verify TTS announces lap time
8. Drive multiple laps, verify rolling 10-lap storage (oldest drops off)

## 11. Future Enhancements (Not in MVP)

- **BLE OTA updates** for both chips (wireless firmware updates)
- **WiFi AP mode** on ESP32 #2 for web-based lap viewing
- **Car MAC address allowlist** (only time specific cars)
- **Segment timing** (multiple detection points around track)
- **Race mode** (multi-car leaderboard with positions)

## 12. Summary of Files to Create

| File | Purpose |
|------|---------|
| `apps/lap_detector/CMakeLists.txt` | Build config for detector firmware |
| `apps/lap_detector/sdkconfig.defaults` | ESP32-S3 SDK config |
| `apps/lap_detector/partitions.csv` | Flash partition table |
| `apps/lap_detector/main/app_main.c` | Entry point |
| `apps/lap_detector/main/ble_detect.c` | BLE scanning for car detection |
| `apps/lap_detector/main/ble_detect.h` | Header |
| `apps/lap_detector/main/i2c_master.c` | I2C master to ESP32 #2 |
| `apps/lap_detector/main/i2c_master.h` | Header |
| `apps/lap_detector/main/lap_detection.c` | RSSI lap detection algorithm |
| `apps/lap_detector/main/lap_detection.h` | Header |
| `apps/lap_base/CMakeLists.txt` | Build config for base station firmware |
| `apps/lap_base/sdkconfig.defaults` | ESP32-S3 SDK config |
| `apps/lap_base/partitions.csv` | Flash partition table |
| `apps/lap_base/main/app_main.c` | Entry point |
| `apps/lap_base/main/ble_lap.c` | BLE GATT server for phone |
| `apps/lap_base/main/ble_lap.h` | Header |
| `apps/lap_base/main/i2c_slave.c` | I2C slave from ESP32 #1 |
| `apps/lap_base/main/i2c_slave.h` | Header |
| `apps/lap_base/main/lap_store.c` | Rolling 10-lap storage |
| `apps/lap_base/main/lap_store.h` | Header |
| `docs/app.js` | Add Lap Timer tab + BLE connect logic |
| `docs/style.css` | Lap Timer tab styles |

---

**Next step:** Review this spec, then begin implementing starting with `apps/lap_detector/main/app_main.c` and `apps/lap_base/main/app_main.c`.
