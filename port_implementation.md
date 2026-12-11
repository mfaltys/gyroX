# Expansion Port ("XTRA CH") - Implementation Specification

**Project:** gyroX (ESP-IDF)
**Hardware:** custom carrier PCB on ESP32-C6-MINI-1U-H4 (compatibility target: Seeed XIAO ESP32-C3)
**Goal:** one shared IO ("XTRA CH", 2.54 mm servo-style 3-pin) whose function the user selects in the web UI: **WS2812B Lights** or **GPS speed telemetry** (GP-02-Kit).

---

## 1. Architecture Overview

The carrier PCB has exactly one spare IO routed to a servo-style header. Rather than hard-wiring it
to one function, the firmware treats it as a **port** with a user-selected mode. The three candidate
functions are mutually exclusive users of the pin, so "one pin, one selected job at a time" is the
correct model - not a compromise.

```
                    ┌──────────────────────────────┐
 XTRA CH header ────┤ PORT MANAGER (owns the pad)  │
 (GND/5V/SIG)       │   mode = lights -> RMT       │
                    │   mode = gps    -> UART1     │
                    │   mode = off    -> idle      │
                    │   mode = throttle (reserved) │
                    └──────────────────────────────┘
```

| Mode | Value | Driver | Status |
|---|---|---|---|
| Off | 0 | none (pad idle) | v1 |
| Lights | 1 | WS2812B rail via RMT (existing `leds.c`) | v1 |
| GPS speed | 2 | UART1 NMEA + telemetry/stats (new `gps.c`) | v1 |
| Throttle | 3 | PWM input decoder (2nd instance) | **reserved, not implemented** |

**Decisions locked for v1:**

- No throttle function at all (mode value 3 reserved; not shown in the UI).
- No TTS anywhere in this feature.
- Session stats are GPS-scoped only (speed, G, distance, runs).
- GPS uses **one data pin** (single-wire half-duplex; see 2.3). Config is sent **every boot**;
  module NVM persistence is never relied on.
- The car is the source of truth: records accumulate while the phone is out of BLE range and are
  pulled as a snapshot on reconnect (same model as the lap timer).

## 2. Hardware

### 2.1 Targets and pin defaults

| Function | XIAO ESP32-C3 (today) | Custom C6 PCB | Note |
|---|---|---|---|
| PWM input (steering) | GPIO10 (D10) | GPIO0 | compile-time |
| Servo output | GPIO8 (D8) | GPIO1 | compile-time |
| Button (tap = gyro off/on, hold 3 s = AP) | GPIO9 (onboard BOOT) | GPIO2 (PCB pushbutton, internal pull-up, active low) | GPIO2 is not a strapping pin on C6 |
| Gyro | MPU-6050, I2C: SDA GPIO7 / SCL GPIO6 (D5/D4) | **BMI323**, SPI: SCK GPIO4, SDI GPIO5 (MCU MOSI), SDO GPIO6 (MCU MISO), CSB GPIO7, INT1 GPIO3 | C6 driver swap is a later change |
| Flash strap | n/a (USB-JTAG flashing) | GPIO9, driven by the external auto-reset flasher | reserved |
| Flashing / console | USB-Serial-JTAG over USB-C | **no onboard USB** - external flasher on UART0 (GPIO16 TX / GPIO17 RX) | |
| **Port (XTRA CH)** | **default GPIO21 (D6)** | **GPIO18** | **runtime-settable (see 4.1)** |
| Port default mode | Lights (1) | Lights (1) | feature parity |

Defaults are chosen so the C3 build behaves **byte-for-byte identically to today** (LEDs on D6,
Lights mode): existing users see only a renamed tab. The `xtra_pin` setting exists specifically
because multiple C6 PCB revisions route XTRA CH to different GPIOs; it is temporary and gets
removed (frozen per-revision) at production.

> **C6 PCB pin map recorded 2026-12-02 from the board design; committed when the
> boards arrived (2026-12-08).** The C3 target has been retired (all dev boards
> scrapped): the build is now esp32c6-only, the pin defs above are the compile-time
> defaults in `config.h`, the BMI323/SPI gyro driver replaced the MPU-6050, and the
> `xtra_pin` runtime setting was removed (the port pin is frozen at GPIO18).
> Notes: GPIO0/1 are ordinary C6 GPIOs (LP-capable, ADC-capable - unused here), and the
> C6 strapping pins are 8/9/15, so IO0/IO1/IO2 carry no boot-mode risk; holding the
> button at power-up is harmless on this board (unlike the C3, GPIO2 is not a strap pin).
> With no onboard USB, console and flashing both ride UART0 through the flasher; OTA
> (BLE + AP web) remains the day-to-day update path.

### 2.2 ESP32-C6-MINI-1U-H4 pin facts (verified)

| Pins | Role | Port usage |
|---|---|---|
| GPIO12 / GPIO13 | Native USB-Serial-JTAG (D-/D+) | forbidden |
| GPIO16 / GPIO17 | UART0 - the flashing UART | forbidden |
| GPIO8 / GPIO9 / GPIO15 | Strapping pins | forbidden |
| GPIO24-30 | In-package SPI flash - **not brought out** on the module | n/a |
| GPIO4-7 | Wired JTAG (MTMS/MTDI/MTCK/MTDO) | allowed, discouraged |
| GPIO18 / GPIO19 | ordinary GPIOs - no strapping, not USB | **18 = port default (PCB); 19 = current dev-bench hookup** |

> **C3 muscle-memory trap:** on the C3, native USB lives on GPIO18/19. On the C6 it moved to
> GPIO12/13 - and this PCB wires no USB at all, so a copied C3 USB routing would simply not flash.
> Flashing here is UART0 (GPIO16/17) through the external auto-reset flasher.

Module notes: `-U` = u.FL connector for the 2.4 GHz WiFi/BLE antenna (mount it away from the GPS
patch antenna - this also improves BLE range vs the XIAO's PCB antenna); `H4` = 4 MB in-package
flash (the existing `partitions.csv` works unchanged); 3.3 V logic; 512 KB SRAM.

### 2.3 Port connector and wiring

The header is already servo-style at 2.54 mm (GND / 5V / SIG) - one connector serves every mode:
Lights need 5 V, the GPS kit needs 5 V, a future throttle input needs signal + GND.

```
XTRA CH (servo-style 3-pin)
  GND ── common ground (BEC/receiver)
  5V  ── BEC/receiver 5 V rail
  SIG ──┬── MCU port pin (xtra_pin, default GPIO18 on the C6 PCB)
        ├── GPS RX0  (direct)
        └── 1 kΩ ── GPS TX0      <- resistor lives on the GPS module side

Lights mode: SIG ── WS2812B DIN (first LED's data-in)
```

**Single-wire GPS (why RX0 and TX0 share SIG):** NMEA output is one-way, so TX0 is the only
mandatory data line. RX0 exists solely to receive CASIC config commands. Bridging them through
1 kΩ gives full configurability on one pin: the MCU always wins the net when it transmits (the GPS
driver sits behind the resistor, worst-case contention ~3 mA), the GPS receives commands cleanly,
and NMEA passes through whenever the MCU is not transmitting.

> Do **not** hard-bridge TX0 to RX0 without the resistor - that is a push-pull-vs-push-pull fight.
> The resistor mod is soldered on the GPS module itself; mark it ("TX0-1k-RX0") so it is not
> mistaken for a fault later. It stays reversible if a future revision provides a second IO.

During boot the pad is an **output for the first few hundred milliseconds** (sending config), then
**input-only for the rest of the session** - real half-duplex is never needed because configuration
only happens at boot.

### 2.4 GPS module reference: Ai-Thinker GP-02-Kit

| Spec | Value |
|---|---|
| Receiver | AT6558R SoC (BDS + GPS joint positioning; GLONASS selectable via `$PCAS04`) |
| Board | 20.3 x 18.0 x 3.1 mm, integrated ceramic patch antenna, -40..85 °C |
| Header | 6 pins: `N/F` (shutdown ctrl, internal pull-up - leave floating), `RX0`, `TX0`, `GND`, `VCC` (5 V), `PPS` (unused) |
| Supply | 5 V into VCC (onboard LDO); UART logic is 3.3 V - safe for ESP32 pads |
| UART | NMEA 0183, 9600 8N1 default, up to 256000 bps |
| Update rate | 1 Hz default, up to 10 Hz (`$PCAS02`) |
| Accuracy | ~2.5 m CEP50 position; **speed ~0.1 m/s** (Doppler-derived, independent of position error) |
| TTFF | cold start ~30-35 s, hot/reacquisition <1 s |
| Sensitivity | -162 dBm tracking / -148 dBm acquisition |
| Current | <25 mA typical at 3.3 V (plus antenna), ~50 mA peak |

> No battery-backup pin is exposed on the kit, so every power-up is a cold start: expect ~30-60 s
> to first fix at the start of each pack. The UI shows "Acquiring" honestly during this window.

### 2.5 Electrical notes

- Logic levels: GPS TX0/RX0 and ELRS PWM are 3.3 V - direct connection to ESP32 pads. WS2812B at
  5 V accepts 3.3 V data (standard caveat: keep data runs short).
- Power both lights and the GPS kit from the port's 5 V pin (BEC rail), common ground throughout.
- The port is single-purpose by selection: if the wrong device is attached, contention is
  **electrically safe** (resistor-limited) but functionally wrong - unplug the other device.
- **Rev-2 checklist (not on the ordered board):**
  - 330 Ω series resistor at the SIG pin of the connector - limits wrong-plug contention and is
    standard practice for WS2812B data lines anyway.
  - 10 kΩ pull-down on the SIG net - stops boot-time LED garbage flicker while the pad is still
    floating; harmless in GPS mode (the GPS drives actively).

## 3. Firmware Architecture

### 3.1 New and modified modules

| File | Change |
|---|---|
| `main/port.h` / `port.c` | **new** - port manager: owns the pad, mode switching, pin validation |
| `main/gps.h` / `gps.c` | **new** - UART NMEA driver, CASIC boot config, telemetry + session stats |
| `main/leds.c` / `leds.h` | `leds_init()` takes the pin as a parameter (RMT setup unchanged) |
| `main/gyro.c` / `gyro.h` | expose accelerometer readout; set accel full-scale to ±16 g |
| `main/config.h` / `config.c` | new NVS keys (4.1), new defaults |
| `main/app_main.c` | `port_init()` replaces the direct `leds_init()` call |
| `main/web.c` | `/api/state` fields, `/api/gps_reset`, post-save port apply hook |
| `main/web/index.html` | tab rename, Port tab, Advanced "Port pin" setting |
| `main/CMakeLists.txt` | add `port.c` `gps.c`; add `esp_driver_uart` to REQUIRES |
| `docs/app.js` | Port sync view (reconnect + snapshot; no TTS) |

### 3.2 Port manager (`port.c`)

```c
typedef enum { PORT_OFF = 0, PORT_LIGHTS = 1, PORT_GPS = 2, PORT_THROTTLE = 3 } port_mode_t;

void        port_init(void);                 /* boot: apply s_cfg.xtra_mode + xtra_pin */
esp_err_t   port_set_mode(port_mode_t m);    /* live switch, validates pin vs mode     */
esp_err_t   port_set_pin(int32_t gpio);      /* validate + re-init current mode        */
port_mode_t port_get_mode(void);
int32_t     port_get_pin(void);
bool        port_pin_valid(int32_t gpio, port_mode_t m);
```

- Mode and pin live in `s_cfg` (`xtra_mode`, `xtra_pin`), applied through the existing
  `config_set_from_json()` -> save -> apply-hook flow (same pattern as `leds_apply()`).
- **Live switching order** (no reboot): stop/disable driver task -> deinit peripheral (RMT channel
  delete / UART driver delete) -> set pad to safe idle (input + internal pull-down) -> init the
  new driver on the (possibly new) pin.
- Mode changes apply immediately; they are settings actions (the AP is only up while parked, and a
  BLE change is a deliberate user action).

**Pin validation (`port_pin_valid`, target-aware):**

| Target | Forbidden | Mode-restricted |
|---|---|---|
| ESP32-C3 | 11-17 (flash), 18-19 (USB D±), 9 (strap/boot), 2 (strap - avoid), 6-7 (I2C), 8 (servo), 10 (PWM in), 20 (console RX) | **21 = Lights only** (console TX + factory LED pin) |
| ESP32-C6 (generic) | 12-13 (USB-JTAG), 16-17 (UART0 flashing), 8/9/15 (strapping), 24-30 (flash), 4-7 (wired JTAG - discouraged) | - |
| ESP32-C6 PCB (this board) | adds the routed in-use pins: 0 (PWM in), 1 (servo), 2 (button), 3-7 (gyro SPI + INT1), 18 (the port itself); 12/13 are technically free here since no USB is wired, but they are not broken out | - |

Usable on C3: GPIO 3, 4, 5 (and 21 for Lights). On the C6 PCB only GPIO18 is routed to a
connector, so the port pin is effectively fixed there; `xtra_pin` exists for bench rigs (currently
GPIO19) and future revisions.

> Rejecting an invalid pin keeps the previous mode running and surfaces the reason in the UI
> (e.g. "GPIO21 is the console TX on this board - pick another pin for GPS").

### 3.3 GPS driver (`gps.c`)

**UART:** `UART1`, remapped onto the port pin via the GPIO matrix (mandatory - UART1 has no fixed
pins on C3/C6). 9600 8N1 first; the probe below may move it to 115200. `uart_driver_install` with
a 2 KB RX ring buffer; dedicated task, low priority, 4 KB stack. The 100 Hz mixer loop is untouched.

**Boot config state machine** (config is re-sent every boot; NVM persistence is never relied on):

```
1. Pad = UART1 RX @ 9600. Listen up to 2 s for any checksum-valid NMEA sentence.
   (A factory-default module streams immediately at power-up, even without a fix.)
2. Valid @ 9600  -> pad = UART1 TX, send config (7), wait 200 ms,
                    pad = UART1 RX @ 115200, verify valid NMEA within 2 s -> RUNNING.
3. Silent @ 9600 -> listen @ 115200 for 2 s (module previously saved at 115200).
   Valid         -> send config at 115200 (no baud change needed), verify -> RUNNING.
4. Neither       -> SILENT state: keep alternating 9600/115200 probes every 3 s
                    (the module may power up late). UI reports "No response - check wiring".
```

During the TX phase the GPS may be mid-burst; contention is resistor-limited (the MCU wins the
net) and the GPS still reads the commands correctly. Any clobbered pre-config NMEA is discarded.

**NMEA parsing** (lightweight, no external library):

- Accept talkers `GP`/`GN`/`BD`; verify the `*XX` checksum (XOR of chars between `$` and `*`).
- **RMC**: field 2 = status `A`/`V` (fix valid), field 7 = speed over ground **in knots**
  (1 kn = 1.852 km/h exactly). This is the speed source - never differentiate position.
- **GGA**: field 6 = fix quality (0 = none), field 7 = satellites used, field 8 = HDOP.
- All other sentences ignored. Position is stored only for future track features; altitude is
  ignored (~10 m error - useless at RC scale).

**Config sent at every boot** (exact strings in section 7): `$PCAS02,100` (10 Hz) then
`$PCAS01,5` (115200, sent **last** because it changes the link baud). The firmware deliberately
does **not** send `$PCAS00` (save) in the field - module NVM stays at factory 9600 so every boot
takes the fast 2-second probe path, and the baud probe (step 3) self-heals any unit that was
ever bench-configured and saved at 115200.

### 3.4 Telemetry and session stats (GPS mode)

All values are computed in metric internally and converted for display only (`gps_units`).

**Top speed** - from RMC Doppler speed at 10 Hz; peak latch into `gps_max_spd` (km/h x10).
At 10 Hz the recorded peak is honest for bashing; expect it to read a hair low on the absolute
instantaneous peak of a hard pass (sampling, not accuracy - Doppler error is ~0.1 m/s throughout).

**Max G** - from the MPU-6050 accelerometer, not from GPS (differentiating 10 Hz GPS speed carries
~0.1 G of noise per sample; the IMU is at 100 Hz):

- `gyro.c` sets accel full-scale to **±16 g** (`AFS_SEL = 3`, 2048 LSB/g) so hard landings do not
  clip, and exposes `gyro_accel_snapshot(float *xyz_g)` filled by the existing 100 Hz loop.
- The mixing loop feeds `gps_feed_accel(|a|_g)` each cycle, where `|a| = sqrt(x²+y²+z²)/2048`.
- Recorded value is **dynamic G** = `|a| - 1.0` (floored at 0): sitting still reads 0.0 G.
- Noise gates: the sample is only considered while the GPS reports moving (speed >= 2 km/h) or
  within 2 s of last movement (captures the end-of-run crash), and a candidate peak must repeat on
  the next sample (20 ms) before it latches - rejects single-sample glitches.
- The GPS speed at the moment the peak latches is stored alongside it (the "at 22 mph" tag).
- Honest expectation note for the docs: broadband chassis vibration contributes; these gates keep
  it sane but max-G is inherently a "best effort" stat.

**Best 0-30** (mph; the arm/trigger thresholds follow `gps_units`):

- Armed when speed < 0.5 for >= 2 s. Trigger on crossing >= 0.5 -> start timestamp.
- Complete on first sample >= 30.0 -> store elapsed x100 s (10 Hz -> ±0.1 s resolution).
- Abort (re-arm) if speed falls back under 0.5 before reaching 30. Stored as 0 until first success.

**Run segmentation** (for the history list - no user action required):

- RUN START: speed >= 3 km/h sustained 2 s (after < 1 km/h for >= 10 s).
- RUN END: speed < 1 km/h sustained 10 s -> close the run, append a summary, flush NVS.

**Distance / moving time** - integrate RMC speed x dt (0.1 s at 10 Hz); accumulate moving time
while speed >= 1 km/h. Integration beats position differencing (2.5 m CEP would poison it).

**Run history** - rolling ring of the last 20 runs, 6 bytes each:
`{uint16 dur_s; uint16 top_kmh_x10; uint8 max_g_x10; uint8 flags}` = 120 B, one NVS blob.
This is what makes the sync tab satisfying after a session: a per-run list, not one giant aggregate.

### 3.5 Persistence policy (NVS)

Records accumulate in RAM the whole session and are flushed on:

1. run-end events,
2. a 60 s timer while the dirty flag is set,
3. `POST /api/gps_reset` (zeroes RAM + NVS).

A battery yank loses at most ~60 s of records; NVS wear at this rate is negligible (a handful of
writes per session against ~100k program/erase cycles with wear leveling). Mode/pin/config keys
persist through the normal `config_save()` path. A mode switch does **not** clear stats - only the
reset button does.

## 4. Configuration and API

### 4.1 New NVS keys (namespace `gyrox`, same pattern as existing keys)

| Key | Type | Meaning | Default |
|---|---|---|---|
| `xtra_mode` | int32 | 0 off, 1 lights, 2 gps, 3 throttle (reserved) | 1 (lights) |
| `xtra_pin` | int32 | port GPIO (**temporary setting**, removed at production) | 21 on C3 / 18 on the C6 PCB (19 on the dev bench) |
| `gps_units` | int32 | 0 = km/h, 1 = mph | 1 (mph) |
| `gps_max_spd` | int32 | session top speed, km/h x10 | 0 |
| `gps_max_g` | int32 | session max dynamic G, x100 | 0 |
| `gps_dist` | int32 | session distance, meters | 0 |
| `gps_moving` | int32 | session moving time, seconds | 0 |
| `gps_030` | int32 | best 0-30 time, x100 s (0 = none yet) | 0 |
| `gps_runs` | int32 | completed run count | 0 |
| `gps_hist` | blob | last-20 run summaries, 120 B | empty |

No config version bump is required: absent keys read as defaults, and the defaults reproduce
current C3 behavior exactly (lights on GPIO21).

### 4.2 HTTP API

`POST /api/config` (and `GET /api/config`) gain `xtra_mode`, `xtra_pin`, `gps_units` through the
existing `UPDATE_I32` mechanism. After save, the post-save apply hook diffs `xtra_mode`/`xtra_pin`
against the running port and live-switches; an invalid pin/mode combination returns an error string
the UI shows verbatim (previous state keeps running).

`GET /api/state` gains:

```json
{
  "port_mode": 2, "port_pin": 19,
  "gps_seen": true,          /* valid NMEA seen at least once this session */
  "gps_fix": true,           /* RMC status A + GGA quality > 0             */
  "gps_sats": 9,
  "gps_speed_x10": 437,      /* live speed, km/h x10                       */
  "gps_max_spd_x10": 502,
  "gps_max_g_x100": 418,
  "gps_max_g_kph_x10": 354,  /* speed when max G latched                   */
  "gps_dist_m": 412,
  "gps_moving_s": 372,
  "gps_best030_x100": 184,
  "gps_runs": 7,
  "gps_units": 1
}
```

`POST /api/gps_reset` `{}` -> `{"ok": true}` - zeroes session stats and history (RAM + NVS).

### 4.3 BLE (phone app path)

The CONFIG characteristic (`0xA102`) reuses `config_set_from_json()`, so every key above is
automatically readable/writable over BLE - no new GATT plumbing. The phone app follows the
lap-timer model: the device is the source of truth, records accumulate while out of range, and a
snapshot pull on (re)connect restores the view. Reconnection reuses the existing
`scheduleLapReconnect()` pattern (3 s retry loop, remembered device object, no re-prompt).

> Live speed while driving is explicitly **not** a goal: at RC distances the GATT link will drop
> mid-run, so the phone shows the synced snapshot, not a live feed. The AP web UI is the "live"
> console (bench/pit use, where the AP is actually on).

## 5. Web UI (`main/web/index.html`)

Tab bar becomes **Drive | Port | Advanced** (the LEDs tab is renamed, not replaced).

**Port tab:**

```
┌─────────────────────────────────────┐
│  Port                               │
│  Port function [GPS speed ▾]        │
│                                     │
│          27.4  mph                  │
│  GPS fix · 9 sats · 10 Hz           │
│                                     │
│  ┌─ Session records ─────────────┐  │
│  │ Top speed     31.2 mph        │  │
│  │ Max G         4.18 G @ 22 mph │  │
│  │ Best 0-30     1.84 s          │  │
│  │ Distance      412 m           │  │
│  │ Moving time   6:12            │  │
│  │ Runs          7               │  │
│  └───────────────────────────────┘  │
│  [Reset session]   Units [mph ▾]    │
└─────────────────────────────────────┘
```

- `Port function` select (Off / Lights / GPS speed): posts immediately (partial
  `/api/config` body), then the panel content below swaps. No "coming soon" throttle entry -
  mode 3 stays invisible until it exists.
- **Lights panel**: the existing LED rows (Power / Color / Brightness) move here unchanged.
- **GPS panel**: big live speed readout, fix/sat status line, records grid, Reset button,
  units select. Status states: `Acquiring…` (powered, no fix yet - normal for 30-60 s),
  `GPS fix · N sats`, `No response - check wiring` (mode GPS > 10 s with `gps_seen == false`).
- **Wiring hint block** shown per selected mode until first success (lights: "did they light
  up?"; GPS: "GPS TX0 -> port SIG via 1 kΩ, VCC -> 5V, GND -> GND").
- **Off panel**: "Port disabled" + hint.
- Telemetry strip gains a **Speed** tile (RX / Rate / Heading / Output / Speed); visible only
  when `port_mode == 2`.

**Advanced tab** gains a `Port pin (dev)` row: number input + its own small Save button
(`btnSaveName` pattern), applying immediately and showing validation errors inline. Labeled as
temporary in the UI copy ("removed in production firmware") per plan.

`loadState()` extends to the new `/api/state` fields; `applyCfg()`/`saveCfg()` handle the three
new config keys (port function and units post immediately; `xtra_pin` posts from its own button).

## 6. Phone app (`docs/app.js`)

- Reuses the lap timer's connection hygiene: remembered device object, `gattserverdisconnected`
  handler, 3 s auto-reconnect loop, snapshot pull on (re)join.
- Adds a compact Port section (records + status) built from the same JSON keys - read-only in v1.
- **No TTS anywhere** (decision). The voice-picker plumbing stays untouched for the lap timer.

## 7. CASIC command reference (GP-02 / ATGM336H family)

Checksum = XOR of all characters between `$` and `*`, appended as two hex digits.

| Command | Meaning | Firmware usage |
|---|---|---|
| `$PCAS02,100*1E` | 10 Hz output (interval in ms) | sent every boot |
| `$PCAS01,5*19` | 115200 baud | sent every boot, **last** |
| `$PCAS00*01` | save config to NVM | **never sent by the firmware** (bench only) |
| `$PCAS10,0*1C` / `$PCAS10,2*1E` / `$PCAS10,3*1F` | hot restart / cold restart / factory reset | recovery tooling only |
| `$PCAS04,x` | constellation mask (1 GPS, 2 BDS, 3 GPS+BDS, 5 GPS+GLONASS) | not sent - default GPS+BDS is fine |
| `$PCAS03,...` | per-sentence output mask | not sent in v1 - at 115200 the default sentence set (~6 kB/s at 10 Hz) fits the link with headroom; add later only if needed |

Verified checksum examples (method cross-checked against `$PCAS02,5000*2A` = 0.2 Hz from the
CASIC command reference).

## 8. Build and integration notes

- `main/CMakeLists.txt`: add `port.c` and `gps.c` to SRCS; add `esp_driver_uart` to REQUIRES
  (IDF 6.x moved the UART driver out of the legacy `driver` component - same situation as
  `esp_driver_gpio` noted in the lap-timer spec).
- `app_main.c` boot order: `config_load()` -> `gyro_init()` (unchanged) -> `pwm_in_init()` /
  `servo_init()` / `mixing_init()` -> **`port_init()`** (replaces the direct `leds_init()`;
  internally starts LEDs on the port pin or the GPS probe, per saved mode) -> mixer task -> BLE.
- RAM/flash cost is small: the NMEA parser and stats are a few KB of code; the GPS task is 4 KB
  stack. Both targets have ample headroom (C3 ~400 KB SRAM, C6 512 KB; 2 MB OTA slots).
- No impact on the drive path: the mixer, PWM decoder, and servo are untouched; GPS mode adds a
  read-only telemetry task and an accel sample feed into the existing 100 Hz loop.
- C6 migration (PCB landed 2026-12-08): `sdkconfig` target `esp32c6`, compile-time
  pin defs in `config.h`, BMI323 driver in `gyro.c`, `xtra_pin` setting removed.
  Done - no build-script flavor needed (the single gyroX target is C6-only).

## 9. Testing and validation

### 9.1 Bench

1. **Defaults regression (C3):** stock XIAO build with defaults must behave exactly as today
   (LEDs on D6, LEDs tab controls working) - only the tab name changes.
2. **Live mode switching:** Off <-> Lights <-> GPS on the bench without reboot; verify the pad is
   released cleanly (no LED ghost flicker, no UART garbage), and that stats survive the switches.
3. **Live pin change:** move `xtra_pin` between valid pins with the GPS attached; NMEA re-acquires.
4. **Wrong-plug safety:** with Lights mode active, plug the GPS into SIG - verify no damage and
   that the LED rail merely misbehaves (resistor-limited contention); unplug, restore.
5. **Baud-probe recovery:** on the bench, configure + save a module at 115200 (`$PCAS01,5` +
   `$PCAS00*01`), then boot the car - it must self-heal via the step-3 probe within ~4 s.
6. **10 Hz verification:** sat count and speed updates at ~10 Hz in the status line; `idf.py
   monitor` shows the probe completing in ~2-4 s from boot.
7. **Silent detection:** mode GPS with nothing attached -> "No response - check wiring" after
   ~10 s, previous-mode telemetry unaffected.
8. **Records:** verify max speed / max G / 0-30 against a phone GPS app on a straight pass
   (expect agreement within ~1 mph on top speed; max G sanity-check only).
9. **NVS behavior:** power-yank mid-session loses at most ~60 s of records; Reset zeroes
   everything; mode switch does not clear stats.

### 9.2 Field

1. First pack: "Acquiring" for ~30-60 s outdoors, then fix; patch antenna facing sky.
2. Full bash session with the phone in pocket: records accumulate with no connection; walking
   back to the car re-syncs automatically (snapshot on rejoin), history list populated.
3. Speed-run pass: recorded top speed within a few percent of a reference GPS unit.
4. CF/metal-bodied car: if fixes are marginal, reposition the module for sky view (body shielding,
   not RF noise, is the usual cause).

## 10. Future enhancements (not in v1)

- **Throttle mode (3):** second PWM decoder instance on the port; throttle % telemetry, then a
  slide/slip indicator (gyro yaw rate + accel fusion). A true traction *computer* would have to
  act on the steering side only - the mixer physically cannot touch throttle - and is a
  significant control-loop project on its own.
- **Brake lights:** IMU-based deceleration trigger works in Lights mode with no throttle input
  (the accelerometer that max-G enables anyway). Needs threshold + hold tuning so bumps don't
  flash the brakes.
- `$PCAS03` sentence trimming (bandwidth headroom), `$PCAS04` GLONASS for other regions.
- Two-pin GPS wiring if a future revision provides a second IO (drop the resistor bridge).
- VBAT backup mod / A-GNSS to cut the per-pack cold start.
- ~~Remove the `Port pin` setting at production~~ **done 2026-12-08** - the port pin is
  compile-time (`GPIO_PORT_SIG` = GPIO18) and the Advanced "Port pin" row is gone.

## 11. Summary of files to create / modify

| File | Purpose |
|---|---|
| `main/port.h` / `port.c` | port manager: mode + pin state machine, validation, live switching |
| `main/gps.h` / `gps.c` | UART1 NMEA driver, boot probe/config, telemetry + session stats |
| `main/leds.c` / `leds.h` | parameterize LED pin |
| `main/gyro.c` / `gyro.h` | accel snapshot API, ±16 g full scale |
| `main/config.h` / `config.c` | `xtra_mode`, `xtra_pin`, `gps_units` + stat keys, defaults |
| `main/app_main.c` | `port_init()` in the boot order |
| `main/web.c` | state/config fields, `/api/gps_reset`, post-save apply hook |
| `main/web/index.html` | Port tab (rename + mode dropdown + panels), Advanced Port pin |
| `main/CMakeLists.txt` | new sources + `esp_driver_uart` |
| `docs/app.js` | Port sync section (snapshot on reconnect, no TTS) |
| `README.md` | wiring table + feature notes |

**Suggested implementation order:** parameterize `leds.c` + `port.c` Lights path first (ship the
rename with zero behavior change), then `gps.c` (probe -> parser -> stats), then the web UI, then
the phone-app sync view.

---

**Next step:** implement in that order on the current C3 target with defaults (zero regression),
then validate on the C6 dev bench (GPS currently wired to GPIO19; the PCB routes XTRA CH to
GPIO18 - set `xtra_pin` to match each rig) before the carrier PCB arrives.
