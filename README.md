<div align="center">

# gyroX

Steering gyro + lap timer for RC cars

[![Latest release](https://img.shields.io/github/v/release/mfaltys/gyroX?include_prereleases&label=release&color=38bdf8)](https://github.com/mfaltys/gyroX/releases)
[![gyroX config](https://img.shields.io/badge/⚙_gyroX_config-38bdf8)](https://mfaltys.github.io/gyroX/#gyro)
[![Lap timer](https://img.shields.io/badge/🏁_lap_timer-38bdf8)](https://mfaltys.github.io/gyroX/#lap)
[![Web flasher](https://img.shields.io/badge/⚡_web_flasher-38bdf8)](https://mfaltys.github.io/gyroX/flash.html)

*ESP-IDF 6.0.1 · ESP32-C6 (custom PCB) / S3*

</div>

---

gyroX is a small steering gyro for RC cars, built on a custom carrier PCB
around the ESP32-C6-MINI-1U-H4 module with a BMI323 gyro on SPI. It goes
between your ELRS receiver and the steering servo: it reads the receiver PWM,
adds yaw correction from the gyro, and drives the servo.

```
Receiver (PWM) ──┐
                 ├─ ESP32-C6 ──► Servo
BMI323 (SPI) ────┘        (gyro mixing)
```

Settings live in a web UI the board hosts over Wi-Fi. The AP is off by default - hold
the PCB button for ~3 s after power-up to turn it on, and it goes away again on
the next power cycle.

There's also a lap timer in here now. Two more boards:

| Target | Chip | Job |
|---|---|---|
| `gyroX` | ESP32-C6 | the steering gyro itself |
| `lap_detector` | ESP32-S3 | sits at the start/finish line, watches for the car's BLE beacon to come around |
| `lap_base` | ESP32-S3 | takes the passes over I2C, hands lap times to your phone over BLE |

All of these run in the browser, nothing to install:

- [Web lap timer](https://mfaltys.github.io/gyroX/#lap) - open it on your phone for live lap times, and it'll call out laps over TTS if you turn that on
- [Web config](https://mfaltys.github.io/gyroX/#gyro) - tune the gyro over BLE from the same page
- [Web flasher](https://mfaltys.github.io/gyroX/flash.html) - flashes any of the three boards over USB

Firmware targets ESP-IDF 6.0.1 (5.x works too).

## Releasing a new version

Tag with semver (patch = fix, minor = feature, major = breaking):

```
git tag -a v1.0.2 -m "v1.0.2"
git push origin main v1.0.2
```

The tag triggers CI (~20 min): it builds all three targets, attaches the app bins to a
GitHub Release, and uploads the flasher parts to S3. Phone OTA updates pull from S3.
Published tags are immutable - never re-point one.

## Features

- PWM input decode (ELRS steering channel); signal-lost failsafe centers the steering
- BMI323 6-axis IMU over SPI, zero-rate gyro calibration stored in NVS
- Two mixing modes: rate (correction proportional to yaw rate) and heading hold
  (target captured with "Reset heading-hold target")
- Adjustable gain, axis reversing, deadband, trim, servo min/center/max (µs)
- Tuning profiles - General / Drift / Bashing / Custom - one tap in the web UI
- Gyro DLPF bandwidth and full-scale range, applied live
- Zone lighting on the WS2812B rail - underglow, headlights and brake-reactive
  taillights on one wire; on/off + per-zone colors + brightness from the web UI
- Expansion port ("Port" tab): the LED rail and an optional GP-02-Kit GPS share one
  user-selected pin - pick Lights or GPS speed per board, records (top speed, max G,
  0-30, distance) persist in NVS and sync to the phone over BLE
- OTA firmware updates over the AP web UI
- Web UI at http://192.168.4.1/ while in AP mode, captive portal DNS included
- Settings survive reboots (NVS)
- 100 Hz control loop

## Wiring (fixed by the carrier PCB)

The custom carrier PCB routes everything - these are the GPIOs the firmware
expects (compile-time defaults in `main/config.h`):

| GPIO | Function | Connects to |
|------|----------|-------------|
| **GPIO 0** | PWM input | ELRS receiver steering-channel signal |
| **GPIO 1** | Servo signal | Servo signal wire (usually white/orange) |
| **GPIO 2** | Button | PCB pushbutton (onboard, active low) |
| **GPIO 4** | Gyro SPI SCK | BMI323 SCK |
| **GPIO 5** | Gyro SPI MOSI | BMI323 SDI |
| **GPIO 6** | Gyro SPI MISO | BMI323 SDO |
| **GPIO 7** | Gyro SPI CS | BMI323 CSB |
| **GPIO 3** | Gyro INT1 | BMI323 INT1 (wired, unused by the firmware) |
| **GPIO 18** | Expansion port SIG ("XTRA CH") | WS2812B data-in **or** GPS TX0 (via 1k) |
| GND | Common ground | Servo GND, receiver GND, port GND |
| 5V / 3V3 | Power | Servo/BEC rail; port header feeds 5 V |

> **Reserved pins on this board:** GPIO 8/9/15 (strapping), GPIO 16/17 (UART0 -
> the flashing/console UART through the external auto-reset flasher - this
> board has no onboard USB), GPIO 24-30 (in-package flash).

The **button (GPIO 2)** is on the PCB itself - no wiring needed.

> **Can you hold the button at power-up?** Yes - unlike the old XIAO's GPIO 9,
> GPIO 2 is not a strapping pin on the ESP32-C6, so holding it at reset is
> harmless. The firmware still only checks the button after boot: hold it for
> ~3 s once the car is powered.

**Power:** run the servo from its own supply/BEC, not the module's 3V3 rail.
All grounds must be common - the port header's 5V pin is the BEC rail that
powers the lights or the GPS kit.

**LED rail:** 3× WS2812B on the **expansion port** ("XTRA CH", GPIO 18) - data
into the first LED's DIN, powered from the port's 5V pin with common GND. Full
white on all three draws ~150-200 mA; prefer medium colors, or feed the rail
from an external supply (common ground still required). The same pin can
instead carry a GP-02-Kit GPS (Port → GPS speed) - see `port_implementation.md`.

> GPIO pins are compile-time defaults in `main/config.h` - change them there and rebuild
> if you want a different layout. All *tuning* values (gain, mode, trim, servo limits…)
> are stored in NVS and editable over the web UI. The port pin is fixed by the PCB
> (GPIO 18) and is not a setting; the button (GPIO 2) is not remappable either.

## How it works

1. **Drive mode (default):** power the car **without** holding the boot button.
   - No Wi-Fi is started.
   - The mixer runs at 100 Hz: `output = clamp(rx + gyro_correction, -100, 100)`.
   - On first boot (no saved gyro offset) the firmware auto-calibrates the gyro
     zero-rate offset - **keep the car still for ~1.5 s after power-up**.

2. **Web UI mode:** power up normally, then **press and hold the boot button for
   ~3 seconds** (any time after power-up).
   - The XIAO starts an open AP: SSID `gyroX`, address `192.168.4.1`.
   - Connect your phone/laptop, open `http://192.168.4.1/`.
   - Pick a tuning profile (General / Drift / Bashing / Custom), adjust gyro
     gain/mode/reversing, steering deadband/trim, servo limits, reset the
     heading-hold target, control the LED rail, and click **Save** (writes NVS).
     The Advanced tab holds the sensor settings, the gyro calibration button
     (under the zero-offset readout), and firmware updates.
   - The mixer keeps running the whole time - you can tune the car live.
   - **Power cycle the car** → AP comes back up only if you hold the boot button again.

## Config parameters (web UI / NVS)

| Key | Meaning | Default |
|-----|---------|---------|
| gyro_mode | 0 = rate, 1 = heading hold | 0 |
| gyro_gain | Correction strength, ×0.1 % per °/s | 80 (8 %) |
| gyro_reverse | Invert gyro correction axis | 0 |
| steer_reverse | Invert steering input | 0 |
| steer_deadband | RX deadband around center, % | 8 |
| steer_trim | Steering offset, % | 0 |
| servo_min_us | Servo pulse at -100 % | 500 |
| servo_center_us | Servo pulse at 0 % | 1500 |
| servo_max_us | Servo pulse at +100 % | 2500 |
| hold_p | Heading-hold P, ×0.1 (°/s per °) | 40 |
| gyro_z_offset | Stored gyro zero-rate offset (°/s) | calibrated |
| gyro_dlpf | Gyro low-pass bandwidth (Hz) | 21 |
| gyro_fs | Gyro full-scale range (°/s) | 1000 |
| profile | 0 general, 1 drift, 2 bashing, 3 custom | 0 |
| leds_on | LED rail power | 0 |
| leds_color | LED rail color, 0xRRGGBB | 0xFF0000 |
| leds_bright | LED rail brightness, % (legacy - migrates into the zone list) | 100 |
| light_zones | Ordered zone list (blob): role 0 static / 1 brake / 2 flash-brake / 3 F1 light (idle while moving, on/off blink while staged), count, color, brightness % (brake_bright = brake/blink level for roles 1 and 3) - wire order = list order | one static zone, 3 LEDs |
| light_brake_axis | Brake detector forward axis: 0=+X 1=-X 2=+Y 3=-Y 4=+Z 5=-Z | 0 |
| light_brake_g | Brake trigger threshold, g x100 (max 100) | 30 |
| light_brake_on | Brake lights feature | 1 |
| xtra_mode | Port function: 0 off, 1 lights, 2 gps | 1 (lights) |
| gps_units | GPS display units: 0 km/h, 1 mph | 1 (mph) |
| web_ap_ssid | AP SSID in web UI mode | gyroX |

## Build & flash

The carrier PCB has **no onboard USB** - flashing and the serial console both run
over UART0 (GPIO 16/17) through the external auto-reset flasher (`build.bat flash
-p COMx`). Day-to-day firmware updates go over the air: BLE (phone app) or the
AP web UI's OTA page.

### Flashing from the browser

Easier: the [web flasher](https://mfaltys.github.io/gyroX/flash.html) flashes any of
the three boards over USB - full image (bootloader + partition table + app), pulled
from the latest release. Desktop Chrome or Edge only. If a board won't enter download
mode, hold its BOOT button while re-plugging.

## Project layout

```
gyroX/
├── CMakeLists.txt
├── sdkconfig.defaults      # ESP-IDF sdkconfig overrides (esp32c6, 4 MB, custom partitions)
├── partitions.csv          # NVS + dual OTA app slots (ota_0/ota_1) + otadata
├── README.md
├── main/                   # gyroX firmware (ESP32-C6)
│   ├── CMakeLists.txt
│   ├── app_main.c          # entry point: button monitor (3 s hold), gyro cal, mixer task
│   ├── config.h / config.c # NVS settings with first-boot defaults
│   ├── gyro.h / gyro.c     # BMI323 driver (SPI) + heading integration
│   ├── pwm_in.h / pwm_in.c # ELRS PWM input decode (GPIO ISR)
│   ├── servo.h / servo.c   # LEDC servo output
│   ├── leds.h / leds.c     # WS2812B rail (RMT) - on/off + color
│   ├── mixing.h / mixing.c # rx + gyro mixing + failsafe
│   ├── web.h / web.c       # softAP + captive DNS + HTTP settings API
│   ├── web/index.html      # web UI (embedded at build time)
│   ├── web/style.css
│   └── cjson.c / cjson.h   # vendored cJSON (MIT, Dave Gamble et al.)
├── apps/
│   ├── lap_detector/       # line detector firmware (ESP32-S3)
│   └── lap_base/           # base station firmware (ESP32-S3)
├── docs/                   # GitHub Pages: lap timer UI + web flasher
└── tools/                  # icon generator etc.
```

## Notes & limitations

- The gyro integrates yaw rate into a heading; it assumes the car stays roughly flat
  (no pitch/roll compensation). For drift cars this is exactly the axis you want.
- Heading hold captures its target when you click **Reset heading-hold target** - do
  that with the car pointing straight.
- AP mode is deliberately temporary: 3 s boot-button hold after power-up → AP on;
  power cycle → AP off.
- OTA: the upload is written to the *inactive* app slot and the bootloader verifies
  the image at boot, falling back to the previous firmware if it is invalid. The car
  may micro-glitch for a moment while flash sectors erase - update while parked.
  After an OTA reboot the AP is off (drive mode): hold the boot button 3 s to return
  here. The partition layout is OTA-only (no factory slot), so the first firmware
  install after adopting this table must be over USB.
- ELRS PWM update rates vary (50-500 Hz typical); the decoder edge-times every pulse
  and low-pass filters the result, so it works across rates.

## License

Open source. `main/cjson.{c,h}` is vendored cJSON, MIT licensed (see the file headers).
Everything else in this repo is MIT licensed - add a `LICENSE` file before publishing.
