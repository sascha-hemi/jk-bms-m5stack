# JK/JBD BMS Monitor for M5Stack FIRE

A BLE-based battery management system (BMS) monitor running on the [M5Stack FIRE](https://docs.m5stack.com/en/core/fire) (ESP32). Supports **JK BMS** and **JBD/DALY BMS** simultaneously with automatic detection.

## Features

- **BLE Auto-Scan** — scans for nearby BMS devices on boot; auto-connects if exactly one known BMS is found
- **4 Screens** (navigate with buttons A / C):
  - **Overview** — SOC bar, voltage, current, power, capacity
  - **Cells** — individual cell voltages with min/max highlighting
  - **Details** — cycles, temperatures, MOSFET status, protection flags, internal battery
  - **Settings** — all parameters configurable and persisted to flash (NVS)
- **SK6812 LED strip** (10 LEDs):
  - Left 5 LEDs: SOC bar (green → yellow → red), fills bottom to top
  - Right 5 LEDs: charge (blue dot moving up) / discharge (orange dot moving down) animation, speed proportional to current
  - Button B short press: white torch mode (100% brightness) / toggle off
  - Boot animation: blue comet sweep
- **Auto-Dim** — configurable timeout (15 s – 5 min) with configurable dim brightness; any button press wakes the display
- **Power saving** — WiFi disabled, configurable LCD brightness and LED brightness
- **IP5306** internal battery monitoring (level + charging state shown in title bar)

## Hardware

| Component | Details |
|---|---|
| Board | M5Stack FIRE (ESP32-D0WDQ6, 320×240 IPS LCD) |
| BLE | ESP32 built-in |
| LED strip | SK6812 RGB, GPIO 15, 10 LEDs |
| Battery IC | IP5306 (I2C) |

## Supported BMS

| BMS | BLE Service | Detection |
|---|---|---|
| JK BMS | `FFE0` / `FFE1` | Service UUID or name prefix `JK` |
| JBD / DALY BMS | `FF00` / `FF01` / `FF02` | Service UUID |

## Controls

| Button | Short Press | Long Press (1.5 s) |
|---|---|---|
| **A** (left) | Previous screen | — |
| **B** (middle) | Toggle LED torch mode | Disconnect & rescan |
| **C** (right) | Next screen | — |

On the **Settings screen**, A/C change the selected value and B advances to the next setting (exits back to Overview after the last setting).

## Settings

| Setting | Options | Default |
|---|---|---|
| Helligkeit (LCD) | 50 – 255 (step 10) | 150 |
| Aktualisierung | 1 s / 2 s / 5 s / 10 s | 2 s |
| Scan-Dauer | 8 s / 12 s / 20 s | 12 s |
| LED-Leiste | Aus / Nacht / 25% / 50% / 75% / 100% | 75% |
| Auto-Dim | Aus / 15 s / 30 s / 1 min / 2 min / 5 min | 1 min |
| Dim-Helligkeit | 5 / 10 / 20 / 40 / 70 | 20 |

All settings are saved to ESP32 NVS (survives power cycles).

## Build & Flash

This project uses [PlatformIO](https://platformio.org/).

```bash
# Build
pio run

# Flash (adjust port as needed)
pio run --target upload --upload-port /dev/cu.usbserial-XXXXXXXX
```

> **Note:** The M5Stack FIRE requires `--no-stub` for reliable flashing. This is already configured in `platformio.ini`.

### Dependencies

```ini
lib_deps =
    m5stack/M5Stack @ ^0.4.6
    adafruit/Adafruit NeoPixel @ ^1.12.0
```

## platformio.ini

```ini
[env:m5stack-fire]
platform  = espressif32
board     = m5stack-fire
framework = arduino

lib_deps =
    m5stack/M5Stack @ ^0.4.6
    adafruit/Adafruit NeoPixel @ ^1.12.0

monitor_speed = 115200
upload_speed  = 115200
upload_flags  = --no-stub

build_flags =
    -DCORE_DEBUG_LEVEL=1
    -DBOARD_HAS_PSRAM
    -mfix-esp32-psram-cache-issue
```

## License

MIT
