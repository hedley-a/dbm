# Hardware & PlatformIO Context (KiCad-DBL-V2)

## Board & Core
- **Microcontroller:** Seeed Studio XIAO nRF52840 (Standard edition — no onboard IMU or microphone).
- **Framework:** Arduino via the Adafruit nRF52 core (`seeed-xiao-afruitnrf52-nrf52840`), NOT Mbed OS.
- **Libraries:** Always use `bluefruit.h` for BLE. Never suggest `ArduinoBLE.h`.

## Onboard Hardware Rules
- Use Seeed silkscreen pin names (`D0` through `D10`, `A0` through `A5`).
- The onboard RGB LED (`LED_RED`, `LED_GREEN`, `LED_BLUE`) is **active-low** (`digitalWrite(LED_RED, LOW)` turns it on).
- USB CDC Serial is used (`Serial.begin(115200)`). Do not block indefinitely on `while (!Serial)` so battery-powered operation works when USB is disconnected.

## Custom PCB Pinout & Peripherals

| XIAO Pin | nRF52 Pin | Connected Hardware | Circuit Details & Firmware Notes |
| :--- | :--- | :--- | :--- |
| **A0** | `P0.02` | Connector `DB1` (Pin 1) | `DBP` `10K Thermistor to GND` `18k` (`R2`); `10nF` (`C1`) filter to GND. Pin 2 is GND. |
| **A1** | `P0.03` | Connector `TP2` (Pin 1) | `TOP` `10K Thermistor to GND` `18k` (`R1`); `10nF` (`C2`) filter to GND. Pin 2 is GND. |
| **A2** | `P0.28` | Voltage Divider Reference | `18k` (`R3`) from `D9` + `18k` (`R4`) to GND (half-rail reference when `D9` is HIGH); `10nF` (`C3`) to GND. |
| **D4** | `P0.04` | I2C `SDA` (`U2` TMP102) | `5.1k` (`R7`) pull-up to `3V3`. |
| **D5** | `P0.05` | I2C `SCL` (`U2` TMP102) | `5.1k` (`R8`) pull-up to `3V3`. |
| **D7** | `P1.12` | Hall Sensor `U4` & Reed Switch `SW1` | Shared active-low digital input (`DRV5032FADBZT` push-pull output + `SW1` to GND). |
| **D8** | `P1.13` | External LED Connector `LD1` (Pin 1) | Current-limited via `270R` (`R6`) with `10nF` (`C5`) to GND. Pin 2 is GND. |
| **D9** | `P1.14` | Sensor Excitation / Power Enable | Feeds `R1`, `R2`, and `R3` (`18k` each). Set `HIGH` before reading `A0`, `A1`, `A2` and `LOW` to save battery. |

## I2C Devices & Power Notes
- **Temperature Sensor (`U2`):** TI `TMP102AIDRLR` on `3V3`. Note: `ADD0` (Pin 4) GND address is `0x48`).
- **Magnetic Sensors (`U4` & `SW1`):** TI `DRV5032FADBZT` (omnipolar digital Hall switch, powered by `3V3`) and `SW1` (Littlefuse `MDSR-7` reed switch to GND) share `D7`.
- **Power / Reverse Polarity:** Battery (`J2`, JST-PH 2-pin) feeds `BAT+` through P-MOSFET `Q1` (`SI2305CDS` / `AO3401A`) with `VBUS` gate-off control (`R9` 1k / `R10` 100k).
