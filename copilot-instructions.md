# Copilot Instructions & Development Roadmap — Marten Den Box Logger (`KiCad-DBL-V2`)

## 1. System Overview & Core Constraints
- **Project:** Ultra-low-power Marten den box temperature, humidity, and occupancy logger (~4+ year battery life on 2× AAA $\text{LiFeS}_2$ cells).
- **Target MCU:** Seeed Studio XIAO nRF52840 (Standard edition — no onboard IMU or microphone).
- **Framework & Core:** Arduino framework via Adafruit nRF52 core (`seeed-xiao-afruitnrf52-nrf52840`). **NEVER** use Mbed OS.
- **BLE Stack:** Always use `bluefruit.h` (Adafruit Bluefruit nRF52). **NEVER** use `ArduinoBLE.h`.
- **Sleep Power Budget:** Average current must stay $<35\,\mu\text{A}$ (target $\sim 9\,\mu\text{A}$). Put onboard QSPI flash (`P25Q16H`) into Deep Power-Down (`0xB9`) between hourly writes, 
- **USB Serial Security & Power Gate:** Keep USB CDC Serial disabled on normal battery boots (`D7 == HIGH`) to prevent field hangs and block unauthorized physical serial access. 
- **Only enable `Serial.begin(115200)` (with a bounded `3000 ms` `while (!Serial)` wait) when `D7 == LOW` at boot (magnetic switch active).
---

## 2. Hardware Pinout & Electrical Rules (`KiCad-DBL-V2`)
Always use Seeed silkscreen pin names (`D0`–`D10`, `A0`–`A5`):

| XIAO Pin | nRF52 Pin | Peripheral / Net | Hardware & Firmware Rules |
| :--- | :--- | :--- | :--- |
| **A0** | `P0.02` | `DB1` (Den Box Probe) | 10k NTC to GND + 18k (`R2`) pull-up to `D9`; `10nF` (`C1`) filter to GND. |
| **A1** | `P0.03` | `TP2` (Top Extreme Probe) | 10k NTC to GND + 18k (`R1`) pull-up to `D9`; `10nF` (`C2`) filter to GND. |
| **A2** | `P0.28` | Half-Rail Reference | 18k (`R3`) to `D9` + 18k (`R4`) to GND (ratiometric ADC reference); `10nF` (`C3`) to GND. |
| **D4** | `P0.04` | I2C `SDA` (`U2` TMP102) | `5.1k` (`R7`) pull-up to `3V3`. (Also supports optional SHT41 if populated). |
| **D5** | `P0.05` | I2C `SCL` (`U2` TMP102) | `5.1k` (`R8`) pull-up to `3V3`. |
| **D7** | `P1.12` | Hall `U4` / Reed `SW1` | Active-low wake/pairing input (`DRV5032FADBZT` push-pull or `MDSR-7` reed to GND). |
| **D8** | `P1.13` | External LED (`LD1`) | Current-limited via `270R` (`R6`) + `10nF` (`C5`) to GND. |
| **D9** | `P1.14` | Sensor Excitation | Feeds `R1`, `R2`, `R3`. Set `HIGH`, wait for RC settling ($\ge 1\,\text{ms}$), read `A0–A2`, set `LOW`. |
| **Onboard** | — | RGB LED | `LED_RED`, `LED_GREEN`, `LED_BLUE` are **active-low** (`LOW` = ON). |

### Critical Pin & Bus Rules
1. **Ratiometric Thermistor Math:** Compute NTC resistance using `A2` as the half-rail reference (`V_ref = 2 * ADC_A2`) so `D9` driver droop or supply drift cancels out.
2. **I2C Address:** `U2` (`TMP102AIDRLR`) has `ADD0` tied to GND $\rightarrow$ address `0x48`.
3. **Magnetic Wake Switch (`D7`):** Use hardware `NRF_GPIO_PIN_SENSE_LOW` for wake-on-magnet. Do not leave the magnet parked over the switch during sleep (avoids pull-up current drain).

---

## 3. Data Packing & 256-Byte Flash Page Specification
- **Storage Medium:** Onboard 2 MB QSPI Flash (`P25Q16H`, 8,192 pages × 256 bytes, 4 KB erase sectors = ~341 days continuous 1-minute logging).
- **RAM Staging:** Buffer 60 records (1 exact hour) in a `.noinit` retained RAM struct with magic header + CRC so soft resets (`DOG`/`SREQ`) survive and backfill missing minutes with sentinel `raw_dbp = 1023`.
- **Endianness:** All multi-byte integers (`sync_epoch`, `start_idx`, `crc16`, 32-bit records) are **Little-Endian**.

### 3.1 4-Byte (32-Bit) Minute Record (`LogRecord_t`, `__attribute__((packed))`)

| Bits | Width | Field | Encoding & Range |
| :--- | :--- | :--- | :--- |
| `[9:0]` | 10 bits | `raw_dbp` | Den Box Probe: `-20.0°C` to `+62.0°C` @ `0.1°C` (`0..820`, `1023` = Missing/Fault) |
| `[15:10]` | 6 bits | `raw_top` | Top Probe Delta vs DBP (signed 2's complement): `-16.0°C` to `+15.5°C` @ `0.5°C` (`-32..+31`) |
| `[23:16]` | 8 bits | `raw_amb` | Ambient Delta vs DBP (signed `int8_t`): `-12.8°C` to `+12.7°C` @ `0.1°C` (`-128..+127`) |
| `[28:24]` | 5 bits | `occ_flags` | Occupancy detection confidence / Joyce Z-score threshold flags (`0..31`) |
| `[31:29]` | 3 bits | `reserved` | Spare status bits (set `0`) |

### 3.2 256-Byte Flash Page Layout (`FlashPage_t`, `__attribute__((packed))`)

| Offset | Size | Field | Description |
| :--- | :--- | :--- | :--- |
| `0x00` | 4 B | `sync_epoch` | Unix timestamp (s) at session start (`0xFFFFFFFF` if unanchored after power loss) |
| `0x04` | 3 B | `start_idx` | 24-bit minute offset from `sync_epoch` |
| `0x07` | 1 B | `session_id` | Increments on hard power-loss boot (`NRF_POWER->RESETREAS`) |
| `0x08` | 1 B | `battery_mv` | `2000 mV + (val × 10 mV)` (`2.00 V` to `4.55 V`) |
| `0x09` | 1 B | `page_flags` | Bits `[3:0]`: `RESETREAS`, Bit `4`: sensor fault, Bits `[7:5]`: spare |
| `0x0A` | 4 B | `humid_qtr[4]` | Quarterly %RH at min 0, 15, 30, 45 (`0..200` = `0.0..100.0%` @ `0.5%`; `255` = N/A) |
| `0x0E` | 240 B | `records[60]` | 60 × 4-byte packed records (1.00 hour per page) |
| `0xFE` | 2 B | `crc16` | CRC16-CCITT (`poly 0x1021`, `init 0xFFFF`) over bytes `0x00..0xFD` |

---

## 4. BLE Security, Multi-Central & Provisioning Architecture
- **Concurrent Connections:** Initialize `Bluefruit.begin(3, 0)` to allow up to **3 simultaneous peripheral connections** (e.g., Lead Technician phone + Field Assistant phone + Gateway).
- **Security Mode:** LE Secure Connections with **6-digit Static Passkey** (`SECMODE_ENC_WITH_MITM`) and multi-device bonding (up to 8 stored bonds).
- **Primary Provisioning Workflow (App-Driven):**
  - A pre-authorized (already bonded) user writes `0x01` to the **Provisioning Control Characteristic** (`SECMODE_ENC_WITH_MITM`) to open a **5-minute Continuous Advertising Window**.
  - Inside `connect_callback()`, if the provisioning window is active and `Bluefruit.Periph.connected() < 3`, immediately call `Bluefruit.Advertising.start(0)` so additional field devices can connect and bond concurrently.
- **Fallback / Last-Resort Magnetic Switch (`D7`):**
  - Used only when no bonded device is available or for wired debugging.
  - **Boot with `D7 == LOW`:** Enables USB CDC Serial (`115200` baud, `3000 ms` bounded wait) and opens a 5-minute BLE pairing window.
  - **Long Hold (`D7 == LOW` for `> 8s`):** Calls `Bluefruit.Security.clearBonds()` to wipe all stored bonds.
- **GATT Characteristics (Route notifications per `conn_handle`):**
  1. `Hourly Page (256 B, Notify, Encrypted)`: Streams unacknowledged pages to ESP32 Gateway.
  2. `Gateway ACK (1 B, Write, Encrypted)`: Gateway writes `0x01` after CRC16 check & MQTT publish to advance read pointer. *(Phone web app MUST NEVER write here).*
  3. `Live Snapshot (16 B, Read/Notify, Encrypted)`: Current DBP, TOP, AMB, RH, occupancy score, and `battery_mv`.
  4. `History Browser (256 B, Write+Notify, Encrypted)`: Phone writes 2-byte page index; XIAO streams that page read-only to that `conn_handle` without advancing Gateway pointer.
  5. `Provisioning Control (1 B, Write, Encrypted)`: Pre-authorized user writes `0x01` to enable 5-minute multi-device advertising (`0x00` to close early).
- **Web Bluetooth Compatibility:** Chunk notifications to $\le 128$ bytes (2 packets per 256-byte page) when serving the Web Bluetooth PWA so iOS (**Bluefy**) and Android/Desktop (**Chrome**) handle transfers identically without MTU truncation.

---

## 5. Phased Development & Testing Roadmap

### Phase 1: Hardware Bring-Up & Power Baseline
- [ ] **1.1 Pin & Sensor Verification:** Verify `D9` excitation switching, ratiometric ADC reads on `A0`/`A1`/`A2`, `TMP102` I2C (`0x48`), and `D7` active-low magnetic trigger.
- [ ] **1.2 Deep Sleep Current Audit:** Confirm QSPI `0xB9` Deep Power-Down, `D9 = LOW`, and `System ON` idle sleep draw $<15\,\mu\text{A}$ (target $\sim 9\,\mu\text{A}$) on PPK2 / ammeter.
- [ ] **1.3 Battery Curve & Brown-Out Check:** Verify battery voltage divider scaling and safe cutoff threshold before QSPI writes.

### Phase 2: Packed Storage, `.noinit` RAM & Crash Recovery
- [ ] **2.1 Bit-Packing Unit Tests:** Verify boundary values (`-20.0°C`, `+62.0°C`, `-16.0°C`, `+15.5°C`, `-12.8°C`, `+12.7°C`, and `1023` sentinel) round-trip identically between C++ and JS/Python decoders.
- [ ] **2.2 Retained RAM & Soft Reset Test:** Fill 15 minutes in `.noinit` buffer, trigger a watchdog reset (`DOG`), and confirm boot recovery backfills missing minutes with `1023` without losing prior minutes.
- [ ] **2.3 Hard Power-Loss Session Test:** Pull battery mid-hour, reboot, verify `session_id` increments, `sync_epoch = 0xFFFFFFFF`, and `start_idx` resets to `0`.
- [ ] **2.4 QSPI Ring Buffer & CRC16:** Stress-test 4 KB sector erase boundaries and verify CRC16-CCITT catches simulated partial writes.

### Phase 3: Occupancy Detection Algorithm (Joyce Rate-of-Change)
- [ ] **3.1 Differential & Z-Score Engine:** Implement differential temperature (`DBP - AMB`) and rate-of-change threshold flags into the 5-bit `occ_flags` field.
- [ ] **3.2 Thermal Chamber / Heater Box Validation:** Validate occupancy flag triggers against simulated marten thermal profile (5 W / 3.5 W / 2 W heater cycles).

### Phase 4: BLE Dual-Access & Security
- [ ] **4.1 Static Passkey & Bonding:** Verify `SECMODE_ENC_WITH_MITM` blocks unauthenticated reads/writes and persists bonds across deep sleep.
- [ ] **4.2 Magnetic Wake & Multi-Bond State Machine:** Test `D7` short-tap wake, medium-hold pairing of a second device, and long-hold bond wipe.
- [ ] **4.3 ESP32-S3 Gateway Integration:** Verify automatic hourly wake-up sync, CRC16 validation, MQTT JSON publish, SNTP time-sync write-back, and `0x01` ACK pointer advance.

### Phase 5: Web Bluetooth PWA (`/docs/index.html`)
- [ ] **5.1 Single-File Offline PWA:** Build `/docs/index.html` using `navigator.bluetooth` (tested on Android Chrome and iOS Bluefy).
- [ ] **5.2 Live Dashboard & History Unpacker:** Implement `DataView` decoder for `Live Snapshot` and `History Browser`, backward timestamp anchoring for `0xFFFFFFFF` sessions, `uPlot` time-series chart, and `navigator.share` / CSV export.

---

## 6. Code Generation Rules for Copilot
1. **No Dynamic Heap Allocation in Loop:** Avoid `String` concatenation or `new`/`malloc` inside the 1-minute logging loop; use fixed-size structs and `snprintf`.
2. **Header Hygiene:** Never include `secrets.h` in commits; reference `secrets.h.example` for dummy BLE passkeys or Wi-Fi/MQTT placeholders.
3. **Cross-Platform Decoder Parity: Whenever modifying LogRecord_t or FlashPage_t in C++, update the corresponding DataView bit-unpacking offsets in /docs/index.html in the same change.
