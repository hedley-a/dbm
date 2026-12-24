// config.h

#pragma once
#include <Arduino.h>
#include <bluefruit.h>
#include <cstdint> // Ensures uint8_t is recognized
#include "secrets.h"  // Contains BLE passcode & fleet secret key (not in GitHub)


// ============================================================================
// BUILD MODES
// ============================================================================
// #define DEBUG     // Enables register snapshots, blue adv LED, & fast intervals

// ============================================================================
// FIRMWARE VERSION (Single source of truth)
// ============================================================================
constexpr uint8_t FW_VER_MAJOR = 0;
constexpr uint8_t FW_VER_MINOR = 2;
constexpr uint8_t FW_VER_PATCH = 2;

// 22.12.2026 : TMP102 subsitute for SHT41 -  
// poll the OS ready bit in register 0x01 for conversion complete
// Add: 3 users for BLE connection - advertise - allows connection setup share
// Change dump Pin to D8  

// ============================================================================
// 1. TIMING & PROTOCOL CONSTANTS
// ============================================================================
#ifdef DEBUG
  constexpr uint32_t LOOP_INTERVAL_MS        = 10000UL;  // 10s main loop cadence (debug)
  constexpr uint32_t SLOW_SENSOR_INTERVAL_MS = 30000UL;  // 30s VBAT + TMP102 cadence (debug)
  constexpr uint32_t AUTH_TIMEOUT_MS         = 20000UL;  // 20s auth window for manual testing
#else
  constexpr uint32_t LOOP_INTERVAL_MS        = 60000UL;  // 60s main loop cadence (field)
  constexpr uint32_t SLOW_SENSOR_INTERVAL_MS = 600000UL; // 10m VBAT + TMP102 cadence (field)
  constexpr uint32_t AUTH_TIMEOUT_MS         = 15000UL;  // 15s auth window for mobile app
#endif

constexpr uint32_t CONNECTED_INTERVAL_MS   = 5000UL;   // 5s live GATT notification cadence
constexpr uint32_t FAST_SENSOR_INTERVAL_MS = 60000UL;  // 60s NTC burst cadence (field)
constexpr uint32_t LOG_TIMEOUT_MS          = 180000UL; // 180s (3m) max BLE session timeout before disconnect
constexpr uint8_t  BLE_COOLDOWN            = 1;        // Number of loops to skip after disconnect
constexpr uint8_t  MAX_ALLOWED_CLIENTS     = 6;        // Max bonded phones allowed (LRU evicted)

// Two-Mode Advertising Cadences
constexpr uint16_t ADV_INT_PROVISIONING    = 160;      // 100 ms continuous when D3 == LOW (0.625ms units)
constexpr uint32_t ADV_INT_FIELD_SLOW     = 4800UL;    // 10,000 ms slow cadence when D3 == HIGH
constexpr uint16_t ADV_INT_FIELD_BURST     = 320;      // 200 ms interval during brief field window
constexpr uint32_t FIELD_ADV_WINDOW_MS     = 650UL;    // ~3-4 packets per 20s window (~2-3 uA avg)

// Fleet Challenge-Response Authentication Constants (0x5679)
constexpr uint8_t FLEET_SECRET_LEN = sizeof(FLEET_SECRET) - 1;
constexpr uint8_t AUTH_NONCE_LEN   = 8; // 8-byte hardware RNG challenge
constexpr uint8_t AUTH_RESP_LEN    = 8; // Truncated 8-byte SHA-256 response

// Control Characteristic Protocol Opcodes (UUID: 0x567A)
enum CtrlCmd : uint8_t {
  CTRL_CMD_EXTEND_5MIN  = 0x01, // App -> Logger: Extend session timeout by +5 mins (1 byte)
  CTRL_STATUS_WARN_1MIN = 0x02, // Logger -> App: Warning that 1 min remains (1 byte)
  CTRL_CMD_SYNC_TIME    = 0x04, // App -> Logger: 0x04 + uint32_t Unix epoch (5 bytes)
  CTRL_CMD_START_DWNLD  = 0x05, // App -> Logger: Enter DWNLD (0x00=All, 0x01=Since Sync)
  CTRL_CMD_START_SETUP  = 0x06, // App -> Logger: Enter SETUP with config payload
  CTRL_STATUS_CMD_DONE  = 0x07, // Logger -> App: Acknowledge DWNLD or SETUP complete
  CTRL_CMD_ENTER_DFU    = 0x08  // App -> Logger: Reboot into Nordic OTA DFU Bootloader
};

// ============================================================================
// 2. PIN & HARDWARE DEFINITIONS (Seeed XIAO nRF52840)
// ============================================================================
constexpr int     DUMP_PIN       = D8; // P0.29: Reed switch / jumper for Serial & BLE dump
constexpr uint8_t DUMP_PORT_PIN  = 29; // Raw nRF52 Port 0 pin number for SENSE interrupt
constexpr uint8_t TMP102_ADDR     = 0x48;

constexpr int PIN_EXCITATION = D9; // Switched 3V3 bias rail for NTC voltage dividers
constexpr int PIN_AMB        = D0; // A0 / D0: Ambient NTC thermistor probe
constexpr int PIN_DBP        = D1; // A1 / D1: Deep-body / core NTC thermistor probe
constexpr int PIN_HALF_BIAS  = D2; // A2 / D2: 18k/18k midpoint ratiometric reference

// ============================================================================
// 3. DATA STRUCTURES & ENUMS
// ============================================================================

// Finite State Machine states (used as indices into STATE_TABLE in main.cpp)
enum class LoggerState : uint8_t {
  BOOT = 0, // Hardware & BLE stack initialization
  LOG,      // Ultra-low-power periodic sampling + short BLE beacon bursts
  DUMP,     // D3 switch closed: Serial telemetry, LEDs, & continuous BLE enabled
  READ,     // Phone connected: 5s live updates & command gateway
  DWNLD,    // Streaming stored flash logs over BLE (sub-state of READ)
  SETUP,    // Receiving & saving configuration over BLE (sub-state of READ)
  ERROR     // Unrecoverable fault -> triggers hardware reset
};

// Active-low RGB LED bitmask (Bit 0 = Red, Bit 1 = Green, Bit 2 = Blue)
enum LedColor : uint8_t {
  ALL_OFF     = 0b000,
  RED_LED     = 0b001,
  GREEN_LED   = 0b010,
  BLUE_LED    = 0b100,
  YELLOW_LED  = RED_LED | GREEN_LED,
  MAGENTA_LED = RED_LED | BLUE_LED,
  CYAN_LED    = GREEN_LED | BLUE_LED,
  WHITE_LED   = RED_LED | GREEN_LED | BLUE_LED
};

// 36-byte naturally aligned BLE payload
struct SensorPayload {
  float    ambTemp;        // Bytes 0..3:   D0 Ambient NTC (°C)
  float    dbpTemp;        // Bytes 4..7:   D1 DBP NTC (°C)
  float    rDev;           // Bytes 8..11:  First derivative dT/dt (°C/min)
  float    batteryVoltage; // Bytes 12..15: Raw VBAT (V)
  float    tmp102Temp;      // Bytes 16..19: Enclosure TMP102 Temp (°C)
  //float    sht41Humid;     // Bytes 20..23: Enclosure SHT41 Humidity (%RH)
  uint32_t uptimeSec;      // Bytes 24..27: Seconds since boot (millis() / 1000)
  uint16_t txDropCount;    // Bytes 28..29: Cumulative failed BLE notify() count
  uint8_t  batteryLevel;   // Byte 30:      Bits 0..2 = 3-bit battery state (0..6)
  int8_t   rssi;           // Byte 31:      Live RX RSSI in dBm (0 if disconnected)
  uint8_t  errorFlags;     // Byte 32:      Bit 0=AmbErr, Bit 1=DbpErr, Bit 2=ShtErr, Bit 3=TxDrop
  uint8_t  packetSeq;      // Byte 33:      Rolling 0..255 packet counter
  uint8_t  verMajor;       // Byte 34:      Firmware Major version
  uint8_t  verMinor;       // Byte 35:      Firmware Minor version
  uint8_t  verPatch;       // Byte 36:      Firmware Patch version
  uint8_t  reserved[3];    // Bytes 37..39: Explicit 4-byte alignment padding
};

// Rolling 24-hour min/max trackers (reset at UTC/local midnight)
struct DailyStats {
  float minTemp, maxTemp;
  float minHumid, maxHumid;
  float minVbat, maxVbat;
};

// Core application state & inter-task flags (written by BLE/ISR callbacks, read by loop)
struct SystemFlags {
  LoggerState state          = LoggerState::BOOT;
  volatile bool reqDownload  = false; // Set by CTRL_CMD_START_DWNLD
  volatile uint8_t downloadMode = 0;  // 0 = all logs, 1 = since last sync
  volatile bool reqSetup     = false; // Set by CTRL_CMD_START_SETUP
  volatile bool transferDone = false; // Set when DWNLD or SETUP finishes
  volatile bool fault        = false; // Triggers transition to LoggerState::ERROR
  volatile bool debugWoke    = false; // Set by GPIOTE_IRQHandler when D3 goes LOW
  bool dumpEnabled           = false; // True while D3 switch is debounced LOW
};

// BLE connection & session watchdog state
struct BleSession {
  volatile bool connected      = false;
  volatile bool authenticated  = false; // True after valid PASSCODE write to 0x5679
  volatile uint16_t connHandle = BLE_CONN_HANDLE_INVALID;
  volatile uint32_t connectMs  = 0;     // Timestamp when connection was established
  //volatile uint32_t timeoutMs  = 30000UL;
  volatile uint32_t timeoutMs = LOG_TIMEOUT_MS;
  volatile bool oneMinWarnSent = false; // True after CTRL_STATUS_WARN_1MIN is sent
  uint8_t skipCycles           = 0;     // Cooldown counter to suppress beacon after disconnect
  bool initialized             = false;
  bool lastAdvOk               = false;
};

// Hardware register snapshot for low-power sleep diagnostics (#ifdef DEBUG)
struct RegSnapshot {
  uint32_t timestampMs;
  uint8_t  snapshotId;
  uint32_t loopCount;
  uint32_t powerResetReas;
  uint32_t uart0Enable;
  uint8_t  sdEnabled;
  bool     sdEvtPending;
  bool     advRunning;
  bool     advStartResult;
  uint8_t  skipCycles;
  uint32_t p0PinCnfDump;
  uint32_t gpioteIntenset;
  uint32_t nvicIspr0;
  uint32_t fpuFpscr;
};

// ============================================================================
// 4. SHARED GLOBALS (Defined in main.cpp)
// ============================================================================
extern SystemFlags sys;
extern BleSession ble;
extern SensorPayload payload;
extern DailyStats dailyStats;

extern TaskHandle_t loopTaskHandle; // FreeRTOS handle used to wake main loop from ISRs/BLE
extern uint32_t nextWakeMs;         // Target timestamp for next main loop iteration
extern uint32_t loopCounter;

extern uint8_t dbpCount;            // Number of valid DBP samples collected (max 3)
extern bool rDevValid;              // True once 3 samples exist to compute dT/dt
extern uint32_t baseEpochSec;       // Wall-clock Unix epoch synced from phone
extern uint32_t baseSyncMs;         // millis() timestamp when baseEpochSec was received
extern uint32_t lastDayIndex;       // Day number (epoch / 86400) for midnight rollover

// ============================================================================
// 5. MODULE FUNCTION PROTOTYPES
// ============================================================================
// sensors.cpp: ADC bursts, thermistor lookup, SHT41 I2C, & derivative math
void sampleFastSensors(SensorPayload &p, uint32_t sampleTimestampMs);
void sampleSlowSensors(SensorPayload &p);
void resetDerivatives();
uint32_t getCurrentEpochSec();
uint8_t getBatteryLevelPersisted(float raw_vbat, float temp_c, bool force_reset = false);
uint8_t batteryLevelToPercent(uint8_t level);

// ble_manage.cpp: SoftDevice GATT setup, auth callbacks, & beacon bursts
void setupBLE();
void updateBlePayloadAndNotify(SensorPayload &p);
void manageBleAdvertisingAndSession();
void notifyBleCommandDone();

// system.cpp: Pin setup, QSPI sleep, PORT SENSE wake, & debug telemetry
void configureHardwarePins();
void shutdownOnboardFlash();
void clearFpuAndPowerDomains();
void armZeroPowerSenseWake();
bool isDebugSwitchClosed();
void enterDumpMode(bool onBoot);
void handleDumpPinState();

void setLed(LedColor colour);
void registerSnapshot(int snapshotId, uint32_t timestamp);
void saveSnapshotsToFlash();
void printDebugReadings(uint32_t timestamp);
void printDumpReadings(const SensorPayload &p, uint32_t sampleTimestampMs, bool didSlowSample);

