#pragma once

#include <Arduino.h>
#include <bluefruit.h>
//#include <ble_types.h>

// ============================================================================
// BUILD MODES
// ============================================================================
// #define DEBUG
// #define SNAPSHOT_TO_FLASH // Comment out for true zero-flash-write field profiling

// ============================================================================
// 1. TIMING & PROTOCOL CONSTANTS
// ============================================================================
#ifdef DEBUG
  #define LOOP_INTERVAL_MS        10000UL  // 10-second loop cadence (debug)
  #define SLOW_SENSOR_INTERVAL_MS 30000UL  // 30-second VBAT + SHT41 cadence (debug)
  const uint32_t AUTH_TIMEOUT_MS  = 20000UL; // 20s for manual testing (nRF Connect)
#else
  #define LOOP_INTERVAL_MS        60000UL  // 60-second loop cadence (field)
  #define SLOW_SENSOR_INTERVAL_MS 600000UL // 10-minute VBAT + SHT41 cadence (field)
  const uint32_t AUTH_TIMEOUT_MS  = 5000UL;  // 5s for production phone app
#endif

#define CONNECTED_INTERVAL_MS 5000UL // 5-second live update cadence when connected
#define ADV_BURST_MS          750UL  // 750ms beacon guarantees reliable phone discovery
#define BLE_COOLDOWN          1      // Number of 60s loops to skip after disconnect
#define MAX_ALLOWED_CLIENTS   2

const char PASSCODE[]        = "123456";
const uint8_t PASSCODE_LEN   = 6;

// Control Characteristic Protocol Bytes (0x567A)

#define CTRL_CMD_EXTEND_5MIN   0x01 // App -> Logger: Extend session by 5 mins (1 byte)
#define CTRL_STATUS_WARN_1MIN  0x02 // Logger -> App: 1 minute left before disconnect (1 byte)
#define CTRL_CMD_SYNC_TIME     0x04 // App -> Logger: 0x04 + uint32_t local Unix epoch (5 bytes)
#define CTRL_CMD_START_DWNLD   0x05 // App -> Logger: Enter DWNLD state (0x00=All, 0x01=Since Sync)
#define CTRL_CMD_START_SETUP   0x06 // App -> Logger: Enter SETUP state with config payload
#define CTRL_STATUS_CMD_DONE   0x07 // Logger -> App: Notify DWNLD or SETUP complete

// ============================================================================
// 2. PIN & HARDWARE DEFINITIONS (Seeed XIAO nRF52840)
// ============================================================================
#define DUMP_PIN      D3 // P0.29: Reed switch / jumper for manual BLE & Serial dump
#define DUMP_PORT_PIN 29
#define SHT41_ADDR    0x44

const int PIN_EXCITATION = D9; // Switched 3V3 bias rail for NTC dividers
const int PIN_AMB        = D0; // A0 / D0: Ambient NTC Probe
const int PIN_DBP        = D1; // A1 / D1: DBP NTC Probe
const int PIN_HALF_BIAS  = D2; // A2 / D2 (P0.28): 18k/18k midpoint reference

// ============================================================================
// 3. DATA STRUCTURES & ENUMS
// ============================================================================

enum class LoggerState {
  BOOT,   // Hardware & BLE initialization
  LOG,    // Low-power periodic sensor logging & BLE beacon bursts
  DUMP,   // Manual switch PIN D3 closed - Serial & LEDs active
  READ,   // Phone connected - 5s live GATT notifications
  DWNLD,  // Active log transfer over BLE (sub-state of READ)
  SETUP,  // Updating logging parameters over BLE (sub-state of READ)
  ERROR   // Unrecoverable fault -> triggers NVIC_SystemReset()
};

enum LedColor {
  ALL_OFF = 0, RED_LED, GREEN_LED, BLUE_LED,
  YELLOW_LED, MAGENTA_LED, CYAN_LED, WHITE_LED
};

// 24-byte naturally aligned BLE payload (6 floats x 4 bytes)
struct SensorPayload {
  float ambTemp;        // D0 Ambient NTC (°C)
  float dbpTemp;        // D1 DBP NTC (°C)
  float rDev;           // First derivative dT/dt (°C/min)
  float batteryVoltage; // VBAT (V)
  float sht41Temp;      // SHT41 Temp (°C, 0.1 res)
  float sht41Humid;     // SHT41 Humidity (%RH, 0.1 res)
};

struct DailyStats {
  float minTemp, maxTemp;
  float minHumid, maxHumid;
  float minVbat, maxVbat;
};

struct RegSnapshot {
  uint32_t timestampMs;
  uint8_t  snapshotId;
  uint32_t loopCount;
  uint32_t powerResetReas;
  uint32_t powerDcdc;
  uint32_t uart0Enable;
  uint32_t clockHfclkStat;
  uint32_t clockLfclkStat;
  uint32_t radioState;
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
extern LoggerState currentState;
extern volatile bool bleRequestDownload;
extern volatile uint8_t downloadMode; // 0 = all logs, 1 = since last sync
extern volatile bool bleRequestSetup;
extern volatile bool bleTransferDone;
extern volatile bool systemFault;


extern SensorPayload payload;
extern DailyStats dailyStats;

extern TaskHandle_t loopTaskHandle;
extern volatile bool debugWoke;
extern bool dumpEnabled;
extern uint32_t nextWakeMs;
extern uint32_t loopCounter;

extern volatile bool isConnected;
extern volatile bool isAuthenticated;
extern volatile uint16_t activeConnHandle;
extern volatile uint32_t connectTimestampMs;
extern volatile uint32_t sessionTimeoutMs;
extern volatile bool oneMinWarningSent;
extern uint8_t bleSkipCycles;
extern bool bleInitialized;
extern bool lastAdvOk;

extern uint8_t dbpCount;
extern bool rDevValid;
extern uint32_t baseEpochSec;
extern uint32_t baseSyncMs;
extern uint32_t lastDayIndex;

// ============================================================================
// 5. MODULE FUNCTION PROTOTYPES
// ============================================================================
// sensors.cpp
void sampleFastSensors(SensorPayload &p, uint32_t sampleTimestampMs);
void sampleSlowSensors(SensorPayload &p);
void resetDerivatives();
uint32_t getCurrentEpochSec();

// system_ble.cpp (Power, BLE & Debug)
void configureHardwarePins();
void shutdownOnboardFlash();
void clearFpuAndPowerDomains();
void armZeroPowerSenseWake();
bool isDebugSwitchClosed(bool useTicklessSleep);
void enterDumpMode(bool onBoot);
void handleDumpPinState();

void setupBLE();
void updateBlePayloadAndNotify(const SensorPayload &p);
void manageBleAdvertisingAndSession();
void notifyBleCommandDone();

void setLed(LedColor colour);
void registerSnapshot(int snapshotId, uint32_t timestamp);
void saveSnapshotsToFlash();
void printDebugReadings(uint32_t timestamp);
void printDumpReadings(const SensorPayload &p, uint32_t sampleTimestampMs, bool didSlowSample);
