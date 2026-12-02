#include <Wire.h>
#include "config.h"

// ============================================================================
// PROJECT ARCHITECTURE (Seeed XIAO nRF52840 Environmental & DBP Logger)
// ============================================================================
// src/
// ├── config.h          // Build flags (#define DEBUG), pin mappings, timing constants,
// │                     // GATT protocol bytes, structs, externs & all function prototypes
// ├── sensors.cpp       // 18k NTC thermistor lookup table, 18-sample burst ADC filtering,
// │                     // Joyce central-difference dT/dt derivative, VBAT & SHT41 I2C
// ├── ble_manager.cpp   // Bluefruit LE stack, GATT service/characteristics, passcode auth,
// │                     // bond allowlist, wall-clock epoch sync & 750ms beacon bursts
// ├── system_debug.cpp  // QSPI flash shutdown, pin clamping, FPU domain clear, zero-power
// │                     // GPIOTE PORT SENSE wake, Dump mode, LEDs & register snapshots
// └── main.cpp          // Single-source-of-truth global definitions, safety boot window,
//                       // setup() & drift-free FreeRTOS tickless sleep main loop
// ============================================================================

// 16:18 02/12/26 commit to GitHub:

// ============================================================================
// GLOBAL VARIABLE DEFINITIONS (Single source of truth)
// ============================================================================
SensorPayload payload = {0};
DailyStats dailyStats = {999.0f, -999.0f, 999.0f, -999.0f, 999.0f, -999.0f};

TaskHandle_t loopTaskHandle = NULL;
volatile bool debugWoke     = false;
bool dumpEnabled            = false;
uint32_t nextWakeMs         = 0;
uint32_t loopCounter        = 0;

volatile bool isConnected            = false;
volatile bool isAuthenticated        = false;
volatile uint16_t activeConnHandle   = BLE_CONN_HANDLE_INVALID;
volatile uint32_t connectTimestampMs = 0;
volatile uint32_t sessionTimeoutMs   = 30000UL;
volatile bool oneMinWarningSent      = false;
uint8_t bleSkipCycles                = 0;
bool bleInitialized                  = false;
bool lastAdvOk                       = false;

uint8_t dbpCount      = 0;
bool rDevValid        = false;
uint32_t baseEpochSec = 0;
uint32_t baseSyncMs   = 0;
uint32_t lastDayIndex = 0;

static uint32_t lastSlowSampleMs = 0;
static bool firstSlowSampleDone  = false;

// ============================================================================
// SETUP
// ============================================================================
void setup() {
  loopTaskHandle = xTaskGetCurrentTaskHandle();

  configureHardwarePins();
  shutdownOnboardFlash();

  if (isDebugSwitchClosed(false)) {
    enterDumpMode(true);
  } else {
    NRF_UART0->ENABLE = 0;
    // Safety Boot Window: Flashes Red LED for 20 seconds on startup
    for (int i = 0; i < 40; i++) {
      setLed(RED_LED);
      delay(250);
      setLed(ALL_OFF);
      delay(250);
    }
  }

  Wire.begin();
  setupBLE();

  registerSnapshot(0, millis());         // ID 0: Post-BLE Init
  sd_power_reset_reason_clr(0xFFFFFFFF); // SoftDevice-safe way to clear RESETREAS

  if (dumpEnabled) {
    Serial.println("SETUP DONE -> entering loop()");
    Serial.flush();
    delay(30);
  } else {
    armZeroPowerSenseWake();
  }

  nextWakeMs = millis();
}

// ============================================================================
// DRIFT-FREE MAIN LOOP
// ============================================================================
void loop() {
  loopCounter++;
  registerSnapshot(1, millis()); // ID 1: Top of loop (post-sleep wake state)
  handleDumpPinState();

  // On-demand register dump in Dump Mode by sending 'd' over Serial
  if (dumpEnabled && Serial.available()) {
    char c = Serial.read();
    if (c == 'd' || c == 'D') {
      printDebugReadings(millis());
    }
  }

  uint32_t loopStartMs = millis();
  uint32_t activeIntervalMs = (isConnected || dumpEnabled) ? CONNECTED_INTERVAL_MS : LOOP_INTERVAL_MS;
  nextWakeMs = loopStartMs + activeIntervalMs;

  // 1. Sample NTC probes every cycle; sample VBAT & internal SHT41 on slow cadence
  bool didSlowSample = false;
  sampleFastSensors(payload, loopStartMs);

  if (!firstSlowSampleDone || ((uint32_t)(loopStartMs - lastSlowSampleMs) >= SLOW_SENSOR_INTERVAL_MS)) {
    sampleSlowSensors(payload);
    lastSlowSampleMs = loopStartMs;
    firstSlowSampleDone = true;
    didSlowSample = true;
  }

  // 2. Write GATT characteristic & push live notifications if connected
  updateBlePayloadAndNotify(payload);

  // 3. Handle advertising bursts (disconnected) or session timeouts (connected)
  manageBleAdvertisingAndSession();

  // 4. Print Serial telemetry if in Dump Mode
  if (dumpEnabled) {
    setLed(MAGENTA_LED);
    printDumpReadings(payload, loopStartMs, didSlowSample);
    delay(20);
    setLed(ALL_OFF);
  }

  // 5. Low-Power Tickless Sleep
  clearFpuAndPowerDomains();
  registerSnapshot(5, millis()); // ID 5: Immediately BEFORE entering tickless sleep
  ulTaskNotifyTake(pdTRUE, 0);   // Clear any stale wake notification before sleeping

  int32_t sleepDuration = (int32_t)(nextWakeMs - millis());
  if (sleepDuration > 0) {
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS((uint32_t)sleepDuration));
  }
}
