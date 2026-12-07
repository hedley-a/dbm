// main.cpp

#include <Wire.h>
#include "storage.h"
#include "config.h"

// ============================================================================
// GLOBAL INSTANCES (Single source of truth)
// ============================================================================
SystemFlags sys;
BleSession ble;
SensorPayload payload = {0};
DailyStats dailyStats = {999.0f, -999.0f, 999.0f, -999.0f, 999.0f, -999.0f};

TaskHandle_t loopTaskHandle = NULL;
uint32_t nextWakeMs         = 0;
uint32_t loopCounter        = 0;

uint8_t dbpCount      = 0;
bool rDevValid        = false;
uint32_t baseEpochSec = 0;
uint32_t baseSyncMs   = 0;
uint32_t lastDayIndex = 0;

static uint32_t lastSlowSampleMs = 0;
static bool firstSlowSampleDone  = false;
static uint32_t lastFastSampleMs = 0;
static bool firstFastSampleDone  = false;

// ============================================================================
// TABLE-DRIVEN FINITE STATE MACHINE
// ============================================================================
struct StateConfig {
  uint32_t intervalMs; // Loop sleep cadence while in this state
  uint8_t allowedMask; // Bitmask of valid target states from this state
};

constexpr uint8_t stateBit(LoggerState s) {
  return (1U << static_cast<uint8_t>(s));
}

// Indexed directly by static_cast<uint8_t>(LoggerState)
constexpr StateConfig STATE_TABLE[] = {
  /* BOOT  */ { 0,                     stateBit(LoggerState::LOG) | stateBit(LoggerState::DUMP) | stateBit(LoggerState::ERROR) },
  /* LOG   */ { LOOP_INTERVAL_MS,      stateBit(LoggerState::READ) | stateBit(LoggerState::DUMP) | stateBit(LoggerState::ERROR) },
  /* DUMP  */ { CONNECTED_INTERVAL_MS, stateBit(LoggerState::LOG) | stateBit(LoggerState::ERROR) },
  /* READ  */ { CONNECTED_INTERVAL_MS, stateBit(LoggerState::DWNLD) | stateBit(LoggerState::SETUP) | stateBit(LoggerState::LOG) | stateBit(LoggerState::ERROR) },
  /* DWNLD */ { 50,                    stateBit(LoggerState::READ) | stateBit(LoggerState::LOG) | stateBit(LoggerState::ERROR) },
  /* SETUP */ { 100,                   stateBit(LoggerState::READ) | stateBit(LoggerState::LOG) | stateBit(LoggerState::ERROR) },
  /* ERROR */ { 0,                     0 }
};

bool transitionTo(LoggerState nextState) {
  if (sys.state == nextState) return true;

  // Validate transition against allowed bitmask
  uint8_t fromIdx = static_cast<uint8_t>(sys.state);
  if ((STATE_TABLE[fromIdx].allowedMask & stateBit(nextState)) == 0) {
    if (sys.dumpEnabled) {
      Serial.printf("INVALID TRANSITION: %d -> %d\n", fromIdx, static_cast<int>(nextState));
    }
    return false;
  }

  // Clear sub-state flags on EXIT (avoids racing with incoming BLE requests)
  if (sys.state == LoggerState::DWNLD || sys.state == LoggerState::SETUP) {
    sys.reqDownload  = false;
    sys.reqSetup     = false;
    sys.transferDone = false;
  }

  sys.state = nextState;

  // Ensure stale transfer flags are cleared if connection drops abruptly
  if (nextState == LoggerState::LOG) {
    sys.reqDownload  = false;
    sys.reqSetup     = false;
    sys.transferDone = false;
  }

  return true;
}

// ============================================================================
// HELPER: SENSOR SAMPLING SCHEDULER
// ============================================================================
// Decouples sensor sampling cadences from the BLE advertising & live UI loops
static bool runSensorCycle(uint32_t nowMs) {
  static uint32_t lastLogRecordMs = 0;
  static bool firstLogRecordDone  = false;

  bool didFastSample = false;
  bool didSlowSample = false;

  // In READ/DUMP (5s cadence), sample fast sensors every cycle; in LOG, every 60s
  uint32_t fastInterval = (sys.state == LoggerState::LOG) ? FAST_SENSOR_INTERVAL_MS : 0;

  if (!firstFastSampleDone || ((uint32_t)(nowMs - lastFastSampleMs) >= fastInterval)) {
    sampleFastSensors(payload, nowMs);
    lastFastSampleMs    = nowMs;
    firstFastSampleDone = true;
    didFastSample       = true;
  }

  if (!firstSlowSampleDone || ((uint32_t)(nowMs - lastSlowSampleMs) >= SLOW_SENSOR_INTERVAL_MS)) {
    sampleSlowSensors(payload);
    lastSlowSampleMs    = nowMs;
    firstSlowSampleDone = true;
    didSlowSample       = true;
  }

  // Strictly log 1 record per 60s (FAST_SENSOR_INTERVAL_MS) regardless of 5s READ/DUMP UI updates
  if (!firstLogRecordDone || ((uint32_t)(nowMs - lastLogRecordMs) >= FAST_SENSOR_INTERVAL_MS)) {
    appendSensorRecord(payload);
    lastLogRecordMs    = nowMs;
    firstLogRecordDone = true;
  }

  // Only update GATT characteristic buffer if new sensor readings were taken
  if (didFastSample || didSlowSample) {
    updateBlePayloadAndNotify(payload);
  }

  return didSlowSample;
}


// ============================================================================
// SETUP (BOOT STATE)
// ============================================================================
void setup() {
  sys.state      = LoggerState::BOOT;
  loopTaskHandle = xTaskGetCurrentTaskHandle();

  // 1. Put unused pins, ADC rails, and onboard QSPI flash into lowest-power state
  configureHardwarePins();
  shutdownOnboardFlash();

  // 2. Check D3 reed switch immediately; keep UART powered down if in field mode
  if (isDebugSwitchClosed()) {
    enterDumpMode(true); // Enables UART0, starts Serial, & sets sys.dumpEnabled = true
  } else {
    //NRF_UART0->ENABLE = 0; 
  }

  // 3. Initialize I2C bus and SoftDevice BLE peripheral stack
  Wire.begin();
  setupBLE();

  registerSnapshot(0, millis());         // ID 0: Post-BLE init baseline

  initStorage(); //Setup flash storage for logger data 

  sd_power_reset_reason_clr(0xFFFFFFFF); // Clear RESETREAS via SoftDevice API

  // 4. Transition to initial operating state
  if (sys.dumpEnabled) {
    Serial.println("SETUP DONE -> entering DUMP state");
    Serial.flush();
    transitionTo(LoggerState::DUMP);
  } else {
    armZeroPowerSenseWake(); // Arm zero-current PORT SENSE interrupt on D3
    transitionTo(LoggerState::LOG);
  }

  nextWakeMs = millis();
}

// ============================================================================
// STATE-DRIVEN MAIN LOOP
// ============================================================================
void loop() {
  loopCounter++;
  registerSnapshot(1, millis()); // ID 1: Top of loop

  // Check for D3 switch state changes (woken via PORT SENSE ISR or polled)
  handleDumpPinState();

  uint32_t loopStartMs = millis();
  if (sys.fault) {
    transitionTo(LoggerState::ERROR);
  }

  switch (sys.state) {
    // ------------------------------------------------------------------------
    // LOG: Low-power periodic sampling + short BLE beacon bursts
    // ------------------------------------------------------------------------
    case LoggerState::LOG: {
      if (sys.dumpEnabled) { transitionTo(LoggerState::DUMP); break; }
      if (ble.connected)   { transitionTo(LoggerState::READ); break; }

      runSensorCycle(loopStartMs);
      //updateBlePayloadAndNotify(payload);
      manageBleAdvertisingAndSession();
      if (ble.connected) { 
        transitionTo(LoggerState::READ); 
      }
      break;
    }

    // ------------------------------------------------------------------------
    // DUMP: D3 switch closed -> Serial telemetry, LEDs, & continuous advertising
    // ------------------------------------------------------------------------
    case LoggerState::DUMP: {
      if (!sys.dumpEnabled) { transitionTo(LoggerState::LOG); break; }

      // Listen for 'd' command over USB Serial to print register snapshot ring-buffer
      if (Serial.available()) {
        char c = Serial.read();
        if (c == 'd' || c == 'D') {
          printDebugReadings(millis());
        }
      }

      bool didSlow = runSensorCycle(loopStartMs);
      //updateBlePayloadAndNotify(payload);
      manageBleAdvertisingAndSession();

      setLed(MAGENTA_LED);
      printDumpReadings(payload, loopStartMs, didSlow);
      delay(20);
      setLed(ALL_OFF);
      break;
    }

    // ------------------------------------------------------------------------
    // READ: Phone connected -> 5s live updates & command gateway
    // ------------------------------------------------------------------------
    case LoggerState::READ: {
      if (!ble.connected)  { transitionTo(LoggerState::LOG);   break; }
      if (sys.reqDownload) { transitionTo(LoggerState::DWNLD); break; }
      if (sys.reqSetup)    { transitionTo(LoggerState::SETUP); break; }

      runSensorCycle(loopStartMs);
      //updateBlePayloadAndNotify(payload);
      manageBleAdvertisingAndSession();
      break;
    }

    // ------------------------------------------------------------------------
    // DWNLD: Bulk log transfer to phone (sub-state of READ, 50ms cadence)
    // ------------------------------------------------------------------------
    case LoggerState::DWNLD: {
      if (!ble.connected) { transitionTo(LoggerState::LOG); break; }

      if (streamLogsStep()) {
        sys.transferDone = true;
      }

      manageBleAdvertisingAndSession();

      if (sys.transferDone) {
        notifyBleCommandDone();
        transitionTo(LoggerState::READ);
      }
      break;
    }
    // ------------------------------------------------------------------------
    // SETUP: Updating logging parameters from phone (sub-state of READ, 100ms)
    // ------------------------------------------------------------------------
    case LoggerState::SETUP: {
      if (!ble.connected) { transitionTo(LoggerState::LOG); break; }

      // TODO: Validate & persist new config parameters to LittleFS / QSPI flash
      // Set sys.transferDone = true once saved

      manageBleAdvertisingAndSession();

      if (sys.transferDone) {
        notifyBleCommandDone();
        transitionTo(LoggerState::READ);
      }
      break;
    }

    // ------------------------------------------------------------------------
    // ERROR / FALLBACK: Flash red LED and trigger clean hardware reset
    // ------------------------------------------------------------------------
    case LoggerState::ERROR:
    case LoggerState::BOOT:
    default: {
      if (sys.dumpEnabled) {
        Serial.println("FATAL ERROR -> NVIC_SystemReset()");
        Serial.flush();
      }
      for (int i = 0; i < 6; i++) {
        setLed(RED_LED);
        delay(100);
        setLed(ALL_OFF);
        delay(100);
      }
      NVIC_SystemReset();
      break;
    }
  }

  // ==========================================================================
  // LOW-POWER TICKLESS SLEEP
  // ==========================================================================
  uint32_t activeIntervalMs = STATE_TABLE[static_cast<uint8_t>(sys.state)].intervalMs;
  nextWakeMs = loopStartMs + activeIntervalMs;

  // Clear FPU exception flags so Cortex-M4 can enter System ON deep sleep
  clearFpuAndPowerDomains();
  registerSnapshot(5, millis()); // ID 5: Immediately before entering sleep

  // Drain any stale notifications, then sleep until nextWakeMs or ISR/BLE wake
  ulTaskNotifyTake(pdTRUE, 0);
  int32_t sleepDuration = (int32_t)(nextWakeMs - millis());
  if (sleepDuration > 0) {
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS((uint32_t)sleepDuration));
  }
}