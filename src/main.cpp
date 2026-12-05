#include <Wire.h>
#include "config.h"

// ============================================================================
// STATE MACHINE & GLOBAL VARIABLE DEFINITIONS (Single source of truth)
// ============================================================================
LoggerState currentState          = LoggerState::BOOT;
volatile bool bleRequestDownload  = false;
volatile uint8_t downloadMode     = 0;
volatile bool bleRequestSetup     = false;
volatile bool bleTransferDone     = false;
volatile bool systemFault         = false;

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
// STATE TRANSITION GUARD & HANDLER
// ============================================================================
bool isValidTransition(LoggerState from, LoggerState to) {
  if (to == LoggerState::ERROR) return true;

  switch (from) {
    case LoggerState::BOOT:
      return (to == LoggerState::LOG || to == LoggerState::DUMP);

    case LoggerState::LOG:
      return (to == LoggerState::READ || to == LoggerState::DUMP);

    case LoggerState::DUMP:
      return (to == LoggerState::LOG);

    case LoggerState::READ:
      return (to == LoggerState::DWNLD ||
              to == LoggerState::SETUP ||
              to == LoggerState::LOG);

    case LoggerState::DWNLD:
    case LoggerState::SETUP:
      return (to == LoggerState::READ || to == LoggerState::LOG);

    case LoggerState::ERROR:
      return false;
  }
  return false;
}

bool transitionTo(LoggerState nextState) {
  if (currentState == nextState) return true;

  if (!isValidTransition(currentState, nextState)) {
    if (dumpEnabled) {
      Serial.printf("INVALID TRANSITION: %d -> %d\n", (int)currentState, (int)nextState);
    }
    return false;
  }

  currentState = nextState;

  // On-entry state cleanup
  switch (currentState) {
    case LoggerState::READ:
    case LoggerState::LOG:
      bleRequestDownload = false;
      bleRequestSetup    = false;
      bleTransferDone    = false;
      break;

    default:
      break;
  }

  return true;
}

// ============================================================================
// HELPER: SENSOR SAMPLING
// ============================================================================
static bool runSensorCycle(uint32_t nowMs) {
  bool didSlowSample = false;
  sampleFastSensors(payload, nowMs);

  if (!firstSlowSampleDone || ((uint32_t)(nowMs - lastSlowSampleMs) >= SLOW_SENSOR_INTERVAL_MS)) {
    sampleSlowSensors(payload);
    lastSlowSampleMs = nowMs;
    firstSlowSampleDone = true;
    didSlowSample = true;
  }
  return didSlowSample;
}

// ============================================================================
// SETUP (BOOT STATE)
// ============================================================================
void setup() {
  currentState = LoggerState::BOOT;
  loopTaskHandle = xTaskGetCurrentTaskHandle();

  configureHardwarePins();
  shutdownOnboardFlash();

  if (isDebugSwitchClosed(false)) {
    enterDumpMode(true); // Sets dumpEnabled = true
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
    Serial.println("SETUP DONE -> entering DUMP state");
    Serial.flush();
    delay(30);
    transitionTo(LoggerState::DUMP);
  } else {
    armZeroPowerSenseWake();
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

  // Manages D3 reed switch hardware & toggles dumpEnabled safely
  handleDumpPinState();

  uint32_t loopStartMs = millis();
  uint32_t activeIntervalMs = LOOP_INTERVAL_MS;

  if (systemFault) {
    transitionTo(LoggerState::ERROR);
  }

  switch (currentState) {
    // ------------------------------------------------------------------------
    // LOG: Low-power periodic sampling + BLE advertising bursts
    // ------------------------------------------------------------------------
    case LoggerState::LOG: {
      activeIntervalMs = LOOP_INTERVAL_MS;

      if (dumpEnabled) {
        transitionTo(LoggerState::DUMP);
        break;
      }
      if (isConnected) {
        transitionTo(LoggerState::READ);
        break;
      }

      runSensorCycle(loopStartMs);
      updateBlePayloadAndNotify(payload);
      manageBleAdvertisingAndSession();
      break;
    }

    // ------------------------------------------------------------------------
    // DUMP: D3 switch active, Serial telemetry & LEDs enabled
    // ------------------------------------------------------------------------
    case LoggerState::DUMP: {
      activeIntervalMs = CONNECTED_INTERVAL_MS;

      if (!dumpEnabled) {
        transitionTo(LoggerState::LOG);
        break;
      }

      if (Serial.available()) {
        char c = Serial.read();
        if (c == 'd' || c == 'D') {
          printDebugReadings(millis());
        }
      }

      bool didSlow = runSensorCycle(loopStartMs);
      updateBlePayloadAndNotify(payload);
      manageBleAdvertisingAndSession();

      setLed(MAGENTA_LED);
      printDumpReadings(payload, loopStartMs, didSlow);
      delay(20);
      setLed(ALL_OFF);
      break;
    }

    // ------------------------------------------------------------------------
    // READ: Phone connected, 5s live updates, gateway to DWNLD / SETUP
    // ------------------------------------------------------------------------
    case LoggerState::READ: {
      activeIntervalMs = CONNECTED_INTERVAL_MS;

      if (!isConnected) {
        transitionTo(LoggerState::LOG);
        break;
      }
      if (bleRequestDownload) {
        transitionTo(LoggerState::DWNLD);
        break;
      }
      if (bleRequestSetup) {
        transitionTo(LoggerState::SETUP);
        break;
      }

      runSensorCycle(loopStartMs);
      updateBlePayloadAndNotify(payload);
      manageBleAdvertisingAndSession();
      break;
    }

    // ------------------------------------------------------------------------
    // DWNLD: Bulk log transfer to phone (accessible only from READ)
    // ------------------------------------------------------------------------
    case LoggerState::DWNLD: {
      activeIntervalMs = 50; // Fast cadence for chunked BLE notifications

      if (!isConnected) {
        transitionTo(LoggerState::LOG);
        break;
      }

      // TODO: Stream flash log chunks based on downloadMode (0=All, 1=Since Sync)
      // Set bleTransferDone = true once final chunk is sent

      manageBleAdvertisingAndSession();

      if (bleTransferDone) {
        notifyBleCommandDone();
        transitionTo(LoggerState::READ);
      }
      break;
    }

    // ------------------------------------------------------------------------
    // SETUP: Updating logging parameters from phone (accessible only from READ)
    // ------------------------------------------------------------------------
    case LoggerState::SETUP: {
      activeIntervalMs = 100;

      if (!isConnected) {
        transitionTo(LoggerState::LOG);
        break;
      }

      // TODO: Validate & persist new config parameters to LittleFS / QSPI flash
      // Set bleTransferDone = true once saved

      manageBleAdvertisingAndSession();

      if (bleTransferDone) {
        notifyBleCommandDone();
        transitionTo(LoggerState::READ);
      }
      break;
    }

    // ------------------------------------------------------------------------
    // ERROR: Unrecoverable fault -> Hardware Reset
    // ------------------------------------------------------------------------
    case LoggerState::ERROR: {
      if (dumpEnabled) {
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

    case LoggerState::BOOT:
    default:
      transitionTo(LoggerState::ERROR);
      break;
  }

  // ==========================================================================
  // LOW-POWER TICKLESS SLEEP
  // ==========================================================================
  nextWakeMs = loopStartMs + activeIntervalMs;

  clearFpuAndPowerDomains();
  registerSnapshot(5, millis()); // ID 5: Immediately BEFORE entering tickless sleep
  ulTaskNotifyTake(pdTRUE, 0);   // Clear any stale wake notification before sleeping

  int32_t sleepDuration = (int32_t)(nextWakeMs - millis());
  if (sleepDuration > 0) {
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS((uint32_t)sleepDuration));
  }
}