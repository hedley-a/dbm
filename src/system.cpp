// system.cpp

#include <Adafruit_SPIFlash.h>
#include <InternalFileSystem.h>
#include <Adafruit_LittleFS.h>
#include "config.h"

Adafruit_FlashTransport_QSPI flashTransport;
Adafruit_SPIFlash flash(&flashTransport);

constexpr uint8_t MAX_REG_SNAPSHOTS = 24;
#ifdef DEBUG
static RegSnapshot regBuffer[MAX_REG_SNAPSHOTS];
static uint8_t regBufHead  = 0;
static uint8_t regBufCount = 0;
#endif

// ============================================================================
// STATUS LED & REGISTER DIAGNOSTICS
// ============================================================================
// Drives active-low RGB LEDs directly from LedColor bitmask
void setLed(LedColor colour) {
  digitalWrite(LED_RED,   (colour & RED_LED)   ? LOW : HIGH);
  digitalWrite(LED_GREEN, (colour & GREEN_LED) ? LOW : HIGH);
  digitalWrite(LED_BLUE,  (colour & BLUE_LED)  ? LOW : HIGH);
}

// Captures hardware peripheral & SoftDevice state into a circular RAM buffer
void registerSnapshot(int snapshotId, uint32_t timestamp) {
#ifdef DEBUG
  RegSnapshot &s = regBuffer[regBufHead];
  s.timestampMs    = timestamp;
  s.snapshotId     = (uint8_t)snapshotId;
  s.loopCount      = loopCounter;

  uint32_t rstReas = 0;
  sd_power_reset_reason_get(&rstReas);
  s.powerResetReas = rstReas;
  s.uart0Enable    = NRF_UART0->ENABLE;

  uint8_t sdEn = 0;
  sd_softdevice_is_enabled(&sdEn);
  s.sdEnabled      = sdEn;
  s.sdEvtPending   = (NVIC_GetPendingIRQ(SD_EVT_IRQn) != 0);
  s.advRunning     = ble.initialized ? Bluefruit.Advertising.isRunning() : false;
  s.advStartResult = ble.lastAdvOk;
  s.skipCycles     = ble.skipCycles;

  s.p0PinCnfDump   = NRF_P0->PIN_CNF[DUMP_PORT_PIN];
  s.gpioteIntenset = NRF_GPIOTE->INTENSET;
  s.nvicIspr0      = NVIC->ISPR[0];
  s.fpuFpscr       = __get_FPSCR();

  regBufHead = (regBufHead + 1) % MAX_REG_SNAPSHOTS;
  if (regBufCount < MAX_REG_SNAPSHOTS) regBufCount++;
#else
  (void)snapshotId;
  (void)timestamp;
#endif
}

void saveSnapshotsToFlash() {
#if defined(DEBUG) && defined(SNAPSHOT_TO_FLASH)
  InternalFS.begin();
  InternalFS.remove("/regdump.bin");
  Adafruit_LittleFS_Namespace::File f = InternalFS.open("/regdump.bin", Adafruit_LittleFS_Namespace::FILE_O_WRITE);
  if (f) {
    f.write(&regBufCount, sizeof(regBufCount));
    f.write(&regBufHead, sizeof(regBufHead));
    f.write((uint8_t*)regBuffer, sizeof(regBuffer));
    f.close();
  }
#endif
}

static void loadSnapshotsFromFlash() {
#if defined(DEBUG) && defined(SNAPSHOT_TO_FLASH)
  InternalFS.begin();
  Adafruit_LittleFS_Namespace::File f = InternalFS.open("/regdump.bin", Adafruit_LittleFS_Namespace::FILE_O_READ);
  if (f) {
    f.read(&regBufCount, sizeof(regBufCount));
    f.read(&regBufHead, sizeof(regBufHead));
    f.read((uint8_t*)regBuffer, sizeof(regBuffer));
    f.close();
  }
#endif
}

void printDebugReadings(uint32_t debugTimestampMs) {
  (void)debugTimestampMs;
#ifdef DEBUG
  Serial.println("\n=== REGISTER SNAPSHOT DUMP ===");
  Serial.printf("Captured snapshots: %u\n", regBufCount);

  uint8_t startIdx = (regBufCount < MAX_REG_SNAPSHOTS) ? 0 : regBufHead;

  for (uint8_t i = 0; i < regBufCount; i++) {
    uint8_t idx = (startIdx + i) % MAX_REG_SNAPSHOTS;
    const RegSnapshot &s = regBuffer[idx];

    Serial.printf("[%.3fs] ID:%u Loop:%lu | AdvRun:%d AdvOk:%d Skip:%u | SD_En:%u SD_EvtPend:%d | RST:0x%lX UART0:0x%lX | PIN_CNF:0x%lX GPIOTE:0x%lX ISPR0:0x%lX FPSCR:0x%lX\n",
                  s.timestampMs / 1000.0f, s.snapshotId, s.loopCount,
                  s.advRunning, s.advStartResult, s.skipCycles,
                  s.sdEnabled, s.sdEvtPending,
                  s.powerResetReas, s.uart0Enable,
                  s.p0PinCnfDump, s.gpioteIntenset, s.nvicIspr0, s.fpuFpscr);
  }
  Serial.println("==============================\n");
#endif
}

void printDumpReadings(const SensorPayload &p, uint32_t sampleTimestampMs, bool didSlowSample) {
  uint32_t epochNow = getCurrentEpochSec();

  Serial.print("[");
  Serial.print(sampleTimestampMs / 1000.0f, 3);
  Serial.print("s | Epoch:");
  if (epochNow > 0) Serial.print(epochNow);
  else              Serial.print("UNSYNCED");

  Serial.printf("] AMB: %.2f C | DBP: %.2f C | R_dev: ", p.ambTemp, p.dbpTemp);
  if (rDevValid) {
    Serial.printf("%.4f C/min\n", p.rDev);
  } else {
    Serial.printf("WAIT (%u/3)\n", dbpCount);
  }

  if (didSlowSample) {
    Serial.printf("   -> ENCLOSURE: %.1f C (%.1f..%.1f) | %.1f %%RH (%.1f..%.1f) | VBAT: %.3f V (Lvl %u / %u%%, %.3f..%.3f)\n",
                  p.sht41Temp, dailyStats.minTemp, dailyStats.maxTemp,
                  p.sht41Humid, dailyStats.minHumid, dailyStats.maxHumid,
                  p.batteryVoltage, p.batteryLevel, batteryLevelToPercent(p.batteryLevel),
                  dailyStats.minVbat, dailyStats.maxVbat);
  }

}

// ============================================================================
// ZERO-POWER PORT SENSE INTERRUPT & DUMP MODE MANAGEMENT
// ============================================================================
// Fires asynchronously when D3 reed switch pulls P0.29 LOW during deep sleep
extern "C" void GPIOTE_IRQHandler(void) {
  if (NRF_GPIOTE->EVENTS_PORT) {
    NRF_GPIOTE->EVENTS_PORT = 0;
    // Disarm SENSE immediately in ISR to prevent interrupt storm while pin stays LOW
    NRF_P0->PIN_CNF[DUMP_PORT_PIN] &= ~GPIO_PIN_CNF_SENSE_Msk;
    sys.debugWoke = true;

    if (loopTaskHandle != NULL) {
      BaseType_t xHigherPriorityTaskWoken = pdFALSE;
      vTaskNotifyGiveFromISR(loopTaskHandle, &xHigherPriorityTaskWoken);
      portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
  }
}

// Configures P0.29 DETECT signal (uses <0.1uA vs ~15uA for GPIOTE IN channel)
void armZeroPowerSenseWake() {
  pinMode(DUMP_PIN, INPUT_PULLUP);
  NRF_P0->PIN_CNF[DUMP_PORT_PIN] &= ~GPIO_PIN_CNF_SENSE_Msk;
  NRF_P0->PIN_CNF[DUMP_PORT_PIN] |= (GPIO_PIN_CNF_SENSE_Low << GPIO_PIN_CNF_SENSE_Pos);

  NRF_GPIOTE->EVENTS_PORT = 0;
  NRF_GPIOTE->INTENSET = GPIOTE_INTENSET_PORT_Msk;

  NVIC_SetPriority(GPIOTE_IRQn, 6);
  NVIC_ClearPendingIRQ(GPIOTE_IRQn);
  NVIC_EnableIRQ(GPIOTE_IRQn);
}

static void disarmZeroPowerSenseWake() {
  NRF_GPIOTE->INTENCLR = GPIOTE_INTENCLR_PORT_Msk;
  NRF_P0->PIN_CNF[DUMP_PORT_PIN] &= ~GPIO_PIN_CNF_SENSE_Msk;
  NRF_GPIOTE->EVENTS_PORT = 0;
}

void enterDumpMode(bool onBoot) {
  disarmZeroPowerSenseWake();
  sys.dumpEnabled = true;
  sys.debugWoke   = false;
  ble.skipCycles  = 0;
  ulTaskNotifyTake(pdTRUE, 0);

  if (onBoot) loadSnapshotsFromFlash();

  // NRF_UART0->ENABLE = UART_ENABLE_ENABLE_Enabled;
  Serial.begin(115200);

  for (int i = 0; i < 6; i++) {
    setLed(GREEN_LED);
    delay(150);
    setLed(ALL_OFF);
    delay(150);
  }

  // Wait up to 10s for USB CDC serial monitor to attach
  uint32_t waitStart = millis();
  while (!Serial && (millis() - waitStart < 10000)) {
    delay(50);
  }
  delay(200);

  Serial.println(onBoot
    ? "DEBUG MODE ACTIVE (Boot): Send 'd' anytime to print register dump."
    : "DEBUG MODE ACTIVE (PORT SENSE Wake): Send 'd' anytime to print register dump.");
  printDebugReadings(millis());
}

static void exitDumpMode() {
  sys.dumpEnabled = false;
  if (ble.initialized && Bluefruit.Advertising.isRunning()) {
    Bluefruit.Advertising.stop();
  }
  Serial.end();
  // NRF_UART0->ENABLE = 0;
  armZeroPowerSenseWake();
}

// 50ms tickless debounce check (5 samples x 10ms)
bool isDebugSwitchClosed() {
  for (int i = 0; i < 5; i++) {
    if (digitalRead(DUMP_PIN) != LOW) return false;
    if (i < 4) delay(10);
  }
  return true;
}

void handleDumpPinState() {
  bool jumperGrounded = false;
  if (digitalRead(DUMP_PIN) == LOW || sys.debugWoke) {
    jumperGrounded = isDebugSwitchClosed();
  }

  if (jumperGrounded && !sys.dumpEnabled) {
    enterDumpMode(false);
    nextWakeMs = millis() + LOOP_INTERVAL_MS;
  } else if (!jumperGrounded && sys.dumpEnabled) {
    exitDumpMode();
  } else if (!jumperGrounded && sys.debugWoke) {
    // False/bounce wake: re-arm SENSE interrupt
    sys.debugWoke = false;
    armZeroPowerSenseWake();
  }
}

// ============================================================================
// HARDWARE POWER OPTIMIZATION
// ============================================================================
// Sends 0xB9 Deep Power-Down command to onboard P25Q16H QSPI flash (~1uA standby)
void shutdownOnboardFlash() {
  flash.begin();                  // Properly configures P25Q16H pins & QSPI peripheral
  //flashTransport.begin();
  flashTransport.runCommand(0xB9); // Put P25Q16H into Deep Power-Down (~1uA)
  flashTransport.end();
}

void configureHardwarePins() {
  pinMode(DUMP_PIN, INPUT_PULLUP);

  //pinMode(PIN_QSPI_CS, OUTPUT);
  //digitalWrite(PIN_QSPI_CS, HIGH);

  pinMode(VBAT_ENABLE, OUTPUT);
  digitalWrite(VBAT_ENABLE, HIGH); // Disable VBAT divider bridge when idle

  pinMode(PIN_EXCITATION, OUTPUT);
  digitalWrite(PIN_EXCITATION, LOW); // Disable NTC divider bridge when idle

  pinMode(PIN_AMB, INPUT);
  pinMode(PIN_DBP, INPUT);
  pinMode(PIN_HALF_BIAS, INPUT);

  pinMode(LED_RED, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_BLUE, OUTPUT);
  setLed(ALL_OFF);

  // Pull down floating Port 1 pins on XIAO nRF52840 to prevent input buffer leakage
  uint8_t p1_unused[] = {11, 12, 13, 15};
  for (uint8_t pin : p1_unused) {
    NRF_P1->PIN_CNF[pin] =
        (GPIO_PIN_CNF_DIR_Input << GPIO_PIN_CNF_DIR_Pos) |
        (GPIO_PIN_CNF_PULL_Pulldown << GPIO_PIN_CNF_PULL_Pos);
  }
}

// Clears ARM Cortex-M4 FPU exception bits (IOC, DZC, OFC, UFC, IXC, IDC)
// Required on nRF52840: pending FPU IRQs prevent WFE/WFI from entering deep sleep
void clearFpuAndPowerDomains() {
  __set_FPSCR(__get_FPSCR() & ~(0x0000009F));
  (void)__get_FPSCR();
  NVIC_ClearPendingIRQ(FPU_IRQn);
}
