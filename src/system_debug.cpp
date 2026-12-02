#include <Adafruit_SPIFlash.h>
#include <InternalFileSystem.h>
#include <Adafruit_LittleFS.h>
#include "config.h"

static Adafruit_FlashTransport_QSPI flashTransport;

#define MAX_REG_SNAPSHOTS 24
#ifdef DEBUG
static RegSnapshot regBuffer[MAX_REG_SNAPSHOTS];
static uint8_t regBufHead  = 0;
static uint8_t regBufCount = 0;
#endif

void setLed(LedColor colour) {
  uint8_t r = HIGH, g = HIGH, b = HIGH;

  switch (colour) {
    case RED_LED:     r = LOW; break;
    case GREEN_LED:   g = LOW; break;
    case BLUE_LED:    b = LOW; break;
    case YELLOW_LED:  r = LOW; g = LOW; break;
    case MAGENTA_LED: r = LOW; b = LOW; break;
    case CYAN_LED:    g = LOW; b = LOW; break;
    case WHITE_LED:   r = LOW; g = LOW; b = LOW; break;
    case ALL_OFF:
    default:          break;
  }

  digitalWrite(LED_RED, r);
  digitalWrite(LED_GREEN, g);
  digitalWrite(LED_BLUE, b);
}

void registerSnapshot(int snapshotId, uint32_t timestamp) {
#ifdef DEBUG
  RegSnapshot &s = regBuffer[regBufHead];
  s.timestampMs    = timestamp;
  s.snapshotId     = (uint8_t)snapshotId;
  s.loopCount      = loopCounter;

  uint32_t rstReas = 0;
  sd_power_reset_reason_get(&rstReas);
  s.powerResetReas = rstReas;
  s.powerDcdc      = 0;
  s.uart0Enable    = NRF_UART0->ENABLE;
  s.clockHfclkStat = 0;
  s.clockLfclkStat = 0;

  s.radioState     = 0;
  uint8_t sdEn     = 0;
  sd_softdevice_is_enabled(&sdEn);
  s.sdEnabled      = sdEn;
  s.sdEvtPending   = (NVIC_GetPendingIRQ(SD_EVT_IRQn) != 0);
  s.advRunning     = bleInitialized ? Bluefruit.Advertising.isRunning() : false;
  s.advStartResult = lastAdvOk;
  s.skipCycles     = bleSkipCycles;

  s.p0PinCnfDump   = NRF_P0->PIN_CNF[DUMP_PORT_PIN];
  s.gpioteIntenset = NRF_GPIOTE->INTENSET;
  s.nvicIspr0      = NVIC->ISPR[0];
  s.fpuFpscr       = __get_FPSCR();

  regBufHead = (regBufHead + 1) % MAX_REG_SNAPSHOTS;
  if (regBufCount < MAX_REG_SNAPSHOTS) {
    regBufCount++;
  }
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
  Serial.print("Captured snapshots: ");
  Serial.println(regBufCount);

  uint8_t startIdx = (regBufCount < MAX_REG_SNAPSHOTS) ? 0 : regBufHead;

  for (uint8_t i = 0; i < regBufCount; i++) {
    uint8_t idx = (startIdx + i) % MAX_REG_SNAPSHOTS;
    const RegSnapshot &s = regBuffer[idx];

    Serial.print("[");
    Serial.print(s.timestampMs / 1000.0f, 3);
    Serial.print("s] ID:");
    Serial.print(s.snapshotId);
    Serial.print(" Loop:");
    Serial.print(s.loopCount);

    Serial.print(" | AdvRun:");
    Serial.print(s.advRunning);
    Serial.print(" AdvOk:");
    Serial.print(s.advStartResult);
    Serial.print(" Skip:");
    Serial.print(s.skipCycles);

    Serial.print(" | SD_En:");
    Serial.print(s.sdEnabled);
    Serial.print(" SD_EvtPend:");
    Serial.print(s.sdEvtPending);
    Serial.print(" RADIO:0x");
    Serial.print(s.radioState, HEX);

    Serial.print(" | RST:0x");
    Serial.print(s.powerResetReas, HEX);
    Serial.print(" DCDC:");
    Serial.print(s.powerDcdc);
    Serial.print(" UART0:0x");
    Serial.print(s.uart0Enable, HEX);
    Serial.print(" HFCLK:0x");
    Serial.print(s.clockHfclkStat, HEX);
    Serial.print(" LFCLK:0x");
    Serial.print(s.clockLfclkStat, HEX);

    Serial.print(" | PIN_CNF:0x");
    Serial.print(s.p0PinCnfDump, HEX);
    Serial.print(" GPIOTE:0x");
    Serial.print(s.gpioteIntenset, HEX);
    Serial.print(" ISPR0:0x");
    Serial.print(s.nvicIspr0, HEX);
    Serial.print(" FPSCR:0x");
    Serial.println(s.fpuFpscr, HEX);
  }
  Serial.println("==============================\n");
#endif
}

void printDumpReadings(const SensorPayload &p, uint32_t sampleTimestampMs, bool didSlowSample) {
  uint32_t epochNow = getCurrentEpochSec();

  Serial.print("[");
  Serial.print(sampleTimestampMs / 1000.0f, 3);
  Serial.print("s | Epoch:");
  if (epochNow > 0) {
    Serial.print(epochNow);
  } else {
    Serial.print("UNSYNCED");
  }
  Serial.print("] AMB: ");
  Serial.print(p.ambTemp, 2);
  Serial.print(" C | DBP: ");
  Serial.print(p.dbpTemp, 2);
  Serial.print(" C | R_dev: ");
  if (rDevValid) {
    Serial.print(p.rDev, 4);
    Serial.println(" C/min");
  } else {
    Serial.print("WAIT (");
    Serial.print(dbpCount);
    Serial.println("/3)");
  }

  if (didSlowSample) {
    Serial.print("   -> ENCLOSURE: ");
    Serial.print(p.sht41Temp, 1);
    Serial.print(" C (");
    Serial.print(dailyStats.minTemp, 1);
    Serial.print("..");
    Serial.print(dailyStats.maxTemp, 1);
    Serial.print(") | ");
    Serial.print(p.sht41Humid, 1);
    Serial.print(" %RH (");
    Serial.print(dailyStats.minHumid, 1);
    Serial.print("..");
    Serial.print(dailyStats.maxHumid, 1);
    Serial.print(") | VBAT: ");
    Serial.print(p.batteryVoltage, 3);
    Serial.print(" V (");
    Serial.print(dailyStats.minVbat, 3);
    Serial.print("..");
    Serial.print(dailyStats.maxVbat, 3);
    Serial.println(")");
  }
}

extern "C" void GPIOTE_IRQHandler(void) {
  if (NRF_GPIOTE->EVENTS_PORT) {
    NRF_GPIOTE->EVENTS_PORT = 0;
    NRF_P0->PIN_CNF[DUMP_PORT_PIN] &= ~GPIO_PIN_CNF_SENSE_Msk;
    debugWoke = true;

    if (loopTaskHandle != NULL) {
      BaseType_t xHigherPriorityTaskWoken = pdFALSE;
      vTaskNotifyGiveFromISR(loopTaskHandle, &xHigherPriorityTaskWoken);
      portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
  }
}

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
  dumpEnabled = true;
  debugWoke = false;
  bleSkipCycles = 0;
  ulTaskNotifyTake(pdTRUE, 0);

  if (onBoot) {
    loadSnapshotsFromFlash();
  }

  NRF_UART0->ENABLE = UART_ENABLE_ENABLE_Enabled;
  Serial.begin(115200);

  pinMode(LED_GREEN, OUTPUT);
  for (int i = 0; i < 6; i++) {
    digitalWrite(LED_GREEN, LOW);
    delay(150);
    digitalWrite(LED_GREEN, HIGH);
    delay(150);
  }

  uint32_t waitStart = millis();
  while (!Serial && (millis() - waitStart < 10000)) {
    delay(50);
  }
  delay(200);

  if (onBoot) {
    Serial.println("DEBUG MODE ACTIVE (Boot): Send 'd' anytime to print register dump.");
  } else {
    Serial.println("DEBUG MODE ACTIVE (PORT SENSE Wake): Send 'd' anytime to print register dump.");
  }
  printDebugReadings(millis());
}

static void exitDumpMode() {
  dumpEnabled = false;
  if (bleInitialized && Bluefruit.Advertising.isRunning()) {
    Bluefruit.Advertising.stop();
  }
  Serial.end();
  NRF_UART0->ENABLE = 0;
  armZeroPowerSenseWake();
}

bool isDebugSwitchClosed(bool useTicklessSleep) {
  for (int i = 0; i < 5; i++) {
    if (digitalRead(DUMP_PIN) != LOW) {
      return false;
    }
    if (i < 4) {
      if (useTicklessSleep) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));
      } else {
        delay(10);
      }
    }
  }
  return true;
}

void handleDumpPinState() {
  bool jumperGrounded = false;
  if (digitalRead(DUMP_PIN) == LOW || debugWoke) {
    jumperGrounded = isDebugSwitchClosed(true);
  }

  if (jumperGrounded && !dumpEnabled) {
    enterDumpMode(false);
    nextWakeMs = millis() + LOOP_INTERVAL_MS;
  } else if (!jumperGrounded && dumpEnabled) {
    exitDumpMode();
  } else if (!jumperGrounded && debugWoke) {
    debugWoke = false;
    armZeroPowerSenseWake();
  }
}

void shutdownOnboardFlash() {
  flashTransport.begin();
  flashTransport.runCommand(0xB9);
  flashTransport.end();
}

void configureHardwarePins() {
  pinMode(DUMP_PIN, INPUT_PULLUP);

  pinMode(PIN_QSPI_CS, OUTPUT);
  digitalWrite(PIN_QSPI_CS, HIGH);

  pinMode(VBAT_ENABLE, OUTPUT);
  digitalWrite(VBAT_ENABLE, HIGH);

  pinMode(PIN_EXCITATION, OUTPUT);
  digitalWrite(PIN_EXCITATION, LOW);

  pinMode(PIN_AMB, INPUT);
  pinMode(PIN_DBP, INPUT);
  pinMode(PIN_HALF_BIAS, INPUT);

  pinMode(LED_RED, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_BLUE, OUTPUT);
  setLed(ALL_OFF);

  uint8_t p1_unused[] = {11, 12, 13, 15};
  for (uint8_t i = 0; i < sizeof(p1_unused); i++) {
    NRF_P1->PIN_CNF[p1_unused[i]] =
        (GPIO_PIN_CNF_DIR_Input << GPIO_PIN_CNF_DIR_Pos) |
        (GPIO_PIN_CNF_PULL_Pulldown << GPIO_PIN_CNF_PULL_Pos);
  }
}

void clearFpuAndPowerDomains() {
  __set_FPSCR(__get_FPSCR() & ~(0x0000009F));
  (void)__get_FPSCR();
  NVIC_ClearPendingIRQ(FPU_IRQn);
}
