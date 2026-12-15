// storage.cpp
#include "storage.h"

constexpr uint32_t RAM_MAGIC = 0x5245544E; // "RETN"

struct RetainedBuffer {
  uint32_t  magic;
  uint32_t  sessionEpoch;
  uint32_t  currentMinuteIdx;
  uint8_t   sessionId;
  uint8_t   recordCount;
  uint8_t   lastResetReas;
  bool      shtErrorInPage;
  uint8_t   humidQtr[4];
  uint32_t  nextWritePageAddr; // Byte offset in 2MB QSPI flash
  uint32_t  totalPagesWritten;
  LogRecord records[RECORDS_PER_PAGE];
};

static bool qspiInitialized = false;


// Survives soft resets (watchdog/assert/fault) without zero-initialization
__attribute__((section(".noinit"))) static RetainedBuffer retBuf;

static uint16_t computeCrc16(const uint8_t *data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (uint8_t b = 0; b < 8; b++) {
      crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
    }
  }
  return crc;
}
/*
static void wakeQspi() {
  if (!qspiInitialized) {
    flash.begin();
    qspiInitialized = true;
  } else {
    NRF_QSPI->ENABLE = QSPI_ENABLE_ENABLE_Enabled << QSPI_ENABLE_ENABLE_Pos;
  }
  flashTransport.runCommand(0xAB); // Release P25Q16H from Deep Power-Down
  delayMicroseconds(50);           // tRES1 >= 30us
}

static void sleepQspi() {
  if (qspiInitialized) {
    flashTransport.runCommand(0xB9); // Deep Power-Down (~1uA)
    NRF_QSPI->TASKS_DEACTIVATE = 1;
    NRF_QSPI->ENABLE = 0;            // Shut down internal QSPI & release HFCLK
  }
}
*/
static void wakeQspi() {
  if (!qspiInitialized) {
    flash.begin();
    qspiInitialized = true;
  } else {
    NRF_QSPI->ENABLE = QSPI_ENABLE_ENABLE_Enabled << QSPI_ENABLE_ENABLE_Pos;
    NRF_QSPI->TASKS_ACTIVATE = 1;
    while (NRF_QSPI->EVENTS_READY == 0);
    NRF_QSPI->EVENTS_READY = 0;
  }
  flashTransport.runCommand(0xAB);
  delayMicroseconds(50);
}

static void sleepQspi() {
  if (qspiInitialized) {
    flashTransport.runCommand(0xB9); // P25Q16H Deep Power-Down
    NRF_QSPI->TASKS_DEACTIVATE = 1;
    NRF_QSPI->ENABLE = 0;

    // Prevent floating CS / WP / HOLD pins from leaking current into P25Q16H
    pinMode(PIN_QSPI_CS, OUTPUT);
    digitalWrite(PIN_QSPI_CS, HIGH);
    pinMode(PIN_QSPI_IO2, INPUT_PULLUP); // /WP
    pinMode(PIN_QSPI_IO3, INPUT_PULLUP); // /HOLD
  }
}



static void waitQspiReady() {
  uint8_t status = 0x01;
  uint32_t start = millis();
  while ((status & 0x01) && (millis() - start < 500)) {
    flashTransport.readCommand(0x05, &status, 1); // Read Status Register-1 (WIP bit 0)
  }
}

static void resetStagingPage() {
  retBuf.recordCount    = 0;
  retBuf.shtErrorInPage = false;
  memset(retBuf.humidQtr, 0xFF, sizeof(retBuf.humidQtr));
  memset(retBuf.records,  0xFF, sizeof(retBuf.records));
}

// Scans QSPI flash on cold boot to find the next free 256-byte page & last session_id
/*
static void recoverFlashRingPointers(uint32_t &outNextAddr, uint32_t &outTotalPages, uint8_t &outLastSession) {
  wakeQspi();
  outNextAddr    = 0;
  outTotalPages  = 0;
  outLastSession = 0;

  static FlashPage hdr;
  for (uint32_t page = 0; page < MAX_FLASH_PAGES; page++) {
    uint32_t addr = page * QSPI_PAGE_SIZE;
    flashTransport.readMemory(addr, (uint8_t*)&hdr, sizeof(FlashPage));
    uint32_t firstWord;
    memcpy(&firstWord, &hdr.records[0], sizeof(uint32_t));
    if (firstWord == 0xFFFFFFFF) {
      outNextAddr = addr;
      break;
    }
    if (computeCrc16((uint8_t*)&hdr, offsetof(FlashPage, crc16)) == hdr.crc16) {
      outTotalPages++;
      outLastSession = hdr.session_id;
      outNextAddr = (addr + QSPI_PAGE_SIZE) % QSPI_TOTAL_BYTES;
    }
  }
  sleepQspi();
}
*/
static void recoverFlashRingPointers(uint32_t &outNextAddr, uint32_t &outTotalPages, uint8_t &outLastSession) {
  wakeQspi();
  outNextAddr    = 0;
  outTotalPages  = 0;
  outLastSession = 0;

  static FlashPage hdr;
  for (uint32_t page = 0; page < MAX_FLASH_PAGES; page++) {
    uint32_t addr = page * QSPI_PAGE_SIZE;
    flashTransport.readMemory(addr, (uint8_t*)&hdr, sizeof(FlashPage));
    uint32_t firstWord;
    memcpy(&firstWord, &hdr.records[0], sizeof(uint32_t));
    if (firstWord == 0xFFFFFFFF) {
      outNextAddr = addr;
      break;
    }
    if (computeCrc16((uint8_t*)&hdr, offsetof(FlashPage, crc16)) == hdr.crc16) {
      outTotalPages++;
      outLastSession = hdr.session_id;
      outNextAddr = (addr + QSPI_PAGE_SIZE) % QSPI_TOTAL_BYTES;
    }
    if ((page & 0xFF) == 0) yield(); // Feed RTOS/watchdog every 256 pages
  }
  sleepQspi();
}

void initStorage() {
  uint32_t rstReas = 0;
  sd_power_reset_reason_get(&rstReas);

  bool isSoftReset = (retBuf.magic == RAM_MAGIC) &&
                     ((rstReas & (POWER_RESETREAS_RESETPIN_Msk | POWER_RESETREAS_OFF_Msk)) == 0) &&
                     (rstReas != 0);

// storage.cpp -> inside initStorage()
  if (isSoftReset && retBuf.recordCount <= RECORDS_PER_PAGE) {
    wakeQspi(); //ensureQspiHardwareReady();
    retBuf.lastResetReas = (uint8_t)(rstReas & 0x0F);
    if (retBuf.recordCount < RECORDS_PER_PAGE) {
      LogRecord gap = {0};
      gap.sht_temp  = 1023;
      gap.amb_delta = -128;
      gap.dbp_delta = -128;
      gap.rebooted  = 1;
      retBuf.records[retBuf.recordCount++] = gap;
      retBuf.currentMinuteIdx++;
    }
    if (retBuf.recordCount >= RECORDS_PER_PAGE) {
      flushStoragePageNow(); // Already calls sleepQspi() at the end
    } else {
      sleepQspi();           // Ensure flash is put back to sleep!
    }
  } else {
    // Cold boot path: recoverFlashRingPointers() calls wakeQspi() -> sleepQspi()
    uint32_t nextAddr = 0, totalPages = 0;
    uint8_t lastSess = 0;
    recoverFlashRingPointers(nextAddr, totalPages, lastSess);

    memset(&retBuf, 0, sizeof(retBuf));
    retBuf.magic             = RAM_MAGIC;
    retBuf.sessionEpoch      = 0xFFFFFFFF;
    retBuf.currentMinuteIdx  = 0;
    retBuf.sessionId         = lastSess + 1;
    retBuf.lastResetReas     = (uint8_t)(rstReas & 0x0F);
    retBuf.nextWritePageAddr = nextAddr;
    retBuf.totalPagesWritten = totalPages;
    resetStagingPage();
  }
}

void flushStoragePageNow() {
  if (retBuf.recordCount == 0) return;

  static FlashPage page;
  memset(&page, 0xFF, sizeof(FlashPage));

  uint32_t nowEpoch = getCurrentEpochSec();
  if (nowEpoch > 0 && retBuf.sessionEpoch == 0xFFFFFFFF) {
    retBuf.sessionEpoch = nowEpoch - (retBuf.currentMinuteIdx * 60UL);
  }

  uint32_t pageStartIdx = retBuf.currentMinuteIdx - retBuf.recordCount;
  page.sync_epoch   = retBuf.sessionEpoch;
  page.start_idx[0] = (uint8_t)(pageStartIdx & 0xFF);
  page.start_idx[1] = (uint8_t)((pageStartIdx >> 8) & 0xFF);
  page.start_idx[2] = (uint8_t)((pageStartIdx >> 16) & 0xFF);
  page.session_id   = retBuf.sessionId;

  int mv = (int)(payload.batteryVoltage * 1000.0f);
  page.battery_mv = (uint8_t)constrain((mv - 2000) / 10, 0, 255);
  page.page_flags = (retBuf.lastResetReas & 0x0F) | (retBuf.shtErrorInPage ? (1 << 4) : 0);

  memcpy(page.humid_qtr, retBuf.humidQtr, sizeof(page.humid_qtr));
  memcpy(page.records,   retBuf.records,  retBuf.recordCount * sizeof(LogRecord));
  page.crc16 = computeCrc16((uint8_t*)&page, offsetof(FlashPage, crc16));

  wakeQspi();
  // Erase 4KB sector whenever writing to the first page of a sector
  if ((retBuf.nextWritePageAddr % QSPI_SECTOR_SIZE) == 0) {
    flashTransport.runCommand(0x06); // Write Enable
    flashTransport.eraseCommand(0x20, retBuf.nextWritePageAddr); // 4KB Sector Erase
    waitQspiReady();
  }
  flashTransport.runCommand(0x06); // Write Enable
  flashTransport.writeMemory(retBuf.nextWritePageAddr, (uint8_t*)&page, sizeof(FlashPage));
  waitQspiReady();
  sleepQspi();

  retBuf.nextWritePageAddr = (retBuf.nextWritePageAddr + QSPI_PAGE_SIZE) % QSPI_TOTAL_BYTES;
  if (retBuf.totalPagesWritten < MAX_FLASH_PAGES) retBuf.totalPagesWritten++;
  resetStagingPage();
}

void appendSensorRecord(const SensorPayload &p) {
  uint8_t slot = retBuf.recordCount;
  LogRecord rec = {0};

  // 1. Capture quarterly enclosure humidity at minutes 0, 15, 30, 45 (0.5% RH resolution)
  if ((slot % 15) == 0 && (slot / 15) < 4) {
    uint8_t qIdx = slot / 15;
    if ((p.errorFlags & 0x04) || isnan(p.sht41Humid)) {
      retBuf.humidQtr[qIdx] = 255;
    } else {
      retBuf.humidQtr[qIdx] = (uint8_t)constrain((int)roundf(p.sht41Humid * 2.0f), 0, 200);
    }
  }

  // 2. Pack SHT41 Temperature (-40.0..+62.2°C -> 0..1022; 1023 = SHT41 fault / missing)
  bool shtFault = (p.errorFlags & 0x04) || isnan(p.sht41Temp) ||
                  p.sht41Temp < -40.0f || p.sht41Temp > 62.2f;
  if (shtFault) {
    rec.sht_temp = 1023;
    retBuf.shtErrorInPage = true;
  } else {
    rec.sht_temp = (uint16_t)roundf((p.sht41Temp + 40.0f) * 10.0f);
  }

  // 3. Pack AMB delta relative to SHT41 (-25.4..+25.4°C @ 0.2°C -> -127..+127; -128 = fault / OOR)
  if (shtFault || (p.errorFlags & 0x01) || p.ambTemp <= -90.0f) {
    rec.amb_delta = -128;
  } else {
    int dAmbFifths = (int)roundf((p.ambTemp - p.sht41Temp) * 5.0f);
    rec.amb_delta = (dAmbFifths < -127 || dAmbFifths > 127) ? -128 : (int8_t)dAmbFifths;
  }

  // 4. Pack DBP delta relative to SHT41 (-12.7..+12.7°C @ 0.1°C -> -127..+127; -128 = fault / OOR)
  if (shtFault || (p.errorFlags & 0x02) || p.dbpTemp <= -90.0f) {
    rec.dbp_delta = -128;
  } else {
    int dDbp = (int)roundf((p.dbpTemp - p.sht41Temp) * 10.0f);
    rec.dbp_delta = (dDbp < -127 || dDbp > 127) ? -128 : (int8_t)dDbp;
  }

  rec.rebooted   = 0;
  rec.zder_flags = (p.errorFlags >> 4) & 0x0F;
  rec.reserved   = 0;

  retBuf.records[retBuf.recordCount++] = rec;
  retBuf.currentMinuteIdx++;

  if (retBuf.recordCount >= RECORDS_PER_PAGE) {
    flushStoragePageNow();
  }
}

uint32_t getStoredPageCount() {
  return retBuf.totalPagesWritten;
}

bool readStoredPage(uint32_t pageIdx, FlashPage &outPage) {
  if (pageIdx >= retBuf.totalPagesWritten) return false;
  uint32_t oldestAddr = (retBuf.totalPagesWritten < MAX_FLASH_PAGES)
                          ? 0
                          : retBuf.nextWritePageAddr;
  uint32_t targetAddr = (oldestAddr + (pageIdx * QSPI_PAGE_SIZE)) % QSPI_TOTAL_BYTES;

  wakeQspi();
  flashTransport.readMemory(targetAddr, (uint8_t*)&outPage, sizeof(FlashPage));
  sleepQspi();
  return (computeCrc16((uint8_t*)&outPage, offsetof(FlashPage, crc16)) == outPage.crc16);
}

uint32_t getDeviceUptimeMins() {
  return retBuf.currentMinuteIdx;
}
