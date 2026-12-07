// storage.h
#pragma once
#include <Arduino.h>
#include "config.h"

constexpr uint8_t  RECORDS_PER_PAGE = 60; // Exact 1.0 hour per 256-byte page
constexpr uint32_t QSPI_TOTAL_BYTES = 2 * 1024 * 1024UL; // 2 MB P25Q16H
constexpr uint32_t QSPI_SECTOR_SIZE = 4096UL;
constexpr uint32_t QSPI_PAGE_SIZE   = 256UL;
constexpr uint32_t MAX_FLASH_PAGES  = QSPI_TOTAL_BYTES / QSPI_PAGE_SIZE; // 8,192 pages (~341.3 days)

uint32_t getDeviceUptimeMins();

// 32-bit (4-byte) packed 1-minute sensor record
struct __attribute__((packed)) LogRecord {
  uint32_t sht_temp   : 10; // 0..1022 (-40.0°C to +62.2°C @ 0.1°C); 1023 = MISSING / SHT41 FAULT
  int32_t  amb_delta  : 8;  // AMB - SHT41 (-25.4°C to +25.4°C @ 0.2°C); -128 = FAULT / OUT OF RANGE
  int32_t  dbp_delta  : 8;  // DBP - SHT41 (-12.7°C to +12.7°C @ 0.1°C); -128 = FAULT / OUT OF RANGE
  uint32_t rebooted   : 1;  // Bit 26: 1 = Soft-reset gap sentinel
  uint32_t zder_flags : 4;  // Bits 27..30: 0..15 states / transition flags for Z-DER
  uint32_t reserved   : 1;  // Bit 31: Spare (0 on valid records, 1 on erased 0xFFFFFFFF slots)
};
static_assert(sizeof(LogRecord) == 4, "LogRecord must be 4 bytes");

// 256-byte flash page aligned to QSPI hardware page size (14B header + 240B records + 2B CRC16)
struct __attribute__((packed)) FlashPage {
  uint32_t  sync_epoch;   // 0x00..0x03: Unix epoch at session start (0xFFFFFFFF if unanchored)
  uint8_t   start_idx[3]; // 0x04..0x06: 24-bit minute offset from sync_epoch
  uint8_t   session_id;   // 0x07: Increments on every hard power-loss boot
  uint8_t   battery_mv;   // 0x08: 2000mV + (val * 10mV) -> covers 2.00V..4.55V
  uint8_t   page_flags;   // 0x09: Bits 0..3 = RESETREAS, Bit 4 = SHT41 error in this page, Bits 5..7 = spare
  uint8_t   humid_qtr[4]; // 0x0A..0x0D: Enclosure %RH at min 0, 15, 30, 45 (0..200 = 0.0..100.0% @ 0.5%; 255 = fault)
  LogRecord records[RECORDS_PER_PAGE]; // 0x0E..0xFD: 60 * 4 = 240 bytes
  uint16_t  crc16;        // 0xFE..0xFF: CRC16-CCITT over bytes 0x00..0xFD
};
static_assert(sizeof(FlashPage) == 256, "FlashPage must be exactly 256 bytes");

void initStorage();
void appendSensorRecord(const SensorPayload &p);
void flushStoragePageNow();
uint32_t getStoredPageCount();
bool readStoredPage(uint32_t pageIdx, FlashPage &outPage);
