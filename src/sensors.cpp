// sensors.cpp

#include <Wire.h>
#include "config.h"

// ============================================================================
// NTC THERMISTOR LOOKUP TABLE (-18°C to +60°C, 1°C steps, 10k B=3950)
// ============================================================================
static constexpr uint32_t R_BIAS     = 18000; // Fixed upper divider resistor (Ohms)
static constexpr int16_t TEMP_OFFSET = 18;    // Index 0 corresponds to -18°C

static constexpr uint16_t R_TABLE[] = {
    61990, 59100, 56360, 53762, 51298, 48961, 46742, 44636, // -18 to -11°C (0..7)
    42636, 40737, 38933, 37218, 35588, 34038, 32564, 31161, // -10 to -3°C  (8..15)
    29827, 28557, 27348, 26196, 25099, 24054, 23058, 22108, //  -2 to 5°C   (16..23)
    21203, 20339, 19516, 18730, 17979, 17263, 16579, 15926, //   6 to 13°C  (24..31)
    15302, 14706, 14136, 13591, 13070, 12571, 12094, 11638, //  14 to 21°C  (32..39)
    11202, 10784, 10383, 10000, 9633,  9281,  8944,  8621,  //  22 to 29°C  (40..47)
    8311,  8014,  7729,  7455,  7193,  6941,  6699,  6467,  //  30 to 37°C  (48..55)
    6245,  6030,  5825,  5627,  5437,  5255,  5079,  4911,  //  38 to 45°C  (56..63)
    4748,  4592,  4442,  4297,  4158,  4024,  3895,  3771,  //  46 to 53°C  (64..71)
    3651,  3536,  3425,  3318,  3215,  3116,  3020          //  54 to 60°C  (72..78)
};
static constexpr int TABLE_SIZE = sizeof(R_TABLE) / sizeof(*R_TABLE);

// Sliding 3-point history buffer for first derivative (dT/dt)
static float tHist[3]      = {0.0f, 0.0f, 0.0f};
static float dbpHist[3]    = {0.0f, 0.0f, 0.0f};
static float latestR_dev   = 0.0f;
static uint32_t dayStartMs = 0; // Fallback 24h counter when wall-clock is unsynced

// ============================================================================
// NTC RATIOMETRIC ADC & INTERPOLATION
// ============================================================================
// Binary search + linear interpolation across R_TABLE (descending resistance)
static float lookupTempFloat(uint32_t resistance) {
  if (resistance < 500 || resistance > 100000) return -99.99f; // Open/short fault
  if (resistance >= R_TABLE[0]) return (float)(0 - TEMP_OFFSET);
  if (resistance <= R_TABLE[TABLE_SIZE - 1]) return (float)((TABLE_SIZE - 1) - TEMP_OFFSET);

  int low = 0;
  int high = TABLE_SIZE - 1;
  while (low <= high) {
    int mid = low + (high - low) / 2;
    uint16_t tableVal = R_TABLE[mid];
    if (tableVal == resistance) {
      return (float)(mid - TEMP_OFFSET);
    } else if (tableVal > resistance) {
      low = mid + 1;
    } else {
      high = mid - 1;
    }
  }

  // After loop: high < low, and R_TABLE[high] > resistance > R_TABLE[low]
  float r1 = (float)R_TABLE[high];
  float r2 = (float)R_TABLE[low];
  float t1 = (float)(high - TEMP_OFFSET);
  return t1 + ((r1 - (float)resistance) / (r1 - r2));
}

// Takes 18 ADC samples, discards min and max outliers, and averages the middle 16
static uint32_t readBurstAdc(int pin) {
  (void)analogRead(pin); // Dummy read to settle SAADC mux capacitor
  delayMicroseconds(200);

  uint32_t sum = 0;
  uint32_t minVal = 65535;
  uint32_t maxVal = 0;

  for (int i = 0; i < 18; i++) {
    uint32_t val = analogRead(pin);
    if (val < minVal) minVal = val;
    if (val > maxVal) maxVal = val;
    sum += val;
    delayMicroseconds(500);
  }
  return (sum - minVal - maxVal) >> 4; // Divide by 16
}

// Energizes NTC excitation rail briefly and computes ratiometric thermistor resistances
static void measureNtcBurst(float &ambTempC, float &dbpTempC) {
  analogReference(AR_INTERNAL_3_0);
  analogReadResolution(12);

  digitalWrite(PIN_EXCITATION, HIGH);
  delay(3); // Allow RC filter/divider stabilization
  uint32_t vMid = readBurstAdc(PIN_HALF_BIAS);
  uint32_t vAmb = readBurstAdc(PIN_AMB);
  uint32_t vDbp = readBurstAdc(PIN_DBP);
  digitalWrite(PIN_EXCITATION, LOW);

  // Ratiometric math: vExcitation = 2 * vMid cancels out supply voltage drift
  uint32_t vExcitation = 2 * vMid;
  uint32_t rAmb = (vExcitation > vAmb && vAmb > 10)
                      ? (R_BIAS * vAmb) / (vExcitation - vAmb)
                      : 0;
  uint32_t rDbp = (vExcitation > vDbp && vDbp > 10)
                      ? (R_BIAS * vDbp) / (vExcitation - vDbp)
                      : 0;

  if (sys.dumpEnabled) {
    Serial.printf("RAW ADC -> vMid: %lu | vAmb: %lu (R=%lu) | vDbp: %lu (R=%lu)\n",
                  vMid, vAmb, rAmb, vDbp, rDbp);
  }

  ambTempC = lookupTempFloat(rAmb);
  dbpTempC = lookupTempFloat(rDbp);
  NRF_SAADC->ENABLE = 0;
}

// ============================================================================
// DERIVATIVE CALCULATION (dT/dt)
// ============================================================================
void resetDerivatives() {
  dbpCount    = 0;
  rDevValid   = false;
  latestR_dev = 0.0f;
}

static void updateDbpDerivative(float tempBurstAvgC, uint32_t sampleMs) {
  if (tempBurstAvgC <= -90.0f) {
    resetDerivatives();
    return;
  }

  float tNowMin = sampleMs / 60000.0f;
  if (dbpCount < 3) {
    tHist[dbpCount]   = tNowMin;
    dbpHist[dbpCount] = tempBurstAvgC;
    dbpCount++;
    if (dbpCount < 3) return;
  } else {
    tHist[0] = tHist[1]; tHist[1] = tHist[2]; tHist[2] = tNowMin;
    dbpHist[0] = dbpHist[1]; dbpHist[1] = dbpHist[2]; dbpHist[2] = tempBurstAvgC;
  }

  // Central difference slope across 3 points: (T[2] - T[0]) / (t[2] - t[0])
  float dtTemp = tHist[2] - tHist[0];
  if (dtTemp <= 0.05f) return;

  latestR_dev = (dbpHist[2] - dbpHist[0]) / dtTemp;
  rDevValid   = true;
}

// ============================================================================
// BATTERY & SHT41 I2C SENSORS
// ============================================================================
static float readBatteryVoltage() {
  digitalWrite(VBAT_ENABLE, LOW); // Active-low FET connects VBAT divider on XIAO
  delay(5);

  analogReference(AR_INTERNAL_3_0);
  analogReadResolution(12);
  (void)analogRead(PIN_VBAT);
  delayMicroseconds(200);

  uint32_t adcSum = 0;
  for (int i = 0; i < 4; i++) {
    adcSum += analogRead(PIN_VBAT);
    delayMicroseconds(500);
  }
  float avgAdc = adcSum / 4.0f;
  digitalWrite(VBAT_ENABLE, HIGH);
  NRF_SAADC->ENABLE = 0; // Power down SAADC for minimum sleep current

  // XIAO divider ratio: 1M + 510k -> 1510 / 510; 3.0V full-scale reference (AR_INTERNAL_3_0)
  return (avgAdc / 4096.0f) * 3.0f * (1510.0f / 510.0f);
}

static uint8_t sht41Crc8(const uint8_t *data, size_t len) {
  uint8_t crc = 0xFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; b++) {
      crc = (crc & 0x80) ? (crc << 1) ^ 0x31 : (crc << 1);
    }
  }
  return crc;
}

// Powers up TWIM0 peripheral only during transaction, then disables it to save ~300uA
static void readSHT41TempHumid(float &tempC, float &humidRH) {
  tempC   = NAN;
  humidRH = NAN;

  NRF_TWIM0->ENABLE = (TWIM_ENABLE_ENABLE_Enabled << TWIM_ENABLE_ENABLE_Pos);
  Wire.beginTransmission(SHT41_ADDR);
  Wire.write(0xE0); // Low-repeatability single-shot measurement command (~1.6ms)
  if (Wire.endTransmission() != 0) {
    NRF_TWIM0->ENABLE = 0;
    return;
  }

  delay(2);

  if (Wire.requestFrom(SHT41_ADDR, (uint8_t)6) == 6) {
    uint8_t buf[6];
    for (int i = 0; i < 6; i++) buf[i] = Wire.read();

    if (sht41Crc8(&buf[0], 2) == buf[2] && sht41Crc8(&buf[3], 2) == buf[5]) {
      uint16_t rawTemp = ((uint16_t)buf[0] << 8) | buf[1];
      uint16_t rawHum  = ((uint16_t)buf[3] << 8) | buf[4];

      float rawTempC = -45.0f + 175.0f * ((float)rawTemp / 65535.0f);
      float rawHumRH = -6.0f + 125.0f * ((float)rawHum / 65535.0f);

      tempC   = roundf(rawTempC * 10.0f) / 10.0f;
      humidRH = constrain(roundf(rawHumRH * 10.0f) / 10.0f, 0.0f, 100.0f);
    }
  }
  NRF_TWIM0->ENABLE = 0;
}

// ============================================================================
// DAILY ROLLING STATS & PUBLIC SAMPLING ENTRY POINTS
// ============================================================================
static void updateDailyStats(float tempC, float humidRH, float vbat) {
  if (!isnan(tempC)) {
    dailyStats.minTemp = min(dailyStats.minTemp, tempC);
    dailyStats.maxTemp = max(dailyStats.maxTemp, tempC);
  }
  if (!isnan(humidRH)) {
    dailyStats.minHumid = min(dailyStats.minHumid, humidRH);
    dailyStats.maxHumid = max(dailyStats.maxHumid, humidRH);
  }
  if (vbat > 0.5f) {
    dailyStats.minVbat = min(dailyStats.minVbat, vbat);
    dailyStats.maxVbat = max(dailyStats.maxVbat, vbat);
  }
}

uint32_t getCurrentEpochSec() {
  if (baseEpochSec == 0) return 0;
  return baseEpochSec + ((uint32_t)(millis() - baseSyncMs) / 1000UL);
}

static void resetDailyStats() {
  dailyStats = {999.0f, -999.0f, 999.0f, -999.0f, 999.0f, -999.0f};
}

void sampleFastSensors(SensorPayload &p, uint32_t sampleTimestampMs) {
  measureNtcBurst(p.ambTemp, p.dbpTemp);
  updateDbpDerivative(p.dbpTemp, sampleTimestampMs);
  p.rDev = rDevValid ? latestR_dev : NAN;

  // Update NTC fault bits (Bit 0 = Ambient, Bit 1 = DBP)
  if (p.ambTemp <= -90.0f) p.errorFlags |= (1 << 0); else p.errorFlags &= ~(1 << 0);
  if (p.dbpTemp <= -90.0f) p.errorFlags |= (1 << 1); else p.errorFlags &= ~(1 << 1);
}

void sampleSlowSensors(SensorPayload &p) {
  // Check for midnight rollover using synced epoch (or 24h millis fallback)
  uint32_t nowEpoch = getCurrentEpochSec();
  if (nowEpoch > 0) {
    uint32_t currentDay = nowEpoch / 86400UL;
    if (currentDay != lastDayIndex) {
      resetDailyStats();
      lastDayIndex = currentDay;
    }
  } else if ((uint32_t)(millis() - dayStartMs) >= 86400000UL) {
    resetDailyStats();
    dayStartMs += 86400000UL;
  }

  p.batteryVoltage = readBatteryVoltage();
  readSHT41TempHumid(p.sht41Temp, p.sht41Humid);
  if (isnan(p.sht41Temp) || isnan(p.sht41Humid)) {
    p.errorFlags |= (1 << 2);  // Bit 2 = SHT41 I2C/CRC fault
  } else {
    p.errorFlags &= ~(1 << 2);
  }
  p.batteryLevel   = getBatteryLevelPersisted(p.batteryVoltage,
                                              isnan(p.sht41Temp) ? 20.0f : p.sht41Temp);
  updateDailyStats(p.sht41Temp, p.sht41Humid, p.batteryVoltage);
}

// ============================================================================
// PERSISTED 3-BIT BATTERY LEVEL (GPREGRET2 MONOTONIC LATCH)
// ============================================================================
// Battery level reading robust to cold-weather sag and power-loss resets.
// The flat discharge curve of Li-ion cells makes it difficult to accurately map voltage to percentage. 
// Output will remain at > 80% until the cell is below 3.1V, then drop to 50% at ~3.0V, and finally to 0% at ~2.55V.
// that relates ot capacities of 1000mAh, 500mAh, and 0mAh remaining. 
// The monotonic latch ensures that the reported level never increases after a power cycle,
// The 3-bit level is stored in GPREGRET2 (retention register) with a magic bit to indicate validity. The mapping is as follows:  

static constexpr uint8_t BATT_RETENTION_MAGIC = 0x80; // Bit 7: valid stored level flag
static constexpr uint8_t BATT_LEVEL_MASK      = 0x07; // Bits 0..2: 3-bit level (0..6)

// 7 discrete states: Level 6 (100%) down to Level 0 (0%)
static constexpr uint8_t BATT_NUM_LEVELS                = 7;
static constexpr int BATT_THRESH_MV[BATT_NUM_LEVELS]    = {2550, 2650, 2800, 2930, 3050, 3100, 3200};
static constexpr uint8_t BATT_PCT_MAP[BATT_NUM_LEVELS]  = {   0,   10,   25,   50,   80,   95,  100};

static uint8_t readRetentionReg() {
  uint32_t val = 0;
  sd_power_gpregret_get(1, &val); // 1 = GPREGRET2 (persists across soft resets)
  return static_cast<uint8_t>(val & 0xFF);
}

static void writeRetentionReg(uint8_t val) {
  sd_power_gpregret_clr(1, 0xFF);
  sd_power_gpregret_set(1, val);
}

// Maps 3-bit battery state (0..6) to display percentage (0..100%)
uint8_t batteryLevelToPercent(uint8_t level) {
 // static constexpr uint8_t BATT_PCT_MAP[7] = {0, 10, 25, 50, 80, 95, 100};
  return (level < 7) ? BATT_PCT_MAP[level] : 0;
}

// Returns 3-bit battery state (0..6) with cold-weather sag compensation & monotonic latch
uint8_t getBatteryLevelPersisted(float raw_vbat, float temp_c, bool force_reset) {
  // 1. Recover latched 3-bit level from GPREGRET2 (default to max level 6)
  uint8_t reg = readRetentionReg();
  uint8_t latched_level = BATT_NUM_LEVELS - 1;

  if (reg & BATT_RETENTION_MAGIC) {
    uint8_t stored = reg & BATT_LEVEL_MASK;
    if (stored < BATT_NUM_LEVELS) {
      latched_level = stored;
    }
  }

  // 2. Reset latch on cold power-loss boot, explicit reset, or fresh cells (> 3.25V)
  if (force_reset || !(reg & BATT_RETENTION_MAGIC) || raw_vbat > 3.25f) {
    latched_level = BATT_NUM_LEVELS - 1;
  }

  // 3. Cold-weather voltage sag compensation (< 20°C, clamped at -20°C)
  float comp_v = raw_vbat;
  if (temp_c < 20.0f) {
    float clamped_t = max(temp_c, -20.0f);
    comp_v += (20.0f - clamped_t) * 0.0016f;
  }

  // 4. Map compensated millivolts to discrete 3-bit state (0..6)
  int mv = static_cast<int>(comp_v * 1000.0f);
  uint8_t current_level = 0;
  for (uint8_t lvl = BATT_NUM_LEVELS - 1; lvl > 0; lvl--) {
    if (mv >= BATT_THRESH_MV[lvl]) {
      current_level = lvl;
      break;
    }
  }

  // 5. Enforce monotonic decrease and write to GPREGRET2 only when level drops
  if (current_level < latched_level) {
    latched_level = current_level;
  }

  uint8_t new_reg = BATT_RETENTION_MAGIC | (latched_level & BATT_LEVEL_MASK);
  if (new_reg != reg) {
    writeRetentionReg(new_reg);
  }

  return latched_level;
}

