#include <Wire.h>
#include "config.h"

static const uint32_t R_BIAS     = 18000;
static const int16_t TEMP_OFFSET = 18;

static const uint16_t R_TABLE[] = {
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
static const int TABLE_SIZE = sizeof(R_TABLE) / sizeof(*R_TABLE);

static float tHist[3]      = {0.0f, 0.0f, 0.0f};
static float dbpHist[3]    = {0.0f, 0.0f, 0.0f};
static float latestR_dev   = 0.0f;
static uint32_t dayStartMs = 0;

static float lookupTempFloat(uint32_t resistance) {
  if (resistance < 500 || resistance > 100000) return -99.99f;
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

  float r1 = (float)R_TABLE[high];
  float r2 = (float)R_TABLE[low];
  float t1 = (float)(high - TEMP_OFFSET);
  return t1 + ((r1 - (float)resistance) / (r1 - r2));
}

static uint32_t readBurstAdc(int pin) {
  (void)analogRead(pin);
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
  return (sum - minVal - maxVal) >> 4;
}

static void measureNtcBurst(float &ambTempC, float &dbpTempC) {
  analogReference(AR_INTERNAL_3_0);
  analogReadResolution(12);

  digitalWrite(PIN_EXCITATION, HIGH);
  delay(3);
  uint32_t vMid = readBurstAdc(PIN_HALF_BIAS);
  uint32_t vAmb = readBurstAdc(PIN_AMB);
  uint32_t vDbp = readBurstAdc(PIN_DBP);
  digitalWrite(PIN_EXCITATION, LOW);

  uint32_t vExcitation = 2 * vMid;
  uint32_t rAmb = (vExcitation > vAmb && vAmb > 10)
                      ? (R_BIAS * vAmb) / (vExcitation - vAmb)
                      : 0;
  uint32_t rDbp = (vExcitation > vDbp && vDbp > 10)
                      ? (R_BIAS * vDbp) / (vExcitation - vDbp)
                      : 0;

  if (dumpEnabled) {
    Serial.print("RAW ADC -> vMid: ");
    Serial.print(vMid);
    Serial.print(" | vAmb: ");
    Serial.print(vAmb);
    Serial.print(" (R=");
    Serial.print(rAmb);
    Serial.print(") | vDbp: ");
    Serial.print(vDbp);
    Serial.print(" (R=");
    Serial.print(rDbp);
    Serial.println(")");
  }

  ambTempC = lookupTempFloat(rAmb);
  dbpTempC = lookupTempFloat(rDbp);
}

void resetDerivatives() {
  dbpCount = 0;
  rDevValid = false;
  latestR_dev = 0.0f;
}

static void updateDbpDerivative(float tempBurstAvgC, uint32_t sampleMs) {
  if (tempBurstAvgC <= -90.0f) {
    resetDerivatives();
    return;
  }

  float tNowMin = sampleMs / 60000.0f;
  if (dbpCount < 3) {
    tHist[dbpCount] = tNowMin;
    dbpHist[dbpCount] = tempBurstAvgC;
    dbpCount++;
    if (dbpCount < 3) return;
  } else {
    tHist[0] = tHist[1];
    tHist[1] = tHist[2];
    tHist[2] = tNowMin;
    dbpHist[0] = dbpHist[1];
    dbpHist[1] = dbpHist[2];
    dbpHist[2] = tempBurstAvgC;
  }

  float dtTemp = tHist[2] - tHist[0];
  if (dtTemp <= 0.05f) return;

  latestR_dev = (dbpHist[2] - dbpHist[0]) / dtTemp;
  rDevValid = true;
}

static float readBatteryVoltage() {
  digitalWrite(VBAT_ENABLE, LOW);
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

  return (avgAdc / 4096.0f) * 3.6f * (1510.0f / 510.0f);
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

static void readSHT41TempHumid(float &tempC, float &humidRH) {
  tempC = NAN;
  humidRH = NAN;

  NRF_TWIM0->ENABLE = (TWIM_ENABLE_ENABLE_Enabled << TWIM_ENABLE_ENABLE_Pos);
  Wire.beginTransmission(SHT41_ADDR);
  Wire.write(0xE0);
  if (Wire.endTransmission() != 0) {
    NRF_TWIM0->ENABLE = 0;
    return;
  }

  delay(2);

  if (Wire.requestFrom((uint8_t)SHT41_ADDR, (uint8_t)6) == 6) {
    uint8_t buf[6];
    for (int i = 0; i < 6; i++) {
      buf[i] = Wire.read();
    }

    if (sht41Crc8(&buf[0], 2) == buf[2] && sht41Crc8(&buf[3], 2) == buf[5]) {
      uint16_t rawTemp = ((uint16_t)buf[0] << 8) | buf[1];
      uint16_t rawHum  = ((uint16_t)buf[3] << 8) | buf[4];

      float rawTempC = -45.0f + 175.0f * ((float)rawTemp / 65535.0f);
      float rawHumRH = -6.0f + 125.0f * ((float)rawHum / 65535.0f);

      tempC   = roundf(rawTempC * 10.0f) / 10.0f;
      humidRH = roundf(rawHumRH * 10.0f) / 10.0f;

      if (humidRH < 0.0f) humidRH = 0.0f;
      if (humidRH > 100.0f) humidRH = 100.0f;
    }
  }
  NRF_TWIM0->ENABLE = 0;
}

static void updateDailyStats(float tempC, float humidRH, float vbat) {
  if (!isnan(tempC)) {
    if (tempC < dailyStats.minTemp) dailyStats.minTemp = tempC;
    if (tempC > dailyStats.maxTemp) dailyStats.maxTemp = tempC;
  }
  if (!isnan(humidRH)) {
    if (humidRH < dailyStats.minHumid) dailyStats.minHumid = humidRH;
    if (humidRH > dailyStats.maxHumid) dailyStats.maxHumid = humidRH;
  }
  if (vbat > 0.5f) {
    if (vbat < dailyStats.minVbat) dailyStats.minVbat = vbat;
    if (vbat > dailyStats.maxVbat) dailyStats.maxVbat = vbat;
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
}

void sampleSlowSensors(SensorPayload &p) {
  uint32_t nowEpoch = getCurrentEpochSec();
  if (nowEpoch > 0) {
    uint32_t currentDay = nowEpoch / 86400UL;
    if (currentDay != lastDayIndex) {
      resetDailyStats();
      lastDayIndex = currentDay;
    }
  } else {
    if ((uint32_t)(millis() - dayStartMs) >= 86400000UL) {
      resetDailyStats();
      dayStartMs += 86400000UL;
    }
  }

  p.batteryVoltage = readBatteryVoltage();
  readSHT41TempHumid(p.sht41Temp, p.sht41Humid);
  updateDailyStats(p.sht41Temp, p.sht41Humid, p.batteryVoltage);
}
