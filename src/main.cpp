#include <Adafruit_LittleFS.h>
#include <Adafruit_SPIFlash.h>
#include <Adafruit_TinyUSB.h>
#include <Arduino.h>
#include <InternalFileSystem.h>
#include <bluefruit.h>

// v.0.2 revision 09:50 hrs Saturday 28th Nov 2026

// ============================================================================
// 1. TIMING & PIN DEFINITIONS (Seeed XIAO nRF52840)
// ============================================================================
#define SAMPLE_INTERVAL_MS 60000UL // Exact 60-second cadence on 32.768 kHz LFXO

// Debug Jumper Pin: D3 on XIAO nRF52840 is physical pin P0.29
#define DEBUG_PIN D3
#define DEBUG_PORT_PIN 29 // P0.29

// Dual NTC Thermistor & Half-Bias Reference Pins
const int PIN_EXCITATION = D9; // Switched 3V3 bias rail for NTC dividers
const int PIN_AMB = D0;        // A0 / D0: Ambient NTC Probe
const int PIN_DBP = D1;        // A1 / D1: DBP NTC Probe
const int PIN_HALF_BIAS = D2;  // A2 / D2 (P0.28): 18k/18k midpoint reference

// ============================================================================
// 2. THERMISTOR LOOKUP TABLE (-18°C to +60°C, 18k Bias)
// ============================================================================
const uint32_t R_BIAS = 18000;
const int16_t TEMP_OFFSET = 18;

const uint16_t R_TABLE[] = {
    61990, 59100, 56360, 53762, 51298, 48961, 46742,
    44636, // -18 to -11°C (0..7)
    42636, 40737, 38933, 37218, 35588, 34038, 32564,
    31161, // -10 to -3°C  (8..15)
    29827, 28557, 27348, 26196, 25099, 24054, 23058,
    22108, //  -2 to 5°C   (16..23)
    21203, 20339, 19516, 18730, 17979, 17263, 16579,
    15926, //   6 to 13°C  (24..31)
    15302, 14706, 14136, 13591, 13070, 12571, 12094,
    11638, //  14 to 21°C  (32..39)
    11202, 10784, 10383, 10000, 9633,  9281,  8944,
    8621, //  22 to 29°C  (40..47)
    8311,  8014,  7729,  7455,  7193,  6941,  6699,
    6467, //  30 to 37°C  (48..55)
    6245,  6030,  5825,  5627,  5437,  5255,  5079,
    4911, //  38 to 45°C  (56..63)
    4748,  4592,  4442,  4297,  4158,  4024,  3895,
    3771,                                          //  46 to 53°C  (64..71)
    3651,  3536,  3425,  3318,  3215,  3116,  3020 //  54 to 60°C  (72..78)
};
const int TABLE_SIZE = sizeof(R_TABLE) / sizeof(*R_TABLE);

// ============================================================================
// 3. OBJECTS, BLE & DERIVATIVE BUFFERS
// ============================================================================
#define PASSKEY "123456" // Must be exactly 6 ASCII digits
#define MAX_ALLOWED_CLIENTS                                                    \
  2 // Lock out new pairings once your phones are bonded

Adafruit_FlashTransport_QSPI flashTransport;

BLEService loggerService = BLEService(0x1234);
BLECharacteristic dataChar = BLECharacteristic(0x5678);

volatile bool isConnected = false;
volatile uint16_t activeConnHandle = BLE_CONN_HANDLE_INVALID;
volatile uint32_t connectTimestampMs = 0;

volatile bool debugWoke = false;
bool debugEnabled = false;
TaskHandle_t loopTaskHandle = NULL;
uint32_t nextWakeMs = 0;

// Joyce Study Central-Difference Buffers (DBP probe, 1-min cadence -> R_dev
// only)
float tHist[3] = {0.0f, 0.0f, 0.0f};   // Timestamps in minutes
float dbpHist[3] = {0.0f, 0.0f, 0.0f}; // Burst-averaged DBP °C
uint8_t dbpCount = 0;
float latestR_dev = 0.0f; // Most recent R_i (°C/min)
bool rDevValid = false;

// 16-byte naturally aligned BLE payload (4 floats x 4 bytes = 16 bytes)
struct SensorPayload {
  float ambTemp;        // D0 Ambient NTC (°C)
  float dbpTemp;        // D1 DBP NTC (°C)
  float rDev;           // First derivative dT/dt (°C/min), NaN until 3 samples
  float batteryVoltage; // VBAT (V)
};

// Function Prototypes
void shutdownOnboardFlash();
void setupBLE();
void disableAllUnusedPins();
float lookupTempFloat(uint32_t resistance);
uint32_t readBurstAdc(int pin);
void measureNtcBurst(float &ambTempC, float &dbpTempC);
void resetDerivatives();
void updateDbpDerivative(float tempBurstAvgC, uint32_t sampleMs);
float readBatteryVoltage();
void armZeroPowerSenseWake();
void disarmZeroPowerSenseWake();
void enterDebugMode(bool onBoot);
void exitDebugMode();
void connect_callback(uint16_t conn_handle);
void secured_callback(uint16_t conn_handle);
void disconnect_callback(uint16_t conn_handle, uint8_t reason);
uint8_t getBondedClientCount();

// ============================================================================
// 4. ZERO-POWER GPIO SENSE (PORT EVENT) INTERRUPT HANDLER
// ============================================================================
extern "C" void GPIOTE_IRQHandler(void) {
  if (NRF_GPIOTE->EVENTS_PORT) {
    NRF_GPIOTE->EVENTS_PORT = 0;

    // Disable SENSE while pin is held LOW to prevent an interrupt storm
    NRF_P0->PIN_CNF[DEBUG_PORT_PIN] &= ~GPIO_PIN_CNF_SENSE_Msk;
    debugWoke = true;

    // Immediately wake the main loop task from ulTaskNotifyTake()
    if (loopTaskHandle != NULL) {
      BaseType_t xHigherPriorityTaskWoken = pdFALSE;
      vTaskNotifyGiveFromISR(loopTaskHandle, &xHigherPriorityTaskWoken);
      portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
  }
}

void armZeroPowerSenseWake() {
  NRF_P0->PIN_CNF[DEBUG_PORT_PIN] =
      (GPIO_PIN_CNF_DIR_Input << GPIO_PIN_CNF_DIR_Pos) |
      (GPIO_PIN_CNF_INPUT_Connect << GPIO_PIN_CNF_INPUT_Pos) |
      (GPIO_PIN_CNF_PULL_Pullup << GPIO_PIN_CNF_PULL_Pos) |
      (GPIO_PIN_CNF_SENSE_Low << GPIO_PIN_CNF_SENSE_Pos);

  NRF_GPIOTE->EVENTS_PORT = 0;
  NRF_GPIOTE->INTENSET = GPIOTE_INTENSET_PORT_Msk;

  NVIC_SetPriority(GPIOTE_IRQn, 6);
  NVIC_ClearPendingIRQ(GPIOTE_IRQn);
  NVIC_EnableIRQ(GPIOTE_IRQn);
}

void disarmZeroPowerSenseWake() {
  NRF_GPIOTE->INTENCLR = GPIOTE_INTENCLR_PORT_Msk;
  NRF_P0->PIN_CNF[DEBUG_PORT_PIN] &= ~GPIO_PIN_CNF_SENSE_Msk;
  NRF_GPIOTE->EVENTS_PORT = 0;
}

void enterDebugMode(bool onBoot) {
  disarmZeroPowerSenseWake();
  debugEnabled = true;
  debugWoke = false;
  ulTaskNotifyTake(pdTRUE, 0); // Clear any pending task notification

  NRF_UART0->ENABLE = UART_ENABLE_ENABLE_Enabled;
  Serial.begin(115200);

  pinMode(LED_GREEN, OUTPUT);
  for (int i = 0; i < 6; i++) {
    digitalWrite(LED_GREEN, LOW);
    delay(150);
    digitalWrite(LED_GREEN, HIGH);
    delay(150);
  }

  if (onBoot) {
    Serial.println("DEBUG MODE ACTIVE (Boot): USB Serial enabled.");
  } else {
    Serial.println(
        "DEBUG MODE ACTIVE (PORT SENSE Instant Wake): USB Serial enabled.");
  }
}

void exitDebugMode() {
  debugEnabled = false;
  Serial.end();
  NRF_UART0->ENABLE = 0;
  armZeroPowerSenseWake();
}

// ============================================================================
// 5. HARDWARE POWER OPTIMIZATION
// ============================================================================
void shutdownOnboardFlash() {
  flashTransport.begin();
  flashTransport.runCommand(0xB9);
  flashTransport.end();
}

void disableAllUnusedPins() {
  // Disable onboard battery voltage divider (P0.14: HIGH = OFF, LOW = ON)
  pinMode(VBAT_ENABLE, OUTPUT);
  digitalWrite(VBAT_ENABLE, HIGH);

  // Ensure thermistor excitation rail is OFF (0 uA leak)
  pinMode(PIN_EXCITATION, OUTPUT);
  digitalWrite(PIN_EXCITATION, LOW);

  // Set analog probe & half-bias inputs to high-impedance INPUT (no pull
  // resistors)
  pinMode(PIN_AMB, INPUT);
  pinMode(PIN_DBP, INPUT);
  pinMode(PIN_HALF_BIAS, INPUT);

  pinMode(LED_RED, OUTPUT);
  digitalWrite(LED_RED, HIGH);
  pinMode(LED_GREEN, OUTPUT);
  digitalWrite(LED_GREEN, HIGH);
  pinMode(LED_BLUE, OUTPUT);
  digitalWrite(LED_BLUE, HIGH);

  // Clamp unused P1 edge pins to Ground (Exclude P1.14 which is D9 /
  // PIN_EXCITATION)
  uint8_t p1_unused[] = {11, 12, 13, 15};
  for (uint8_t i = 0; i < sizeof(p1_unused); i++) {
    NRF_P1->PIN_CNF[p1_unused[i]] =
        (GPIO_PIN_CNF_DIR_Input << GPIO_PIN_CNF_DIR_Pos) |
        (GPIO_PIN_CNF_PULL_Pulldown << GPIO_PIN_CNF_PULL_Pos);
  }
}

// ============================================================================
// 6. BLE SETUP - PASSKEY & BOND ALLOWLIST ENABLED
// ============================================================================
void setupBLE() {

  if (debugEnabled) {
    //Bluefruit.Periph.clearBonds();
    //Serial.print("Bonds cleared. Current count: ");
    //Serial.println(getBondedClientCount());
  }

  Bluefruit.begin();
  Bluefruit.autoConnLed(false);
  Bluefruit.setTxPower(0);
  Bluefruit.setName("XIAO_Logger");

  // 1. Configure Static Passkey & Bonding
  Bluefruit.Security.setPIN(PASSKEY);
  Bluefruit.Security.setMITM(true);
  // Display-only capability forces the phone to show the keyboard prompt for
  // the PIN
  Bluefruit.Security.setIOCaps(true, false, false);
  Bluefruit.Security.setSecuredCallback(secured_callback);

  Bluefruit.Periph.setConnectCallback(connect_callback);
  Bluefruit.Periph.setDisconnectCallback(disconnect_callback);

  loggerService.begin();

  // 2. Require Encrypted + Authenticated (MITM) link to read or notify
  dataChar.setProperties(CHR_PROPS_READ | CHR_PROPS_NOTIFY);
  dataChar.setPermission(SECMODE_ENC_WITH_MITM, SECMODE_NO_ACCESS);
  dataChar.setFixedLen(sizeof(SensorPayload)); // 16 bytes
  dataChar.begin();

  // 3. Fast 30ms advertising interval for reliable 800ms bursts
  Bluefruit.Advertising.clearData();
  Bluefruit.Advertising.setInterval(32, 32); // 20ms interval - power saving
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addName();
}

void connect_callback(uint16_t conn_handle) {
  BLEConnection *conn = Bluefruit.Connection(conn_handle);

  activeConnHandle = conn_handle;
  connectTimestampMs = millis();
  isConnected = true;

  // Give the phone 10 seconds to either re-encrypt with an existing bond or complete PIN pairing
  conn->requestPairing();
}


void secured_callback(uint16_t conn_handle) {
  // Link is now encrypted and authenticated via passkey or existing bond!
  (void)conn_handle;
}

void disconnect_callback(uint16_t conn_handle, uint8_t reason) {

  (void)conn_handle;
  (void)reason;
  isConnected = false;
  activeConnHandle = BLE_CONN_HANDLE_INVALID;
}

uint8_t getBondedClientCount() {
  uint8_t count = 0;
  Adafruit_LittleFS_Namespace::File dir =
      InternalFS.open(BOND_DIR_PRPH, Adafruit_LittleFS_Namespace::FILE_O_READ);
  if (!dir || !dir.isDirectory()) {
    return 0;
  }

  Adafruit_LittleFS_Namespace::File entry = dir.openNextFile();
  while (entry) {
    if (!entry.isDirectory()) {
      count++;
    }
    entry.close();
    entry = dir.openNextFile();
  }
  dir.close();
  return count;
}

// ============================================================================
// 7. BURST NTC THERMISTOR FILTERING, R-DERIVATIVE & VBAT SENSING
// ============================================================================
float lookupTempFloat(uint32_t resistance) {
  if (resistance < 500 || resistance > 100000)
    return -99.99f;
  if (resistance >= R_TABLE[0])
    return (float)(0 - TEMP_OFFSET);
  if (resistance <= R_TABLE[TABLE_SIZE - 1])
    return (float)((TABLE_SIZE - 1) - TEMP_OFFSET);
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
// 18-sample trimmed burst: includes 1 throwaway read after channel switch for
// 18k impedance
uint32_t readBurstAdc(int pin) {
  (void)analogRead(pin); // Dummy read to clear SAADC sample-and-hold capacitor
  delayMicroseconds(200);
  uint32_t sum = 0;
  uint32_t minVal = 65535;
  uint32_t maxVal = 0;
  for (int i = 0; i < 18; i++) {
    uint32_t val = analogRead(pin);
    if (val < minVal)
      minVal = val;
    if (val > maxVal)
      maxVal = val;
    sum += val;
    delay(2);
  }
  return (sum - minVal - maxVal) >> 4;
}
void measureNtcBurst(float &ambTempC, float &dbpTempC) {
  // Keep AR_INTERNAL_3_0 (3.6V range) permanently so we NEVER switch ADC
  // references
  analogReference(AR_INTERNAL_3_0);
  analogReadResolution(12);
  // Power on excitation rail (D9) briefly for measurement
  digitalWrite(PIN_EXCITATION, HIGH);
  delay(3); // Allow RC filter/capacitance on 18k divider lines to fully settle
  uint32_t vMid = readBurstAdc(PIN_HALF_BIAS);
  uint32_t vAmb = readBurstAdc(PIN_AMB);
  uint32_t vDbp = readBurstAdc(PIN_DBP);
  // Immediately shut off excitation rail (0 uA leak during sleep)
  digitalWrite(PIN_EXCITATION, LOW);
  // Derive exact excitation rail ADC count from the 18k/18k midpoint divider
  uint32_t vExcitation = 2 * vMid;
  uint32_t rAmb = (vExcitation > vAmb && vAmb > 10)
                      ? (R_BIAS * vAmb) / (vExcitation - vAmb)
                      : 0;
  uint32_t rDbp = (vExcitation > vDbp && vDbp > 10)
                      ? (R_BIAS * vDbp) / (vExcitation - vDbp)
                      : 0;
  if (debugEnabled) {
    Serial.print("RAW ADC -> vMid: ");
    Serial.print(vMid);
    Serial.print(" | vAmb: ");
    Serial.print(vAmb);
    Serial.print(" (R=");
    Serial.print(rAmb);
    Serial.print(")");
    Serial.print(" | vDbp: ");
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
void updateDbpDerivative(float tempBurstAvgC, uint32_t sampleMs) {
  if (tempBurstAvgC <= -90.0f) {
    resetDerivatives();
    return;
  }
  float tNowMin = sampleMs / 60000.0f;
  // Fill initial 3-point temperature window: [0]=T_{i-1}, [1]=T_i, [2]=T_{i+1}
  if (dbpCount < 3) {
    tHist[dbpCount] = tNowMin;
    dbpHist[dbpCount] = tempBurstAvgC;
    dbpCount++;
    if (dbpCount < 3)
      return; // First R ready after 3 samples (2 minutes)
  } else {
    tHist[0] = tHist[1];
    tHist[1] = tHist[2];
    tHist[2] = tNowMin;
    dbpHist[0] = dbpHist[1];
    dbpHist[1] = dbpHist[2];
    dbpHist[2] = tempBurstAvgC;
  }
  // Central-Difference First Derivative: R_i = (T_{i+1} - T_{i-1}) / (t_{i+1} -
  // t_{i-1})
  float dtTemp = tHist[2] - tHist[0];
  if (dtTemp <= 0.05f)
    return;
  latestR_dev = (dbpHist[2] - dbpHist[0]) / dtTemp;
  rDevValid = true;
}
float readBatteryVoltage() {
  // 1. Enable the voltage divider MOSFET (P0.14 LOW = ON)
  digitalWrite(VBAT_ENABLE, LOW);
  delay(5); // Let filter capacitor & high-impedance 1M/510k divider settle
  // 2. Keep AR_INTERNAL_3_0 (3.6V range) consistent across all ADC reads
  analogReference(AR_INTERNAL_3_0);
  analogReadResolution(12);
  // Throwaway dummy read to clear SAADC sample-and-hold capacitor
  (void)analogRead(PIN_VBAT);
  delayMicroseconds(200);
  // Take 4 samples and average
  uint32_t adcSum = 0;
  for (int i = 0; i < 4; i++) {
    adcSum += analogRead(PIN_VBAT);
    delay(1);
  }
  float avgAdc = adcSum / 4.0f;
  // 3. Immediately turn OFF voltage divider (P0.14 HIGH = OFF, 0 uA leak)
  digitalWrite(VBAT_ENABLE, HIGH);
  // XIAO nRF52840 divider ratio is 1M / (1M + 510k) -> multiplier = 1510 / 510
  // = 2.9608
  return (avgAdc / 4096.0f) * 3.6f * (1510.0f / 510.0f);
}
// ============================================================================
// 8. SETUP & DRIFT-FREE MAIN LOOP
// ============================================================================
void setup() {
  loopTaskHandle = xTaskGetCurrentTaskHandle();
  // Configure D3 (P0.29) with internal pull-up
  pinMode(DEBUG_PIN, INPUT_PULLUP);
  delay(2);
  if (digitalRead(DEBUG_PIN) == LOW) {
    enterDebugMode(true);
  } else {
    NRF_UART0->ENABLE = 0;
    // SAFETY BOOT WINDOW: Flashes Red LED for 20 seconds on startup
    pinMode(LED_RED, OUTPUT);
    for (int i = 0; i < 40; i++) {
      digitalWrite(LED_RED, LOW);
      delay(250);
      digitalWrite(LED_RED, HIGH);
      delay(250);
    }
    armZeroPowerSenseWake();
  }
  // Optimize Power Rails & Peripherals (32.768 kHz LFXO remains active in Low
  // Power)
  NRF_POWER->DCDCEN = 1;
  NRF_POWER->TASKS_LOWPWR = 1;
  sd_power_mode_set(NRF_POWER_MODE_LOWPWR);
  shutdownOnboardFlash();
  disableAllUnusedPins();
  setupBLE();
  // Anchor the drift-free 60-second schedule right before entering loop()
  nextWakeMs = millis();
}
void loop() {
  // Advance target wake timestamp by exactly 60,000 ms
  nextWakeMs += SAMPLE_INTERVAL_MS;
  // Check if debug jumper state changed
  bool jumperGrounded = (digitalRead(DEBUG_PIN) == LOW);
  if ((jumperGrounded || debugWoke) && !debugEnabled) {
    enterDebugMode(false);
    nextWakeMs = millis() + SAMPLE_INTERVAL_MS;
  } else if (!jumperGrounded && debugEnabled) {
    exitDebugMode();
  }
  // 1. Burst-sample dual NTC probes (with D2 half-bias), calculate R_dev, and
  // sample VBAT
  uint32_t sampleTimestampMs = millis();
  SensorPayload payload;
  measureNtcBurst(payload.ambTemp, payload.dbpTemp);
  updateDbpDerivative(payload.dbpTemp, sampleTimestampMs);
  payload.rDev = rDevValid ? latestR_dev : NAN;
  payload.batteryVoltage = readBatteryVoltage();
  if (debugEnabled) {
    Serial.print("[");
    Serial.print(sampleTimestampMs / 1000.0f, 3);
    Serial.print("s] AMB: ");
    Serial.print(payload.ambTemp, 2);
    Serial.print(" C | DBP: ");
    Serial.print(payload.dbpTemp, 2);
    Serial.print(" C | R_dev: ");
    if (rDevValid) {
      Serial.print(payload.rDev, 4);
      Serial.print(" C/min");
    } else {
      Serial.print("WAIT (");
      Serial.print(dbpCount);
      Serial.print("/3)");
    }
    Serial.print(" | VBAT: ");
    Serial.print(payload.batteryVoltage, 3);
    Serial.println(" V");
  }

  // Write 16-byte struct to GATT Characteristic
  dataChar.write(&payload, sizeof(payload));

  // If already connected in Debug Mode, actively push notification to the phone
  if (isConnected && debugEnabled) {
    BLEConnection *conn = Bluefruit.Connection(activeConnHandle);
    if (conn && conn->secured() && dataChar.notifyEnabled(activeConnHandle)) {
      dataChar.notify(&payload, sizeof(payload));
      Serial.println("BLE Notification pushed to phone.");
    }
  }

  // 2. Transmit brief 800ms connection window beacon (only if not already connected)
  if (!isConnected) {
    Bluefruit.Advertising.start(0);
    uint32_t advStart = millis();
    while (!isConnected && (millis() - advStart < 300)) {
      delay(5);
    }
    Bluefruit.Advertising.stop();
  }

  // 3. Connection Handling: Blocking One-Shot (Field) vs. Non-Blocking Live (Debug)
  if (isConnected) {
    if (!debugEnabled) {
      // FIELD MODE: Blocking one-shot snapshot with hard 15s battery-protection cutoff
      while (isConnected) {
        BLEConnection *conn = Bluefruit.Connection(activeConnHandle);
        uint32_t elapsed = millis() - connectTimestampMs;

        if ((conn && !conn->secured() && elapsed > 10000) || (elapsed > 15000)) {
          Bluefruit.disconnect(activeConnHandle);
          break;
        }

        digitalWrite(LED_RED, LOW);
        delay(10);
        digitalWrite(LED_RED, HIGH);
        delay(90);
      }
    } else {
      // DEBUG MODE: Do NOT block loop() — let it sleep 60s and take the next sample
      BLEConnection *conn = Bluefruit.Connection(activeConnHandle);
      if (conn && !conn->secured() && (millis() - connectTimestampMs > 10000)) {
        Bluefruit.disconnect(activeConnHandle);
      }
    }
  }


  // 4. Fire indicator LED flash
  digitalWrite(LED_RED, LOW);
  delay(20);
  digitalWrite(LED_RED, HIGH);
  // 5. Drift-Free System ON Low-Power Sleep until nextWakeMs
  // Sleeps in FreeRTOS tickless idle (0 uA overhead), waking immediately on D3
  // notification
  int32_t sleepDuration = (int32_t)(nextWakeMs - millis());
  if (sleepDuration > 0) {
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS((uint32_t)sleepDuration));
  } else {
    // If a BLE session lasted >60s, fast-forward nextWakeMs to stay aligned
    while ((int32_t)(nextWakeMs - millis()) <= 0) {
      nextWakeMs += SAMPLE_INTERVAL_MS;
    }
  }
}
// End of code v.0.2 revision 09:50 hrs Saturday 28th Nov 2026