#include <Arduino.h>
#include <Adafruit_TinyUSB.h>
#include <Adafruit_SPIFlash.h>
#include <bluefruit.h>
#include <Wire.h>

// Timing Configuration (Exact 60-second cadence locked to 32.768 kHz crystal)
#define SAMPLE_INTERVAL_MS 60000UL

// Debug Jumper Pin: D3 on XIAO nRF52840 is physical pin P0.29
#define DEBUG_PIN      D3  
#define DEBUG_PORT_PIN 29  // P0.29

// Onboard Hardware Profiles
Adafruit_FlashTransport_QSPI flashTransport;

// TMP102 I2C Definitions
#define TMP102_ADDR 0x48  
#define CONFIG_REG  0x01  
#define TEMP_REG    0x00  

// Custom BLE Service and Characteristic definitions
BLEService        loggerService = BLEService(0x1234); 
BLECharacteristic dataChar      = BLECharacteristic(0x5678);
volatile bool     isConnected   = false; 
volatile bool     debugWoke     = false;
bool              debugEnabled  = false;
TaskHandle_t      loopTaskHandle = NULL;
uint32_t          nextWakeMs     = 0;

// 8-byte BLE payload structure (4 bytes Temp + 4 bytes VBAT)
struct __attribute__((packed)) SensorPayload {
  float temperature;
  float batteryVoltage;
};

// Function Prototypes
void shutdownOnboardFlash();
void setupBLE();
void disableAllUnusedPins();
void setTMP102Sleep(bool sleepMode);
float readTMP102Temperature();
float readBatteryVoltage();
void armZeroPowerSenseWake();
void disarmZeroPowerSenseWake();
void enterDebugMode(bool onBoot);
void exitDebugMode();
void connect_callback(uint16_t conn_handle);
void disconnect_callback(uint16_t conn_handle, uint8_t reason);

// Low-level GPIOTE Interrupt Handler for PORT events (0 uA sleep overhead)
extern "C" void GPIOTE_IRQHandler(void) {
  if (NRF_GPIOTE->EVENTS_PORT) {
    NRF_GPIOTE->EVENTS_PORT = 0; // Clear PORT event flag
    
    // Disable SENSE while pin is held LOW to prevent an interrupt storm
    NRF_P0->PIN_CNF[DEBUG_PORT_PIN] &= ~GPIO_PIN_CNF_SENSE_Msk;
    debugWoke = true;

    // Immediately abort the main loop's delay() so it wakes instantaneously
    if (loopTaskHandle != NULL) {
      BaseType_t xHigherPriorityTaskWoken = pdFALSE;
      vTaskNotifyGiveFromISR(loopTaskHandle, &xHigherPriorityTaskWoken);
      portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
  }
}

void armZeroPowerSenseWake() {
  NRF_P0->PIN_CNF[DEBUG_PORT_PIN] = 
      (GPIO_PIN_CNF_DIR_Input       << GPIO_PIN_CNF_DIR_Pos)   |
      (GPIO_PIN_CNF_INPUT_Connect   << GPIO_PIN_CNF_INPUT_Pos) |
      (GPIO_PIN_CNF_PULL_Pullup     << GPIO_PIN_CNF_PULL_Pos)  |
      (GPIO_PIN_CNF_SENSE_Low       << GPIO_PIN_CNF_SENSE_Pos);

  NRF_GPIOTE->EVENTS_PORT = 0;
  NRF_GPIOTE->INTENSET    = GPIOTE_INTENSET_PORT_Msk;

  NVIC_SetPriority(GPIOTE_IRQn, 6);
  NVIC_ClearPendingIRQ(GPIOTE_IRQn);
  NVIC_EnableIRQ(GPIOTE_IRQn);
}

void disarmZeroPowerSenseWake() {
  NRF_GPIOTE->INTENCLR = GPIOTE_INTENCLR_PORT_Msk;
  NRF_P0->PIN_CNF[DEBUG_PORT_PIN] &= ~GPIO_PIN_CNF_SENSE_Msk;
  NRF_GPIOTE->EVENTS_PORT = 0;
}

void connect_callback(uint16_t conn_handle) {
  (void)conn_handle;
  isConnected = true;
}

void disconnect_callback(uint16_t conn_handle, uint8_t reason) {
  (void)conn_handle;
  (void)reason;
  isConnected = false;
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
    digitalWrite(LED_GREEN, LOW);  delay(150);
    digitalWrite(LED_GREEN, HIGH); delay(150);
  }

  if (onBoot) {
    Serial.println("DEBUG MODE ACTIVE (Boot): USB Serial enabled.");
  } else {
    Serial.println("DEBUG MODE ACTIVE (PORT SENSE Instant Wake): USB Serial enabled.");
  }
}

void exitDebugMode() {
  debugEnabled = false;
  Serial.end();
  NRF_UART0->ENABLE = 0; 
  armZeroPowerSenseWake(); 
}

void shutdownOnboardFlash() {
  flashTransport.begin();
  flashTransport.runCommand(0xB9); 
  flashTransport.end();
}

void setupBLE() {
  Bluefruit.begin();
  Bluefruit.autoConnLed(false); 
  Bluefruit.setTxPower(-8);     
  
  Bluefruit.Periph.setConnectCallback(connect_callback);
  Bluefruit.Periph.setDisconnectCallback(disconnect_callback);

  loggerService.begin();
  dataChar.setProperties(CHR_PROPS_READ | CHR_PROPS_NOTIFY);
  dataChar.setPermission(SECMODE_OPEN, SECMODE_OPEN);
  dataChar.setFixedLen(sizeof(SensorPayload)); // 8 bytes (Temp + VBAT)
  dataChar.begin();

  Bluefruit.Advertising.clearData();
  Bluefruit.Advertising.setInterval(48, 48); 
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.setName("XIAO_Logger");
}

void disableAllUnusedPins() {
  // Disable onboard battery voltage divider (P0.14: HIGH = OFF, LOW = ON)
  pinMode(VBAT_ENABLE, OUTPUT);
  digitalWrite(VBAT_ENABLE, HIGH);

  pinMode(LED_RED, OUTPUT);   digitalWrite(LED_RED, HIGH);   
  pinMode(LED_GREEN, OUTPUT); digitalWrite(LED_GREEN, HIGH); 
  pinMode(LED_BLUE, OUTPUT);  digitalWrite(LED_BLUE, HIGH);  

  // Clamp unused P0 edge pins to Ground (Exclude 14 [VBAT_EN], 29 [D3], 31 [VBAT_ADC])
  uint8_t p0_unused[] = {28};
  for(uint8_t i=0; i<sizeof(p0_unused); i++) {
    NRF_P0->PIN_CNF[p0_unused[i]] = (GPIO_PIN_CNF_DIR_Input << GPIO_PIN_CNF_DIR_Pos) |
                                    (GPIO_PIN_CNF_PULL_Pulldown << GPIO_PIN_CNF_PULL_Pos);
  }

  // Clamp unused P1 edge pins to Ground
  uint8_t p1_unused[] = {11, 12, 13, 15};
  for(uint8_t i=0; i<sizeof(p1_unused); i++) {
    NRF_P1->PIN_CNF[p1_unused[i]] = (GPIO_PIN_CNF_DIR_Input << GPIO_PIN_CNF_DIR_Pos) |
                                    (GPIO_PIN_CNF_PULL_Pulldown << GPIO_PIN_CNF_PULL_Pos);
  }
}

float readBatteryVoltage() {
  // 1. Enable the voltage divider MOSFET (P0.14 LOW = ON)
  digitalWrite(VBAT_ENABLE, LOW);
  delay(2); // Let filter capacitor & divider settle

  // 2. Configure 12-bit ADC with 3.6V internal reference
  analogReference(AR_INTERNAL_3_0);
  analogReadResolution(12);

  // Take 4 samples and average to filter switching noise
  uint32_t adcSum = 0;
  for (int i = 0; i < 4; i++) {
    adcSum += analogRead(PIN_VBAT);
  }
  float avgAdc = adcSum / 4.0f;

  // 3. Immediately turn OFF voltage divider (P0.14 HIGH = OFF, 0 uA leak)
  digitalWrite(VBAT_ENABLE, HIGH);

  // XIAO nRF52840 divider ratio is 1M / (1M + 510k) -> multiplier = 1510 / 510 = 2.9608
  float vbat = (avgAdc / 4096.0f) * 3.6f * (1510.0f / 510.0f);
  return vbat;
}

void setTMP102Sleep(bool sleepMode) {
  Wire.beginTransmission(TMP102_ADDR);
  Wire.write(CONFIG_REG);
  Wire.write(sleepMode ? 0x01 : 0x00);
  Wire.write(0x60); 
  Wire.endTransmission();
}

float readTMP102Temperature() {
  Wire.beginTransmission(TMP102_ADDR);
  Wire.write(TEMP_REG);
  Wire.endTransmission();
  
  Wire.requestFrom(TMP102_ADDR, 2);
  if (Wire.available() >= 2) {
    uint8_t msb = Wire.read();
    uint8_t lsb = Wire.read();
    int16_t raw_temp = (msb << 4) | (lsb >> 4);
    if (raw_temp & 0x800) {
      raw_temp |= 0xF000; 
    }
    return raw_temp * 0.0625;
  }
  return -999.0; 
}

void setup() {
  // Capture FreeRTOS task handle for loop() so GPIOTE ISR can abort delay() instantly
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
      digitalWrite(LED_RED, LOW);  delay(250);
      digitalWrite(LED_RED, HIGH); delay(250);
    }
    
    armZeroPowerSenseWake();
  }

  // Optimize Power Rails & Peripherals
  NRF_POWER->DCDCEN = 1;
  NRF_POWER->TASKS_LOWPWR = 1; 
  sd_power_mode_set(NRF_POWER_MODE_LOWPWR); 
     
  shutdownOnboardFlash();
  disableAllUnusedPins();
  setupBLE();

  // Initialize Wire, put sensor to sleep, then clamp lines matching pull-ups
  Wire.begin();
  setTMP102Sleep(true);
  Wire.end();
  
  pinMode(PIN_WIRE_SDA, INPUT_PULLUP);
  pinMode(PIN_WIRE_SCL, INPUT_PULLUP);

  // Anchor the drift-free 60-second schedule right before entering loop()
  nextWakeMs = millis();
}

void loop() {
  // Advance the target wake timestamp by exactly 60,000 ms
  nextWakeMs += SAMPLE_INTERVAL_MS;

  // Check if jumper state changed
  bool jumperGrounded = (digitalRead(DEBUG_PIN) == LOW);
  if ((jumperGrounded || debugWoke) && !debugEnabled) {
    enterDebugMode(false);
    // Re-anchor schedule after the 1.8s debug LED blink sequence
    nextWakeMs = millis() + SAMPLE_INTERVAL_MS;
  } else if (!jumperGrounded && debugEnabled) {
    exitDebugMode();
  }

  // 1. Wake up and sample TMP102 temperature + Battery Voltage
  pinMode(PIN_WIRE_SDA, INPUT); 
  pinMode(PIN_WIRE_SCL, INPUT);
  
  Wire.begin();
  setTMP102Sleep(false); 
  delay(30);             
  
  SensorPayload payload;
  payload.temperature    = readTMP102Temperature();
  payload.batteryVoltage = readBatteryVoltage();
  
  setTMP102Sleep(true);  
  Wire.end();            
  
  pinMode(PIN_WIRE_SDA, INPUT_PULLUP); 
  pinMode(PIN_WIRE_SCL, INPUT_PULLUP);

  if (debugEnabled) {
    Serial.print("[");
    Serial.print(millis() / 1000.0f, 3);
    Serial.print("s] Temp: ");
    Serial.print(payload.temperature, 2);
    Serial.print(" C | VBAT: ");
    Serial.print(payload.batteryVoltage, 3);
    Serial.println(" V");
  }

  // Write 8-byte struct (Temp + VBAT) to GATT Characteristic
  dataChar.write(&payload, sizeof(payload));

  // If a device connects during advertising, stall deep sleep
  if (isConnected) {
    while(isConnected) {
      digitalWrite(LED_RED, LOW);  delay(10);              
      digitalWrite(LED_RED, HIGH); delay(90); 
    }
  }

  // 2. Transmit brief 500ms connection window beacon
  Bluefruit.Advertising.start(0); 
  delay(500); 
  
  // If a central connected right before the 500ms mark, wait for disconnect
  if (isConnected) {
    while(isConnected) {
      digitalWrite(LED_RED, LOW);  delay(10);              
digitalWrite(LED_RED, HIGH); delay(90);
}
}
// 3. Stop advertising cleanly
Bluefruit.Advertising.stop();
// 4. Fire indicator LED flash
digitalWrite(LED_RED, LOW);  delay(20);
digitalWrite(LED_RED, HIGH);
// 5. Drift-Free System ON Low-Power Sleep until nextWakeMs
// Signed subtraction handles the 49.7-day millis() rollover safely.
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