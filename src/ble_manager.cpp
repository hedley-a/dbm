// ble_manger.cpp
#include <InternalFileSystem.h>
#include <Adafruit_LittleFS.h>
#include "config.h"
#include "storage.h"


//#include "secrets.h"  // Contains BLE passcode & fleet secret key (not in GitHub)

// ============================================================================
// BLE GATT SERVICE & CHARACTERISTICS
// ============================================================================
static BLEService loggerService        = BLEService(0x1234);
static BLECharacteristic dataChar    = BLECharacteristic(0x5678); // Read + Notify (SensorPayload)
static BLECharacteristic authChar    = BLECharacteristic(0x5679); // Read (8B Nonce) + Write (8B Hash)
static BLECharacteristic controlChar = BLECharacteristic(0x567A); // Write + Notify (Opcodes)
static BLECharacteristic logStreamChar = BLECharacteristic(0x567B); // Notify (128B binary page chunks)

static char deviceName[20] = "Logger-0000";
static uint8_t currentNonce[AUTH_NONCE_LEN] = {0};

// ============================================================================
// DEVICE IDENTITY & CRYPTO CHALLENGE HELPERS
// ============================================================================
static void loadDeviceName() {
  uint16_t shortId = (uint16_t)(NRF_FICR->DEVICEID[0] & 0xFFFF);
  snprintf(deviceName, sizeof(deviceName), "Logger-%04X", shortId);

  InternalFS.begin();
  Adafruit_LittleFS_Namespace::File f = InternalFS.open("/name.txt", Adafruit_LittleFS_Namespace::FILE_O_READ);
  if (f) {
    size_t len = f.readBytes(deviceName, sizeof(deviceName) - 1);
    if (len > 0) deviceName[len] = '\0';
    f.close();
  }
}

// Generates 8 hardware-RNG bytes via SoftDevice and loads them into authChar
static void generateAndPublishNonce() {
  uint8_t bytesAvailable = 0;
  uint32_t waitStart = millis();

  // SoftDevice RNG pool refills continuously; wait briefly if pool is momentarily empty
  while (bytesAvailable < AUTH_NONCE_LEN && (millis() - waitStart < 50)) {
    sd_rand_application_bytes_available_get(&bytesAvailable);
  }

  if (bytesAvailable >= AUTH_NONCE_LEN) {
    sd_rand_application_vector_get(currentNonce, AUTH_NONCE_LEN);
  } else {
    // Fallback entropy mix if RNG pool was drained
    uint32_t t = micros() ^ NRF_FICR->DEVICEID[1];
    memcpy(currentNonce, &t, 4);
    t = millis() ^ NRF_FICR->DEVICEID[0];
    memcpy(currentNonce + 4, &t, 4);
  }

  authChar.write(currentNonce, AUTH_NONCE_LEN);
}

// ============================================================================
// STANDALONE SHA-256 (FIPS 180-4) FOR 8-BYTE CHALLENGE-RESPONSE
// ============================================================================
static void computeSha256(const uint8_t* data, size_t len, uint8_t outHash[32]) {
  static constexpr uint32_t K[64] = {
    0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,
    0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
    0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
    0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
    0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,
    0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
    0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,
    0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2
  };
  auto rotr = [](uint32_t x, uint32_t n) { return (x >> n) | (x << (32 - n)); };

  uint32_t h[8] = {
    0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
    0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19
  };

  // Message padding fits easily in 128 bytes (8B nonce + <=64B fleet secret + 9B pad)
  uint8_t block[128] = {0};
  memcpy(block, data, len);
  block[len] = 0x80;
  size_t totalBytes = ((len + 8) / 64 + 1) * 64;
  uint64_t bitLen = (uint64_t)len * 8;
  for (int i = 0; i < 8; i++) {
    block[totalBytes - 1 - i] = (uint8_t)(bitLen >> (i * 8));
  }

  for (size_t offset = 0; offset < totalBytes; offset += 64) {
    uint32_t w[64];
    for (int i = 0; i < 16; i++) {
      w[i] = ((uint32_t)block[offset + i * 4] << 24) | ((uint32_t)block[offset + i * 4 + 1] << 16) |
             ((uint32_t)block[offset + i * 4 + 2] << 8) | (uint32_t)block[offset + i * 4 + 3];
    }
    for (int i = 16; i < 64; i++) {
      uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
      uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
      w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }

    uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
    for (int i = 0; i < 64; i++) {
      uint32_t S1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
      uint32_t ch = (e & f) ^ ((~e) & g);
      uint32_t temp1 = hh + S1 + ch + K[i] + w[i];
      uint32_t S0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
      uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
      uint32_t temp2 = S0 + maj;
      hh = g; g = f; f = e; e = d + temp1;
      d = c; c = b; b = a; a = temp1 + temp2;
    }
    h[0] += a; h[1] += b; h[2] += c; h[3] += d;
    h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
  }

  for (int i = 0; i < 8; i++) {
    outHash[i * 4]     = (uint8_t)(h[i] >> 24);
    outHash[i * 4 + 1] = (uint8_t)(h[i] >> 16);
    outHash[i * 4 + 2] = (uint8_t)(h[i] >> 8);
    outHash[i * 4 + 3] = (uint8_t)(h[i]);
  }
}

// Computes SHA-256(currentNonce || FLEET_SECRET) and compares first 8 bytes
static bool verifyChallengeResponse(const uint8_t* clientResp, uint16_t len) {
  if (len != AUTH_RESP_LEN) return false;

  uint8_t msg[AUTH_NONCE_LEN + FLEET_SECRET_LEN];
  memcpy(msg, currentNonce, AUTH_NONCE_LEN);
  memcpy(msg + AUTH_NONCE_LEN, FLEET_SECRET, FLEET_SECRET_LEN);

  uint8_t fullHash[32];
  computeSha256(msg, sizeof(msg), fullHash);

  // Constant-time comparison of the 8-byte response
  uint8_t diff = 0;
  for (uint8_t i = 0; i < AUTH_RESP_LEN; i++) {
    diff |= (fullHash[i] ^ clientResp[i]);
  }
  return (diff == 0);
}

// ============================================================================
// SOFTDEVICE GAP & GATT CALLBACKS
// ============================================================================
static void connect_callback(uint16_t conn_handle) {
  ble.connected      = true;
  ble.authenticated  = false; // Strict SHA-256 challenge-response required
  ble.oneMinWarnSent = false;
  ble.connHandle     = conn_handle;
  ble.connectMs      = millis();
  ble.timeoutMs      = LOG_TIMEOUT_MS;
  sd_ble_gap_rssi_start(conn_handle, 2, 0); // Update RSSI on >=2 dBm change

  // Publish fresh 8-byte challenge nonce immediately upon connection
  generateAndPublishNonce();

  // Wake main loop immediately out of advertising burst or tickless sleep
  if (loopTaskHandle != NULL) xTaskNotifyGive(loopTaskHandle);
}

static void disconnect_callback(uint16_t conn_handle, uint8_t reason) {
  (void)conn_handle;
  (void)reason;
  ble.connected     = false;
  ble.authenticated = false;
  ble.connHandle    = BLE_CONN_HANDLE_INVALID;
  memset(currentNonce, 0, AUTH_NONCE_LEN);

  if (loopTaskHandle != NULL) xTaskNotifyGive(loopTaskHandle);
}

// Blocks GATT reads of sensor data until challenge-response succeeds
static void data_read_authorize_cb(uint16_t conn_hdl, BLECharacteristic* chr, ble_gatts_evt_read_t* req) {
  (void)chr;
  (void)req;
  ble_gatts_rw_authorize_reply_params_t reply = { .type = BLE_GATTS_AUTHORIZE_TYPE_READ };
  reply.params.read.gatt_status = (ble.authenticated || sys.dumpEnabled)
                                    ? BLE_GATT_STATUS_SUCCESS
                                    : BLE_GATT_STATUS_ATTERR_READ_NOT_PERMITTED;
  sd_ble_gatts_rw_authorize_reply(conn_hdl, &reply);
}
/*
//DEBUG CONNECTION: For testing, we can skip the challenge-response and auto-authenticate on connect. Uncomment the following line to enable this
static void auth_write_cb(uint16_t conn_hdl, BLECharacteristic* chr, uint8_t* data, uint16_t len) {
  (void)conn_hdl; (void)chr; (void)data; (void)len;
  ble.authenticated = true;
}
*/
// Verifies 8-byte SHA-256 response written by client; disconnects on mismatch
static void auth_write_cb(uint16_t conn_hdl, BLECharacteristic* chr, uint8_t* data, uint16_t len) {
  (void)chr;
  if (verifyChallengeResponse(data, len)) {
    ble.authenticated = true;
    updateBlePayloadAndNotify(payload);
    // Rotate nonce immediately after successful auth so it can never be reused
    generateAndPublishNonce();
    if (sys.dumpEnabled) Serial.println("BLE Challenge-Response Authenticated.");
  } else {
    if (sys.dumpEnabled) Serial.println("BLE Auth Failed -> Disconnecting.");
    Bluefruit.disconnect(conn_hdl);
  }
}


// Handles authenticated control commands from the mobile app
static void control_write_cb(uint16_t conn_hdl, BLECharacteristic* chr, uint8_t* data, uint16_t len) {
  (void)conn_hdl;
  (void)chr;
  if (!ble.authenticated || len < 1) return;

  switch (data[0]) {
    case CTRL_CMD_EXTEND_5MIN:
      ble.timeoutMs += 300000UL;
      ble.oneMinWarnSent = false;
      if (sys.dumpEnabled) Serial.println("BLE Session extended by +5 minutes.");
      break;

    case CTRL_CMD_SYNC_TIME:
      if (len >= 5) {
        uint32_t syncedEpoch;
        memcpy(&syncedEpoch, &data[1], sizeof(uint32_t));
        baseEpochSec = syncedEpoch;
        baseSyncMs   = millis();
        lastDayIndex = baseEpochSec / 86400UL;
        if (sys.dumpEnabled) {
          Serial.print("Wall-clock synced to epoch: ");
          Serial.println(baseEpochSec);
        }
      }
      break;

    case CTRL_CMD_START_DWNLD:
      if (sys.state == LoggerState::READ) {
        sys.downloadMode = (len >= 2) ? data[1] : 0; // Default 0 = all logs
        sys.reqDownload  = true;
        if (loopTaskHandle != NULL) xTaskNotifyGive(loopTaskHandle);
      }
      break;

    case CTRL_CMD_START_SETUP:
      if (sys.state == LoggerState::READ) {
        // Copy setup bytes from &data[1] into a staging buffer here if needed
        sys.reqSetup = true;
        if (loopTaskHandle != NULL) xTaskNotifyGive(loopTaskHandle);
      }
      break;

    default:
      break;
  }
}

// ============================================================================
// PUBLIC BLE API
// ============================================================================
// ============================================================================
// PUBLIC BLE API
// ============================================================================
void setupBLE() {
  if (sys.dumpEnabled) { Serial.println("BLE 1: config..."); Serial.flush(); }

  Bluefruit.autoConnLed(false); // Disable automatic blue LED to save current
  Bluefruit.configPrphBandwidth(BANDWIDTH_MAX);
  Bluefruit.configAttrTableSize(1024);

  if (sys.dumpEnabled) { Serial.println("BLE 2: begin..."); Serial.flush(); }
  Bluefruit.begin();
  Bluefruit.Periph.clearBonds();
  Bluefruit.setTxPower(0);
  loadDeviceName();
  Bluefruit.setName(deviceName);

  Bluefruit.Periph.setConnectCallback(connect_callback);
  Bluefruit.Periph.setDisconnectCallback(disconnect_callback);

  if (sys.dumpEnabled) { Serial.println("BLE 3: service..."); Serial.flush(); }
  loggerService.begin();

  if (sys.dumpEnabled) { Serial.println("BLE 4: dataChar..."); Serial.flush(); }
  dataChar.setProperties(CHR_PROPS_READ | CHR_PROPS_NOTIFY);
  dataChar.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  dataChar.setFixedLen(sizeof(SensorPayload));
  dataChar.setReadAuthorizeCallback(data_read_authorize_cb); // Re-enabled!
  dataChar.begin();

  if (sys.dumpEnabled) { Serial.println("BLE 5: authChar & controlChar..."); Serial.flush(); }
  authChar.setProperties(CHR_PROPS_WRITE | CHR_PROPS_READ);
  authChar.setPermission(SECMODE_OPEN, SECMODE_OPEN);
  authChar.setFixedLen(AUTH_NONCE_LEN); // 8 bytes for both Read (nonce) and Write (response)
  authChar.setWriteCallback(auth_write_cb);
  authChar.begin();
  generateAndPublishNonce(); // Pre-load initial 8-byte nonce so characteristic is valid before connect

  controlChar.setProperties(CHR_PROPS_WRITE | CHR_PROPS_NOTIFY);
  controlChar.setPermission(SECMODE_OPEN, SECMODE_OPEN);
  controlChar.setMaxLen(64);
  controlChar.setWriteCallback(control_write_cb);
  controlChar.begin();

  logStreamChar.setProperties(CHR_PROPS_NOTIFY);
  logStreamChar.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  logStreamChar.setMaxLen(128); // Fits safely inside iOS/Bluefy 185-byte MTU
  logStreamChar.begin();

  // Configure primary advertising packet (flags + 16-bit service UUID + device name)
  Bluefruit.Advertising.clearData();
  Bluefruit.ScanResponse.clearData();
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addService(loggerService);
  Bluefruit.Advertising.addName(); // Included directly in primary ADV packet for reliable Web Bluetooth discovery

  Bluefruit.Advertising.restartOnDisconnect(false);
  Bluefruit.Advertising.setInterval(160, 160); // 100ms advertising interval (0.625ms units)
  Bluefruit.Advertising.setFastTimeout(0);     // Stay in fast advertising until explicitly stopped
  ble.initialized = true;
}


void updateBlePayloadAndNotify(SensorPayload &p) {
  if (ble.connected) {
    int8_t liveRssi = 0;
    uint8_t chIndex = 0;
    if (sd_ble_gap_rssi_get(ble.connHandle, &liveRssi, &chIndex) == NRF_SUCCESS) {
      p.rssi = liveRssi;
    }
  } else {
    p.rssi = 0;
  }

  p.uptimeSec = millis() / 1000UL;
  p.verMajor  = FW_VER_MAJOR;
  p.verMinor  = FW_VER_MINOR;
  p.verPatch  = FW_VER_PATCH;
  p.packetSeq++;

  dataChar.write(&p, sizeof(p));

  if (ble.connected && (ble.authenticated || sys.dumpEnabled)) {
    if (dataChar.notifyEnabled(ble.connHandle)) {
      if (!dataChar.notify(&p, sizeof(p))) {
        p.errorFlags |= (1 << 3); // Bit 3 = BLE TX buffer/notify failure
        if (p.txDropCount < 0xFFFF) p.txDropCount++;
      }
    }
  }
}

/*
void notifyBleCommandDone() {
  uint8_t doneByte = CTRL_STATUS_CMD_DONE;
  if (ble.connected && controlChar.notifyEnabled(ble.connHandle)) {
    controlChar.notify(&doneByte, sizeof(doneByte));
  }
}
*/

void manageBleAdvertisingAndSession() {
  // --------------------------------------------------------------------------
  // BRANCH A: DISCONNECTED -> Run continuous (DUMP) or burst (LOG) advertising
  // --------------------------------------------------------------------------
  if (!ble.connected) {
#ifdef DEBUG
    setLed(BLUE_LED);
#endif
    if (sys.dumpEnabled) {
      if (!Bluefruit.Advertising.isRunning()) {
        ble.lastAdvOk = Bluefruit.Advertising.start(0);
      }
    } else if (ble.skipCycles > 0) {
      ble.skipCycles--; // Cooldown period after a session timeout/disconnect
    } else {
      clearFpuAndPowerDomains();

      registerSnapshot(2, millis());
      ulTaskNotifyTake(pdTRUE, 0); // Clear stale task notifications before starting beacon
      ble.lastAdvOk = Bluefruit.Advertising.start(0);
      registerSnapshot(3, millis());

      // Zero-polling sleep: wakes immediately when connect_callback fires or at 750ms
      if (!ble.connected) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(ADV_BURST_MS));
      }

      registerSnapshot(4, millis());

      if (!ble.connected) {
Bluefruit.Advertising.stop();
} else {
nextWakeMs = millis() + CONNECTED_INTERVAL_MS;
}
saveSnapshotsToFlash();
}
setLed(ALL_OFF);
return;
}
// --------------------------------------------------------------------------
// BRANCH B: CONNECTED -> Enforce authentication & session timeouts
// --------------------------------------------------------------------------
if (sys.dumpEnabled) return; // No timeouts while D3 dump switch is closed
uint32_t elapsed = millis() - ble.connectMs;
// 1. Kick unauthenticated clients after AUTH_TIMEOUT_MS
if (!ble.authenticated) {
if (elapsed > AUTH_TIMEOUT_MS) {
Bluefruit.disconnect(ble.connHandle);
ble.skipCycles = BLE_COOLDOWN;
}
return;
}
// 2. Send 1-minute warning notification before session expires
if (!ble.oneMinWarnSent && ble.timeoutMs > 60000UL && elapsed >= (ble.timeoutMs - 60000UL)) {
uint8_t warnByte = CTRL_STATUS_WARN_1MIN;
if (controlChar.notifyEnabled(ble.connHandle)) {
controlChar.notify(&warnByte, sizeof(warnByte));
}
ble.oneMinWarnSent = true;
}
// 3. Disconnect once session timeout expires
if (elapsed >= ble.timeoutMs) {
Bluefruit.disconnect(ble.connHandle);
ble.skipCycles = BLE_COOLDOWN;
}
}

// Sends CTRL_STATUS_CMD_DONE (0x07) + uint32_t currentMinuteIdx (5 bytes) for backward time anchoring
void notifyBleCommandDone() {
  uint8_t doneBuf[5];
  uint32_t upMins = getDeviceUptimeMins();
  doneBuf[0] = CTRL_STATUS_CMD_DONE;
  memcpy(&doneBuf[1], &upMins, sizeof(uint32_t));

  if (ble.connected && controlChar.notifyEnabled(ble.connHandle)) {
    controlChar.notify(doneBuf, sizeof(doneBuf));
  }
}

// Streams stored 256-byte FlashPages in two 128-byte BLE notifications per call
bool streamLogsStep() {
  static uint32_t streamPageIdx = 0;
  static bool streamingActive   = false;

  if (!streamingActive) {
    flushStoragePageNow(); // Commit current partial RAM page so latest readings are included
    streamPageIdx   = 0;
    streamingActive = true;
    ble.timeoutMs  += 60000UL; // Grant extra session headroom during bulk download
  }

  uint32_t totalPages = getStoredPageCount();
  if (streamPageIdx >= totalPages || !ble.connected) {
    streamingActive = false;
    return true; // Transfer complete (or disconnected)
  }

  FlashPage page;
  if (readStoredPage(streamPageIdx, page)) {
    const uint8_t *raw = reinterpret_cast<const uint8_t*>(&page);
    if (logStreamChar.notifyEnabled(ble.connHandle)) {
      // Send 256-byte page as two 128-byte packets (chunk 0 = bytes 0..127, chunk 1 = bytes 128..255)
      if (!logStreamChar.notify(raw, 128)) return false; // TX buffer full -> retry next 50ms tick
      delay(8); // Brief pacing for iOS/Bluefy BLE stack
      if (!logStreamChar.notify(raw + 128, 128)) return false;
    }
  }

  streamPageIdx++;
  if (streamPageIdx >= totalPages) {
    streamingActive = false;
    return true;
  }
  return false;
}