// ble_manager.cpp
#include "config.h"
#include <Adafruit_LittleFS.h>
#include <InternalFileSystem.h>

// ============================================================================
// BLE GATT SERVICE & CHARACTERISTICS (BLEDfu intentionally omitted = hidden)
// ============================================================================
static BLEService loggerService = BLEService(0x1234);
static BLECharacteristic dataChar =
    BLECharacteristic(0x5678); // Read + Notify (SensorPayload)
static BLECharacteristic authChar =
    BLECharacteristic(0x5679); // Read (8B Nonce) + Write (8B Hash)
static BLECharacteristic controlChar =
    BLECharacteristic(0x567A); // Write + Notify (Opcodes)

static char deviceName[20] = "Logger-0000";
static uint8_t currentNonce[AUTH_NONCE_LEN] = {0};

// ============================================================================
// LRU BOND TRACKER (6-SLOT IRK/BOND EVICTION MANAGER)
// ============================================================================
static constexpr const char *BOND_DIR = "/adafruit/bond_prph";
static constexpr const char *BOND_LRU_FILE = "/bond_lru.bin";
static constexpr uint8_t BOND_NAME_LEN = 24;

struct BondLruTable {
  uint8_t count;
  char names[MAX_ALLOWED_CLIENTS][BOND_NAME_LEN];
};

static BondLruTable lruTable = {0};

static void saveLruTable() {
  InternalFS.begin();
  InternalFS.remove(BOND_LRU_FILE);
  Adafruit_LittleFS_Namespace::File f =
      InternalFS.open(BOND_LRU_FILE, Adafruit_LittleFS_Namespace::FILE_O_WRITE);
  if (f) {
    f.write((uint8_t *)&lruTable, sizeof(lruTable));
    f.close();
  }
}

static void loadLruTable() {
  memset(&lruTable, 0, sizeof(lruTable));
  InternalFS.begin();
  Adafruit_LittleFS_Namespace::File f =
      InternalFS.open(BOND_LRU_FILE, Adafruit_LittleFS_Namespace::FILE_O_READ);
  if (f) {
    f.read((uint8_t *)&lruTable, sizeof(lruTable));
    f.close();
  }
  if (lruTable.count > MAX_ALLOWED_CLIENTS)
    lruTable.count = 0;
}

// Reconciles lruTable against actual files in /adafruit/bond_prph and marks
// newest bond
static void syncAndTouchLatestBond() {
  InternalFS.begin();
  Adafruit_LittleFS_Namespace::File dir = InternalFS.open(BOND_DIR);
  if (!dir || !dir.isDirectory())
    return;

  char diskFiles[MAX_ALLOWED_CLIENTS + 2][BOND_NAME_LEN];
  uint8_t diskCount = 0;

  Adafruit_LittleFS_Namespace::File entry = dir.openNextFile();
  while (entry && diskCount < (MAX_ALLOWED_CLIENTS + 2)) {
    if (!entry.isDirectory()) {
      strncpy(diskFiles[diskCount], entry.name(), BOND_NAME_LEN - 1);
      diskFiles[diskCount][BOND_NAME_LEN - 1] = '\0';
      diskCount++;
    }
    entry.close();
    entry = dir.openNextFile();
  }
  dir.close();

  // 1. Remove any entries from lruTable that no longer exist on disk
  uint8_t validCount = 0;
  for (uint8_t i = 0; i < lruTable.count; i++) {
    bool exists = false;
    for (uint8_t d = 0; d < diskCount; d++) {
      if (strcmp(lruTable.names[i], diskFiles[d]) == 0) {
        exists = true;
        break;
      }
    }
    if (exists && validCount < MAX_ALLOWED_CLIENTS) {
      if (validCount != i) {
        memcpy(lruTable.names[validCount], lruTable.names[i], BOND_NAME_LEN);
      }
      validCount++;
    }
  }
  lruTable.count = validCount;

  // 2. Append any newly created bond file on disk as the Most-Recently-Used
  // (MRU)
  for (uint8_t d = 0; d < diskCount; d++) {
    bool tracked = false;
    for (uint8_t i = 0; i < lruTable.count; i++) {
      if (strcmp(diskFiles[d], lruTable.names[i]) == 0) {
        tracked = true;
        break;
      }
    }
    if (!tracked && lruTable.count < MAX_ALLOWED_CLIENTS) {
      memcpy(lruTable.names[lruTable.count], diskFiles[d], BOND_NAME_LEN);
      lruTable.count++;
    }
  }
  saveLruTable();
}

// Deletes the oldest bond file (index 0) from InternalFS to make room for Phone
// #7
static void evictOldestBondIfFull() {
  syncAndTouchLatestBond();
  if (lruTable.count < MAX_ALLOWED_CLIENTS)
    return;

  char path[48];
  snprintf(path, sizeof(path), "%s/%s", BOND_DIR, lruTable.names[0]);
  InternalFS.remove(path);

  if (sys.dumpEnabled) {
    Serial.printf("Bond table full (6/6) -> Evicted LRU bond: %s\n",
                  lruTable.names[0]);
  }

  for (uint8_t i = 1; i < lruTable.count; i++) {
    memcpy(lruTable.names[i - 1], lruTable.names[i], BOND_NAME_LEN);
  }
  lruTable.count--;
  saveLruTable();
}

// ============================================================================
// DEVICE IDENTITY & CRYPTO CHALLENGE HELPERS
// ============================================================================
static void loadDeviceName() {
  uint16_t shortId = (uint16_t)(NRF_FICR->DEVICEID[0] & 0xFFFF);
  snprintf(deviceName, sizeof(deviceName), "Logger-%04X", shortId);

  InternalFS.begin();
  Adafruit_LittleFS_Namespace::File f =
      InternalFS.open("/name.txt", Adafruit_LittleFS_Namespace::FILE_O_READ);
  if (f) {
    size_t len = f.readBytes(deviceName, sizeof(deviceName) - 1);
    if (len > 0)
      deviceName[len] = '\0';
    f.close();
  }
}

// Generates 8 hardware-RNG bytes via SoftDevice and loads them into authChar
static void generateAndPublishNonce() {
  uint8_t bytesAvailable = 0;
  uint32_t waitStart = millis();

  while (bytesAvailable < AUTH_NONCE_LEN && (millis() - waitStart < 50)) {
    sd_rand_application_bytes_available_get(&bytesAvailable);
  }

  if (bytesAvailable >= AUTH_NONCE_LEN) {
    sd_rand_application_vector_get(currentNonce, AUTH_NONCE_LEN);
  } else {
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
static void computeSha256(const uint8_t *data, size_t len,
                          uint8_t outHash[32]) {
  static constexpr uint32_t K[64] = {
      0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1,
      0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3,
      0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786,
      0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
      0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147,
      0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
      0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
      0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
      0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a,
      0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
      0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};
  auto rotr = [](uint32_t x, uint32_t n) { return (x >> n) | (x << (32 - n)); };

  uint32_t h[8] = {0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
                   0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};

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
      w[i] = ((uint32_t)block[offset + i * 4] << 24) |
             ((uint32_t)block[offset + i * 4 + 1] << 16) |
             ((uint32_t)block[offset + i * 4 + 2] << 8) |
             (uint32_t)block[offset + i * 4 + 3];
    }
    for (int i = 16; i < 64; i++) {
      uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
      uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
      w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }

    uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5],
             g = h[6], hh = h[7];
    for (int i = 0; i < 64; i++) {
      uint32_t S1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
      uint32_t ch = (e & f) ^ ((~e) & g);
      uint32_t temp1 = hh + S1 + ch + K[i] + w[i];
      uint32_t S0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
      uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
      uint32_t temp2 = S0 + maj;
      hh = g;
      g = f;
      f = e;
      e = d + temp1;
      d = c;
      c = b;
      b = a;
      a = temp1 + temp2;
    }
    h[0] += a;
    h[1] += b;
    h[2] += c;
    h[3] += d;
    h[4] += e;
    h[5] += f;
    h[6] += g;
    h[7] += hh;
  }

  for (int i = 0; i < 8; i++) {
    outHash[i * 4] = (uint8_t)(h[i] >> 24);
    outHash[i * 4 + 1] = (uint8_t)(h[i] >> 16);
    outHash[i * 4 + 2] = (uint8_t)(h[i] >> 8);
    outHash[i * 4 + 3] = (uint8_t)(h[i]);
  }
}

static bool verifyChallengeResponse(const uint8_t *clientResp, uint16_t len) {
  if (len != AUTH_RESP_LEN)
    return false;

  uint8_t msg[AUTH_NONCE_LEN + FLEET_SECRET_LEN];
  memcpy(msg, currentNonce, AUTH_NONCE_LEN);
  memcpy(msg + AUTH_NONCE_LEN, FLEET_SECRET, FLEET_SECRET_LEN);

  uint8_t fullHash[32];
  computeSha256(msg, sizeof(msg), fullHash);

  uint8_t diff = 0;
  for (uint8_t i = 0; i < AUTH_RESP_LEN; i++) {
    diff |= (fullHash[i] ^ clientResp[i]);
  }
  return (diff == 0);
}

// ============================================================================
// GATED NORDIC DFU TRIGGER (REBOOTS INTO 0xFE59 BOOTLOADER)
// ============================================================================
static void triggerDfuReset() {
  if (sys.dumpEnabled) {
    Serial.println(
        "DFU Command Received -> Setting GPREGRET=0xB1 & Resetting...");
    Serial.flush();
  }
  // Register 0 = GPREGRET (0xB1 tells Adafruit bootloader to enter BLE OTA DFU)
  // Register 1 = GPREGRET2 (untouched, preserves battery retention state)
  sd_power_gpregret_clr(0, 0xFF);
  sd_power_gpregret_set(0, 0xB1);
  delay(50);
  NVIC_SystemReset();
}

// ============================================================================
// SOFTDEVICE SECURITY, GAP & GATT CALLBACKS

// ============================================================================

/*
static bool pairing_passkey_cb(uint16_t conn_handle, uint8_t const passkey[6], bool match_request) {
  (void)match_request;

  // Reject unbonded pairing attempts immediately if magnet/jumper (D3 == LOW) is not active
  if (!sys.dumpEnabled) {
    Bluefruit.disconnect(conn_handle);
    return false;
  }

  // In Provisioning Mode (D3 == LOW), evict oldest bond if 6 slots are full
  evictOldestBondIfFull();

  if (sys.dumpEnabled) {
    Serial.printf("Provisioning Passkey for new phone: %.6s\n", passkey);
  }
  return true;
}

static void pairing_complete_cb(uint16_t conn_handle, uint8_t auth_status) {
  if (auth_status == BLE_GAP_SEC_STATUS_SUCCESS) {
    syncAndTouchLatestBond();
    if (!sys.dumpEnabled) {
      // Field Mode (D3 == HIGH): Pre-bonded phone matched IRK ->
      // auto-authenticate!
      ble.authenticated = true;
      updateBlePayloadAndNotify(payload);
    }
  } else {
    Bluefruit.disconnect(conn_handle);
  }
}

static void connect_callback(uint16_t conn_handle) {
  ble.connected = true;
  ble.authenticated = false;
  ble.oneMinWarnSent = false;
  ble.connHandle = conn_handle;
  ble.connectMs = millis();
  ble.timeoutMs = LOG_TIMEOUT_MS;
  BLEConnection *conn = Bluefruit.Connection(conn_handle);
  sd_ble_gap_rssi_start(conn_handle, 2, 0);
  // Trigger link encryption/pairing immediately (IRK resolves Phones #1..#6
  // automatically)
  if (conn != nullptr) {
    conn->requestPairing();
  }
  generateAndPublishNonce();
  if (loopTaskHandle != NULL)
    xTaskNotifyGive(loopTaskHandle);
}
    */
static void disconnect_callback(uint16_t conn_handle, uint8_t reason) {
  (void)conn_handle;
  (void)reason;
  ble.connected = false;
  ble.authenticated = false;
  ble.connHandle = BLE_CONN_HANDLE_INVALID;
  memset(currentNonce, 0, AUTH_NONCE_LEN);
  if (loopTaskHandle != NULL)
    xTaskNotifyGive(loopTaskHandle);
}
/*
// Blocks GATT reads of sensor data until authenticated
static void data_read_authorize_cb(uint16_t conn_hdl, BLECharacteristic *chr,
                                   ble_gatts_evt_read_t *req) {
  (void)chr;
  (void)req;
  ble_gatts_rw_authorize_reply_params_t reply = {
      .type = BLE_GATTS_AUTHORIZE_TYPE_READ};
  reply.params.read.gatt_status =
      ble.authenticated ? BLE_GATT_STATUS_SUCCESS
                        : BLE_GATT_STATUS_ATTERR_READ_NOT_PERMITTED;
  sd_ble_gatts_rw_authorize_reply(conn_hdl, &reply);
}
*/
// Verifies 8-byte SHA-256 response written by client during Provisioning Mode
static void auth_write_cb(uint16_t conn_hdl, BLECharacteristic *chr,
                          uint8_t *data, uint16_t len) {
  (void)chr;
  if (verifyChallengeResponse(data, len)) {
    ble.authenticated = true;
    updateBlePayloadAndNotify(payload);
    generateAndPublishNonce();
    if (sys.dumpEnabled)
      Serial.println("BLE Challenge-Response Authenticated.");
  } else {
    if (sys.dumpEnabled)
      Serial.println("BLE Auth Failed -> Disconnecting.");
    Bluefruit.disconnect(conn_hdl);
  }
}
// Handles authenticated control commands from the mobile app
static void control_write_cb(uint16_t conn_hdl, BLECharacteristic *chr,
                             uint8_t *data, uint16_t len) {
  (void)conn_hdl;
  (void)chr;
  if (!ble.authenticated || len < 1)
    return;
  switch (data[0]) {
  case CTRL_CMD_EXTEND_5MIN:
    ble.timeoutMs += 300000UL;
    ble.oneMinWarnSent = false;
    if (sys.dumpEnabled)
      Serial.println("BLE Session extended by +5 minutes.");
    break;
  case CTRL_CMD_SYNC_TIME:
    if (len >= 5) {
      uint32_t syncedEpoch;
      memcpy(&syncedEpoch, &data[1], sizeof(uint32_t));
      baseEpochSec = syncedEpoch;
      baseSyncMs = millis();
      lastDayIndex = baseEpochSec / 86400UL;
      if (sys.dumpEnabled) {
        Serial.print("Wall-clock synced to epoch: ");
        Serial.println(baseEpochSec);
      }
    }
    break;
  case CTRL_CMD_START_DWNLD:
    if (sys.state == LoggerState::READ) {
      sys.downloadMode = (len >= 2) ? data[1] : 0;
      sys.reqDownload = true;
      if (loopTaskHandle != NULL)
        xTaskNotifyGive(loopTaskHandle);
    }
    break;
  case CTRL_CMD_START_SETUP:
    if (sys.state == LoggerState::READ) {
      sys.reqSetup = true;
      if (loopTaskHandle != NULL)
        xTaskNotifyGive(loopTaskHandle);
    }
    break;
  case CTRL_CMD_ENTER_DFU:
    triggerDfuReset();
    break;
  default:
    break;
  }
}
// ============================================================================
// FIXED SECURITY & CONNECTION CALLBACKS (NO SMP COLLISION)
// ============================================================================
static bool pairing_passkey_cb(uint16_t conn_handle, uint8_t const passkey[6], bool match_request) {
  (void)match_request;

  // Reject unbonded pairing attempts immediately if magnet/jumper (D3 == LOW) is not active
  if (!sys.dumpEnabled) {
    Bluefruit.disconnect(conn_handle);
    return false;
  }

  // In Provisioning Mode (D3 == LOW), evict oldest bond if 6 slots are full
  evictOldestBondIfFull();

  if (sys.dumpEnabled) {
    Serial.printf("Provisioning Passkey for new phone: %.6s\n", passkey);
  }
  return true;
}

static void pairing_complete_cb(uint16_t conn_handle, uint8_t auth_status) {
  if (auth_status == BLE_GAP_SEC_STATUS_SUCCESS) {
    syncAndTouchLatestBond();
    if (!sys.dumpEnabled) {
      ble.authenticated = true;
      updateBlePayloadAndNotify(payload);
    }
  } else {
    Bluefruit.disconnect(conn_handle);
  }
}

static void connect_callback(uint16_t conn_handle) {
  ble.connected      = true;
  ble.authenticated  = false;
  ble.oneMinWarnSent = false;
  ble.connHandle     = conn_handle;
  ble.connectMs      = millis();
  ble.timeoutMs      = LOG_TIMEOUT_MS;

  sd_ble_gap_rssi_start(conn_handle, 2, 0);

  // DO NOT call conn->requestPairing() here!
  // Let the bonded phone initiate LL_ENC_REQ when reading dataChar (SECMODE_ENC_WITH_MITM)
  // to avoid SMP collision.

  generateAndPublishNonce();
  if (loopTaskHandle != NULL) xTaskNotifyGive(loopTaskHandle);
}

// Auto-authenticates bonded Field Mode clients as soon as link encryption completes
static void data_read_authorize_cb(uint16_t conn_hdl, BLECharacteristic* chr, ble_gatts_evt_read_t* req) {
  (void)chr;
  (void)req;

  BLEConnection* conn = Bluefruit.Connection(conn_hdl);
  // In Field Mode (D3 == HIGH), if the OS encrypted the link using a stored bond key, auto-authenticate!
  if (!sys.dumpEnabled && conn != nullptr && conn->secured() && !ble.authenticated) {
    ble.authenticated = true;
  }

  ble_gatts_rw_authorize_reply_params_t reply = { .type = BLE_GATTS_AUTHORIZE_TYPE_READ };
  reply.params.read.gatt_status = ble.authenticated
                                    ? BLE_GATT_STATUS_SUCCESS
                                    : BLE_GATT_STATUS_ATTERR_READ_NOT_PERMITTED;
  sd_ble_gatts_rw_authorize_reply(conn_hdl, &reply);
}


// ============================================================================
// PUBLIC BLE API
// ============================================================================
void setupBLE() {
  if (sys.dumpEnabled) {
    Serial.println("BLE 1: config...");
    Serial.flush();
  }
  Bluefruit.autoConnLed(false);
  Bluefruit.configPrphBandwidth(BANDWIDTH_MAX);
  Bluefruit.configAttrTableSize(1024);
  if (sys.dumpEnabled) {
    Serial.println("BLE 2: begin...");
    Serial.flush();
  }
  Bluefruit.begin();
  loadLruTable(); // Load 6-slot LRU bond list from InternalFS (do NOT clear
                  // bonds!)
  Bluefruit.setTxPower(0);
  loadDeviceName();
  Bluefruit.setName(deviceName);
  // Configure LE Secure Connections + MITM Protection
  Bluefruit.Security.setIOCaps(true, false, false); // DisplayOnly
  Bluefruit.Security.setMITM(true);
#ifdef BLE_PAIRING_PIN
  Bluefruit.Security.setPIN(BLE_PAIRING_PIN);
#endif
  Bluefruit.Security.setPairPasskeyCallback(pairing_passkey_cb);
  Bluefruit.Security.setPairCompleteCallback(pairing_complete_cb);
  Bluefruit.Periph.setConnectCallback(connect_callback);
  Bluefruit.Periph.setDisconnectCallback(disconnect_callback);
  if (sys.dumpEnabled) {
    Serial.println("BLE 3: service...");
    Serial.flush();
  }
  loggerService.begin();
  if (sys.dumpEnabled) {
    Serial.println("BLE 4: dataChar...");
    Serial.flush();
  }
  dataChar.setProperties(CHR_PROPS_READ | CHR_PROPS_NOTIFY);
  dataChar.setPermission(SECMODE_ENC_WITH_MITM, SECMODE_NO_ACCESS);
  dataChar.setFixedLen(sizeof(SensorPayload));
  dataChar.setReadAuthorizeCallback(data_read_authorize_cb);
  dataChar.begin();
  if (sys.dumpEnabled) {
    Serial.println("BLE 5: authChar & controlChar...");
    Serial.flush();
  }
  authChar.setProperties(CHR_PROPS_WRITE | CHR_PROPS_READ);
  authChar.setPermission(SECMODE_ENC_WITH_MITM, SECMODE_ENC_WITH_MITM);
  authChar.setFixedLen(AUTH_NONCE_LEN);
  authChar.setWriteCallback(auth_write_cb);
  authChar.begin();
  generateAndPublishNonce();
  controlChar.setProperties(CHR_PROPS_WRITE | CHR_PROPS_NOTIFY);
  controlChar.setPermission(SECMODE_ENC_WITH_MITM, SECMODE_ENC_WITH_MITM);
  controlChar.setMaxLen(64);
  controlChar.setWriteCallback(control_write_cb);
  controlChar.begin();
  // Configure primary advertising packet
  Bluefruit.Advertising.clearData();
  Bluefruit.ScanResponse.clearData();
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addService(loggerService);
  Bluefruit.Advertising.addName();
  Bluefruit.Advertising.restartOnDisconnect(false);
  Bluefruit.Advertising.setFastTimeout(0);
  ble.initialized = true;
}
void updateBlePayloadAndNotify(SensorPayload &p) {
  if (ble.connected) {
    int8_t liveRssi = 0;
    uint8_t chIndex = 0;
    if (sd_ble_gap_rssi_get(ble.connHandle, &liveRssi, &chIndex) ==
        NRF_SUCCESS) {
      p.rssi = liveRssi;
    }
  } else {
    p.rssi = 0;
  }
  p.uptimeSec = millis() / 1000UL;
  p.verMajor = FW_VER_MAJOR;
  p.verMinor = FW_VER_MINOR;
  p.verPatch = FW_VER_PATCH;
  p.packetSeq++;
  dataChar.write(&p, sizeof(p));
  if (ble.connected && ble.authenticated) {
    if (dataChar.notifyEnabled(ble.connHandle)) {
      if (!dataChar.notify(&p, sizeof(p))) {
        p.errorFlags |= (1 << 3);
        if (p.txDropCount < 0xFFFF)
          p.txDropCount++;
      }
    }
  }
}
void notifyBleCommandDone() {
  uint8_t doneByte = CTRL_STATUS_CMD_DONE;
  if (ble.connected && controlChar.notifyEnabled(ble.connHandle)) {
    controlChar.notify(&doneByte, sizeof(doneByte));
  }
}

// ============================================================================
// FIXED TWO-MODE ADVERTISING MANAGER (ZERO DRIFT & TRUE ~3uA SLEEP)
// ============================================================================
void manageBleAdvertisingAndSession() {
  static bool wasProvisioningMode = false;

  // --------------------------------------------------------------------------
  // BRANCH A: DISCONNECTED
  // --------------------------------------------------------------------------
  if (!ble.connected) {
#ifdef DEBUG
    setLed(BLUE_LED);
#endif
  if (!ble.connected) {
    if (sys.dumpEnabled != wasProvisioningMode) {
      if (Bluefruit.Advertising.isRunning()) Bluefruit.Advertising.stop();
      wasProvisioningMode = sys.dumpEnabled;
    }

    if (ble.skipCycles > 0 && !sys.dumpEnabled) {
      ble.skipCycles--;
      return;
    }

    if (!Bluefruit.Advertising.isRunning()) {
      uint16_t advInterval = sys.dumpEnabled ? ADV_INT_PROVISIONING : ADV_INT_FIELD_SLOW;
      Bluefruit.Advertising.setFastTimeout(0); // Never drop or stop advertising
      Bluefruit.Advertising.setInterval(advInterval, advInterval);
      ble.lastAdvOk = Bluefruit.Advertising.start(0);
    }

    
    return;
  }
  setLed(ALL_OFF);
}

  // --------------------------------------------------------------------------
  // BRANCH B: CONNECTED -> Auto-auth check (Field Mode) & Session Timeouts
  // --------------------------------------------------------------------------
  if (!sys.dumpEnabled && !ble.authenticated) {
    BLEConnection* conn = Bluefruit.Connection(ble.connHandle);
    if (conn != nullptr && conn->secured()) {
      ble.authenticated = true;
      updateBlePayloadAndNotify(payload);
    }
  }

  if (sys.dumpEnabled) return; // No timeout while magnet holds D3 == LOW

  uint32_t elapsed = millis() - ble.connectMs;

  if (!ble.authenticated) {
    if (elapsed > AUTH_TIMEOUT_MS) {
      Bluefruit.disconnect(ble.connHandle);
      ble.skipCycles = BLE_COOLDOWN;
    }
    return;
  }

  if (!ble.oneMinWarnSent && ble.timeoutMs > 60000UL && elapsed >= (ble.timeoutMs - 60000UL)) {
    uint8_t warnByte = CTRL_STATUS_WARN_1MIN;
    if (controlChar.notifyEnabled(ble.connHandle)) {
      controlChar.notify(&warnByte, sizeof(warnByte));
    }
    ble.oneMinWarnSent = true;
  }

  if (elapsed >= ble.timeoutMs) {
    Bluefruit.disconnect(ble.connHandle);
    ble.skipCycles = BLE_COOLDOWN;
  }
}

