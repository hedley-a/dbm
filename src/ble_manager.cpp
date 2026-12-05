#include <InternalFileSystem.h>
#include <Adafruit_LittleFS.h>
#include "config.h"

static BLEService loggerService        = BLEService(0x1234);
static BLECharacteristic dataChar    = BLECharacteristic(0x5678);
static BLECharacteristic authChar    = BLECharacteristic(0x5679);
static BLECharacteristic controlChar = BLECharacteristic(0x567A);

static char deviceName[20] = "Logger-0000";

static void loadDeviceName() {
  uint16_t shortId = (uint16_t)(NRF_FICR->DEVICEID[0] & 0xFFFF);
  snprintf(deviceName, sizeof(deviceName), "Logger-%04X", shortId);

  InternalFS.begin();
  Adafruit_LittleFS_Namespace::File f = InternalFS.open("/name.txt", Adafruit_LittleFS_Namespace::FILE_O_READ);
  if (f) {
    size_t len = f.readBytes(deviceName, sizeof(deviceName) - 1);
    if (len > 0) {
      deviceName[len] = '\0';
    }
    f.close();
  }
}

static uint8_t getBondedClientCount() {
  uint8_t count = 0;
  Adafruit_LittleFS_Namespace::File dir = InternalFS.open("/adafruit/bond_prph");
  if (dir && dir.isDirectory()) {
    while (Adafruit_LittleFS_Namespace::File entry = dir.openNextFile()) {
      if (!entry.isDirectory()) count++;
      entry.close();
    }
    dir.close();
  }
  return count;
}

static bool isPeerBonded(uint16_t conn_handle) {
  BLEConnection* conn = Bluefruit.Connection(conn_handle);
  if (!conn) return false;
  ble_gap_addr_t peerAddr = conn->getPeerAddr();
  bond_keys_t bkeys;
  return bond_load_keys(BLE_GAP_ROLE_PERIPH, &peerAddr, &bkeys);
}

static void connect_callback(uint16_t conn_handle) {
  if (!dumpEnabled && getBondedClientCount() >= MAX_ALLOWED_CLIENTS) {
    if (!isPeerBonded(conn_handle)) {
      Bluefruit.disconnect(conn_handle);
      return;
    }
  }

  isConnected = true;
  isAuthenticated = false;
  oneMinWarningSent = false;
  activeConnHandle = conn_handle;
  connectTimestampMs = millis();
  sessionTimeoutMs = 30000UL;
  if (loopTaskHandle != NULL) xTaskNotifyGive(loopTaskHandle);
}

static void secured_callback(uint16_t conn_handle) {
  (void)conn_handle;
  if (dumpEnabled) {
    Serial.println("BLE Link Encrypted & Bonded.");
  }
}

static void disconnect_callback(uint16_t conn_handle, uint8_t reason) {
  (void)conn_handle;
  (void)reason;
  isConnected = false;
  isAuthenticated = false;
  activeConnHandle = BLE_CONN_HANDLE_INVALID;
}

static void data_read_authorize_cb(uint16_t conn_hdl, BLECharacteristic* chr, ble_gatts_evt_read_t* req) {
  (void)chr;
  (void)req;
  if (isAuthenticated || dumpEnabled) {
    ble_gatts_rw_authorize_reply_params_t reply = { .type = BLE_GATTS_AUTHORIZE_TYPE_READ };
    reply.params.read.gatt_status = BLE_GATT_STATUS_SUCCESS;
    sd_ble_gatts_rw_authorize_reply(conn_hdl, &reply);
  } else {
    ble_gatts_rw_authorize_reply_params_t reply = { .type = BLE_GATTS_AUTHORIZE_TYPE_READ };
    reply.params.read.gatt_status = BLE_GATT_STATUS_ATTERR_READ_NOT_PERMITTED;
    sd_ble_gatts_rw_authorize_reply(conn_hdl, &reply);
  }
}

static void auth_write_cb(uint16_t conn_hdl, BLECharacteristic* chr, uint8_t* data, uint16_t len) {
  (void)chr;
  if (len == PASSCODE_LEN && memcmp(data, PASSCODE, PASSCODE_LEN) == 0) {
    isAuthenticated = true;
    if (dumpEnabled) {
      BLEConnection* conn = Bluefruit.Connection(conn_hdl);
      if (conn) conn->requestPairing();
    }
  } else {
    Bluefruit.disconnect(conn_hdl);
  }
}

static void control_write_cb(uint16_t conn_hdl, BLECharacteristic* chr, uint8_t* data, uint16_t len) {
  (void)conn_hdl;
  (void)chr;
  if (!isAuthenticated || len < 1) return;

  if (data[0] == CTRL_CMD_EXTEND_5MIN) {
    sessionTimeoutMs += 300000UL;
    oneMinWarningSent = false;
    if (dumpEnabled) {
      Serial.println("BLE Session extended by +5 minutes.");
    }
  } else if (data[0] == CTRL_CMD_SYNC_TIME && len >= 5) {
    uint32_t syncedEpoch;
    memcpy(&syncedEpoch, &data[1], sizeof(uint32_t));
    baseEpochSec = syncedEpoch;
    baseSyncMs   = millis();
    lastDayIndex = baseEpochSec / 86400UL;
    if (dumpEnabled) {
      Serial.print("Wall-clock synced to epoch: ");
      Serial.println(baseEpochSec);
    }
  } else if (data[0] == CTRL_CMD_START_DWNLD && currentState == LoggerState::READ) {
    downloadMode = (len >= 2) ? data[1] : 0; // Default to 0 (all logs)
    bleRequestDownload = true;
    if (loopTaskHandle != NULL) xTaskNotifyGive(loopTaskHandle);
  } else if (data[0] == CTRL_CMD_START_SETUP && currentState == LoggerState::READ) {
    // Copy any setup bytes from &data[1] into a staging buffer here if needed
    bleRequestSetup = true;
    if (loopTaskHandle != NULL) xTaskNotifyGive(loopTaskHandle);
  }
}

void setupBLE() {
  if (dumpEnabled) { Serial.println("BLE 1: config..."); Serial.flush(); }

  Bluefruit.autoConnLed(false);
  Bluefruit.configPrphBandwidth(BANDWIDTH_MAX);
  Bluefruit.configAttrTableSize(1024);

  if (dumpEnabled) { Serial.println("BLE 2: begin..."); Serial.flush(); }
  Bluefruit.begin();
  Bluefruit.setTxPower(0);
  loadDeviceName();
  Bluefruit.setName(deviceName);

  Bluefruit.Periph.setConnectCallback(connect_callback);
  Bluefruit.Periph.setDisconnectCallback(disconnect_callback);
  Bluefruit.Security.setSecuredCallback(secured_callback);

  if (dumpEnabled) { Serial.println("BLE 3: service..."); Serial.flush(); }
  loggerService.begin();

  if (dumpEnabled) { Serial.println("BLE 4: dataChar..."); Serial.flush(); }
  dataChar.setProperties(CHR_PROPS_READ | CHR_PROPS_NOTIFY);
  dataChar.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  dataChar.setFixedLen(sizeof(SensorPayload));
  dataChar.setReadAuthorizeCallback(data_read_authorize_cb);
  dataChar.begin();

  if (dumpEnabled) { Serial.println("BLE 5: authChar & controlChar..."); Serial.flush(); }
  authChar.setProperties(CHR_PROPS_WRITE);
  authChar.setPermission(SECMODE_OPEN, SECMODE_OPEN);
  authChar.setFixedLen(PASSCODE_LEN);
  authChar.setWriteCallback(auth_write_cb);
  authChar.begin();

  controlChar.setProperties(CHR_PROPS_WRITE | CHR_PROPS_NOTIFY);
  controlChar.setPermission(SECMODE_OPEN, SECMODE_OPEN);
  controlChar.setMaxLen(20);
  controlChar.setWriteCallback(control_write_cb);
  controlChar.begin();

  Bluefruit.Advertising.clearData();
  Bluefruit.ScanResponse.clearData();

  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addService(loggerService);
  Bluefruit.ScanResponse.addName();

  Bluefruit.Advertising.restartOnDisconnect(false);
  Bluefruit.Advertising.setInterval(32, 32);
  Bluefruit.Advertising.setFastTimeout(3);
  bleInitialized = true;
}

void updateBlePayloadAndNotify(const SensorPayload &p) {
  dataChar.write(&p, sizeof(p));

  if (isConnected && (isAuthenticated || dumpEnabled)) {
    if (dataChar.notifyEnabled(activeConnHandle)) {
      dataChar.notify(&p, sizeof(p));
      if (dumpEnabled) {
        Serial.println("BLE Notification pushed to phone.");
      }
    }
  }
}

void notifyBleCommandDone() {
  uint8_t doneByte = CTRL_STATUS_CMD_DONE;
  if (isConnected && controlChar.notifyEnabled(activeConnHandle)) {
    controlChar.notify(&doneByte, sizeof(doneByte));
  }
}

void manageBleAdvertisingAndSession() {
  if (!isConnected) {
#ifdef DEBUG
    setLed(BLUE_LED);
#endif
    if (dumpEnabled) {
      if (!Bluefruit.Advertising.isRunning()) {
        lastAdvOk = Bluefruit.Advertising.start(0);
      }
    } else if (bleSkipCycles > 0) {
      bleSkipCycles--;
    } else {
      clearFpuAndPowerDomains();

      registerSnapshot(2, millis());
      lastAdvOk = Bluefruit.Advertising.start(0);
      registerSnapshot(3, millis());

      uint32_t advStart = millis();
      while (!isConnected && ((int32_t)(millis() - advStart) < (int32_t)ADV_BURST_MS)) {
        delay(20);
      }

      registerSnapshot(4, millis());

      if (!isConnected) {
        Bluefruit.Advertising.stop();
      } else {
        nextWakeMs = millis() + CONNECTED_INTERVAL_MS;
      }
      saveSnapshotsToFlash();
    }
    setLed(ALL_OFF);
  } else {
    uint32_t elapsed = millis() - connectTimestampMs;

    if (!isAuthenticated && !dumpEnabled) {
      if (elapsed > AUTH_TIMEOUT_MS) {
        Bluefruit.disconnect(activeConnHandle);
        bleSkipCycles = BLE_COOLDOWN;
      }
    } else if (!dumpEnabled) {
      if (!oneMinWarningSent && sessionTimeoutMs > 60000UL && elapsed >= (sessionTimeoutMs - 60000UL)) {
        uint8_t warnByte = CTRL_STATUS_WARN_1MIN;
        if (controlChar.notifyEnabled(activeConnHandle)) {
          controlChar.notify(&warnByte, sizeof(warnByte));
        }
        oneMinWarningSent = true;
      }

      if (elapsed >= sessionTimeoutMs) {
        Bluefruit.disconnect(activeConnHandle);
        bleSkipCycles = BLE_COOLDOWN;
      }
    }
  }
}
