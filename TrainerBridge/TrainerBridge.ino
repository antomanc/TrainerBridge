/**
 * SPDX-License-Identifier: GPL-3.0-only
 *
 * TrainerBridge BLE trainer proxy
 *
 * Real trainer:
 *   Van Rysel / FTMS 0x1826
 *   Indoor Bike Data 0x2AD2
 *   Fitness Machine Control Point 0x2AD9
 *
 * Virtual proxy exposed by ESP32:
 *   1. Fitness Machine Service 0x1826 for Zwift/MyWhoosh/TrainerDay
 *   2. Cycling Power Service 0x1818 for Garmin Power
 *   3. Cycling Speed & Cadence Service 0x1816 for Garmin Speed & Distance
 *
 * Garmin receives:
 *   - Cycling Power Measurement 0x2A63 (Watts)
 *   - Cycling Speed Measurement 0x2A5B (Native Speed & Distance)
 *
 * App receives:
 *   - FTMS Indoor Bike Data 0x2AD2
 *   - FTMS Control Point 0x2AD9
 *
 * Architecture:
 *   - Modular components: FtmsConstants, PowerFilter, CommandQueue, TrainerMatcher, VirtualSpeedModel, StatusLed, Settings
 *   - Physics-based flat-terrain aerodynamic and rolling resistance model
 *   - Standard 1/1024s CSC wheel event timing for Garmin Edge/watches
 *   - Flywheel coasting deceleration for realistic momentum
 *   - Thread-safe FreeRTOS coalescing command queue
 *   - Non-blocking serial CLI
 *   - +9 dBm BLE TX power (brownout detector disabled for weak USB supplies)
 *   - Deterministic Control Point state machine (zero double-indication violations)
 *   - Value-based BLE address handling (zero heap leaks)
 */

#include <Arduino.h>
#include <NimBLEDevice.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
#include "Config.h"
#include "FtmsConstants.h"
#include "PowerFilter.h"
#include "CommandQueue.h"
#include "TrainerMatcher.h"
#include "VirtualSpeedModel.h"
#include "StatusLed.h"
#if BOARD_HAS_RGB_STATUS_LED
#include "RgbStatusLed.h"
#endif
#include "Settings.h"
#include "LongPress.h"
#include <esp_mac.h>

// =====================================================
// LOGGING MACROS
// =====================================================

#if DEBUG_LOG
  #define LOG(x) Serial.print(x)
  #define LOGLN(x) Serial.println(x)
  #define LOGF(...) Serial.printf(__VA_ARGS__)
#else
  #define LOG(x)
  #define LOGLN(x)
  #define LOGF(...)
#endif

// Always-on event log for rare, important events (connections, failures, watchdogs).
// Timestamped so a ride log can be matched against what the rider saw.
#define EVT(fmt, ...) Serial.printf("[%lu] " fmt "\n", (unsigned long)millis(), ##__VA_ARGS__)

// =====================================================
// CONTROL POINT TRANSACTION STATE MACHINE
// =====================================================

enum class CpTxState : uint8_t {
  IDLE,
  WAITING_RESPONSE,
  TIMED_OUT
};

// =====================================================
// GLOBAL MODULES & STATE
// =====================================================

static PowerFilter powerFilter(
  DEFAULT_POWER_SCALE,
  SMOOTH_OUTPUT_POWER,
  POWER_SMOOTHING_SHIFT,
  POWER_STALE_TIMEOUT_MS
);

static CommandQueue commandQueue;
static VirtualSpeedModel virtualSpeedModel;
static StatusLed statusLed;
#if BOARD_HAS_RGB_STATUS_LED
static RgbStatusLed rgbStatusLed;
#endif
static SettingsStore settings;
static LongPress bootButton(BOOT_BUTTON_HOLD_MS);

// Sleep (setting sleep_min). Changed only by loop(); the BLE callbacks read asleep and set
// pedalSeen. Asleep and connected to the trainer = probing whether somebody is pedalling.
static volatile bool asleep = false;
static volatile bool pedalSeen = false;
static unsigned long lastActivityAt = 0;
static unsigned long sleepProbeSince = 0;
static LongPress wakePress(SLEEP_WAKE_PRESS_MS);

// Fixed at boot from settings (changing them needs a reboot: they shape the GATT services).
static bool cfgVirtualSpeed = ENABLE_VIRTUAL_SPEED;
static bool cfgSpeedSensor = ENABLE_CSC_SERVICE;
static char deviceName[24] = "";

// Live setting read under telemetryMux: false = virtual model from power, true = trainer speed/distance.
static bool cfgTrainerSpeed = USE_TRAINER_SPEED;

// Trainer selection. The scan callbacks (NimBLE host task) read the target under
// settingsMux; loop() changes it under the same lock and does NVS writes outside it.
static portMUX_TYPE settingsMux = portMUX_INITIALIZER_UNLOCKED;
static char targetMac[18] = "";
static char targetName[33] = "";

// Automatic mode: strongest FTMS advertiser seen in the current scan. Written only by
// the scan callbacks, reset by loop() before a scan starts.
static bool haveCandidate = false;
static int bestCandidateRssi = -128;
static NimBLEAddress bestCandidateAddress;
static char bestCandidateName[33] = "";
// Set when the trainer being connected was picked automatically: remember it once connected.
static volatile bool learnOnConnect = false;
static char matchedTrainerName[33] = "";

// Real trainer client state
static volatile bool realConnected = false;
static volatile bool doScan = false;
static volatile bool scanning = false;
static volatile bool doConnectReal = false;
static volatile bool proxyReady = false;

static NimBLEAddress realTrainerAddress;
static NimBLEClient *realClient = nullptr;
static NimBLERemoteCharacteristic *realIndoorBikeDataChr = nullptr;
static NimBLERemoteCharacteristic *realControlPointChr = nullptr;

// Virtual server state
static NimBLEServer *proxyServer = nullptr;

// Cycling Power (0x1818)
static NimBLECharacteristic *virtualCpsMeasurementChr = nullptr;
static NimBLECharacteristic *virtualCpsFeatureChr = nullptr;
static NimBLECharacteristic *virtualCpsSensorLocationChr = nullptr;
static NimBLECharacteristic *virtualCpsControlPointChr = nullptr;

// Cycling Speed and Cadence (0x1816) for native Garmin speed & distance
static NimBLECharacteristic *virtualCscMeasurementChr = nullptr;
static NimBLECharacteristic *virtualCscFeatureChr = nullptr;
static NimBLECharacteristic *virtualCscControlPointChr = nullptr;

// Fitness Machine Service (0x1826)
static NimBLECharacteristic *virtualFtmsFeatureChr = nullptr;
static NimBLECharacteristic *virtualIndoorBikeDataChr = nullptr;
static NimBLECharacteristic *virtualSupportedPowerRangeChr = nullptr;
static NimBLECharacteristic *virtualSupportedResistanceRangeChr = nullptr;
static NimBLECharacteristic *virtualControlPointChr = nullptr;
static NimBLECharacteristic *virtualStatusChr = nullptr;

static bool proxyAdvertisingStartedOnce = false;

// Per-characteristic subscriber lists (fixed capacity, zero heap allocations).
// Avoids NimBLECharacteristic::notify(buf, len) sending unsolicited notifications
// to every connected peer regardless of CCCD subscription.
struct SubscriberList {
  static constexpr size_t MAX_SUBS = 4;
  uint16_t handles[MAX_SUBS] = {};
  size_t count = 0;

  void setSubscribed(uint16_t handle, bool subscribed) {
    for (size_t i = 0; i < count; i++) {
      if (handles[i] == handle) {
        if (!subscribed) {
          handles[i] = handles[count - 1];
          count--;
        }
        return;
      }
    }
    if (subscribed && count < MAX_SUBS) {
      handles[count++] = handle;
    }
  }

  void clear() { count = 0; }
};

static portMUX_TYPE subMux = portMUX_INITIALIZER_UNLOCKED;
static SubscriberList cpsSubscribers;
static SubscriberList cscSubscribers;
static SubscriberList ibdSubscribers;
static SubscriberList statusSubscribers;

// Telemetry state shared between NimBLE callbacks and loop() watchdog.
// Touch powerFilter, virtualSpeedModel and ftmsStartedNotified only inside
// telemetryMux, and perform BLE/Serial calls after leaving the critical section.
static portMUX_TYPE telemetryMux = portMUX_INITIALIZER_UNLOCKED;
static bool ftmsStartedNotified = false;

// Added to the wheel revolutions sent over CPS and CSC (modulo 2^32, like the counter
// itself). Set by either wheel control point; written inside telemetryMux.
static volatile uint32_t wheelRevOffset = 0;

// Control Point transaction tracking.
// Shared by loop() and the NimBLE host task: read and transition it only inside
// cpTxMux, and make BLE/Serial calls after leaving the critical section.
static portMUX_TYPE cpTxMux = portMUX_INITIALIZER_UNLOCKED;
static volatile CpTxState cpTxState = CpTxState::IDLE;
static QueuedCommand pendingCp = {};
static unsigned long pendingCpSince = 0;
static bool trainerControlAcquired = false;
static uint16_t ergOwnerHandle = CommandQueue::NO_CONN_HANDLE;
static int16_t activeTargetPower = 0;

// Asynchronous write to the real Control Point (never blocks loop()).
// cpWriteSeq identifies the write in flight; callbacks of older writes are ignored.
static volatile bool cpWriteInFlight = false;
static volatile bool cpWriteFailed = false;
static uint32_t cpWriteSeq = 0;
static unsigned long cpWriteSince = 0;

// Last control command the trainer accepted (target power, simulation or resistance).
// Replayed after a trainer reconnect so the workout continues where it was.
static bool hasLastControl = false;
static QueuedCommand lastControl = {};

// Trainer link health: Indoor Bike Data arrives at ~4 Hz even when idle, so silence
// means the link is broken even if the BLE connection still looks up.
static volatile unsigned long lastTrainerPacketAt = 0;
static bool silenceDisconnectRequested = false;
static unsigned long silenceDisconnectAt = 0;

// Packet counters and diagnostics
static uint32_t packetsFromTrainer = 0;
static uint32_t packetsToGarmin = 0;
static uint32_t packetsToApp = 0;

static unsigned long lastScanAt = 0;

#if DEBUG_LOG
static unsigned long lastDebugAt = 0;
#endif

// Non-blocking serial buffer
static char serialRxBuf[64];
static size_t serialRxLen = 0;

static void processQueuedCommands();

// =====================================================
// UTILITY FUNCTIONS
// =====================================================

static int16_t readS16(const uint8_t *data, size_t index)
{
  return (int16_t)(data[index] | (data[index + 1] << 8));
}

static uint16_t readU16(const uint8_t *data, size_t index)
{
  return (uint16_t)(data[index] | (data[index + 1] << 8));
}

static uint32_t readU24(const uint8_t *data, size_t index)
{
  return (uint32_t)data[index] | ((uint32_t)data[index + 1] << 8) | ((uint32_t)data[index + 2] << 16);
}

static uint32_t readU32(const uint8_t *data, size_t index)
{
  return readU24(data, index) | ((uint32_t)data[index + 3] << 24);
}

static void writeS16(uint8_t *data, size_t index, int16_t value)
{
  data[index] = value & 0xff;
  data[index + 1] = (value >> 8) & 0xff;
}

static void writeU16(uint8_t *data, size_t index, uint16_t value)
{
  data[index] = value & 0xff;
  data[index + 1] = (value >> 8) & 0xff;
}

static void writeU24(uint8_t *data, size_t index, uint32_t value)
{
  data[index] = value & 0xff;
  data[index + 1] = (value >> 8) & 0xff;
  data[index + 2] = (value >> 16) & 0xff;
}

static void writeU32(uint8_t *data, size_t index, uint32_t value)
{
  data[index] = value & 0xff;
  data[index + 1] = (value >> 8) & 0xff;
  data[index + 2] = (value >> 16) & 0xff;
  data[index + 3] = (value >> 24) & 0xff;
}

static void printBytes(const char *label, const uint8_t *data, size_t len)
{
#if DEBUG_LOG
  Serial.print(label);
  Serial.print(": ");

  for (size_t i = 0; i < len; i++)
  {
    if (data[i] < 16) Serial.print("0");
    Serial.print(data[i], HEX);
    Serial.print(" ");
  }

  Serial.println();
#endif
}

// =====================================================
// ADVERTISING MANAGEMENT
// =====================================================

static void startProxyAdvertising()
{
  // Asleep, the trainer link is only a probe: never let clients in.
  if (!proxyReady || asleep) return;

  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();

  if (!adv->isAdvertising())
  {
    static unsigned long lastAdvAttemptAt = 0;
    if (millis() - lastAdvAttemptAt >= 500)
    {
      lastAdvAttemptAt = millis();
      if (adv->start())
      {
        proxyAdvertisingStartedOnce = true;
        EVT("[ADV] Advertising proxy avviato (clients=%d)", proxyServer ? proxyServer->getConnectedCount() : 0);
      }
    }
  }
}

static void stopProxyAdvertising()
{
  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();

  if (adv->isAdvertising())
  {
    adv->stop();
    Serial.println("[ADV] Advertising proxy fermato");
  }
}

// =====================================================
// GATT SERVER NOTIFICATIONS
// =====================================================

static void notifySubscribed(
  NimBLECharacteristic *chr,
  SubscriberList &subs,
  const uint8_t *data,
  size_t len
)
{
  if (chr == nullptr) return;

  chr->setValue(data, len);

  uint16_t targets[SubscriberList::MAX_SUBS];
  size_t targetCount = 0;
  portENTER_CRITICAL(&subMux);
  targetCount = subs.count;
  for (size_t i = 0; i < targetCount; i++)
  {
    targets[i] = subs.handles[i];
  }
  portEXIT_CRITICAL(&subMux);

  for (size_t i = 0; i < targetCount; i++)
  {
    chr->notify(data, len, targets[i]);
  }
}

static uint32_t getAdjustedWheelRevs()
{
  portENTER_CRITICAL(&telemetryMux);
  const uint32_t revs = virtualSpeedModel.getCumulativeRevs() + wheelRevOffset;
  portEXIT_CRITICAL(&telemetryMux);
  return revs;
}

static void notifyGarminCyclingPower(int16_t watts, bool hasCadence)
{
  if (virtualCpsMeasurementChr == nullptr) return;

  uint8_t cp[14];
  uint16_t flags = 0;
  writeS16(cp, 2, watts);
  size_t len = 4;
  if (cfgVirtualSpeed)
  {
    flags |= CPS_MEASUREMENT_FLAG_WHEEL_REV_DATA;
    writeU32(cp, len, getAdjustedWheelRevs());
    writeU16(cp, len + 4, virtualSpeedModel.getLastWheelEventTime2048());
    len += 6;
  }
  if (hasCadence)
  {
    flags |= CPS_MEASUREMENT_FLAG_CRANK_REV_DATA;
    writeU16(cp, len, virtualSpeedModel.getCumulativeCrankRevs());
    writeU16(cp, len + 2, virtualSpeedModel.getLastCrankEventTime1024());
    len += 4;
  }
  writeU16(cp, 0, flags);
  notifySubscribed(virtualCpsMeasurementChr, cpsSubscribers, cp, len);
}

static void notifyGarminCyclingSpeed(bool hasCadence)
{
  if (virtualCscMeasurementChr == nullptr || !cfgSpeedSensor || !cfgVirtualSpeed) return;

  uint8_t csc[11];
  csc[0] = CSC_MEASUREMENT_WHEEL_REV_PRESENT;
  writeU32(csc, 1, getAdjustedWheelRevs());
  writeU16(csc, 5, virtualSpeedModel.getLastWheelEventTime1024());
  if (hasCadence)
  {
    csc[0] |= CSC_MEASUREMENT_CRANK_REV_PRESENT;
    writeU16(csc, 7, virtualSpeedModel.getCumulativeCrankRevs());
    writeU16(csc, 9, virtualSpeedModel.getLastCrankEventTime1024());
  }
  notifySubscribed(virtualCscMeasurementChr, cscSubscribers, csc, hasCadence ? 11 : 7);
}

static void notifyAppIndoorBikeData(int16_t watts, bool hasCadence = false, uint16_t cadence05Rpm = 0)
{
  if (virtualIndoorBikeDataChr == nullptr) return;

  if (cfgVirtualSpeed)
  {
    uint16_t speed001Kmh = (uint16_t)(virtualSpeedModel.getSpeedKmh() * 100.0f + 0.5f);
    uint32_t distM = virtualSpeedModel.getDistanceMeters();

    if (hasCadence)
    {
      uint8_t ftms[11];
      writeU16(ftms, 0, FTMS_IBD_FLAG_INST_CADENCE | FTMS_IBD_FLAG_TOTAL_DISTANCE | FTMS_IBD_FLAG_INST_POWER); // 0x0054
      writeU16(ftms, 2, speed001Kmh);
      writeU16(ftms, 4, cadence05Rpm);
      writeU24(ftms, 6, distM);
      writeS16(ftms, 9, watts);

      notifySubscribed(virtualIndoorBikeDataChr, ibdSubscribers, ftms, sizeof(ftms));
    }
    else
    {
      uint8_t ftms[9];
      writeU16(ftms, 0, FTMS_IBD_FLAG_TOTAL_DISTANCE | FTMS_IBD_FLAG_INST_POWER); // 0x0050: speed present, distance present, power present
      writeU16(ftms, 2, speed001Kmh);
      writeU24(ftms, 4, distM);
      writeS16(ftms, 7, watts);

      notifySubscribed(virtualIndoorBikeDataChr, ibdSubscribers, ftms, sizeof(ftms));
    }
  }
  else
  {
    if (hasCadence)
    {
      uint8_t ftms[6];
      writeU16(ftms, 0, FTMS_IBD_FLAG_MORE_DATA | FTMS_IBD_FLAG_INST_CADENCE | FTMS_IBD_FLAG_INST_POWER); // 0x0045
      writeU16(ftms, 2, cadence05Rpm);
      writeS16(ftms, 4, watts);

      notifySubscribed(virtualIndoorBikeDataChr, ibdSubscribers, ftms, sizeof(ftms));
    }
    else
    {
      uint8_t ftms[4];
      writeU16(ftms, 0, FTMS_IBD_FLAG_MORE_DATA | FTMS_IBD_FLAG_INST_POWER); // 0x0041
      writeS16(ftms, 2, watts);

      notifySubscribed(virtualIndoorBikeDataChr, ibdSubscribers, ftms, sizeof(ftms));
    }
  }

  packetsToApp++;
}

static void notifyBoth(int16_t watts, bool hasCadence = false, uint16_t cadence05Rpm = 0)
{
  notifyGarminCyclingPower(watts, hasCadence);
  notifyGarminCyclingSpeed(hasCadence);
  notifyAppIndoorBikeData(watts, hasCadence, cadence05Rpm);
}

static void notifyFtmsStatusNewPower(int16_t watts)
{
  if (virtualStatusChr == nullptr) return;

  uint8_t status[3];
  status[0] = FTMS_STATUS_TARGET_POWER_CHANGED;
  writeS16(status, 1, watts);

  notifySubscribed(virtualStatusChr, statusSubscribers, status, sizeof(status));
}

static void notifyFtmsStatusStarted()
{
  if (virtualStatusChr == nullptr) return;

  uint8_t status[1] = {FTMS_STATUS_STARTED};
  notifySubscribed(virtualStatusChr, statusSubscribers, status, sizeof(status));
}

static void notifyFtmsStatusStopped()
{
  if (virtualStatusChr == nullptr) return;

  uint8_t status[2] = {FTMS_STATUS_STOPPED, 0x01}; // 0x01 = STOP per Bluetooth SIG FTMS spec
  notifySubscribed(virtualStatusChr, statusSubscribers, status, sizeof(status));
}

static void notifyFtmsStatusIndoorSimulation(const uint8_t *cmd, size_t len)
{
  if (virtualStatusChr == nullptr || len < 7) return;

  uint8_t status[7];
  status[0] = FTMS_STATUS_INDOOR_BIKE_SIM_CHANGED;
  memcpy(&status[1], &cmd[1], 6);

  notifySubscribed(virtualStatusChr, statusSubscribers, status, sizeof(status));
}

static void sendVirtualControlPointResponse(uint8_t requestedOpcode, uint8_t resultCode, uint16_t connHandle = CommandQueue::NO_CONN_HANDLE)
{
  if (virtualControlPointChr == nullptr) return;

  uint8_t resp[3] = {FTMS_CP_OP_RESPONSE_CODE, requestedOpcode, resultCode};

  Serial.printf("[CP RESP] opcode=0x%02X, res=0x%02X, connHandle=%d\n",
    requestedOpcode, resultCode, connHandle);

  virtualControlPointChr->setValue(resp, sizeof(resp));

  // Responses belong to the requesting client only. Commands from the serial CLI or
  // from a client that already left have no recipient, so nothing is indicated.
  if (connHandle == CommandQueue::NO_CONN_HANDLE) return;

  bool indOk = virtualControlPointChr->indicate(resp, sizeof(resp), connHandle);
  Serial.printf("[CP INDICATE] connHandle=%d, ok=%d\n", connHandle, indOk ? 1 : 0);
}

// =====================================================
// WRITE TO REAL CONTROL POINT
// =====================================================

static int realControlPointWriteCallback(
  uint16_t connHandle,
  const struct ble_gatt_error *error,
  struct ble_gatt_attr *attr,
  void *arg
)
{
  const uint32_t seq = (uint32_t)(uintptr_t)arg;
  const uint16_t status = error != nullptr ? error->status : 0;
  bool failed = false;

  portENTER_CRITICAL(&cpTxMux);
  if (seq == cpWriteSeq && cpWriteInFlight)
  {
    cpWriteInFlight = false;
    if (status != 0 && cpTxState == CpTxState::WAITING_RESPONSE)
    {
      cpWriteFailed = true;
      failed = true;
    }
  }
  portEXIT_CRITICAL(&cpTxMux);

  if (failed)
  {
    EVT("[TRAINER] CP write rejected, status=%u", status);
  }
  return 0;
}

// Starts a write to the real Control Point and returns at once. The ATT write
// response is reported to realControlPointWriteCallback on the host task; the
// FTMS result arrives as an indication in realControlPointCallback.
static bool writeRealControlPoint(const uint8_t *data, size_t length)
{
  if (!realConnected || realControlPointChr == nullptr || realClient == nullptr)
  {
    LOGLN("Real Control Point non disponibile");
    return false;
  }

  if (!realControlPointChr->canWrite())
  {
    LOGLN("Real Control Point non scrivibile");
    return false;
  }

  printBytes("Write real CP", data, length);

  uint32_t seq;
  portENTER_CRITICAL(&cpTxMux);
  seq = ++cpWriteSeq;
  cpWriteInFlight = true;
  cpWriteFailed = false;
  cpWriteSince = millis();
  portEXIT_CRITICAL(&cpTxMux);

  int rc = ble_gattc_write_flat(
    realClient->getConnHandle(),
    realControlPointChr->getHandle(),
    data,
    (uint16_t)length,
    realControlPointWriteCallback,
    (void *)(uintptr_t)seq
  );

  if (rc != 0)
  {
    portENTER_CRITICAL(&cpTxMux);
    if (seq == cpWriteSeq)
    {
      cpWriteInFlight = false;
    }
    portEXIT_CRITICAL(&cpTxMux);
    EVT("[TRAINER] CP write failed to start, rc=%d", rc);
    return false;
  }

  return true;
}

// =====================================================
// REAL TRAINER FTMS PARSER
// =====================================================

static bool parseRealIndoorBikeData(
  const uint8_t *pData,
  size_t length,
  int16_t &outPowerW,
  uint16_t *outCadence05Rpm = nullptr,
  bool *outHasCadence = nullptr,
  uint16_t *outSpeed001Kmh = nullptr,
  bool *outHasSpeed = nullptr,
  uint32_t *outDistanceM = nullptr,
  bool *outHasDistance = nullptr
)
{
  if (outHasCadence != nullptr) *outHasCadence = false;
  if (outCadence05Rpm != nullptr) *outCadence05Rpm = 0;
  if (outHasSpeed != nullptr) *outHasSpeed = false;
  if (outSpeed001Kmh != nullptr) *outSpeed001Kmh = 0;
  if (outHasDistance != nullptr) *outHasDistance = false;
  if (outDistanceM != nullptr) *outDistanceM = 0;

  if (length < 2) return false;

  uint16_t flags = readU16(pData, 0);
  size_t index = 2;
  bool powerPresent = false;
  int16_t parsedPowerW = 0;
  bool speedPresent = false;
  uint16_t parsedSpeed001Kmh = 0;
  bool cadencePresent = false;
  uint16_t parsedCadence05Rpm = 0;
  bool distancePresent = false;
  uint32_t parsedDistanceM = 0;

  // More Data bit 0: when clear, Instantaneous Speed is present (uint16)
  if ((flags & FTMS_IBD_FLAG_MORE_DATA) == 0)
  {
    if (index + 2 > length) return false;
    parsedSpeed001Kmh = readU16(pData, index);
    speedPresent = true;
    index += 2;
  }

  // Average Speed
  if (flags & FTMS_IBD_FLAG_AVG_SPEED)
  {
    if (index + 2 > length) return false;
    index += 2;
  }

  // Instantaneous Cadence (0.5 rpm resolution)
  if (flags & FTMS_IBD_FLAG_INST_CADENCE)
  {
    if (index + 2 > length) return false;
    parsedCadence05Rpm = readU16(pData, index);
    cadencePresent = true;
    index += 2;
  }

  // Average Cadence
  if (flags & FTMS_IBD_FLAG_AVG_CADENCE)
  {
    if (index + 2 > length) return false;
    index += 2;
  }

  // Total Distance
  if (flags & FTMS_IBD_FLAG_TOTAL_DISTANCE)
  {
    if (index + 3 > length) return false;
    parsedDistanceM = readU24(pData, index);
    distancePresent = true;
    index += 3;
  }

  // Resistance Level
  if (flags & FTMS_IBD_FLAG_RESISTANCE_LEVEL)
  {
    if (index + 2 > length) return false;
    index += 2;
  }

  // Instantaneous Power
  if (flags & FTMS_IBD_FLAG_INST_POWER)
  {
    if (index + 2 > length) return false;
    parsedPowerW = readS16(pData, index);
    powerPresent = true;
  }

  if (!powerPresent) return false;

  outPowerW = parsedPowerW;
  if (outHasCadence != nullptr) *outHasCadence = cadencePresent;
  if (outCadence05Rpm != nullptr) *outCadence05Rpm = parsedCadence05Rpm;
  if (outHasSpeed != nullptr) *outHasSpeed = speedPresent;
  if (outSpeed001Kmh != nullptr) *outSpeed001Kmh = parsedSpeed001Kmh;
  if (outHasDistance != nullptr) *outHasDistance = distancePresent;
  if (outDistanceM != nullptr) *outDistanceM = parsedDistanceM;
  return true;
}

// =====================================================
// REAL TRAINER CALLBACKS
// =====================================================

static void realIndoorBikeDataCallback(
  NimBLERemoteCharacteristic *chr,
  uint8_t *pData,
  size_t length,
  bool isNotify
)
{
  int16_t rawPower = 0;
  uint16_t cadence05Rpm = 0;
  bool hasCadence = false;
  uint16_t trainerSpeed001Kmh = 0;
  bool hasTrainerSpeed = false;
  uint32_t trainerDistanceM = 0;
  bool hasTrainerDistance = false;
  if (!parseRealIndoorBikeData(
        pData, length, rawPower, &cadence05Rpm, &hasCadence,
        &trainerSpeed001Kmh, &hasTrainerSpeed, &trainerDistanceM, &hasTrainerDistance
      )) return;

  packetsFromTrainer++;
  if (rawPower > 0 || (hasCadence && cadence05Rpm > 0)) pedalSeen = true;

  const unsigned long now = millis();
  lastTrainerPacketAt = now;
  int16_t filteredWatts = 0;
  bool sendStarted = false;

  portENTER_CRITICAL(&telemetryMux);
  filteredWatts = powerFilter.update(rawPower, now);
  if (cfgVirtualSpeed)
  {
    virtualSpeedModel.update(
      filteredWatts,
      now,
      cfgTrainerSpeed && hasTrainerSpeed,
      trainerSpeed001Kmh,
      cfgTrainerSpeed && hasTrainerDistance,
      trainerDistanceM
    );
  }
  if (hasCadence)
  {
    virtualSpeedModel.updateCadence(cadence05Rpm, now);
  }
  if (filteredWatts > 0 && !ftmsStartedNotified)
  {
    ftmsStartedNotified = true;
    sendStarted = true;
  }
  portEXIT_CRITICAL(&telemetryMux);

  if (sendStarted)
  {
    notifyFtmsStatusStarted();
  }

  notifyBoth(filteredWatts, hasCadence, cadence05Rpm);
}

static void realControlPointCallback(
  NimBLERemoteCharacteristic *chr,
  uint8_t *pData,
  size_t length,
  bool isNotify
)
{
  printBytes("Real CP response", pData, length);

  if (length < 3 || pData[0] != FTMS_CP_OP_RESPONSE_CODE) return;

  uint8_t opcode = pData[1];
  uint8_t result = pData[2];

  // Claim the pending transaction if this response belongs to it. Responses with
  // another opcode (e.g. the reply to the Request Control sent at connection time)
  // are ignored.
  QueuedCommand completed;
  bool matches = false;
  bool timedOut = false;
  portENTER_CRITICAL(&cpTxMux);
  if (cpTxState != CpTxState::IDLE && opcode == pendingCp.opcode)
  {
    matches = true;
    timedOut = cpTxState == CpTxState::TIMED_OUT;
    completed = pendingCp;
    cpTxState = CpTxState::IDLE;
    if (opcode == FTMS_CP_OP_REQUEST_CONTROL)
    {
      trainerControlAcquired = result == FTMS_CP_RES_SUCCESS;
    }
    else if (result == FTMS_CP_RES_CONTROL_NOT_PERMITTED)
    {
      trainerControlAcquired = false;
    }
  }
  portEXIT_CRITICAL(&cpTxMux);

  if (!matches)
  {
    LOGLN("Unsolicited real CP response ignored");
    return;
  }

  // If the command already timed out, do not send a duplicate indication to app
  if (timedOut)
  {
    LOGLN("Late real CP indication dropped after timeout");
    return;
  }

  // If the trainer lost control ownership (e.g. after a reset or internal timeout),
  // automatically re-acquire control and retry the command from loop() before failing the app.
  if (result == FTMS_CP_RES_CONTROL_NOT_PERMITTED &&
      opcode != FTMS_CP_OP_REQUEST_CONTROL &&
      completed.retriesLeft > 0)
  {
    completed.retriesLeft--;
    QueuedCommand reqCtrl = {};
    reqCtrl.opcode = FTMS_CP_OP_REQUEST_CONTROL;
    reqCtrl.len = 1;
    reqCtrl.data[0] = FTMS_CP_OP_REQUEST_CONTROL;
    reqCtrl.connHandle = CommandQueue::NO_CONN_HANDLE;
    reqCtrl.retriesLeft = CP_MAX_RETRIES;

    // Push the original command first, then Request Control ahead of it.
    if (commandQueue.pushFront(completed))
    {
      commandQueue.pushFront(reqCtrl);
      LOGLN("Control not permitted: queued Request Control + retry");
      return;
    }
  }

  // Forward the real trainer's confirmation only to the client that sent the command
  if (virtualControlPointChr != nullptr)
  {
    Serial.printf("[REAL CP RESP] opcode=0x%02X, res=0x%02X, targetConnHandle=%d\n",
      opcode, result, completed.connHandle);

    virtualControlPointChr->setValue(pData, length);
    if (completed.connHandle != CommandQueue::NO_CONN_HANDLE)
    {
      virtualControlPointChr->indicate(pData, length, completed.connHandle);
    }
  }

  // Emit status notifications ONLY after real trainer confirms success
  if (result != FTMS_CP_RES_SUCCESS)
  {
    EVT("[TRAINER] CP opcode=0x%02X refused by trainer, res=0x%02X", opcode, result);
  }

  if (result == FTMS_CP_RES_SUCCESS)
  {
    if (opcode == FTMS_CP_OP_SET_TARGET_POWER ||
        opcode == FTMS_CP_OP_SET_INDOOR_BIKE_SIM ||
        opcode == FTMS_CP_OP_SET_TARGET_RESISTANCE)
    {
      lastControl = completed;
      lastControl.connHandle = CommandQueue::NO_CONN_HANDLE;
      lastControl.retriesLeft = CP_MAX_RETRIES;
      hasLastControl = true;
    }
    else if (opcode == FTMS_CP_OP_STOP_PAUSE)
    {
      hasLastControl = false;
    }

    if (opcode == FTMS_CP_OP_SET_TARGET_POWER)
    {
      activeTargetPower = completed.targetValue;
      notifyFtmsStatusNewPower(activeTargetPower);
    }
    else if (opcode == FTMS_CP_OP_SET_INDOOR_BIKE_SIM && completed.len >= 7)
    {
      notifyFtmsStatusIndoorSimulation(completed.data, completed.len);
    }
    else if (opcode == FTMS_CP_OP_START_RESUME ||
             (opcode == FTMS_CP_OP_REQUEST_CONTROL &&
              completed.connHandle != CommandQueue::NO_CONN_HANDLE))
    {
      notifyFtmsStatusStarted();
    }
    else if (opcode == FTMS_CP_OP_STOP_PAUSE)
    {
      notifyFtmsStatusStopped();
    }
  }
}

// =====================================================
// VIRTUAL CONTROL POINT CALLBACK
// =====================================================

class VirtualControlPointCallbacks : public NimBLECharacteristicCallbacks
{
  void onWrite(NimBLECharacteristic *chr, NimBLEConnInfo &connInfo) override
  {
    std::string value = chr->getValue();

    if (value.length() < 1)
    {
      return;
    }

    const uint8_t *cmd = (const uint8_t *)value.data();
    size_t len = value.length();
    uint8_t opcode = cmd[0];

    uint16_t clientConnHandle = connInfo.getConnHandle();

    Serial.printf("[CP WRITE] connHandle=%d, opcode=0x%02X, len=%d\n",
      clientConnHandle, opcode, (int)len);

    if (len > CommandQueue::MAX_PAYLOAD_LEN)
    {
      sendVirtualControlPointResponse(opcode, FTMS_CP_RES_INVALID_PARAMETER, clientConnHandle);
      return;
    }

    if (!realConnected || realControlPointChr == nullptr)
    {
      sendVirtualControlPointResponse(opcode, FTMS_CP_RES_OPERATION_FAILED, clientConnHandle);
      return;
    }

    // Immediate handling of control and state transitions to prevent multi-master timeouts
    if (opcode == FTMS_CP_OP_REQUEST_CONTROL)
    {
      portENTER_CRITICAL(&cpTxMux);
      bool controlAcquired = trainerControlAcquired;
      portEXIT_CRITICAL(&cpTxMux);

      if (controlAcquired)
      {
        sendVirtualControlPointResponse(opcode, FTMS_CP_RES_SUCCESS, clientConnHandle);
        notifyFtmsStatusStarted();
      }
      else
      {
        uint8_t retries = CP_MAX_RETRIES;
        if (!commandQueue.push(cmd, len, opcode, 0, clientConnHandle, retries))
        {
          sendVirtualControlPointResponse(opcode, FTMS_CP_RES_OPERATION_FAILED, clientConnHandle);
        }
        else
        {
          EVT("[CP] Forwarding Request Control from connHandle=%d to trainer", clientConnHandle);
        }
      }
      return;
    }

    if (opcode == FTMS_CP_OP_START_RESUME)
    {
      sendVirtualControlPointResponse(opcode, FTMS_CP_RES_SUCCESS, clientConnHandle);
      notifyFtmsStatusStarted();
      // Also start the real trainer, from loop() (writing here would block the host task).
      // It has no originating client: the app already has its response.
      commandQueue.push(cmd, len, opcode);
      return;
    }

    if (opcode == FTMS_CP_OP_RESET)
    {
      portENTER_CRITICAL(&cpTxMux);
      if (ergOwnerHandle == clientConnHandle)
      {
        ergOwnerHandle = CommandQueue::NO_CONN_HANDLE;
      }
      portEXIT_CRITICAL(&cpTxMux);

      sendVirtualControlPointResponse(opcode, FTMS_CP_RES_SUCCESS, clientConnHandle);
      if (virtualStatusChr != nullptr)
      {
        uint8_t st[1] = {FTMS_STATUS_RESET};
        notifySubscribed(virtualStatusChr, statusSubscribers, st, sizeof(st));
      }
      return;
    }

    // Protect an active ERG session (e.g. MyWhoosh) from conflicting control writes
    // sent by a second client (e.g. Garmin paired as Smart Trainer). Answer the other
    // client with SUCCESS locally so it stays connected without overwriting the trainer.
    bool blockedByErgOwner = false;
    portENTER_CRITICAL(&cpTxMux);
    if (opcode == FTMS_CP_OP_SET_TARGET_POWER)
    {
      // The client that most recently set a target power owns ERG: an app running a
      // workout can never be locked out by another client that spoke first.
      ergOwnerHandle = clientConnHandle;
    }
    else if (opcode == FTMS_CP_OP_SET_INDOOR_BIKE_SIM ||
             opcode == FTMS_CP_OP_SET_TARGET_RESISTANCE ||
             opcode == FTMS_CP_OP_STOP_PAUSE)
    {
      if (ergOwnerHandle == clientConnHandle)
      {
        ergOwnerHandle = CommandQueue::NO_CONN_HANDLE;
      }
      else if (ergOwnerHandle != CommandQueue::NO_CONN_HANDLE)
      {
        blockedByErgOwner = true;
      }
    }
    portEXIT_CRITICAL(&cpTxMux);

    if (blockedByErgOwner)
    {
      EVT("[CP IGNORED] connHandle=%d blocked by ergOwner=%d, opcode=0x%02X",
        clientConnHandle, ergOwnerHandle, opcode);
      sendVirtualControlPointResponse(opcode, FTMS_CP_RES_SUCCESS, clientConnHandle);
      return;
    }

    int16_t targetVal = 0;
    if (opcode == FTMS_CP_OP_SET_TARGET_POWER && len >= 3)
    {
      targetVal = readS16(cmd, 1);
    }

    uint8_t retries = (opcode == FTMS_CP_OP_SET_TARGET_POWER ||
                       opcode == FTMS_CP_OP_SET_INDOOR_BIKE_SIM ||
                       opcode == FTMS_CP_OP_SET_TARGET_RESISTANCE)
                      ? CP_MAX_RETRIES : 0;

    // Push into thread-safe coalescing command queue
    if (!commandQueue.push(cmd, len, opcode, targetVal, clientConnHandle, retries))
    {
      // Queue is full and could not coalesce
      sendVirtualControlPointResponse(opcode, FTMS_CP_RES_OPERATION_FAILED, clientConnHandle);
    }
  }

  void onSubscribe(NimBLECharacteristic *chr, NimBLEConnInfo &connInfo, uint16_t subValue) override
  {
    Serial.printf("[CP SUBSCRIBE] connHandle=%d, subValue=%d\n",
      connInfo.getConnHandle(), subValue);
  }

  void onStatus(NimBLECharacteristic *chr, NimBLEConnInfo &connInfo, int code) override
  {
    Serial.printf("[CP IND STATUS] connHandle=%d, code=%d\n",
      connInfo.getConnHandle(), code);
  }
};

static VirtualControlPointCallbacks virtualControlPointCallbacks;

// =====================================================
// WHEEL CONTROL POINT CALLBACK (CPS 0x2A66, CSC 0x2A55)
// =====================================================

// Garmin watches may ignore the wheel data of a power sensor without 0x2A66.
// Only Set Cumulative Value (wheel revolutions) is supported. Nothing reaches the trainer.
class WheelControlPointCallbacks : public NimBLECharacteristicCallbacks
{
  void onWrite(NimBLECharacteristic *chr, NimBLEConnInfo &connInfo) override
  {
    const std::string value = chr->getValue();
    if (value.empty()) return;

    const uint8_t *cmd = (const uint8_t *)value.data();
    uint8_t result = WHEEL_CP_RES_SUCCESS;

    if (cmd[0] != WHEEL_CP_OP_SET_CUMULATIVE_VALUE)
    {
      result = WHEEL_CP_RES_OP_CODE_NOT_SUPPORTED;
    }
    else if (value.length() != 5)
    {
      result = WHEEL_CP_RES_INVALID_PARAMETER;
    }
    else
    {
      const uint32_t wanted = readU32(cmd, 1);
      portENTER_CRITICAL(&telemetryMux);
      wheelRevOffset = wanted - virtualSpeedModel.getCumulativeRevs();
      portEXIT_CRITICAL(&telemetryMux);
    }

    // The response belongs to the requesting client only
    const uint8_t responseCode = chr == virtualCscControlPointChr
                                 ? CSC_CP_OP_RESPONSE_CODE : CPS_CP_OP_RESPONSE_CODE;
    uint8_t resp[3] = {responseCode, cmd[0], result};
    bool indOk = chr->indicate(resp, sizeof(resp), connInfo.getConnHandle());
    Serial.printf("[WHEEL CP] connHandle=%d, opcode=0x%02X, res=0x%02X, ok=%d\n",
      connInfo.getConnHandle(), cmd[0], result, indOk ? 1 : 0);
  }
};

static WheelControlPointCallbacks wheelControlPointCallbacks;

// =====================================================
// GENERIC CALLBACKS
// =====================================================

class GenericCharacteristicCallbacks : public NimBLECharacteristicCallbacks
{
  void onSubscribe(NimBLECharacteristic *chr, NimBLEConnInfo &connInfo, uint16_t subValue) override
  {
    uint16_t handle = connInfo.getConnHandle();
    bool subscribed = subValue != 0;

    portENTER_CRITICAL(&subMux);
    if (chr == virtualCpsMeasurementChr)
    {
      cpsSubscribers.setSubscribed(handle, subscribed);
    }
    else if (chr == virtualCscMeasurementChr)
    {
      cscSubscribers.setSubscribed(handle, subscribed);
    }
    else if (chr == virtualIndoorBikeDataChr)
    {
      ibdSubscribers.setSubscribed(handle, subscribed);
    }
    else if (chr == virtualStatusChr)
    {
      statusSubscribers.setSubscribed(handle, subscribed);
    }
    portEXIT_CRITICAL(&subMux);

    Serial.printf("[SUBSCRIBE] chr=%s, connHandle=%d, val=%d\n",
      chr->getUUID().toString().c_str(), handle, subValue);
  }
};

static GenericCharacteristicCallbacks genericCallbacks;

// =====================================================
// SERVER CALLBACKS
// =====================================================

class ProxyServerCallbacks : public NimBLEServerCallbacks
{
  void onConnect(NimBLEServer *server, NimBLEConnInfo &connInfo) override
  {
    EVT("[BLE] Connect: connHandle=%d, addr=%s, total=%d, interval=%u (x1.25ms), latency=%u, timeout=%u (x10ms)",
      connInfo.getConnHandle(),
      connInfo.getAddress().toString().c_str(),
      server->getConnectedCount(),
      connInfo.getConnInterval(),
      connInfo.getConnLatency(),
      connInfo.getConnTimeout());
  }

  void onDisconnect(NimBLEServer *server, NimBLEConnInfo &connInfo, int reason) override
  {
    uint16_t handle = connInfo.getConnHandle();
    EVT("[BLE] Disconnect: connHandle=%d, addr=%s, reason=0x%04X, remaining=%d",
      handle,
      connInfo.getAddress().toString().c_str(),
      reason,
      server->getConnectedCount());

    portENTER_CRITICAL(&subMux);
    cpsSubscribers.setSubscribed(handle, false);
    cscSubscribers.setSubscribed(handle, false);
    ibdSubscribers.setSubscribed(handle, false);
    statusSubscribers.setSubscribed(handle, false);
    portEXIT_CRITICAL(&subMux);

    portENTER_CRITICAL(&cpTxMux);
    if (pendingCp.connHandle == handle)
    {
      pendingCp.connHandle = CommandQueue::NO_CONN_HANDLE;
    }
    if (ergOwnerHandle == handle)
    {
      ergOwnerHandle = CommandQueue::NO_CONN_HANDLE;
    }
    portEXIT_CRITICAL(&cpTxMux);
  }

  void onMTUChange(uint16_t MTU, NimBLEConnInfo &connInfo) override
  {
    LOG("Proxy MTU changed: ");
    LOGLN(MTU);
  }
};

static ProxyServerCallbacks proxyServerCallbacks;

// =====================================================
// REAL CLIENT CALLBACKS
// =====================================================

class RealClientCallbacks : public NimBLEClientCallbacks
{
  void onConnect(NimBLEClient *client) override
  {
    LOGLN("Connesso al trainer reale");
  }

  void onDisconnect(NimBLEClient *client, int reason) override
  {
    EVT("[TRAINER] Disconnected, reason=0x%04X, packets=%lu", reason, (unsigned long)packetsFromTrainer);

    realConnected = false;
    silenceDisconnectRequested = false;
    proxyReady = false;

    realIndoorBikeDataChr = nullptr;
    realControlPointChr = nullptr;

    // Fail the in-flight and queued commands so apps do not wait for their own timeout
    portENTER_CRITICAL(&cpTxMux);
    bool wasWaiting = cpTxState == CpTxState::WAITING_RESPONSE;
    QueuedCommand inFlight = pendingCp;
    cpTxState = CpTxState::IDLE;
    pendingCp.connHandle = CommandQueue::NO_CONN_HANDLE;
    trainerControlAcquired = false;
    cpWriteInFlight = false;
    cpWriteFailed = false;
    cpWriteSeq++; // Ignore the write callback of the dead connection.
    portEXIT_CRITICAL(&cpTxMux);

    if (wasWaiting)
    {
      sendVirtualControlPointResponse(inFlight.opcode, FTMS_CP_RES_OPERATION_FAILED, inFlight.connHandle);
    }

    QueuedCommand dropped;
    while (commandQueue.pop(dropped))
    {
      sendVirtualControlPointResponse(dropped.opcode, FTMS_CP_RES_OPERATION_FAILED, dropped.connHandle);
    }

    portENTER_CRITICAL(&telemetryMux);
    powerFilter.reset();
    virtualSpeedModel.stop(millis());
    bool sendStopped = ftmsStartedNotified;
    ftmsStartedNotified = false;
    portEXIT_CRITICAL(&telemetryMux);

    if (sendStopped)
    {
      notifyFtmsStatusStopped();
    }

    // Notify connected clients with 0 W so Garmin and Zwift do not freeze on old power
    notifyBoth(0);

    stopProxyAdvertising();

    // Reconnect quickly: riders are mid-workout.
    doScan = true;
    lastScanAt = millis() + (asleep ? SLEEP_PROBE_GAP_MS : RECONNECT_SCAN_DELAY_MS);
  }

  void onMTUChange(NimBLEClient *client, uint16_t MTU) override
  {
    LOG("Real trainer MTU changed: ");
    LOGLN(MTU);
  }

  bool onConnParamsUpdateRequest(NimBLEClient *client, const ble_gap_upd_params *params) override
  {
    return true;
  }
};

static RealClientCallbacks realClientCallbacks;

// =====================================================
// CONNECT TO REAL TRAINER
// =====================================================

static bool connectToRealTrainer()
{
  LOGLN("Connessione al trainer reale...");

  if (realClient == nullptr)
  {
    realClient = NimBLEDevice::createClient();
  }

  if (realClient == nullptr)
  {
    LOGLN("Impossibile creare realClient");
    return false;
  }

  realClient->setClientCallbacks(&realClientCallbacks, false);
  realClient->setConnectionParams(
    CONN_INTERVAL_MIN,
    CONN_INTERVAL_MAX,
    CONN_LATENCY,
    CONN_TIMEOUT
  );
  realClient->setConnectTimeout(10000);

  // Connect using value-stored address (zero dynamic heap allocation)
  if (!realClient->connect(realTrainerAddress))
  {
    LOGLN("Connessione al trainer reale fallita");

    NimBLEDevice::deleteClient(realClient);
    realClient = nullptr;

    return false;
  }

  NimBLERemoteService *ftmsService = realClient->getService(UUID_FTMS_SERVICE);

  if (ftmsService == nullptr)
  {
    LOGLN("Service FTMS 0x1826 non trovato sul trainer reale");

    realClient->disconnect();
    NimBLEDevice::deleteClient(realClient);
    realClient = nullptr;

    return false;
  }

  LOGLN("Service FTMS reale trovato");

  realIndoorBikeDataChr = ftmsService->getCharacteristic(UUID_INDOOR_BIKE_DATA);

  if (realIndoorBikeDataChr == nullptr)
  {
    LOGLN("Indoor Bike Data 0x2AD2 non trovato sul trainer reale");

    realClient->disconnect();
    NimBLEDevice::deleteClient(realClient);
    realClient = nullptr;

    return false;
  }

  if (!realIndoorBikeDataChr->canNotify())
  {
    LOGLN("Indoor Bike Data reale non supporta notify");

    realClient->disconnect();
    NimBLEDevice::deleteClient(realClient);
    realClient = nullptr;

    return false;
  }

  if (!realIndoorBikeDataChr->subscribe(true, realIndoorBikeDataCallback))
  {
    LOGLN("Subscribe Indoor Bike Data reale fallita");

    realClient->disconnect();
    NimBLEDevice::deleteClient(realClient);
    realClient = nullptr;

    return false;
  }

  LOGLN("Subscribe Indoor Bike Data reale OK");

  realControlPointChr = ftmsService->getCharacteristic(UUID_FTMS_CONTROL_POINT);

  if (realControlPointChr == nullptr)
  {
    LOGLN("Control Point reale 0x2AD9 non trovato");
  }
  else
  {
    LOG("Real CP canWrite=");
    LOGLN(realControlPointChr->canWrite() ? "true" : "false");

    LOG("Real CP canIndicate=");
    LOGLN(realControlPointChr->canIndicate() ? "true" : "false");

    LOG("Real CP canNotify=");
    LOGLN(realControlPointChr->canNotify() ? "true" : "false");

    if (realControlPointChr->canIndicate())
    {
      if (realControlPointChr->subscribe(false, realControlPointCallback))
      {
        LOGLN("Subscribe Real Control Point indications OK");
      }
      else
      {
        LOGLN("Subscribe Real Control Point indications FAILED");
      }
    }
    else if (realControlPointChr->canNotify())
    {
      if (realControlPointChr->subscribe(true, realControlPointCallback))
      {
        LOGLN("Subscribe Real Control Point notifications OK");
      }
      else
      {
        LOGLN("Subscribe Real Control Point notifications FAILED");
      }
    }
  }

  realConnected = true;
  proxyReady = true;
  lastTrainerPacketAt = millis();
  silenceDisconnectRequested = false;
  portENTER_CRITICAL(&cpTxMux);
  trainerControlAcquired = false;
  portEXIT_CRITICAL(&cpTxMux);

  // Acquire control before treating app Request Control as a local success.
  // Then replay the last accepted target, so a reconnect mid-workout restores ERG/simulation.
  // Must follow realConnected = true, which writeRealControlPoint requires.
  if (realControlPointChr != nullptr && realControlPointChr->canWrite())
  {
    if (hasLastControl)
    {
      QueuedCommand restore = lastControl;
      if (commandQueue.pushFront(restore))
      {
        EVT("[TRAINER] Restoring last control opcode=0x%02X target=%d", restore.opcode, restore.targetValue);
      }
    }

    QueuedCommand reqCtrl = {};
    reqCtrl.opcode = FTMS_CP_OP_REQUEST_CONTROL;
    reqCtrl.len = 1;
    reqCtrl.data[0] = FTMS_CP_OP_REQUEST_CONTROL;
    reqCtrl.connHandle = CommandQueue::NO_CONN_HANDLE;
    reqCtrl.retriesLeft = CP_MAX_RETRIES;
    commandQueue.pushFront(reqCtrl);
    processQueuedCommands();
  }

  EVT("[TRAINER] Connected, control requested");

  LOGLN("Trainer reale connesso. Proxy pronto per Garmin/Zwift/MyWhoosh.");

  return true;
}

// =====================================================
// SCAN CALLBACKS
// =====================================================

class RealScanCallbacks : public NimBLEScanCallbacks
{
  void onResult(const NimBLEAdvertisedDevice *advertisedDevice) override
  {
    String name = advertisedDevice->getName().c_str();
    String address = advertisedDevice->getAddress().toString().c_str();

#if DEBUG_LOG
    Serial.print("BLE trovato | Nome=");
    Serial.print(name.length() ? name : "(senza nome)");
    Serial.print(" | Address=");
    Serial.print(address);
    Serial.print(" | RSSI=");
    Serial.print(advertisedDevice->getRSSI());

    if (advertisedDevice->haveServiceUUID())
    {
      Serial.print(" | Service UUID=");
      Serial.print(advertisedDevice->getServiceUUID().toString().c_str());
    }

    Serial.println();
#endif

    bool matchByUUID =
      advertisedDevice->haveServiceUUID() &&
      advertisedDevice->isAdvertisingService(UUID_FTMS_SERVICE);

    std::string mfr = advertisedDevice->haveManufacturerData() ? advertisedDevice->getManufacturerData() : std::string();
    bool isBridge = TrainerMatcher::isBridgeAdvert(
      name, reinterpret_cast<const uint8_t *>(mfr.data()), mfr.size());

    char mac[sizeof(targetMac)];
    char nameFilter[sizeof(targetName)];
    portENTER_CRITICAL(&settingsMux);
    memcpy(mac, targetMac, sizeof(mac));
    memcpy(nameFilter, targetName, sizeof(nameFilter));
    portEXIT_CRITICAL(&settingsMux);

    TrainerMatch match = TrainerMatcher::classify(name, address, matchByUUID, isBridge, nameFilter, mac);

    if (match == TrainerMatch::CANDIDATE)
    {
      // Automatic mode: keep the closest trainer; the choice is made when the scan ends.
      int rssi = advertisedDevice->getRSSI();
      if (!haveCandidate || rssi > bestCandidateRssi)
      {
        haveCandidate = true;
        bestCandidateRssi = rssi;
        bestCandidateAddress = advertisedDevice->getAddress();
        snprintf(bestCandidateName, sizeof(bestCandidateName), "%s", name.length() ? advertisedDevice->getName().c_str() : "(no name)");
      }
      return;
    }

    if (match == TrainerMatch::CONNECT)
    {
      LOGLN("TRAINER TARGET TROVATO");

      Serial.print("Trainer matched: ");
      Serial.print(name.length() ? name : "(no name)");
      Serial.print(" | ");
      Serial.println(address);

      NimBLEDevice::getScan()->stop();

      scanning = false;
      doScan = false;

      // Copy address by value (eliminates heap allocation & leaks)
      realTrainerAddress = advertisedDevice->getAddress();
      snprintf(matchedTrainerName, sizeof(matchedTrainerName), "%s", name.length() ? advertisedDevice->getName().c_str() : "(no name)");
      learnOnConnect = false;
      doConnectReal = true;
    }
  }

  void onScanEnd(const NimBLEScanResults &results, int reason) override
  {
    scanning = false;

    LOG("Scan finito. Count=");
    LOG(results.getCount());
    LOG(" reason=");
    LOGLN(reason);

    if (!realConnected && !doConnectReal && haveCandidate)
    {
      EVT("[TRAINER] Closest trainer: %s %s (RSSI %d)", bestCandidateName,
          bestCandidateAddress.toString().c_str(), bestCandidateRssi);
      realTrainerAddress = bestCandidateAddress;
      memcpy(matchedTrainerName, bestCandidateName, sizeof(matchedTrainerName));
      learnOnConnect = true;
      doConnectReal = true;
      return;
    }

    if (!realConnected && !doConnectReal)
    {
      doScan = true;
      lastScanAt = millis() + (asleep ? SLEEP_SCAN_GAP_MS : 3000);
    }
  }
};

static RealScanCallbacks realScanCallbacks;

// =====================================================
// SETUP LOCAL GATT SERVER
// =====================================================

static void setupDeviceInformationService()
{
  NimBLEService *dis = proxyServer->createService(UUID_DIS_SERVICE);

  NimBLECharacteristic *manufacturer = dis->createCharacteristic(
    UUID_MANUFACTURER_NAME,
    NIMBLE_PROPERTY::READ
  );

  NimBLECharacteristic *model = dis->createCharacteristic(
    UUID_MODEL_NUMBER,
    NIMBLE_PROPERTY::READ
  );

  manufacturer->setValue(DEVICE_NAME);
  model->setValue("FTMS-CPS Bridge");
}

static void setupCyclingPowerService()
{
  NimBLEService *cps = proxyServer->createService(UUID_CPS_SERVICE);

  virtualCpsFeatureChr = cps->createCharacteristic(
    UUID_CYCLING_POWER_FEATURE,
    NIMBLE_PROPERTY::READ
  );

  virtualCpsSensorLocationChr = cps->createCharacteristic(
    UUID_SENSOR_LOCATION,
    NIMBLE_PROPERTY::READ
  );

  virtualCpsMeasurementChr = cps->createCharacteristic(
    UUID_CYCLING_POWER_MEASUREMENT,
    NIMBLE_PROPERTY::NOTIFY
  );

  virtualCpsMeasurementChr->setCallbacks(&genericCallbacks);

  if (cfgVirtualSpeed)
  {
    virtualCpsControlPointChr = cps->createCharacteristic(
      UUID_CYCLING_POWER_CONTROL_POINT,
      NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::INDICATE
    );
    virtualCpsControlPointChr->setCallbacks(&wheelControlPointCallbacks);
  }

  // Cycling Power Feature 0x2A65:
  // Bits 2 and 3 = wheel and crank revolution data supported.
  // Bits 20-21 = 0b01 (Not for use in a distributed system)
  uint8_t cpFeature[4];
  writeU32(cpFeature, 0, 0x00100000 | CPS_FEATURE_CRANK_REV_DATA |
                         (cfgVirtualSpeed ? CPS_FEATURE_WHEEL_REV_DATA : 0));
  virtualCpsFeatureChr->setValue(cpFeature, sizeof(cpFeature));

  // Sensor location: SENSOR_LOCATION_OTHER (0x00) prevents erroneous pedal calibration popups
  uint8_t sensorLocation[1] = {CPS_SENSOR_LOCATION};
  virtualCpsSensorLocationChr->setValue(sensorLocation, sizeof(sensorLocation));

  // Initial measurement: instantaneous power 0, wheel revolutions 0
  if (cfgVirtualSpeed)
  {
    uint8_t cpInitial[10] = {0};
    writeU16(cpInitial, 0, CPS_MEASUREMENT_FLAG_WHEEL_REV_DATA); // flags: Wheel Revolution Data present
    virtualCpsMeasurementChr->setValue(cpInitial, sizeof(cpInitial));
  }
  else
  {
    uint8_t cpInitial[4] = {0};
    virtualCpsMeasurementChr->setValue(cpInitial, sizeof(cpInitial));
  }
}

static void setupCyclingSpeedAndCadenceService()
{
  NimBLEService *csc = proxyServer->createService(UUID_CSC_SERVICE);

  virtualCscFeatureChr = csc->createCharacteristic(
    UUID_CSC_FEATURE,
    NIMBLE_PROPERTY::READ
  );

  virtualCscMeasurementChr = csc->createCharacteristic(
    UUID_CSC_MEASUREMENT,
    NIMBLE_PROPERTY::NOTIFY
  );

  virtualCscMeasurementChr->setCallbacks(&genericCallbacks);

  virtualCscControlPointChr = csc->createCharacteristic(
    UUID_SC_CONTROL_POINT,
    NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::INDICATE
  );
  virtualCscControlPointChr->setCallbacks(&wheelControlPointCallbacks);

  // CSC Feature 0x2A5C: Wheel and Crank Revolution Data Supported.
  uint8_t cscFeature[2];
  writeU16(cscFeature, 0, CSC_FEATURE_WHEEL_REV_DATA | CSC_FEATURE_CRANK_REV_DATA);
  virtualCscFeatureChr->setValue(cscFeature, sizeof(cscFeature));

  // Sensor Location 0x2A5D: Other (0x00)
  NimBLECharacteristic *cscSensorLocChr = csc->createCharacteristic(
    UUID_SENSOR_LOCATION,
    NIMBLE_PROPERTY::READ
  );
  uint8_t cscLoc[1] = {SENSOR_LOCATION_OTHER};
  cscSensorLocChr->setValue(cscLoc, sizeof(cscLoc));

  // Initial measurement: flags 0x01 (wheel data present), 7 bytes
  uint8_t cscInitial[7] = {0};
  cscInitial[0] = CSC_MEASUREMENT_WHEEL_REV_PRESENT; // 0x01
  virtualCscMeasurementChr->setValue(cscInitial, sizeof(cscInitial));
}

static void setupFitnessMachineService()
{
  NimBLEService *ftms = proxyServer->createService(UUID_FTMS_SERVICE);

  virtualFtmsFeatureChr = ftms->createCharacteristic(
    UUID_FTMS_FEATURE,
    NIMBLE_PROPERTY::READ
  );

  virtualIndoorBikeDataChr = ftms->createCharacteristic(
    UUID_INDOOR_BIKE_DATA,
    NIMBLE_PROPERTY::NOTIFY
  );

  virtualSupportedResistanceRangeChr = ftms->createCharacteristic(
    UUID_SUPPORTED_RESISTANCE_RANGE,
    NIMBLE_PROPERTY::READ
  );

  virtualSupportedPowerRangeChr = ftms->createCharacteristic(
    UUID_SUPPORTED_POWER_RANGE,
    NIMBLE_PROPERTY::READ
  );

  virtualControlPointChr = ftms->createCharacteristic(
    UUID_FTMS_CONTROL_POINT,
    NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::INDICATE
  );

  virtualStatusChr = ftms->createCharacteristic(
    UUID_FTMS_STATUS,
    NIMBLE_PROPERTY::NOTIFY
  );

  virtualIndoorBikeDataChr->setCallbacks(&genericCallbacks);
  virtualStatusChr->setCallbacks(&genericCallbacks);
  virtualControlPointChr->setCallbacks(&virtualControlPointCallbacks);

  // Fitness Machine Feature: 8 bytes
  uint32_t machineFeatures = 0x00004082; // Cadence + Power + Resistance supported
  if (cfgVirtualSpeed)
  {
    machineFeatures |= 0x00000004; // Bit 2: Total Distance Supported
  }
  uint32_t targetFeatures = 0x0000200C;  // Target Power, Resistance, and Simulation supported

  uint8_t featureData[8];
  featureData[0] = machineFeatures & 0xff;
  featureData[1] = (machineFeatures >> 8) & 0xff;
  featureData[2] = (machineFeatures >> 16) & 0xff;
  featureData[3] = (machineFeatures >> 24) & 0xff;

  featureData[4] = targetFeatures & 0xff;
  featureData[5] = (targetFeatures >> 8) & 0xff;
  featureData[6] = (targetFeatures >> 16) & 0xff;
  featureData[7] = (targetFeatures >> 24) & 0xff;

  virtualFtmsFeatureChr->setValue(featureData, sizeof(featureData));

  // Supported Power Range 0x2AD8
  uint8_t powerRange[6];
  writeS16(powerRange, 0, POWER_MIN_W);
  writeS16(powerRange, 2, POWER_MAX_W);
  writeU16(powerRange, 4, POWER_STEP_W);
  virtualSupportedPowerRangeChr->setValue(powerRange, sizeof(powerRange));

  // Supported Resistance Level Range 0x2AD6
  uint8_t resistanceRange[6];
  writeS16(resistanceRange, 0, RESISTANCE_MIN);
  writeS16(resistanceRange, 2, RESISTANCE_MAX);
  writeU16(resistanceRange, 4, RESISTANCE_STEP);
  virtualSupportedResistanceRangeChr->setValue(resistanceRange, sizeof(resistanceRange));

  // Initial Indoor Bike Data
  if (cfgVirtualSpeed)
  {
    uint8_t indoorInitial[9] = {0};
    writeU16(indoorInitial, 0, FTMS_IBD_FLAG_TOTAL_DISTANCE | FTMS_IBD_FLAG_INST_POWER);
    virtualIndoorBikeDataChr->setValue(indoorInitial, sizeof(indoorInitial));
  }
  else
  {
    uint8_t indoorInitial[4];
    writeU16(indoorInitial, 0, FTMS_IBD_FLAG_MORE_DATA | FTMS_IBD_FLAG_INST_POWER);
    writeS16(indoorInitial, 2, 0);
    virtualIndoorBikeDataChr->setValue(indoorInitial, sizeof(indoorInitial));
  }

  // Initial Control Point response
  uint8_t cpInitial[3] = {FTMS_CP_OP_RESPONSE_CODE, 0x00, FTMS_CP_RES_SUCCESS};
  virtualControlPointChr->setValue(cpInitial, sizeof(cpInitial));

  // Initial Status: Reset (0x01 per Bluetooth SIG FTMS spec)
  uint8_t statusInitial[1] = {FTMS_STATUS_RESET};
  virtualStatusChr->setValue(statusInitial, sizeof(statusInitial));
}

static void setupProxyServer()
{
  proxyServer = NimBLEDevice::createServer();
  proxyServer->setCallbacks(&proxyServerCallbacks);
  proxyServer->advertiseOnDisconnect(false);

  setupDeviceInformationService();
  setupCyclingPowerService();
  if (cfgSpeedSensor)
  {
    setupCyclingSpeedAndCadenceService();
  }
  setupFitnessMachineService();

  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  adv->reset();
  // Enable scan response before setting name so the local name goes to scan response,
  // ensuring that all 3 service UUIDs fit into the primary 31-byte advertising packet.
  adv->enableScanResponse(true);
  adv->setName(deviceName);
  adv->setAppearance(0x0480); // Generic Cycling

  adv->addServiceUUID(UUID_FTMS_SERVICE);
  adv->addServiceUUID(UUID_CPS_SERVICE);
  if (cfgSpeedSensor)
  {
    adv->addServiceUUID(UUID_CSC_SERVICE);
  }

  // Lets other TrainerBridges recognise this one and never pick it as their trainer.
  adv->setManufacturerData(TrainerMatcher::BRIDGE_MFR_DATA, sizeof(TrainerMatcher::BRIDGE_MFR_DATA));

  // FTMS service data for app discovery
  uint8_t ftmsServiceData[3] = {0x01, 0x20, 0x00};
  adv->setServiceData(UUID_FTMS_SERVICE, ftmsServiceData, sizeof(ftmsServiceData));

  adv->setMinInterval(32);
  adv->setMaxInterval(64);

  // Start the GATT server now while no connections are active, registering all services in NimBLE tables
  proxyServer->start();

  Serial.println("Proxy GATT server pronto");
}

// =====================================================
// SCANNER SETUP
// =====================================================

static void setupScanner()
{
  NimBLEScan *scan = NimBLEDevice::getScan();
  scan->setScanCallbacks(&realScanCallbacks, false);
  scan->setActiveScan(true);
  scan->setInterval(100);
  scan->setWindow(99);

  doScan = true;
  lastScanAt = millis();
}

// =====================================================
// COMMAND PROCESSING & STATE MACHINE
// =====================================================

// Requeues a failed command for another attempt, or fails it to its sender.
static void retryOrFail(QueuedCommand cmd, const char *why)
{
  if (cmd.retriesLeft > 0)
  {
    cmd.retriesLeft--;
    if (commandQueue.pushFront(cmd))
    {
      EVT("[CP] opcode=0x%02X %s, retrying (%u left)", cmd.opcode, why, cmd.retriesLeft);
      return;
    }
  }

  EVT("[CP] opcode=0x%02X %s, failing to connHandle=%d", cmd.opcode, why, cmd.connHandle);
  sendVirtualControlPointResponse(cmd.opcode, FTMS_CP_RES_OPERATION_FAILED, cmd.connHandle);
}

// Drops the trainer link so the normal reconnect path (scan, connect, Request Control,
// restore last target) runs. Used when the link looks up but is no longer working.
static void forceTrainerReconnect(const char *why)
{
  if (!realConnected || realClient == nullptr || silenceDisconnectRequested) return;

  EVT("[WATCHDOG] %s: forcing trainer reconnect", why);
  silenceDisconnectRequested = true;
  silenceDisconnectAt = millis();
  realClient->disconnect();
}

static void processQueuedCommands()
{
  const unsigned long now = millis();

  portENTER_CRITICAL(&cpTxMux);
  bool waiting = cpTxState == CpTxState::WAITING_RESPONSE;
  bool writeFailed = waiting && cpWriteFailed;
  bool timedOut = waiting && !writeFailed && now - pendingCpSince > CP_TIMEOUT_MS;
  bool writeInFlight = cpWriteInFlight;
  unsigned long writeSince = cpWriteSince;
  QueuedCommand expired = pendingCp;
  if (writeFailed)
  {
    cpTxState = CpTxState::IDLE;
    cpWriteFailed = false;
  }
  else if (timedOut)
  {
    cpTxState = CpTxState::TIMED_OUT;
    pendingCp.connHandle = CommandQueue::NO_CONN_HANDLE;
  }
  portEXIT_CRITICAL(&cpTxMux);

  if (writeFailed)
  {
    retryOrFail(expired, "rejected by trainer link");
    return;
  }

  if (waiting)
  {
    if (timedOut)
    {
      retryOrFail(expired, "timed out");
    }
    return;
  }

  // Only one ATT request may be outstanding: wait for the previous write response.
  if (writeInFlight)
  {
    if (now - writeSince > CP_WRITE_STUCK_MS)
    {
      forceTrainerReconnect("Control Point write unanswered");
    }
    return;
  }

  // Ready for next command
  QueuedCommand cmd;
  if (!commandQueue.pop(cmd))
  {
    return;
  }

  if (!realConnected || realControlPointChr == nullptr)
  {
    sendVirtualControlPointResponse(cmd.opcode, FTMS_CP_RES_OPERATION_FAILED, cmd.connHandle);
    return;
  }

  // Start waiting before the write: the trainer's response is delivered on the
  // host task and can arrive before the write call returns.
  portENTER_CRITICAL(&cpTxMux);
  cpTxState = CpTxState::WAITING_RESPONSE;
  pendingCp = cmd;
  pendingCpSince = now;
  portEXIT_CRITICAL(&cpTxMux);

  bool ok = writeRealControlPoint(cmd.data, cmd.len);

  if (!ok)
  {
    portENTER_CRITICAL(&cpTxMux);
    if (cpTxState == CpTxState::WAITING_RESPONSE && pendingCp.opcode == cmd.opcode)
    {
      cpTxState = CpTxState::IDLE;
    }
    portEXIT_CRITICAL(&cpTxMux);

    retryOrFail(cmd, "write failed");
  }
}

// =====================================================
// RUNTIME SETTINGS
// =====================================================

// Copies the trainer target from settings to what the scan callbacks read.
static void syncTargetFromSettings()
{
  const BridgeSettings &c = settings.get();
  portENTER_CRITICAL(&settingsMux);
  memcpy(targetMac, c.trainerMac, sizeof(targetMac));
  memcpy(targetName, c.trainerName, sizeof(targetName));
  portEXIT_CRITICAL(&settingsMux);
}

// Settings that take effect without a reboot.
static void applyLiveSettings()
{
  const BridgeSettings &c = settings.get();
  portENTER_CRITICAL(&telemetryMux);
  powerFilter.setScale(c.powerScale);
  VirtualSpeedModel::configure(c.massKg, c.wheelMm / 1000.0f);
  cfgTrainerSpeed = c.trainerSpeed;
  portEXIT_CRITICAL(&telemetryMux);
}

static void applySettingsAtBoot()
{
  settings.load();
  const BridgeSettings &c = settings.get();
  cfgVirtualSpeed = c.virtualSpeed;
  cfgSpeedSensor = c.speedSensor;
  syncTargetFromSettings();
  applyLiveSettings();

  if (c.deviceName[0] != '\0')
  {
    snprintf(deviceName, sizeof(deviceName), "%s", c.deviceName);
  }
  else if (DEVICE_NAME_ADD_SUFFIX)
  {
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_BT);
    snprintf(deviceName, sizeof(deviceName), "%.18s-%02X%02X", DEVICE_NAME, mac[4], mac[5]);
  }
  else
  {
    snprintf(deviceName, sizeof(deviceName), "%s", DEVICE_NAME);
  }

  Serial.print("Trainer: ");
  if (c.trainerMac[0] != '\0') Serial.printf("MAC %s%s\n", c.trainerMac, settings.isSaved("trainer_mac") ? " (saved)" : "");
  else if (c.trainerName[0] != '\0') Serial.printf("name contains \"%s\"\n", c.trainerName);
  else Serial.println("automatic (closest FTMS trainer)");
}

// Saves the automatically chosen trainer so the bridge never switches to another one.
static void rememberTrainer(const char *mac)
{
  settings.learnTrainer(mac);
  syncTargetFromSettings();
  EVT("[TRAINER] Remembered %s (hold BOOT %lus or send 'forget' to change)", mac, BOOT_BUTTON_HOLD_MS / 1000);
}

// =====================================================
// SLEEP
// =====================================================

static void dropProxyClients()
{
  for (uint16_t handle : proxyServer->getPeerDevices())
  {
    proxyServer->disconnect(handle);
  }
}

// Restarts the idle time, and wakes the bridge if it was asleep.
static void noteActivity(const char *why)
{
  lastActivityAt = millis();
  if (!asleep) return;

  asleep = false;
  lastScanAt = millis(); // Search again at once.
  EVT("[SLEEP] Awake: %s", why);
}

static void enterSleep()
{
  EVT("[SLEEP] No pedalling for %u min: going to sleep", (unsigned)settings.get().sleepMin);
  asleep = true;
  hasLastControl = false; // The next ride must not start with this one's target.
  stopProxyAdvertising();
  dropProxyClients();
  forceTrainerReconnect("Going to sleep");
}

static void updateSleep(bool buttonDown)
{
  if (pedalSeen)
  {
    pedalSeen = false;
    noteActivity("pedalling");
  }
  if (wakePress.update(buttonDown, millis())) noteActivity("button");

  if (!asleep)
  {
    const unsigned long idleMs = settings.get().sleepMin * 60000UL;
    if (idleMs != 0 && millis() - lastActivityAt >= idleMs) enterSleep();
    return;
  }

  if (realConnected && millis() - sleepProbeSince >= SLEEP_PROBE_MS)
  {
    forceTrainerReconnect("Asleep, nobody pedalling");
  }

  // A client that connected just as the bridge fell asleep.
  static unsigned long lastDropAt = 0;
  if (proxyServer->getConnectedCount() > 0 && millis() - lastDropAt >= 1000)
  {
    lastDropAt = millis();
    dropProxyClients();
  }
}

static void forgetTrainer(const char *why)
{
  noteActivity("trainer forgotten");
  settings.forgetTrainer();
  syncTargetFromSettings();
  statusLed.confirm(1500);
#if BOARD_HAS_RGB_STATUS_LED
  rgbStatusLed.confirm(1500);
#endif
  EVT("[TRAINER] %s: trainer forgotten, searching for the closest one", why);
  forceTrainerReconnect("Trainer forgotten");
}

// =====================================================
// SERIAL STATUS & NON-BLOCKING CLI
// =====================================================

static void printStatus()
{
  Serial.println();
  Serial.println("===== TRAINERBRIDGE STATUS =====");

  Serial.print("realConnected: ");
  Serial.println(realConnected ? "true" : "false");

  Serial.print("asleep: ");
  Serial.println(asleep ? "true" : "false");

  Serial.print("proxyReady: ");
  Serial.println(proxyReady ? "true" : "false");

  portENTER_CRITICAL(&cpTxMux);
  bool controlAcquired = trainerControlAcquired;
  portEXIT_CRITICAL(&cpTxMux);
  Serial.print("trainerControlAcquired: ");
  Serial.println(controlAcquired ? "true" : "false");

  Serial.print("proxy clients: ");
  Serial.println(proxyServer ? proxyServer->getConnectedCount() : 0);

  Serial.print("trainerMatch: ");
  if (settings.get().trainerMac[0] != '\0')
  {
    Serial.print("MAC equals ");
    Serial.println(settings.get().trainerMac);
  }
  else if (settings.get().trainerName[0] != '\0')
  {
    Serial.print("name contains \"");
    Serial.print(settings.get().trainerName);
    Serial.println("\" (case-insensitive)");
  }
  else
  {
    Serial.println("automatic (closest FTMS trainer)");
  }

  Serial.print("trainer: ");
  Serial.println(realConnected ? matchedTrainerName : "(not connected)");

  Serial.print("bluetoothName: ");
  Serial.println(deviceName);

  Serial.print("realPowerW: ");
  Serial.println(powerFilter.getLastRaw());

  Serial.print("outputPowerW: ");
  Serial.println(powerFilter.getLastOutput());

  Serial.print("speedSource: ");
  Serial.println(settings.get().trainerSpeed ? "trainer" : "virtual");

  Serial.print("virtualSpeedKmh: ");
  Serial.println(virtualSpeedModel.getSpeedKmh(), 2);

  Serial.print("virtualDistanceKm: ");
  Serial.println(virtualSpeedModel.getDistanceKm(), 3);

  Serial.print("cumulativeWheelRevs: ");
  Serial.println(virtualSpeedModel.getCumulativeRevs());

  Serial.print("powerScale: ");
  Serial.println(powerFilter.getScale(), 2);

  Serial.print("activeTargetPower: ");
  Serial.println(activeTargetPower);

  Serial.print("packetsFromTrainer: ");
  Serial.println(packetsFromTrainer);

  Serial.print("packetsToGarmin: ");
  Serial.println(packetsToGarmin);

  Serial.print("packetsToApp: ");
  Serial.println(packetsToApp);

  Serial.print("queuedCommands: ");
  Serial.println(commandQueue.count());

  Serial.print("cpTxState: ");
  Serial.println(cpTxState == CpTxState::IDLE ? "IDLE" :
                 (cpTxState == CpTxState::WAITING_RESPONSE ? "WAITING_RESPONSE" : "TIMED_OUT"));

  Serial.print("proxyAdvertisingStartedOnce: ");
  Serial.println(proxyAdvertisingStartedOnce ? "true" : "false");

  Serial.print("statusLed: ");
#if BOARD_HAS_RGB_STATUS_LED
  Serial.printf("RGB, GPIO %d\n", RGB_STATUS_LED_PIN);
#else
  if (!ENABLE_STATUS_LED)
  {
    Serial.println("disabled");
  }
  else
  {
    Serial.print("GPIO ");
    Serial.print(STATUS_LED_PIN);
    Serial.print(" [");
    Serial.print(statusLed.getState() == LedState::SOLID_ON ? "SOLID_ON" :
                 (statusLed.getState() == LedState::BLINK_SCANNING ? "BLINK_SCANNING" : "OFF"));
    Serial.println("]");
  }
#endif

  Serial.println("==============================");
  Serial.println();
}

static const char *onOff(bool v) { return v ? "on" : "off"; }

// Machine-readable settings dump, parsed by the web page. One key=value per line.
static void printConfig()
{
  const BridgeSettings &c = settings.get();
  Serial.println("CONFIG BEGIN");
  Serial.printf("device_name=%s\n", deviceName);
  Serial.printf("name=%s\n", c.deviceName);
  Serial.printf("trainer_mac=%s\n", c.trainerMac);
  Serial.printf("trainer_mac_pinned=%s\n", c.trainerPinned ? "yes" : "no");
  Serial.printf("trainer_name=%s\n", c.trainerName);
  Serial.printf("trainer_connected=%s\n", realConnected ? "yes" : "no");
  Serial.printf("trainer_current=%s\n", realConnected ? matchedTrainerName : "");
  Serial.printf("power_scale=%.2f\n", (double)c.powerScale);
  Serial.printf("mass_kg=%.1f\n", (double)c.massKg);
  Serial.printf("wheel_mm=%u\n", (unsigned)c.wheelMm);
  Serial.printf("virtual_speed=%s\n", onOff(c.virtualSpeed));
  Serial.printf("speed_source=%s\n", c.trainerSpeed ? "trainer" : "virtual");
  Serial.printf("speed_sensor=%s\n", onOff(c.speedSensor));
  Serial.printf("sleep_min=%u\n", (unsigned)c.sleepMin);
  Serial.println("CONFIG END");
}

static void printHelp()
{
  Serial.println("Commands:");
  Serial.println("  status                 live connection and power state");
  Serial.println("  config                 saved settings");
  Serial.println("  set <key> <value>      save a setting (empty value = factory default)");
  Serial.println("      keys: trainer_mac, trainer_name, name, power_scale, mass_kg,");
  Serial.println("            wheel_mm, virtual_speed, speed_source, speed_sensor,");
  Serial.println("            sleep_min");
  Serial.println("  forget                 forget the trainer and pick the closest one again");
  Serial.println("  reset                  erase all saved settings and reboot");
  Serial.println("  reboot                 restart the bridge");
  Serial.println("  scale 1.05             power calibration until reboot (testing)");
  Serial.println("  p 200                  send an ERG target to the trainer (testing)");
  Serial.println("  adv / noadv            start or stop advertising");
}

static void executeSerialCommand(const char *rawCmd)
{
  // Split into a lowercase keyword and the rest, whose case is kept (names, MACs).
  char line[sizeof(serialRxBuf)];
  snprintf(line, sizeof(line), "%s", rawCmd);
  char *p = line;
  while (*p == ' ' || *p == '\t') p++;
  char *end = p + strlen(p);
  while (end > p && (end[-1] == ' ' || end[-1] == '\t' || end[-1] == '\r')) *--end = '\0';
  if (*p == '\0') return;

  char *args = p;
  while (*args != '\0' && *args != ' ' && *args != '\t') args++;
  if (*args != '\0') *args++ = '\0';
  while (*args == ' ' || *args == '\t') args++;
  for (char *k = p; *k != '\0'; k++) *k = (char)tolower((unsigned char)*k);
  const char *cmd = p;

  if (!strcmp(cmd, "status"))
  {
    printStatus();
  }
  else if (!strcmp(cmd, "config"))
  {
    printConfig();
  }
  else if (!strcmp(cmd, "set"))
  {
    char *key = args;
    char *value = key;
    while (*value != '\0' && *value != ' ' && *value != '\t') value++;
    if (*value != '\0') *value++ = '\0';
    while (*value == ' ' || *value == '\t') value++;
    for (char *k = key; *k != '\0'; k++) *k = (char)tolower((unsigned char)*k);

    SetResult result = settings.set(key, value);
    if (result == SetResult::UNKNOWN_KEY)
    {
      Serial.printf("ERR unknown key '%s'\n", key);
    }
    else if (result == SetResult::INVALID_VALUE)
    {
      Serial.printf("ERR invalid value for %s\n", key);
    }
    else
    {
      Serial.printf("OK %s\n", key);
      noteActivity("setting changed");
      if (result == SetResult::OK_REBOOT)
      {
        Serial.println("REBOOT NEEDED");
      }
      else if (!strcmp(key, "trainer_mac") || !strcmp(key, "trainer_name"))
      {
        syncTargetFromSettings();
        forceTrainerReconnect("Trainer setting changed");
      }
      else
      {
        applyLiveSettings();
      }
    }
  }
  else if (!strcmp(cmd, "forget"))
  {
    forgetTrainer("Serial command");
    Serial.println("OK forget");
  }
  else if (!strcmp(cmd, "reset"))
  {
    settings.resetAll();
    Serial.println("OK reset, rebooting");
    Serial.flush();
    esp_restart();
  }
  else if (!strcmp(cmd, "reboot"))
  {
    Serial.println("OK rebooting");
    Serial.flush();
    esp_restart();
  }
  else if (!strcmp(cmd, "adv"))
  {
    startProxyAdvertising();
  }
  else if (!strcmp(cmd, "noadv"))
  {
    stopProxyAdvertising();
  }
  else if (!strcmp(cmd, "scale"))
  {
    float sc = strtof(args, nullptr);

    if (sc >= 0.1f && sc <= 5.0f)
    {
      powerFilter.setScale(sc);
      Serial.print("powerScale=");
      Serial.println(powerFilter.getScale(), 2);
    }
    else
    {
      Serial.println("Invalid scale (0.1 - 5.0)");
    }
  }
  else if (!strcmp(cmd, "p"))
  {
    int watts = atoi(args);

    if (watts > 0 && watts <= POWER_MAX_W && realConnected && realControlPointChr != nullptr)
    {
      uint8_t c[3];
      c[0] = FTMS_CP_OP_SET_TARGET_POWER;
      writeS16(c, 1, (int16_t)watts);

      commandQueue.push(c, sizeof(c), FTMS_CP_OP_SET_TARGET_POWER, (int16_t)watts);
      Serial.print("Target power queued: ");
      Serial.println(watts);
    }
  }
  else
  {
    printHelp();
  }
}

static void handleSerialNonBlocking()
{
  while (Serial.available() > 0)
  {
    char c = (char)Serial.read();

    if (c == '\r') continue;

    if (c == '\n')
    {
      if (serialRxLen > 0)
      {
        serialRxBuf[serialRxLen] = '\0';
        executeSerialCommand(serialRxBuf);
        serialRxLen = 0;
      }
    }
    else
    {
      if (serialRxLen < sizeof(serialRxBuf) - 1)
      {
        serialRxBuf[serialRxLen++] = c;
      }
    }
  }
}

// =====================================================
// SETUP & LOOP
// =====================================================

void setup()
{
  // Disable brownout detector to prevent resets caused by microsecond voltage dips when USB RF initializes
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

  Serial.begin(115200);
  delay(1000);

  statusLed.begin(
    STATUS_LED_PIN,
    STATUS_LED_ACTIVE_HIGH,
    ENABLE_STATUS_LED,
    STATUS_LED_BLINK_WHILE_SCANNING
  );
#if BOARD_HAS_RGB_STATUS_LED
  rgbStatusLed.begin(RGB_STATUS_LED_PIN);
#endif

  Serial.println();
  Serial.println("TrainerBridge boot");

  Serial.print("Status LED self-check: ");
  Serial.println(StatusLed::selfCheck() ? "OK" : "FAILED");

  Serial.print("Virtual speed model self-check: ");
  Serial.println(VirtualSpeedModel::selfCheck() ? "OK" : "FAILED");

  Serial.print("Trainer matcher self-check: ");
  Serial.println(TrainerMatcher::selfCheck() ? "OK" : "FAILED");

  Serial.print("Settings self-check: ");
  Serial.println(SettingsStore::selfCheck() ? "OK" : "FAILED");

  applySettingsAtBoot();
  Serial.print("Bluetooth name: ");
  Serial.println(deviceName);

  if (ENABLE_BOOT_BUTTON && BOOT_BUTTON_PIN >= 0)
  {
    pinMode(BOOT_BUTTON_PIN, BOOT_BUTTON_MODE);
  }

  NimBLEDevice::init(deviceName);

  // Set transmission power to P9 (+9 dBm): maximum range and link robustness
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);
  NimBLEDevice::setMTU(185);

#ifdef MYNEWT_VAL_MSYS_1_BLOCK_COUNT
  Serial.printf("NimBLE msys1 blocks: %d\n", (int)MYNEWT_VAL_MSYS_1_BLOCK_COUNT);
#endif

  setupProxyServer();
  setupScanner();
  lastActivityAt = millis();

  Serial.println("Setup completato");
}

void loop()
{
  // Asleep: LED off, also during a probe.
  statusLed.update(realConnected && !asleep, !asleep && (scanning || doScan || doConnectReal));
#if BOARD_HAS_RGB_STATUS_LED
  rgbStatusLed.update(realConnected, doConnectReal, proxyServer ? proxyServer->getConnectedCount() : 0, asleep);
#endif

  handleSerialNonBlocking();

  const bool buttonDown =
    ENABLE_BOOT_BUTTON && BOOT_BUTTON_PIN >= 0 && digitalRead(BOOT_BUTTON_PIN) == LOW;
  updateSleep(buttonDown);

  if (bootButton.update(buttonDown, millis()))
  {
    forgetTrainer("BOOT button held");
  }

  // Process queued app commands outside BLE callback
  processQueuedCommands();

  // Connect to real trainer when matched
  if (doConnectReal)
  {
    doConnectReal = false;

    if (connectToRealTrainer())
    {
      Serial.println("Trainer reale connesso. Proxy visibile a Garmin/Zwift/MyWhoosh.");
      sleepProbeSince = millis();
      if (learnOnConnect)
      {
        learnOnConnect = false;
        rememberTrainer(realTrainerAddress.toString().c_str());
      }
    }
    else
    {
      Serial.println("Connect real trainer fallita. Riprovo scan tra 3 secondi.");

      realConnected = false;
      proxyReady = false;

      stopProxyAdvertising();

      doScan = true;
      lastScanAt = millis() + (asleep ? SLEEP_PROBE_GAP_MS : 3000);
    }
  }

  // Periodic trainer scan
  if (!realConnected && doScan && !scanning && millis() >= lastScanAt)
  {
    Serial.println("Avvio scan trainer reale...");

    stopProxyAdvertising();

    NimBLEScan *scan = NimBLEDevice::getScan();
    scan->clearResults();

    haveCandidate = false;
    bestCandidateRssi = -128;

    scanning = true;
    doScan = false;

    // The short scan is enough for a known trainer, which connects as soon as it is seen.
    // Choosing the closest one needs the full scan.
    const bool knownTrainer = targetMac[0] != '\0' || targetName[0] != '\0';
    if (!scan->start(asleep && knownTrainer ? SLEEP_SCAN_MS : 8000, false, true))
    {
      Serial.println("Avvio scan fallito. Riprovo tra 3 secondi.");
      scanning = false;
      doScan = true;
      lastScanAt = millis() + 3000;
    }
  }

  // Keep proxy advertising active whenever fewer than 2 clients are connected
  if (realConnected && proxyReady && proxyServer != nullptr)
  {
    if (proxyServer->getConnectedCount() < 2)
    {
      startProxyAdvertising();
    }
    else
    {
      stopProxyAdvertising();
    }
  }

  // Power stale watchdog: zero output power if trainer telemetry pauses, but do not
  // emit FTMS_STATUS_STOPPED so transient BLE hiccups never abort an ERG workout.
  if (realConnected)
  {
    const unsigned long now = millis();
    bool staleTriggered = false;

    portENTER_CRITICAL(&telemetryMux);
    if (powerFilter.isStale(now) && powerFilter.getLastOutput() != 0)
    {
      powerFilter.reset();
      virtualSpeedModel.stop(now);
      staleTriggered = true;
    }
    portEXIT_CRITICAL(&telemetryMux);

    if (staleTriggered)
    {
      EVT("[WATCHDOG] No trainer data for %lu ms: reporting 0 W", POWER_STALE_TIMEOUT_MS);
      notifyBoth(0);
    }

    // Trainer link health: the trainer streams data even when idle. If it goes silent,
    // drop and rebuild the link; if even that does not complete, restart the bridge.
    // Signed difference: the host task may stamp a packet after 'now' was read.
    const unsigned long lastPacketAt = lastTrainerPacketAt;
    if (!silenceDisconnectRequested && (long)(now - lastPacketAt) > (long)TRAINER_SILENCE_RECONNECT_MS)
    {
      forceTrainerReconnect("Trainer silent");
    }
    else if (silenceDisconnectRequested && now - silenceDisconnectAt > TRAINER_RECONNECT_STUCK_MS)
    {
      EVT("[WATCHDOG] Trainer disconnect did not complete: restarting bridge");
      Serial.flush();
      esp_restart();
    }
  }

#if DEBUG_LOG
  if (millis() - lastDebugAt > 2000)
  {
    lastDebugAt = millis();

    Serial.print("Live | real=");
    Serial.print(realConnected ? "Y" : "N");

    Serial.print(" ready=");
    Serial.print(proxyReady ? "Y" : "N");

    Serial.print(" clients=");
    Serial.print(proxyServer ? proxyServer->getConnectedCount() : 0);

    Serial.print(" power=");
    Serial.print(powerFilter.getLastOutput());

    Serial.print(" target=");
    Serial.print(activeTargetPower);

    Serial.print(" in=");
    Serial.print(packetsFromTrainer);

    Serial.print(" garmin=");
    Serial.print(packetsToGarmin);

    Serial.print(" app=");
    Serial.println(packetsToApp);
  }
#endif

  delay(1);
}
